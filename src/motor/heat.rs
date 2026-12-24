//! Heat in the stator's section: from the winding and the iron to the stator's far edge and on to the
//! surroundings. The rotor makes no heat here and has no cooling of its own, so it takes the temperature of the bore.

use super::mesh::{MotorMesh, Region};
use super::solve::{gradient_matrix, NONE};
use super::sparse2d::Pattern;
use super::spec::MotorSpec;
use anyhow::{Result, bail};
use std::collections::HashSet;
use std::f64::consts::PI;

/// Insulation between the wires and its mixture with copper [W/(m·K)]; paper and gaps around the coil: thickness
/// [m] and conductivity.
const RESIN: f64 = 0.2;
const COPPER: f64 = 390.0;
const LINER: (f64, f64) = (0.3e-3, 0.2);

/// Conductivities [W/(m·K)], stack length [m], far edge to surroundings [K/W].
pub struct Conduct {
    pub iron: f64,
    pub coil: f64,
    pub length: f64,
    pub to_ambient: f64,
}

/// Temperature rises [K].
#[derive(Clone, Copy, Debug, Default)]
pub struct Rise {
    pub coil: f64,
    pub coil_top: f64,
    pub bore: f64,
    pub surface: f64,
}

/// Across a bundle of round wires in resin (Hashin and Shtrikman's lower bound).
pub fn across_wires(fill: f64) -> f64 {
    RESIN * ((1.0 + fill) * COPPER + (1.0 - fill) * RESIN) / ((1.0 - fill) * COPPER + (1.0 + fill) * RESIN)
}

/// Rises caused by 1 W in the whole motor, shared between the stator's triangles by `weight` × area.
pub fn spread(mesh: &MotorMesh, c: &Conduct, weight: &[f64]) -> Result<Rise> {
    let tris = 0..mesh.stator_tris;
    let k: Vec<f64> = mesh.region[tris.clone()].iter().map(|r| match r {
        Region::Coil { .. } => c.coil,
        Region::StatorSteel => c.iron,
        // the slot's opening
        _ => 0.0,
    }).collect();
    // unknowns: nodes of coils and iron; both sides of the part have the same temperature
    let mut same: Vec<u32> = (0..mesh.stator_nodes as u32).collect();
    for &(e, s) in mesh.pairs.iter().filter(|p| (p.0 as usize) < mesh.stator_nodes) {
        same[e as usize] = s;
    }
    let mut dof = vec![NONE; mesh.stator_nodes];
    let mut at = vec![];
    for t in tris.clone().filter(|&t| k[t] > 0.0) {
        for i in mesh.tris[t].map(|i| same[i as usize] as usize) {
            if dof[i] == NONE {
                dof[i] = at.len() as u32;
                at.push(mesh.nodes[i]);
            }
        }
    }
    let of = |i: u32| dof[same[i as usize] as usize];
    let mut edges = vec![];
    for t in tris.clone().filter(|&t| k[t] > 0.0) {
        let d = mesh.tris[t].map(of);
        (0..6).for_each(|a| (0..a).for_each(|b| edges.push((d[a], d[b]))));
    }
    let pattern = Pattern::new(at.len(), &edges, &at);
    let (mut a, mut f) = (pattern.zeros(), vec![0.0; at.len()]);
    let mut add = |d: &[u32], m: &dyn Fn(usize, usize) -> f64| {
        for r in 0..d.len() {
            for s in 0..=r {
                let twice = if r != s && d[r] == d[s] { 2.0 } else { 1.0 };
                a[pattern.place(d[r], d[s])] += twice * m(r, s);
            }
        }
    };
    let all: f64 = tris.clone().map(|t| weight[t] * mesh.area(t)).sum::<f64>() * mesh.repeats as f64 * c.length;
    if !(all > 0.0) {
        return Ok(Rise::default());
    }
    // film on the far edge that lets 1 W through at `to_ambient`
    let far: HashSet<u32> = mesh.edge.iter().copied().filter(|i| (*i as usize) < mesh.stator_nodes).collect();
    let r = far.iter().next().map_or(1.0, |i| mesh.nodes[*i as usize][0].hypot(mesh.nodes[*i as usize][1]));
    let film = 1.0 / (c.to_ambient * 2.0 * PI * r * c.length);
    let mut rim: Vec<([u32; 3], f64)> = vec![];
    for t in tris.clone().filter(|&t| k[t] > 0.0) {
        let n = mesh.tris[t];
        let d = n.map(of);
        let g = mesh.gauss(t);
        let ke = gradient_matrix(&g, k[t]);
        add(&d, &|r, s| ke[r][s]);
        for g in &g {
            (0..6).for_each(|i| f[d[i] as usize] += g.w * g.n[i] * weight[t] / all);
        }
        for (i, j, m) in [(0, 1, 3), (1, 2, 4), (2, 0, 5)] {
            if [n[i], n[j], n[m]].iter().all(|x| far.contains(x)) {
                let (p, q) = (mesh.nodes[n[i] as usize], mesh.nodes[n[j] as usize]);
                // length of the arc over the chord
                let l = 2.0 * r * ((p[0] - q[0]).hypot(p[1] - q[1]) / (2.0 * r)).min(1.0).asin();
                const M: [[f64; 3]; 3] = [[4.0, -1.0, 2.0], [-1.0, 4.0, 2.0], [2.0, 2.0, 16.0]];
                let e = [d[i], d[j], d[m]];
                add(&e, &|r, s| film * l / 30.0 * M[r][s]);
                rim.push((e, l));
            }
        }
    }
    let x = pattern.factor(&a)?.solve(&f);
    let mean = |v: &mut dyn Iterator<Item = (f64, f64)>| {
        let (s, w) = v.fold((0.0, 0.0), |a, x| (a.0 + x.0 * x.1, a.1 + x.1));
        s / w
    };
    let coils = || tris.clone().filter(|&t| matches!(mesh.region[t], Region::Coil { .. }));
    let edge_r = tris.clone().filter(|&t| mesh.region[t] == Region::StatorSteel).flat_map(|t| mesh.tris[t]).map(|i| mesh.nodes[i as usize][0].hypot(mesh.nodes[i as usize][1]));
    let near = if r > mesh.ring_radii[1] { edge_r.fold(f64::INFINITY, f64::min) } else { edge_r.fold(0.0, f64::max) };
    let face = (0..mesh.stator_nodes as u32).filter(|&i| of(i) != NONE && (mesh.nodes[i as usize][0].hypot(mesh.nodes[i as usize][1]) / near - 1.0).abs() < 1e-3);
    Ok(Rise {
        coil: mean(&mut coils().flat_map(|t| mesh.gauss(t).map(|g| ((0..6).map(|i| g.n[i] * x[of(mesh.tris[t][i]) as usize]).sum(), g.w)))),
        coil_top: coils().flat_map(|t| mesh.tris[t]).map(|i| x[of(i) as usize]).fold(0.0, f64::max),
        bore: mean(&mut face.map(|i| (x[of(i) as usize], 1.0))),
        surface: mean(&mut rim.iter().map(|(e, l)| ((x[e[0] as usize] + x[e[1] as usize] + 4.0 * x[e[2] as usize]) / 6.0, *l))),
    })
}

/// Steady temperatures [°C] of a motor.
#[derive(Clone, Copy, Debug)]
pub struct Temperatures {
    pub winding: f64,
    pub hottest: f64,
    pub magnet: f64,
    pub surface: f64,
}

/// How a motor warms up per watt of copper loss, and by its iron loss.
pub struct Warming {
    copper: Rise,
    /// Drop across the paper around the coils [K/W].
    liner: f64,
}

impl Warming {
    pub fn new(mesh: &MotorMesh, s: &MotorSpec, iron: f64) -> Result<Warming> {
        let coils: Vec<f64> = mesh.region[..mesh.stator_tris].iter().map(|r| matches!(r, Region::Coil { .. }) as u8 as f64).collect();
        let q = s.slot()?;
        let (p3, p4) = (q.p[2], q.p[3]);
        let around = 2.0 * (p4[0] - p3[0]).hypot(p4[1] - p3[1]) + 2.0 * q.r_yoke * p4[1].atan2(p4[0]);
        let wall = s.slots as f64 * around * 1e-3 * s.length * 1e-3;
        Ok(Warming { copper: spread(mesh, &Self::conduct(s, iron), &coils)?, liner: LINER.0 / LINER.1 / wall })
    }
    fn conduct(s: &MotorSpec, iron: f64) -> Conduct {
        Conduct { iron: iron * s.stacking_factor, coil: across_wires(s.slot_fill), length: s.length * 1e-3, to_ambient: s.housing_resistance }
    }

    /// `cold`: copper loss at 20 °C [W], growing by `growth` per kelvin; `iron`: its loss [W], shared by `weight`.
    pub fn settle(&self, mesh: &MotorMesh, s: &MotorSpec, conductivity: f64, cold: f64, growth: f64, iron: f64, weight: &[f64]) -> Result<Temperatures> {
        let from_iron = if iron > 0.0 { spread(mesh, &Self::conduct(s, conductivity), weight)? } else { Rise::default() };
        let base = s.ambient_temperature + iron * from_iron.coil;
        let per_watt = self.copper.coil + self.liner;
        // T = base + R·P₂₀·(1 + α(T − 20)): hotter copper makes more heat
        let gain = per_watt * cold * growth;
        let winding = (base + per_watt * cold * (1.0 - 20.0 * growth)) / (1.0 - gain);
        if gain >= 1.0 || winding > 400.0 {
            bail!("the winding would {}: with housing_resistance {} K/W this current is too much. Lower current or housing_resistance, or give the motor more copper", if gain >= 1.0 { "heat up without end".into() } else { format!("reach {winding:.0} °C") }, s.housing_resistance);
        }
        let copper = cold * (1.0 + growth * (winding - 20.0));
        let at = |c: f64, i: f64| s.ambient_temperature + copper * c + iron * i;
        Ok(Temperatures {
            winding,
            hottest: at(self.copper.coil_top + self.liner, from_iron.coil_top),
            magnet: at(self.copper.bore, from_iron.bore),
            surface: at(self.copper.surface, from_iron.surface),
        })
    }
}
