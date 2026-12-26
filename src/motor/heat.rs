//! Heat in the stator's section: from the winding and the iron to the stator's far edge and on to the
//! surroundings. The rotor makes no heat here and has no cooling of its own, so it follows the temperature of the bore,
//! through the air gap. Steady, or over time with the heat that copper, iron, magnets and housing store.

use super::mesh::{MotorMesh, Region};
use super::solve::{gradient_matrix, NONE};
use super::sparse2d::Pattern;
use super::spec::MotorSpec;
use super::sparse2d::Factor;
use anyhow::Result;
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

/// Insulation between the wires and its mixture with copper [W/(m·K)]; paper and gaps around the coil: thickness
/// [m] and conductivity.
const RESIN: f64 = 0.2;
const COPPER: f64 = 390.0;
const LINER: (f64, f64) = (0.3e-3, 0.2);
/// Heat stored per volume [J/(m³·K)] by copper and by magnets. The resin is left out, which is on the safe side.
const STORED: (f64, f64) = (8960.0 * 385.0, 7500.0 * 440.0);
/// Conductivity of air at 60 °C [W/(m·K)]; across a narrow gap heat is only conducted.
const AIR: f64 = 0.028;
/// Nothing in a motor stands more [°C].
pub const RUNAWAY: f64 = 400.0;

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

/// Heat stored per volume of the section [J/(m³·K)], by the housing [J/K], and across the coils' paper and the air gap [W/(m²·K)].
struct Store {
    iron: f64,
    coil: f64,
    rotor_iron: f64,
    housing: f64,
    liner: f64,
    gap: f64,
}

/// The stator's section as a system of equations for one part and one metre: M dT/dt + K T = heat. The rotor is one mass
/// at the end of the list.
struct Section {
    pattern: Pattern,
    stiff: Vec<f64>,
    mass: Vec<f64>,
    /// Air gap: conductance from each unknown to the rotor, their sum, and the rotor's heat per kelvin.
    link: Vec<f64>,
    links: f64,
    rotor: f64,
    /// Unknown of each corner and middle of the triangles.
    dofs: Vec<[u32; 6]>,
    /// Shares of the unknowns in the mean temperatures of coils, bore and surface; all unknowns of coils.
    coil: Vec<f64>,
    bore: Vec<f64>,
    surface: Vec<f64>,
    coils: Vec<u32>,
    /// Parts in the motor times its length [m].
    scale: f64,
}

/// (αM + K) taken apart.
struct Solver<'a> {
    of: &'a Section,
    factor: Factor<'a>,
    /// What one kelvin of the rotor does to the stator, and what is left of the rotor's own equation.
    pull: Vec<f64>,
    own: f64,
}

impl Section {
    fn new(mesh: &MotorMesh, c: &Conduct, store: Option<&Store>) -> Result<Section> {
        let k = |t: usize| match mesh.region[t] {
            Region::Coil { .. } => c.coil,
            Region::StatorSteel => c.iron,
            // the slot's opening
            _ => 0.0,
        };
        let is_coil = |t: usize| matches!(mesh.region[t], Region::Coil { .. });
        let tris: Vec<usize> = (0..mesh.stator_tris).filter(|&t| k(t) > 0.0).collect();
        // both sides of the part have the same temperature; coils have unknowns of their own when paper surrounds them
        let mut same: Vec<u32> = (0..mesh.stator_nodes as u32).collect();
        for &(e, s) in mesh.pairs.iter().filter(|p| (p.0 as usize) < mesh.stator_nodes) {
            same[e as usize] = s;
        }
        let mut dof = [vec![NONE; mesh.stator_nodes], vec![NONE; mesh.stator_nodes]];
        let mut at = vec![];
        let mut dofs = vec![[NONE; 6]; mesh.stator_tris];
        for &t in &tris {
            let own = &mut dof[(store.is_some() && is_coil(t)) as usize];
            dofs[t] = mesh.tris[t].map(|i| {
                let i = same[i as usize] as usize;
                if own[i] == NONE {
                    own[i] = at.len() as u32;
                    at.push(mesh.nodes[i]);
                }
                own[i]
            });
        }
        const SIDES: [(usize, usize, usize); 3] = [(0, 1, 3), (1, 2, 4), (2, 0, 5)];
        // sides where a coil meets iron: the coil's unknowns, the iron's, the length
        let length = |t: usize, (i, j, _): (usize, usize, usize)| {
            let (p, q) = (mesh.nodes[mesh.tris[t][i] as usize], mesh.nodes[mesh.tris[t][j] as usize]);
            (p[0] - q[0]).hypot(p[1] - q[1])
        };
        let mut walls: Vec<([u32; 3], [u32; 3], f64)> = vec![];
        if store.is_some() {
            let middle = |t: usize, m: usize| same[mesh.tris[t][m] as usize];
            let mut iron: HashMap<u32, [u32; 3]> = HashMap::new();
            for &t in tris.iter().filter(|&&t| !is_coil(t)) {
                for (i, j, m) in SIDES {
                    let d = dofs[t];
                    // the neighbour goes round the other way
                    iron.insert(middle(t, m), [d[j], d[i], d[m]]);
                }
            }
            for &t in tris.iter().filter(|&&t| is_coil(t)) {
                for s in SIDES {
                    if let Some(other) = iron.get(&middle(t, s.2)) {
                        walls.push(([dofs[t][s.0], dofs[t][s.1], dofs[t][s.2]], *other, length(t, s)));
                    }
                }
            }
        }
        let mut edges = vec![];
        for &t in &tris {
            let d = dofs[t];
            (0..6).for_each(|a| (0..a).for_each(|b| edges.push((d[a], d[b]))));
        }
        for (a, b, _) in &walls {
            a.iter().for_each(|x| b.iter().for_each(|y| edges.push((*x, *y))));
        }
        let n = at.len();
        let pattern = Pattern::new(n, &edges, &at);
        let (mut stiff, mut mass) = (pattern.zeros(), pattern.zeros());
        let add = |v: &mut Vec<f64>, d: &[u32], m: &dyn Fn(usize, usize) -> f64| {
            for r in 0..d.len() {
                for s in 0..=r {
                    let twice = if r != s && d[r] == d[s] { 2.0 } else { 1.0 };
                    v[pattern.place(d[r], d[s])] += twice * m(r, s);
                }
            }
        };
        // ∫ N N over a side of length 1, ends then middle, times 30
        const M: [[f64; 3]; 3] = [[4.0, -1.0, 2.0], [-1.0, 4.0, 2.0], [2.0, 2.0, 16.0]];
        const SHARE: [f64; 3] = [1.0 / 6.0, 1.0 / 6.0, 4.0 / 6.0];
        // film on the far edge that lets 1 W through at `to_ambient`
        let far: HashSet<u32> = mesh.edge.iter().copied().filter(|i| (*i as usize) < mesh.stator_nodes).collect();
        let radius = |i: u32| mesh.nodes[i as usize][0].hypot(mesh.nodes[i as usize][1]);
        let r = far.iter().next().map_or(1.0, |i| radius(*i));
        let rim = 2.0 * PI * r * c.length;
        let film = 1.0 / (c.to_ambient * rim);
        // the iron's edge at the air gap
        let steel = || tris.iter().filter(|&&t| !is_coil(t)).flat_map(|&t| mesh.tris[t]).map(radius);
        let near = if r > mesh.ring_radii[1] { steel().fold(f64::INFINITY, f64::min) } else { steel().fold(0.0, f64::max) };
        let gap = store.map_or(0.0, |s| s.gap);
        let (mut coil, mut bore, mut surface, mut link) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        let mut coils: Vec<u32> = vec![];
        for &t in &tris {
            let (n, d, g) = (mesh.tris[t], dofs[t], mesh.gauss(t));
            let ke = gradient_matrix(&g, k(t));
            add(&mut stiff, &d, &|r, s| ke[r][s]);
            if let Some(s) = store {
                let c = if is_coil(t) { s.coil } else { s.iron };
                add(&mut mass, &d, &|r, s| c * g.iter().map(|g| g.w * g.n[r] * g.n[s]).sum::<f64>());
            }
            if is_coil(t) {
                coils.extend(d);
                g.iter().for_each(|g| (0..6).for_each(|i| coil[d[i] as usize] += g.w * g.n[i]));
            }
            for (i, j, m) in SIDES {
                let (all, e) = ([n[i], n[j], n[m]], [d[i], d[j], d[m]]);
                if all.iter().all(|x| far.contains(x)) {
                    // length of the arc over the chord
                    let l = 2.0 * r * (length(t, (i, j, m)) / (2.0 * r)).min(1.0).asin();
                    add(&mut stiff, &e, &|r, s| film * l / 30.0 * M[r][s]);
                    if let Some(s) = store {
                        add(&mut mass, &e, &|a, b| s.housing / rim * l / 30.0 * M[a][b]);
                    }
                    (0..3).for_each(|k| surface[e[k] as usize] += l * SHARE[k]);
                } else if !is_coil(t) && all.iter().all(|x| (radius(*x) / near - 1.0).abs() < 1e-3) {
                    let l = length(t, (i, j, m));
                    add(&mut stiff, &e, &|r, s| gap * l / 30.0 * M[r][s]);
                    (0..3).for_each(|k| {
                        bore[e[k] as usize] += l * SHARE[k];
                        link[e[k] as usize] += gap * l * SHARE[k];
                    });
                }
            }
        }
        for (a, b, l) in &walls {
            let h = store.map_or(0.0, |s| s.liner) * l / 30.0;
            add(&mut stiff, a, &|r, s| h * M[r][s]);
            add(&mut stiff, b, &|r, s| h * M[r][s]);
            for r in 0..3 {
                for s in 0..3 {
                    stiff[pattern.place(a[r], b[s])] -= h * M[r][s];
                }
            }
        }
        for v in [&mut coil, &mut bore, &mut surface] {
            let s: f64 = v.iter().sum();
            v.iter_mut().for_each(|x| *x /= s);
        }
        coils.sort_unstable();
        coils.dedup();
        let rotor = store.map_or(0.0, |s| {
            (mesh.stator_tris..mesh.tris.len()).map(|t| mesh.area(t) * match mesh.region[t] {
                Region::RotorSteel => s.rotor_iron,
                Region::Magnet { .. } => STORED.1,
                _ => 0.0,
            }).sum()
        });
        Ok(Section { pattern, stiff, mass, links: link.iter().sum(), link, rotor, dofs, coil, bore, surface, coils, scale: mesh.repeats as f64 * c.length })
    }

    /// 1 W in the whole motor, shared between the stator's triangles by `weight` × area.
    fn heat(&self, mesh: &MotorMesh, weight: &[f64]) -> Vec<f64> {
        let mut f = vec![0.0; self.link.len()];
        let all: f64 = (0..mesh.stator_tris).map(|t| weight[t] * mesh.area(t)).sum::<f64>() * self.scale;
        if all > 0.0 {
            for t in (0..mesh.stator_tris).filter(|&t| self.dofs[t][0] != NONE) {
                for g in mesh.gauss(t) {
                    (0..6).for_each(|i| f[self.dofs[t][i] as usize] += g.w * g.n[i] * weight[t] / all);
                }
            }
        }
        f
    }

    /// `rate`: 1/s in front of the stored heat; 0 for the steady state.
    fn solver(&self, rate: f64) -> Result<Solver<'_>> {
        let a: Vec<f64> = self.stiff.iter().zip(&self.mass).map(|(k, m)| k + rate * m).collect();
        let factor = self.pattern.factor(&a)?;
        let pull = if self.links > 0.0 { factor.solve(&self.link) } else { vec![0.0; self.link.len()] };
        let own = rate * self.rotor + self.links - dot(&self.link, &pull);
        Ok(Solver { of: self, factor, pull, own })
    }

    /// Rises [K] of coils, their hottest spot, bore or rotor, surface.
    fn read(&self, x: &[f64]) -> Rise {
        let n = self.link.len();
        Rise { coil: dot(&self.coil, x), coil_top: self.coils.iter().map(|&i| x[i as usize]).fold(0.0, f64::max), bore: if self.links > 0.0 { x[n] } else { dot(&self.bore, x) }, surface: dot(&self.surface, x) }
    }
    /// Heat of the whole motor per kelvin [J/K].
    fn stored(&self) -> f64 {
        let n = self.link.len();
        let mut y = vec![0.0; n];
        self.pattern.product(&self.mass, &vec![1.0; n], &mut y);
        (y.iter().sum::<f64>() + self.rotor) * self.scale
    }
}

impl Solver<'_> {
    /// `f`: right side of the stator's unknowns; `r`: of the rotor's. The rotor is last in the answer.
    fn solve(&self, f: &[f64], r: f64) -> Vec<f64> {
        let mut x = self.factor.solve(f);
        let rotor = if self.of.links > 0.0 { (r + dot(&self.of.link, &x)) / self.own } else { 0.0 };
        x.iter_mut().zip(&self.pull).for_each(|(x, p)| *x += rotor * p);
        x.push(rotor);
        x
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Rises caused by 1 W in the whole motor, shared between the stator's triangles by `weight` × area.
pub fn spread(mesh: &MotorMesh, c: &Conduct, weight: &[f64]) -> Result<Rise> {
    let s = Section::new(mesh, c, None)?;
    let x = s.solver(0.0)?.solve(&s.heat(mesh, weight), 0.0);
    Ok(s.read(&x))
}

/// Temperatures [°C] of a motor.
#[derive(Clone, Copy, Debug)]
pub struct Temperatures {
    pub winding: f64,
    pub hottest: f64,
    pub magnet: f64,
    pub surface: f64,
}

/// Heat made in the motor.
pub struct Losses {
    /// Copper loss at 20 °C for 1 A of peak current [W/A²], and its growth per kelvin.
    pub cold: f64,
    pub growth: f64,
    /// Iron loss from turning the magnetisation [W per Hz] and from eddy currents [W per Hz²].
    pub iron: [f64; 2],
}

/// A time with the same load: seconds, peak current [A], electrical frequency [Hz].
#[derive(Clone, Copy, Debug)]
pub struct Load {
    pub seconds: f64,
    pub current: f64,
    pub hz: f64,
}

/// A motor's course from cold.
#[derive(Default)]
pub struct Course {
    /// (seconds, temperatures), from the surroundings' temperature up. A work cycle counts by its mean losses here.
    pub warming: Vec<(f64, Temperatures)>,
    /// The cycle once it repeats itself.
    pub cycle: Vec<(f64, Temperatures)>,
    /// Where it ends: steady, or of the settled cycle the winding's mean and the highest of the others. None: it never settles.
    pub end: Option<Temperatures>,
    /// Seconds from cold until the hottest spot reaches the limit.
    pub limit: Option<f64>,
}

/// How a motor warms up.
pub struct Warming {
    section: Section,
    losses: Losses,
    ambient: f64,
    /// Heat per watt of copper loss, and of each iron loss.
    copper: Vec<f64>,
    iron: [Vec<f64>; 2],
    /// Steady rises per watt of each.
    steady: [Vec<f64>; 3],
}

/// γ of the two-stage method: second order, and it damps what is faster than the step.
const GAMMA: f64 = 1.0 - std::f64::consts::FRAC_1_SQRT_2;
/// Steps with the same length while a motor warms up; then they double.
const STEPS: usize = 32;

impl Warming {
    /// `steel`: conductivity [W/(m·K)] and heat stored per volume [J/(m³·K)]. `copper`: all of it, end turns too [kg]. `spread`: how each iron loss is shared.
    pub fn new(mesh: &MotorMesh, s: &MotorSpec, steel: (f64, f64), copper: f64, losses: Losses, spread: [&[f64]; 2]) -> Result<Warming> {
        let coils: Vec<f64> = mesh.region[..mesh.stator_tris].iter().map(|r| matches!(r, Region::Coil { .. }) as u8 as f64).collect();
        let space: f64 = (0..mesh.stator_tris).filter(|&t| coils[t] > 0.0).map(|t| mesh.area(t)).sum::<f64>() * mesh.repeats as f64 * s.length * 1e-3;
        let c = Conduct { iron: steel.0 * s.stacking_factor, coil: across_wires(s.slot_fill), length: s.length * 1e-3, to_ambient: s.housing_resistance };
        let store = Store {
            iron: steel.1 * s.stacking_factor,
            coil: copper / 8960.0 * STORED.0 / space,
            rotor_iron: steel.1,
            housing: s.housing_mass * s.housing_heat_capacity,
            liner: LINER.1 / LINER.0,
            gap: AIR / (s.air_gap * 1e-3),
        };
        let section = Section::new(mesh, &c, Some(&store))?;
        let copper = section.heat(mesh, &coils);
        let iron = spread.map(|w| section.heat(mesh, w));
        let k = section.solver(0.0)?;
        let steady = [k.solve(&copper, 0.0), k.solve(&iron[0], 0.0), k.solve(&iron[1], 0.0)];
        Ok(Warming { losses, ambient: s.ambient_temperature, copper, iron, steady, section })
    }
    pub fn stored(&self) -> f64 {
        self.section.stored()
    }
    fn temperatures(&self, x: &[f64]) -> Temperatures {
        let r = self.section.read(x);
        Temperatures { winding: self.ambient + r.coil, hottest: self.ambient + r.coil_top, magnet: self.ambient + r.bore, surface: self.ambient + r.surface }
    }
    /// Watts of the two iron losses, and copper loss at 20 °C.
    fn watts(&self, l: &Load) -> (f64, [f64; 2]) {
        (self.losses.cold * l.current * l.current, [self.losses.iron[0] * l.hz, self.losses.iron[1] * l.hz * l.hz])
    }

    /// Rises after a long time with these losses; None when hotter copper makes ever more heat.
    fn settled(&self, cold: f64, iron: [f64; 2]) -> Option<Vec<f64>> {
        let at = |x: &[f64]| dot(&self.section.coil, x);
        let base = self.ambient + iron[0] * at(&self.steady[1]) + iron[1] * at(&self.steady[2]);
        // T = base + R·P₂₀·(1 + α(T − 20))
        let (r, a) = (at(&self.steady[0]), self.losses.growth);
        let winding = (base + r * cold * (1.0 - 20.0 * a)) / (1.0 - r * cold * a);
        if r * cold * a >= 1.0 || winding > RUNAWAY {
            return None;
        }
        let w = [cold * (1.0 + a * (winding - 20.0)), iron[0], iron[1]];
        Some((0..self.steady[0].len()).map(|i| (0..3).map(|k| w[k] * self.steady[k][i]).sum()).collect())
    }
    /// Steady temperatures at a load that never changes.
    pub fn steady(&self, l: &Load) -> Option<Temperatures> {
        let (c, i) = self.watts(l);
        self.settled(c, i).map(|x| self.temperatures(&x))
    }
    /// Highest peak current [A] that keeps the hottest spot below `limit` for good; 0 when the iron loss is too much already.
    pub fn continuous(&self, limit: f64, hz: f64) -> f64 {
        let cool = |current: f64| self.steady(&Load { seconds: 0.0, current, hz }).is_some_and(|t| t.hottest <= limit);
        if !cool(0.0) {
            return 0.0;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        while cool(hi) && hi < 1e6 {
            (lo, hi) = (hi, 2.0 * hi);
        }
        for _ in 0..40 {
            let m = 0.5 * (lo + hi);
            if cool(m) { lo = m } else { hi = m }
        }
        lo
    }

    /// One step of `dt` seconds from rises `x`. `trend`: change of the winding's temperature [K/s] in the step before.
    /// Returns the energy the copper turned into heat [J] beside the new rises.
    fn step(&self, k: &Solver, dt: f64, cold: f64, iron: [f64; 2], x: &[f64], trend: f64) -> (Vec<f64>, f64) {
        let (s, n) = (&self.section, x.len() - 1);
        let rate = 1.0 / (GAMMA * dt);
        let now = dot(&s.coil, x);
        let copper = |ahead: f64| cold * (1.0 + self.losses.growth * (self.ambient + now + trend * ahead - 20.0));
        let stage = |from: &[f64], w: f64| {
            let mut f = vec![0.0; n];
            s.pattern.product(&s.mass, &from[..n], &mut f);
            f.iter_mut().enumerate().for_each(|(i, f)| *f = *f * rate + w * self.copper[i] + iron[0] * self.iron[0][i] + iron[1] * self.iron[1][i]);
            k.solve(&f, rate * s.rotor * from[n])
        };
        let (w1, w2) = (copper(GAMMA * dt), copper(dt));
        let first = stage(x, w1);
        // x + dt (1 − γ) k₁ with k₁ = (first − x) / (γ dt)
        let c = (1.0 - GAMMA) / GAMMA;
        let from: Vec<f64> = x.iter().zip(&first).map(|(x, y)| x + c * (y - x)).collect();
        (stage(&from, w2), dt * ((1.0 - GAMMA) * w1 + GAMMA * w2))
    }

    /// From cold with a load that never changes, until it is settled, or 50 K above the limit when it never is. `above`: what a
    /// cycle's peaks reach above its mean. `x`, `t`: where to begin.
    fn warm_up(&self, cold: f64, iron: [f64; 2], limit: f64, above: f64, mut x: Vec<f64>, mut t: f64, stop: &dyn Fn() -> Result<()>) -> Result<(Vec<(f64, Temperatures)>, Option<f64>)> {
        let end = self.settled(cold, iron).map(|x| self.temperatures(&x).hottest);
        let mut out = vec![(t, self.temperatures(&x))];
        let (mut reached, mut trend) = (None, 0.0);
        let mut dt = (self.section.stored() * 1e-6).clamp(1e-4, 0.02);
        'all: for _ in 0..60 {
            stop()?;
            let k = self.section.solver(1.0 / (GAMMA * dt))?;
            for _ in 0..STEPS {
                let before = out[out.len() - 1];
                x = self.step(&k, dt, cold, iron, &x, trend).0;
                t += dt;
                let now = self.temperatures(&x);
                trend = (now.winding - before.1.winding) / dt;
                out.push((t, now));
                if reached.is_none() && now.hottest + above >= limit {
                    let share = (limit - above - before.1.hottest) / (now.hottest - before.1.hottest);
                    reached = Some(before.0 + dt * share.clamp(0.0, 1.0));
                }
                let done = match end {
                    Some(e) => (e - now.hottest).abs() < 2e-3 * (e - self.ambient).abs().max(1e-6),
                    None => reached.is_some() && now.hottest + above > limit.max(self.ambient) + 50.0,
                };
                if done {
                    break 'all;
                }
            }
            dt *= 2.0;
        }
        Ok((out, reached))
    }

    /// A motor from cold with loads that repeat for ever; one load alone never changes.
    pub fn course(&self, loads: &[Load], limit: f64, stop: &dyn Fn() -> Result<()>) -> Result<Course> {
        let zero = || vec![0.0; self.steady[0].len()];
        let long: f64 = loads.iter().map(|l| l.seconds).sum();
        let watts: Vec<(f64, [f64; 2])> = loads.iter().map(|l| self.watts(l)).collect();
        if let [w] = watts[..] {
            let (warming, reached) = self.warm_up(w.0, w.1, limit, 0.0, zero(), 0.0, stop)?;
            return Ok(Course { warming, cycle: vec![], end: self.settled(w.0, w.1).map(|x| self.temperatures(&x)), limit: reached });
        }
        let mean = |f: &dyn Fn(&(f64, [f64; 2])) -> f64| loads.iter().zip(&watts).map(|(l, w)| l.seconds * f(w)).sum::<f64>() / long;
        let (cold, iron) = (mean(&|w| w.0), [mean(&|w| w.1[0]), mean(&|w| w.1[1])]);

        // steps of each stage: short ones first, since copper answers at once, then twice as long each time
        let per = (600 / loads.len()).clamp(6, 40);
        let mut solvers: HashMap<u64, Solver> = HashMap::new();
        let plan: Vec<Vec<f64>> = loads.iter().map(|l| {
            let levels = if per >= 24 { per / 4 } else { 1 };
            let parts: f64 = (0..levels).map(|i| (per / levels) as f64 * 1.6f64.powi(i as i32)).sum();
            (0..levels).flat_map(|i| vec![l.seconds / parts * 1.6f64.powi(i as i32); per / levels]).collect()
        }).collect();
        for dt in plan.iter().flatten() {
            if let std::collections::hash_map::Entry::Vacant(e) = solvers.entry(dt.to_bits()) {
                stop()?;
                e.insert(self.section.solver(1.0 / (GAMMA * dt))?);
            }
        }
        /// One round through the cycle.
        struct Round {
            path: Vec<(f64, Temperatures)>,
            end: Vec<f64>,
            /// Mean rises, and mean copper loss at 20 °C that would make the same heat at the mean temperature [W].
            mean: Vec<f64>,
            copper: f64,
        }
        let round = |start: &[f64]| -> Result<Round> {
            stop()?;
            let mut x = start.to_vec();
            let (mut t, mut heat, mut sum) = (0.0, 0.0, zero());
            let mut path = vec![(0.0, self.temperatures(&x))];
            for (w, plan) in watts.iter().zip(&plan) {
                let mut trend = 0.0;
                for &dt in plan {
                    let (y, j) = self.step(&solvers[&dt.to_bits()], dt, w.0, w.1, &x, trend);
                    trend = (dot(&self.section.coil, &y) - dot(&self.section.coil, &x)) / dt;
                    sum.iter_mut().zip(x.iter().zip(&y)).for_each(|(s, (a, b))| *s += 0.5 * dt * (a + b));
                    (x, t, heat) = (y, t + dt, heat + j);
                    path.push((t, self.temperatures(&x)));
                }
            }
            sum.iter_mut().for_each(|s| *s /= long);
            Ok(Round { path, end: x, mean: sum, copper: heat / long })
        };
        let highest = |r: &Round| r.path.iter().map(|p| p.1.hottest).fold(f64::NEG_INFINITY, f64::max);
        let steady_of = |copper: f64| -> Vec<f64> { (0..self.steady[0].len()).map(|i| copper * self.steady[0][i] + iron[0] * self.steady[1][i] + iron[1] * self.steady[2][i]).collect() };

        // the settled cycle: its mean must be the steady state of its mean heat, so shift the start until it is
        let mut settled = None;
        if let Some(mut x) = self.settled(cold, iron) {
            for _ in 0..40 {
                let r = round(&x)?;
                let hot = highest(&r);
                if hot > 2.0 * RUNAWAY {
                    break;
                }
                let want = steady_of(r.copper);
                let still = r.end.iter().zip(&x).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
                let off = want.iter().zip(&r.mean).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
                x = r.end.iter().zip(want.iter().zip(&r.mean)).map(|(e, (w, m))| e + w - m).collect();
                // the last round began where it should
                let done = still < 0.05 && off < 0.05;
                settled = Some(r);
                if done {
                    break;
                }
            }
        }
        if settled.as_ref().is_some_and(|r| highest(r) > RUNAWAY) {
            settled = None;
        }
        let end = settled.as_ref().map(|r| {
            let top = |f: &dyn Fn(&Temperatures) -> f64| r.path.iter().map(|p| f(&p.1)).fold(f64::NEG_INFINITY, f64::max);
            Temperatures { winding: self.temperatures(&r.mean).winding, hottest: top(&|t| t.hottest), magnet: top(&|t| t.magnet), surface: top(&|t| t.surface) }
        });

        // from cold: the first rounds as they are, then by mean losses with the peaks of the last round on top
        let mut reached = None;
        if end.is_none_or(|e| e.hottest >= limit) {
            let (mut x, mut t, mut above) = (zero(), 0.0, 0.0);
            for _ in 0..30 {
                let r = round(&x)?;
                if let Some(i) = r.path.iter().position(|p| p.1.hottest >= limit) {
                    let (a, b) = (r.path[i.max(1) - 1], r.path[i.max(1)]);
                    reached = Some(t + a.0 + (b.0 - a.0) * ((limit - a.1.hottest) / (b.1.hottest - a.1.hottest)).clamp(0.0, 1.0));
                    break;
                }
                above = highest(&r) - self.temperatures(&r.mean).hottest;
                (x, t) = (r.end, t + long);
            }
            if reached.is_none() {
                reached = self.warm_up(cold, iron, limit, above, x, t, stop)?.1;
            }
        }
        let warming = self.warm_up(cold, iron, limit, 0.0, zero(), 0.0, stop)?.0;
        Ok(Course { warming, cycle: settled.map(|r| r.path).unwrap_or_default(), end, limit: reached })
    }
}
