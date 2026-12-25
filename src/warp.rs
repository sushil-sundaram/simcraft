//! Warping of printed plastic parts. The part is built up layer by layer: a new layer is free of stress where the plastic
//! turns solid, then shrinks onto the colder part below. The bed holds the part until it is cold; then it is let go.
//! Linear elastic, so all movements grow in proportion to the shrinkage.

use crate::fem::{self, ElemGeneral, ElemUnit, Prog};
use crate::geometry::{Shape, V3, cross, sub};
use crate::mesh::{CORNER, Mesh, REGION_SOLID};
use crate::model::Model;
use crate::results::{Quantity, Results};
use crate::sparse::{NodeSparse, Solver};
use anyhow::{Result, bail};
use rayon::prelude::*;
use serde_json::json;
use std::collections::{HashMap, HashSet};

/// Parts with more elements than this are solved with multigrid.
const DIRECT_MAX_ELEMENTS: usize = 6_000;
/// Heat loss of a still part to the air [W/(m²·K)], for how far up the bed keeps it warm.
const AIR: f64 = 10.0;

#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    /// Where the plastic turns solid [°C]; None: from the material's name.
    pub solid_c: Option<f64>,
    pub bed_c: Option<f64>,
    pub chamber_c: f64,
    pub room_c: f64,
    /// False: nothing holds the part while it is printed.
    pub held: bool,
    /// Factor on the shrinkage, from a measured part.
    pub scale: f64,
    pub measured_lift_mm: Option<f64>,
    /// Thickness of the printed layers [mm].
    pub layer_mm: f64,
    /// Most layers to compute; thinner ones are put together.
    pub steps: usize,
}
impl Default for Options {
    fn default() -> Self {
        Options { solid_c: None, bed_c: None, chamber_c: 25.0, room_c: 20.0, held: true, scale: 1.0, measured_lift_mm: None, layer_mm: 0.2, steps: 60 }
    }
}

/// Where a printed plastic turns solid and its usual bed [°C]: about its glass transition, or for nylon and other partly
/// crystalline ones about where it stiffens.
fn plastic(name: &str) -> Option<(f64, f64)> {
    let n = name.to_lowercase();
    [("petg", 80.0, 75.0), ("pla", 60.0, 55.0), ("abs", 105.0, 100.0), ("asa", 100.0, 95.0), ("nylon", 150.0, 80.0), ("pc", 145.0, 110.0), ("polycarbonate", 145.0, 110.0)]
        .iter()
        .find(|(k, ..)| n.split(|c: char| !c.is_alphanumeric()).any(|w| w == *k))
        .map(|x| (x.1, x.2))
}

/// The mesh with its elements and nodes in the order in which they are printed.
struct Build {
    mesh: Mesh,
    /// Nodes of the given mesh, in the new order.
    from: Vec<u32>,
    /// Per step: elements and nodes that exist after it.
    upto: Vec<(usize, usize)>,
    /// Nodes on the bed.
    bed: Vec<u32>,
    /// Nodes of undersides that printed supports carry.
    held_up: Vec<u32>,
}

fn build(mesh: &Mesh, axis: usize, sign: f64, per_step: u32) -> Build {
    let level = |e: usize| if sign > 0.0 { mesh.elem_cell[e][axis] } else { u32::MAX - mesh.elem_cell[e][axis] };
    let mut order: Vec<usize> = (0..mesh.elems.len()).filter(|&e| mesh.elem_region[e] == REGION_SOLID).collect();
    order.sort_by_key(|&e| level(e));
    let first = level(order[0]);
    let mut new = vec![u32::MAX; mesh.nodes.len()];
    let (mut from, mut upto, mut elems) = (vec![], vec![], Vec::with_capacity(order.len()));
    for (i, &e) in order.iter().enumerate() {
        elems.push(mesh.elems[e].map(|n| {
            if new[n as usize] == u32::MAX {
                new[n as usize] = from.len() as u32;
                from.push(n);
            }
            new[n as usize]
        }));
        if order.get(i + 1).is_none_or(|&f| (level(f) - first) / per_step != (level(e) - first) / per_step) {
            upto.push((elems.len(), from.len()));
        }
    }
    let side = if sign > 0.0 { 0 } else { 1 };
    let low: Vec<usize> = (0..8).filter(|&c| CORNER[c][axis] == side).collect();
    let low = [low[0], low[1], low[2], low[3]];
    let mut bed: Vec<u32> = order.iter().zip(&elems).filter(|(e, _)| level(**e) == first).flat_map(|(_, en)| low.map(|c| en[c])).collect();
    bed.sort_unstable();
    bed.dedup();
    // flat undersides lie on supports; a cell that leans out by no more than its own width (45°) carries itself
    let cells: HashSet<[i64; 3]> = order.iter().map(|&e| mesh.elem_cell[e].map(i64::from)).collect();
    let (s1, s2) = ((axis + 1) % 3, (axis + 2) % 3);
    let mut held_up: Vec<u32> = order
        .iter()
        .zip(&elems)
        .filter(|(e, _)| {
            let c = mesh.elem_cell[**e].map(i64::from);
            let at = |a: i64, b: i64, down: i64| { let mut q = c; q[s1] += a; q[s2] += b; q[axis] -= down * sign as i64; cells.contains(&q) };
            level(**e) != first && !at(0, 0, 1) && ![(1, 0), (-1, 0), (0, 1), (0, -1)].iter().any(|&(a, b)| at(a, b, 0) && at(a, b, 1))
        })
        .flat_map(|(_, en)| low.map(|c| en[c]))
        .collect();
    held_up.sort_unstable();
    held_up.dedup();
    let pick = |v: &[bool]| if v.is_empty() { vec![] } else { order.iter().map(|&e| v[e]).collect() };
    let m = Mesh {
        nodes: from.iter().map(|&n| mesh.nodes[n as usize]).collect(),
        elem_mat: order.iter().map(|&e| mesh.elem_mat[e]).collect(),
        elem_region: vec![REGION_SOLID; order.len()],
        elem_body: order.iter().map(|&e| mesh.elem_body[e]).collect(),
        elem_cell: order.iter().map(|&e| mesh.elem_cell[e]).collect(),
        fitted: pick(&mesh.fitted),
        elems,
        faces: vec![],
        contacts: vec![],
        pretensions: vec![],
        ..mesh.clone()
    };
    Build { mesh: m, from, upto, bed, held_up }
}

/// The part as it is after a step.
fn part(m: &Mesh, (ne, nn): (usize, usize)) -> Mesh {
    let cut = |v: &[bool]| v[..ne.min(v.len())].to_vec();
    Mesh {
        h: m.h,
        origin: m.origin,
        dims: m.dims,
        nodes: m.nodes[..nn].to_vec(),
        elems: m.elems[..ne].to_vec(),
        elem_mat: m.elem_mat[..ne].to_vec(),
        elem_region: m.elem_region[..ne].to_vec(),
        elem_body: m.elem_body[..ne].to_vec(),
        elem_cell: m.elem_cell[..ne].to_vec(),
        fitted: cut(&m.fitted),
        ..m.clone()
    }
}

/// Element stiffness and shrinkage forces.
struct Elements {
    units: Vec<ElemUnit>,
    shrink: Vec<Vec<f64>>,
    general: Vec<Option<ElemGeneral>>,
}
impl Elements {
    fn new(m: &Mesh) -> Self {
        let nu = |e: usize| m.materials[m.elem_mat[e] as usize].poisson_ratio;
        Elements {
            units: m.materials.iter().map(|x| fem::hex_elastic_unit(x.poisson_ratio)).collect(),
            shrink: m.materials.iter().map(|x| fem::thermal_load_unit(x.poisson_ratio)).collect(),
            general: (0..m.elems.len()).into_par_iter().map(|e| m.is_fitted(e).then(|| fem::hex_elastic_general(&fem::elem_xyz_m(m, e), nu(e)))).collect(),
        }
    }
    /// Stiffness for E = 1 with its factor.
    fn k<'a>(&'a self, m: &Mesh, e: usize) -> (&'a [f64], f64) {
        let young = m.materials[m.elem_mat[e] as usize].youngs_modulus_gpa * 1e9;
        match &self.general[e] {
            Some(g) => (&g.k, young),
            None => (&self.units[m.elem_mat[e] as usize].k, young * m.h * 1e-3),
        }
    }
    /// Add to `f` what the elements press on their nodes with after moving by `u` and growing by `grow` (free strain).
    fn forces(&self, m: &Mesh, ne: usize, u: Option<&[f64]>, grow: &(dyn Fn(usize) -> f64 + Sync), f: &mut [f64]) {
        let each: Vec<[f64; 24]> = (0..ne)
            .into_par_iter()
            .map(|e| {
                let (en, mat) = (&m.elems[e], m.elem_mat[e] as usize);
                let (k, s) = self.k(m, e);
                let mut out = [0.0; 24];
                if let Some(u) = u {
                    let ue: [f64; 24] = std::array::from_fn(|i| u[en[i / 3] as usize * 3 + i % 3]);
                    for (r, o) in out.iter_mut().enumerate() {
                        *o = s * k[r * 24..r * 24 + 24].iter().zip(&ue).map(|(a, b)| a * b).sum::<f64>();
                    }
                }
                let g = grow(e);
                if g != 0.0 {
                    let young = m.materials[mat].youngs_modulus_gpa * 1e9;
                    let (fth, s) = match &self.general[e] {
                        Some(x) => (&x.fth, young),
                        None => (&self.shrink[mat], young * (m.h * 1e-3).powi(2)),
                    };
                    for (o, t) in out.iter_mut().zip(fth) {
                        *o -= s * t * g;
                    }
                }
                out
            })
            .collect();
        for (en, fe) in m.elems.iter().zip(&each) {
            for i in 0..24 {
                f[en[i / 3] as usize * 3 + i % 3] += fe[i];
            }
        }
    }
}

/// Movements that make the forces `f` vanish at every node that is not fixed.
fn relax(m: &Mesh, el: &Elements, fixed: &[bool], f: &[f64], prog: Prog) -> Result<Vec<f64>> {
    let mut rhs: Vec<f64> = f.iter().zip(fixed).map(|(f, x)| if *x { 0.0 } else { -f }).collect();
    let mut u = vec![0.0; rhs.len()];
    if m.elems.len() > DIRECT_MAX_ELEMENTS {
        crate::elastic_mg::ElasticMg::new(m, &el.units, fixed.to_vec())?.solve(&rhs, &vec![0.0; u.len()], &mut u, 1e-8, 1000, &prog.check_scalar())?;
        return Ok(u);
    }
    let mut k = NodeSparse::new(m.nodes.len(), &m.elems, 3);
    for (e, en) in m.elems.iter().enumerate() {
        let (ke, s) = el.k(m, e);
        k.add_element(en, ke, s);
    }
    k.apply_dirichlet(&fixed.iter().map(|x| x.then_some(0.0)).collect::<Vec<_>>(), &mut rhs);
    Solver::new(&k)?.solve(&k, &rhs, &mut u, 1e-10, &prog.check_scalar())?;
    Ok(u)
}

/// Pieces that do not touch each other: a number for each node.
fn pieces(elems: &[[u32; 8]], nn: usize) -> Vec<u32> {
    let mut up: Vec<u32> = (0..nn as u32).collect();
    fn root(up: &mut [u32], mut n: u32) -> u32 {
        while up[n as usize] != n {
            up[n as usize] = up[up[n as usize] as usize];
            n = up[n as usize];
        }
        n
    }
    for en in elems {
        let a = root(&mut up, en[0]);
        for &n in &en[1..] {
            let b = root(&mut up, n);
            up[b as usize] = a;
        }
    }
    (0..nn as u32).map(|n| root(&mut up, n)).collect()
}

/// Hold a piece at three of its nodes, just enough that it cannot fly away.
fn rest(nodes: &[V3], piece: &[u32], axis: usize, fixed: &mut [bool]) {
    let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
    let at = |n: u32| nodes[n as usize];
    let far = |f: &dyn Fn(u32) -> f64| *piece.iter().max_by(|x, y| f(**x).total_cmp(&f(**y))).unwrap();
    let p = far(&|n| -at(n)[b] - at(n)[c]);
    let q = far(&|n| (at(n)[b] - at(p)[b]).hypot(at(n)[c] - at(p)[c]));
    let d = [at(q)[b] - at(p)[b], at(q)[c] - at(p)[c]];
    let r = far(&|n| (d[0] * (at(n)[c] - at(p)[c]) - d[1] * (at(n)[b] - at(p)[b])).abs());
    (0..3).for_each(|k| fixed[p as usize * 3 + k] = true);
    fixed[q as usize * 3 + axis] = true;
    fixed[q as usize * 3 + if d[0].abs() >= d[1].abs() { c } else { b }] = true;
    fixed[r as usize * 3 + axis] = true;
}

/// Take the movement as a whole out of `u`: the part's underside lies as flat on a table as it can, its lowest point touching.
fn set_down(nodes: &[V3], under: &[u32], axis: usize, sign: f64, u: &mut [V3]) {
    let n = under.len() as f64;
    let mean = |f: &dyn Fn(usize) -> V3| under.iter().fold([0.0; 3], |s, &i| { let v = f(i as usize); [s[0] + v[0] / n, s[1] + v[1] / n, s[2] + v[2] / n] });
    let (x0, u0) = (mean(&|i| nodes[i]), mean(&|i| u[i]));
    // small turn w: least squares of u − u0 = w × (x − x0)
    let (mut a, mut g) = (vec![0.0; 9], [0.0; 3]);
    for &i in under {
        let (x, v) = (sub(nodes[i as usize], x0), sub(u[i as usize], u0));
        let (r2, m) = (x.iter().map(|x| x * x).sum::<f64>(), cross(x, v));
        for r in 0..3 {
            for c in 0..3 {
                a[r * 3 + c] += if r == c { r2 } else { 0.0 } - x[r] * x[c];
            }
            g[r] += m[r];
        }
    }
    // an underside that is a line says nothing about turning around it
    let small = 1e-9 * (a[0] + a[4] + a[8]).max(1e-30);
    (0..3).for_each(|k| a[k * 4] += small);
    let inv = crate::sparse::dense_inverse(&a, 3);
    let w: V3 = std::array::from_fn(|r| (0..3).map(|c| inv[r * 3 + c] * g[c]).sum());
    for (v, x) in u.iter_mut().zip(nodes) {
        *v = sub(sub(*v, u0), cross(w, sub(*x, x0)));
    }
    let lowest = under.iter().map(|&i| sign * u[i as usize][axis]).fold(f64::MAX, f64::min);
    u.iter_mut().for_each(|v| v[axis] -= sign * lowest);
}

/// One way to stack the layers.
struct Job<'a> {
    mesh: &'a Mesh,
    o: &'a Options,
    axis: usize,
    sign: f64,
    solid: &'a [f64],
    bed_c: f64,
    first: usize,
}
struct Stack {
    build: Build,
    /// Movement [m] at the nodes of the whole mesh.
    u: Vec<f64>,
    pull: f64,
    history: Vec<(f64, f64)>,
    reach: f64,
}
impl Job<'_> {
    /// Print, cool and let go, `together` rows of elements at a time.
    fn stack(&self, together: u32, prog: Prog) -> Result<Stack> {
        prog.report(0.0, "stacking the layers")?;
        let Job { mesh, o, axis, sign, solid, bed_c, first } = *self;
        let b = build(mesh, axis, sign, together);
        let el = Elements::new(&b.mesh);
        let nn = b.mesh.nodes.len();
        let floor = b.bed.iter().map(|&n| sign * b.mesh.nodes[n as usize][axis]).fold(f64::MAX, f64::min);

        // temperature while printing: the bed's near it, the chamber's further up
        let (mut volume, mut skin) = (0.0, 0.0);
        for f in mesh.faces.iter().filter(|f| !f.outer && f.dir as usize / 2 != axis) {
            let p = f.nodes.map(|n| mesh.nodes[n as usize]);
            skin += 0.5 * cross(sub(p[2], p[0]), sub(p[3], p[1])).iter().map(|x| x * x).sum::<f64>().sqrt();
        }
        let place: Vec<(f64, f64)> = (0..b.mesh.elems.len())
            .map(|e| {
                volume += fem::node_volumes(&b.mesh, e).iter().sum::<f64>();
                let x = b.mesh.elem_nodes(e);
                (x.iter().map(|x| sign * x[axis]).sum::<f64>() / 8.0 - floor, 0.0)
            })
            .collect();
        let k = b.mesh.materials[first].thermal_conductivity.max(1e-3);
        let reach = 1e3 * (k * volume / (AIR * (skin * 1e-6).max(1e-12))).sqrt();
        let printing = |e: usize| {
            let t = solid[b.mesh.elem_mat[e] as usize];
            (o.chamber_c + (bed_c - o.chamber_c) * (-place[e].0 / reach).exp()).min(t)
        };
        let strain = |e: usize, dt: f64| o.scale * b.mesh.materials[b.mesh.elem_mat[e] as usize].thermal_expansion * dt;

        let mut u = vec![0.0; nn * 3];
        // what the elements press on the nodes with, all steps together
        let mut f = vec![0.0; nn * 3];
        let pull = |f: &[f64]| b.bed.iter().map(|&n| (-sign * f[n as usize * 3 + axis]).max(0.0)).sum::<f64>();
        let (mut most, mut before) = (0.0f64, 0);
        let mut history = vec![];
        let steps = b.upto.len();
        for (i, &(ne, nodes)) in b.upto.iter().enumerate() {
            let p = prog.slice(0.02 + 0.9 * i as f64 / steps as f64, 0.9 / steps as f64);
            p.report(0.0, &format!("printing layer {} of {steps}", i + 1))?;
            let m = part(&b.mesh, (ne, nodes));
            let mut fixed = vec![false; nodes * 3];
            if o.held {
                b.bed.iter().for_each(|&n| (0..3).for_each(|k| fixed[n as usize * 3 + k] = true));
            }
            b.held_up.iter().filter(|n| (**n as usize) < nodes).for_each(|&n| (0..3).for_each(|k| fixed[n as usize * 3 + k] = true));
            if !o.held {
                let of = pieces(&m.elems, nodes);
                let mut loose: HashMap<u32, Vec<u32>> = HashMap::new();
                b.bed.iter().for_each(|&n| loose.entry(of[n as usize]).or_default().push(n));
                loose.values().for_each(|l| rest(&m.nodes, l, axis, &mut fixed));
            }
            let new = |e: usize| if e >= before { strain(e, printing(e) - solid[m.elem_mat[e] as usize]) } else { 0.0 };
            el.forces(&m, ne, None, &new, &mut f);
            let du = relax(&m, &el, &fixed, &f[..nodes * 3], p)?;
            el.forces(&m, ne, Some(&du), &|_| 0.0, &mut f);
            u.iter_mut().zip(&du).for_each(|(u, d)| *u += d);
            before = ne;
            if o.held {
                most = most.max(pull(&f));
                let top = m.nodes.iter().map(|x| sign * x[axis]).fold(f64::MIN, f64::max) - floor;
                history.push((top, pull(&f)));
            }
        }
        // cool down to the room, still held, then let go
        let all = b.mesh.elems.len();
        let mut fixed = vec![false; nn * 3];
        let cool = |e: usize| strain(e, o.room_c - printing(e));
        el.forces(&b.mesh, all, None, &cool, &mut f);
        if o.held {
            prog.report(0.92, "cooling down on the bed")?;
            b.bed.iter().chain(&b.held_up).for_each(|&n| (0..3).for_each(|k| fixed[n as usize * 3 + k] = true));
            let du = relax(&b.mesh, &el, &fixed, &f, prog)?;
            el.forces(&b.mesh, all, Some(&du), &|_| 0.0, &mut f);
            u.iter_mut().zip(&du).for_each(|(u, d)| *u += d);
            most = most.max(pull(&f));
            fixed.fill(false);
        }
        prog.report(0.96, "taking the part off")?;
        let of = pieces(&b.mesh.elems, nn);
        let mut parts: HashMap<u32, Vec<u32>> = HashMap::new();
        b.bed.iter().for_each(|&n| parts.entry(of[n as usize]).or_default().push(n));
        if parts.len() > 1 || of.iter().any(|r| !parts.contains_key(r)) {
            bail!("the bodies do not touch each other: print_warp takes one part at a time");
        }
        rest(&b.mesh.nodes, &b.bed, axis, &mut fixed);
        let du = relax(&b.mesh, &el, &fixed, &f, prog)?;
        u.iter_mut().zip(&du).for_each(|(u, d)| *u += d);

        let mut out = vec![0.0; mesh.nodes.len() * 3];
        b.from.iter().enumerate().for_each(|(i, &n)| (0..3).for_each(|k| out[n as usize * 3 + k] = u[i * 3 + k]));
        Ok(Stack { build: b, u: out, pull: most, history, reach })
    }
}

pub fn run(model: &Model, mesh: &Mesh, o: &Options, prog: Prog) -> Result<Results> {
    let start = std::time::Instant::now();
    if mesh.octree || !mesh.shell.is_empty() {
        bail!("print_warp needs a solid part with one element size: turn local refinement off and use no sheets");
    }
    for (name, v) in [("scale", o.scale), ("layer_mm", o.layer_mm), ("measured_lift_mm", o.measured_lift_mm.unwrap_or(1.0))] {
        if !(v > 0.0 && v.is_finite()) {
            bail!("{name} must be above 0, got {v}");
        }
    }
    let used: Vec<usize> = {
        let mut v: Vec<usize> = (0..mesh.elems.len()).filter(|&e| mesh.elem_region[e] == REGION_SOLID).map(|e| mesh.elem_mat[e] as usize).collect();
        v.sort_unstable();
        v.dedup();
        v
    };
    if used.is_empty() {
        bail!("there is no part to print");
    }
    let mut solid = vec![0.0; mesh.materials.len()];
    for &m in &used {
        let mat = &mesh.materials[m];
        solid[m] = match o.solid_c.or(plastic(&mat.name).map(|p| p.0)) {
            Some(t) => t,
            None => bail!("give solid_c, the temperature where {} turns solid (about its glass transition)", mat.name),
        };
        if solid[m] <= o.room_c.max(o.chamber_c) {
            bail!("solid_c ({} °C) must be above the room and the chamber", solid[m]);
        }
        if mat.thermal_expansion <= 0.0 {
            bail!("{} has no thermal expansion", mat.name);
        }
    }
    let lowest = used.iter().map(|&m| solid[m]).fold(f64::MAX, f64::min);
    let bed_c = o.bed_c.unwrap_or_else(|| if o.held { plastic(&mesh.materials[used[0]].name).map_or(lowest - 5.0, |p| p.1).min(lowest) } else { o.chamber_c });
    let up = model.bodies.iter().find(|b| b.role.is_solid() && b.build_direction.is_some()).and_then(|b| b.build_direction).unwrap_or([0.0, 0.0, 1.0]);
    let axis = (0..3).max_by(|a, b| up[*a].abs().total_cmp(&up[*b].abs())).unwrap();
    let len = up.iter().map(|v| v * v).sum::<f64>().sqrt();
    if up[axis].abs() < 0.999 * len {
        bail!("print_warp needs a build direction along x, y or z: turn the part as it is printed");
    }
    let sign = up[axis].signum();
    let cells = (0..mesh.elems.len()).filter(|&e| mesh.elem_region[e] == REGION_SOLID).map(|e| mesh.elem_cell[e][axis]);
    let height = cells.clone().max().unwrap_or(0) - cells.min().unwrap_or(0) + 1;
    let together = height.div_ceil(o.steps.max(1) as u32);
    let job = Job { mesh, o, axis, sign, solid: &solid, bed_c, first: used[0] };
    // a computed layer is thicker than a printed one, and the error is in proportion to that: two thicknesses show how the
    // answer goes on to the printed one
    let t = together as f64 * mesh.h;
    let further = if o.held && height > together { ((t - o.layer_mm) / t).max(0.0) } else { 0.0 };
    let split = if further > 0.0 { 0.62 } else { 1.0 };
    let mut s = job.stack(together, prog.slice(0.0, split))?;
    if further > 0.0 {
        let c = job.stack(2 * together, prog.slice(split, 1.0 - split))?;
        s.u.iter_mut().zip(&c.u).for_each(|(a, b)| *a += further * (*a - b));
        s.pull += further * (s.pull - c.pull);
    }
    let Stack { build: b, u, pull: most, history, reach } = s;
    let (all, nn, steps) = (b.mesh.elems.len(), b.mesh.nodes.len(), b.upto.len());
    // both stacks number the nodes in their own order, so the movements are kept in that of the mesh
    let mut moved: Vec<V3> = b.from.iter().map(|&n| std::array::from_fn(|k| 1e3 * u[n as usize * 3 + k])).collect();
    set_down(&b.mesh.nodes, &b.bed, axis, sign, &mut moved);
    let lift = b.bed.iter().map(|&n| sign * moved[n as usize][axis]).fold(0.0, f64::max);
    let mut disp = vec![[0.0; 3]; mesh.nodes.len()];
    b.from.iter().zip(&moved).for_each(|(&n, v)| disp[n as usize] = *v);

    let mut r = Results::new(model.analysis.kind);
    let mut q = |name: &str, value: f64, unit: &str| r.quantities.push(Quantity { name: name.into(), value, unit: unit.into() });
    q("Corner lift", lift, "mm");
    q("Largest movement", moved.iter().map(|v| v.iter().map(|x| x * x).sum::<f64>().sqrt()).fold(0.0, f64::max), "mm");
    for (k, name) in ["x", "y", "z"].iter().enumerate() {
        // between the outermost points, as a calliper measures
        let ends = |s: f64| b.mesh.nodes.iter().map(|x| s * x[k]).fold(f64::MIN, f64::max);
        let moved = |s: f64| b.mesh.nodes.iter().zip(&moved).map(|(x, u)| s * (x[k] + u[k])).fold(f64::MIN, f64::max);
        q(&format!("Shrinkage along {name}"), ends(1.0) + ends(-1.0) - moved(1.0) - moved(-1.0), "mm");
    }
    if o.held {
        q("Pull of the bed", most, "N");
        r.history = history;
        r.history_label = "Pull of the bed [N]".into();
        r.history_x = "height [mm]".into();
    }
    let mut data = json!({"solid_c": solid[used[0]], "bed_c": bed_c, "chamber_c": o.chamber_c, "steps": steps, "layer_mm": o.layer_mm, "scale": o.scale, "warm_reach_mm": reach, "build_axis": format!("{}{}", if sign > 0.0 { "+" } else { "-" }, ["x", "y", "z"][axis])});
    if let Some(m) = o.measured_lift_mm {
        if lift < 1e-6 {
            bail!("this part does not lift in the model, so a measured lift gives no factor");
        }
        data["scale_from_measurement"] = json!(o.scale * m / lift);
    }
    r.data.insert("warp".into(), data);
    r.warnings.push(if o.scale == 1.0 {
        "Approximate: not compared with a printed part yet. Print one, measure how far a corner lifts and pass it as measured_lift_mm; use the factor as scale from then on.".into()
    } else {
        "Approximate: the factor comes from a measured part and holds for the same plastic, printer and settings.".into()
    });
    if o.held && steps < 4 {
        r.warnings.push(format!("Only {steps} layers were computed: use smaller elements, at least 4 over the height."));
    }
    if !o.held {
        r.warnings.push("Without a bed the bend depends on the layer thickness: make the elements as thick as the printed layers.".into());
    }
    if !b.held_up.is_empty() {
        r.warnings.push("Flat undersides are taken to lie on supports that do not give way until the part is taken off. Without supports they curl up while printing.".into());
    }
    if used.len() > 1 {
        r.warnings.push("Several materials: the bed's warmth is worked out from the first one.".into());
    }
    r.note = "after cooling, off the bed".into();
    r.info.solver = if all > DIRECT_MAX_ELEMENTS { "layer by layer, multigrid CG (CPU)" } else { "layer by layer, direct (CPU)" }.into();
    r.info.elements = all;
    r.info.dofs = 3 * nn;
    r.info.seconds = start.elapsed().as_secs_f64();
    r.info.element_size_mm = mesh.h;
    r.info.mass_kg = (0..all).map(|e| b.mesh.materials[b.mesh.elem_mat[e] as usize].density * fem::node_volumes(&b.mesh, e).iter().sum::<f64>()).sum();
    r.info.nodes = nn;
    r.disp = Some(disp);
    Ok(r)
}

/// The part's surface moved by minus `disp`, so that it warps into shape.
pub fn bent_back(model: &Model, mesh: &Mesh, disp: &[V3]) -> Vec<[V3; 3]> {
    let solids: Vec<_> = model.bodies.iter().filter(|b| b.role.is_solid()).collect();
    let own = match solids[..] {
        [b] => match &b.shape {
            Shape::Stl { data: Some(d), .. } => Some(d.tris.clone()),
            Shape::Step { data: Some(d), .. } => Some(d.mesh.tris.clone()),
            _ => None,
        },
        _ => None,
    };
    let mut todo = own.unwrap_or_else(|| {
        let solid = |f: &&crate::mesh::BFace| !f.outer && mesh.elem_region[f.elem as usize] == REGION_SOLID;
        mesh.faces.iter().filter(solid).flat_map(|f| { let p = f.nodes.map(|n| mesh.nodes[n as usize]); [[p[0], p[1], p[2]], [p[0], p[2], p[3]]] }).collect()
    });
    // halve edges that are longer than two elements; both triangles at an edge see the same edge, so no gaps open
    let long = 2.0 * mesh.h;
    let mut tris: Vec<[V3; 3]> = vec![];
    while let Some(t) = todo.pop() {
        let l: [f64; 3] = std::array::from_fn(|i| sub(t[(i + 1) % 3], t[i]).iter().map(|x| x * x).sum::<f64>());
        let i = (0..3).max_by(|a, b| l[*a].total_cmp(&l[*b])).unwrap();
        if l[i] <= long * long * (1.0 + 1e-9) {
            tris.push(t);
            continue;
        }
        let (a, b, c) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
        let m: V3 = std::array::from_fn(|k| 0.5 * (a[k] + b[k]));
        todo.push([a, m, c]);
        todo.push([m, b, c]);
    }
    let bits = |p: &V3| p.map(f64::to_bits);
    let mut index: HashMap<[u64; 3], usize> = HashMap::new();
    let mut points: Vec<V3> = vec![];
    for p in tris.iter().flatten() {
        index.entry(bits(p)).or_insert_with(|| {
            points.push(*p);
            points.len() - 1
        });
    }
    let mut near: Vec<u32> = mesh.faces.iter().filter(|f| mesh.elem_region[f.elem as usize] == REGION_SOLID).flat_map(|f| f.nodes).collect();
    near.sort_unstable();
    near.dedup();
    let at = mesh.locate_points(&points);
    let moved: Vec<V3> = points
        .par_iter()
        .zip(at)
        .map(|(p, at)| {
            let u = match at.filter(|(e, _)| mesh.elem_region[*e] == REGION_SOLID) {
                Some((e, w)) => std::array::from_fn(|k| mesh.elems[e].iter().zip(&w).map(|(&n, w)| w * disp[n as usize][k]).sum()),
                // just outside the mesh: like the nearest point of it
                None => {
                    let d = |n: u32| sub(mesh.nodes[n as usize], *p).iter().map(|x| x * x).sum::<f64>();
                    disp[near.iter().copied().min_by(|a, b| d(*a).total_cmp(&d(*b))).unwrap_or(0) as usize]
                }
            };
            sub(*p, u)
        })
        .collect();
    tris.iter().map(|t| t.map(|p| moved[index[&bits(&p)]])).collect()
}

pub fn write_stl(tris: &[[V3; 3]], path: &str) -> Result<()> {
    let mut out = vec![0u8; 80];
    let tag = b"SimCraft, bent against print warping";
    out[..tag.len()].copy_from_slice(tag);
    out.extend((tris.len() as u32).to_le_bytes());
    for t in tris {
        let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let l = n.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-300);
        for v in [n.map(|x| x / l)].iter().chain(t) {
            v.iter().for_each(|c| out.extend((*c as f32).to_le_bytes()));
        }
        out.extend([0, 0]);
    }
    std::fs::write(path, out)?;
    Ok(())
}
