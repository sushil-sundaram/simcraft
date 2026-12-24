//! A solid skin with a graded gyroid inside: settings, averaged properties, the optimiser that grades the
//! density, and the check of the result. `gyroid` turns it into triangles.
//!
//! The curves were calculated for one repeating cell (|g| < t, 64³ points, ν = 0.35) for densities from 0.13
//! to 0.8 and fitted within 2 %; the unit tests recompute some of the values.

use crate::design::{Rules, Space};
use crate::fem;
use crate::limits::{self, Case, Finished, Law, LimitCheck, Limits, Physics, Warm};
use crate::manufacture::Process;
use crate::mesh::Mesh;
use crate::mma::Mma;
use crate::model::Model;
use crate::results::Field;
use crate::topo::{Made, TopoResult, TopoSettings};
use anyhow::{Result, bail};
use rayon::prelude::*;
use std::collections::HashMap;
use std::f64::consts::PI;

/// Densities the curves hold for.
pub const RANGE: (f64, f64) = (0.12, 0.8);

/// Squeeze at which gyroid walls wrinkle, per density: buckling analyses of 1 to 2 cells pressed along an
/// axis gave 0.46 to 0.54 for densities of 0.12 to 0.2 (32 elements per cell).
const WRINKLE: f64 = 0.46;

#[derive(Clone, Debug, PartialEq)]
pub struct Openings {
    pub faces: Vec<String>,
    pub diameter: f64,
}

/// Sizes in mm.
#[derive(Clone, Debug, PartialEq)]
pub struct Spec {
    pub cell: f64,
    pub skin: f64,
    pub min_wall: f64,
    pub max_density: f64,
    pub graded: bool,
    pub openings: Option<Openings>,
}

impl Default for Spec {
    fn default() -> Self {
        Spec { cell: 8.0, skin: 1.2, min_wall: 0.8, max_density: 0.6, graded: true, openings: None }
    }
}

fn poly(c: &[f64], x: f64) -> (f64, f64) {
    c.iter().rev().fold((0.0, 0.0), |(v, d), a| (v * x + a, d * x + v))
}

/// Level t of the gyroid function below which there is wall.
pub fn level(r: f64) -> f64 {
    poly(&[0.0, 1.5461, 0.03116, -0.11046, 0.0, -0.01011], r).0
}
/// Stiffness and conductivity as shares of the solid's, with their slopes.
pub fn stiffness(r: f64) -> (f64, f64) {
    poly(&[0.0, 0.21557, 0.54032, -0.28018, 0.50488], r)
}
pub fn conduction(r: f64) -> (f64, f64) {
    poly(&[0.0, 0.60959, 0.13667, 0.21921], r)
}
/// Peak stress² = a²·vm² + c²·(E·trε)², with the stress solid material would have at the same strain:
/// (a², its slope, c², its slope).
pub fn peak(r: f64) -> (f64, f64, f64, f64) {
    // the middle between lowest and highest ratio to the calculated peaks of random loads
    const MID: f64 = 1.06;
    let (a, da) = poly(&[1.00305, -0.54188, 2.60821, -1.51026], r);
    let (c, dc) = poly(&[0.82554, -1.45453, 3.08146, -0.97081], r);
    let m = MID * MID;
    (m * a * a, 2.0 * m * a * da, m * c * c, 2.0 * m * c * dc)
}
/// Thinnest spot of the walls, as a share of the cell.
pub fn thinnest_wall(r: f64) -> f64 {
    level(r) / (3f64.sqrt() * PI)
}

impl Spec {
    /// Lowest and highest density.
    pub fn range(&self) -> Result<(f64, f64)> {
        for (v, n) in [(self.cell, "cell_mm"), (self.skin, "skin_mm"), (self.min_wall, "min_wall_mm")] {
            if !(v.is_finite() && v > 0.0) {
                bail!("lattice {n} must be more than 0");
            }
        }
        if !(self.max_density > RANGE.0 && self.max_density <= RANGE.1) {
            bail!("lattice max_density must be above {} and at most {}, got {}", RANGE.0, RANGE.1, self.max_density);
        }
        if let Some(o) = &self.openings {
            if o.faces.is_empty() {
                bail!("lattice openings need faces: the faces to drill");
            }
            if !(o.diameter.is_finite() && o.diameter > 0.0) {
                bail!("lattice openings diameter_mm must be more than 0");
            }
        }
        let want = self.min_wall / self.cell;
        let (mut lo, mut hi) = RANGE;
        if thinnest_wall(hi) < want {
            bail!("walls of {} mm do not fit a {} mm cell: use cells of at least {:.1} mm", self.min_wall, self.cell, self.min_wall / thinnest_wall(self.max_density));
        }
        if thinnest_wall(lo) < want {
            for _ in 0..50 {
                let m = 0.5 * (lo + hi);
                if thinnest_wall(m) < want { lo = m } else { hi = m }
            }
            lo = hi;
        }
        if lo > self.max_density - 0.01 {
            bail!(
                "walls of {} mm in {} mm cells are at least {:.0}% dense, which leaves no room below max_density {:.0}%: use cells of at least {:.1} mm, thinner walls or a higher max_density",
                self.min_wall,
                self.cell,
                lo * 100.0,
                self.max_density * 100.0,
                1.05 * self.min_wall / thinnest_wall(self.max_density)
            );
        }
        Ok((lo, self.max_density))
    }
}

/// What is solid and what is lattice, per element of the mesh.
pub struct Layout {
    /// Share of solid skin (1: solid all through, below 0: empty).
    pub share: Vec<f64>,
    /// Density of the lattice in the rest.
    pub rho: Vec<f64>,
}

impl Layout {
    pub fn has_lattice(&self, e: usize) -> bool {
        (0.0..1.0).contains(&self.share[e])
    }
    /// Material per volume.
    pub fn fill(&self, e: usize) -> f64 {
        let s = self.share[e];
        if s < 0.0 { 0.0 } else { s + (1.0 - s) * self.rho[e] }
    }
}

/// Share of every element that the skin takes.
fn shares(mesh: &Mesh, space: &Space, outer: &crate::gyroid::Outer, skin: f64) -> Vec<f64> {
    const N: usize = 4;
    (0..mesh.elems.len())
        .into_par_iter()
        .map(|e| {
            if space.void[e] {
                return -1.0;
            }
            if space.keep[e] {
                return 1.0;
            }
            let c = mesh.elem_cell[e];
            let at = |k: usize, i: usize| mesh.origin[k] + (c[k] as f64 + (i as f64 + 0.5) / N as f64) * mesh.h;
            let mid = std::array::from_fn(|k| mesh.origin[k] + (c[k] as f64 + 0.5) * mesh.h);
            // the whole element is far inside
            if outer.depth(mid) > skin + 0.87 * mesh.h {
                return 0.0;
            }
            // a sample that the skin ends in counts in part
            let w = mesh.h / N as f64;
            let sum: f64 = (0..N * N * N).map(|i| ((skin - outer.depth([at(0, i % N), at(1, i / N % N), at(2, i / N / N)])) / w + 0.5).clamp(0.0, 1.0)).sum();
            let share = sum / (N * N * N) as f64;
            if share > 0.999 { 1.0 } else { share }
        })
        .collect()
}

/// Lattice elements in places narrower than two cells between their skins.
fn narrow(mesh: &Mesh, lay: &Layout, cell: f64) -> usize {
    let d = mesh.dims;
    let mut grid = vec![0.0; d.iter().product()];
    let id = |c: [usize; 3]| c[0] + d[0] * (c[1] + d[1] * c[2]);
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        if lay.has_lattice(e) {
            grid[id(c.map(|v| v as usize))] = 1.0 - lay.share[e];
        }
    }
    (0..mesh.elems.len())
        .filter(|&e| {
            lay.has_lattice(e)
                && (0..3).any(|a| {
                    let c = mesh.elem_cell[e].map(|v| v as usize);
                    let (mut run, mut most) = (0.0, 0.0f64);
                    for up in [true, false] {
                        let mut q = c;
                        if !up {
                            if q[a] == 0 {
                                continue;
                            }
                            q[a] -= 1;
                        }
                        while grid[id(q)] > 0.0 {
                            run += grid[id(q)] * mesh.h;
                            most = most.max(grid[id(q)]);
                            if up {
                                q[a] += 1;
                                if q[a] == d[a] {
                                    break;
                                }
                            } else if q[a] == 0 {
                                break;
                            } else {
                                q[a] -= 1;
                            }
                        }
                    }
                    // a row beside a skin holds part of it all along: that does not make it shorter
                    run / most < 2.0 * cell * 0.98
                })
        })
        .count()
}

/// The layout as a mesh of averaged materials for the ordinary solvers, and its walls' peak factors.
fn averaged(mesh: &Mesh, lay: &Layout) -> (Mesh, Vec<limits::Peak>) {
    let law = Law::Lattice(lay.share.clone());
    let mut m = mesh.clone();
    m.materials.clear();
    let mut known: HashMap<(u16, u32, u32), u16> = HashMap::new();
    let mut how = vec![];
    for e in 0..mesh.elems.len() {
        // steps of half a percent: more would only make more materials
        let step = |v: f64| (v * 200.0).round();
        let (s, r) = (lay.share[e].max(0.0), if lay.has_lattice(e) { step(lay.rho[e]) / 200.0 } else { 1.0 });
        let key = (mesh.elem_mat[e], (s * 64.0).round() as u32, step(r) as u32);
        m.elem_mat[e] = *known.entry(key).or_insert_with(|| {
            let base = &mesh.materials[key.0 as usize];
            let (stiff, k, fill) = (law.stiff(e, r).0, law.conduct(e, r).0, law.heavy(e, r).0);
            m.materials.push(crate::material::Material {
                name: format!("{} {:.1}%", base.name, fill * 100.0),
                youngs_modulus_gpa: base.youngs_modulus_gpa * stiff,
                density: base.density * fill,
                thermal_conductivity: base.thermal_conductivity * k,
                conductivity_xyz: base.conductivity_xyz.map(|v| v.map(|x| x * k)),
                conductivity_table: base.conductivity_table.iter().map(|p| [p[0], p[1] * k]).collect(),
                ..base.clone()
            });
            (m.materials.len() - 1) as u16
        });
        if lay.share[e] >= 0.0 {
            let (a, _, c, _) = law.peak(e, r);
            how.push(limits::Peak { stiff: law.stiff(e, r).0, a, c, kind: if s >= 1.0 { 0 } else if s > 0.0 { 1 } else { 2 } });
        }
    }
    (limits::finished_mesh(&m, &lay.share.iter().map(|s| *s >= 0.0).collect::<Vec<_>>()), how)
}

struct Job<'a> {
    model: &'a Model,
    mesh: &'a Mesh,
    cases: &'a [Case],
    limits: &'a Limits,
    prog: fem::Prog<'a>,
}

impl Job<'_> {
    fn check(&self, lay: &Layout) -> Result<Finished> {
        let (m, how) = averaged(self.mesh, lay);
        limits::check_with(self.model, &m, self.cases, self.limits, Some(&how), self.prog)
    }
    fn mass(&self, lay: &Layout) -> f64 {
        let vol = (self.mesh.h * 1e-3).powi(3);
        (0..lay.share.len()).map(|e| self.mesh.materials[self.mesh.elem_mat[e] as usize].density * vol * lay.fill(e)).sum()
    }
}

/// Rounds of "check, correct the optimiser's estimates, go on", their length, and layouts tried at the end.
const ROUNDS: usize = 3;
const ROUND: usize = 12;
const BLENDS: usize = 6;

struct Graded {
    lay: Layout,
    check: Finished,
    history: Vec<(usize, f64, f64)>,
}

/// Find the densities: the stiffest layout of a given weight, or the lightest within the limits.
fn grade(job: &Job, s: &TopoSettings, spec: &Spec, space: &Space, share: Vec<f64>, (lo, hi): (f64, f64), vf: f64) -> Result<Graded> {
    let (mesh, ne) = (job.mesh, job.mesh.elems.len());
    let mut lay = Layout { share, rho: vec![lo; ne] };
    let free: Vec<usize> = (0..ne).filter(|&e| lay.has_lattice(e)).collect();
    let is_free: Vec<bool> = (0..ne).map(|e| lay.has_lattice(e)).collect();
    let groups: Vec<Vec<u32>> = if spec.graded {
        space.groups.iter().map(|g| g.iter().copied().filter(|&e| is_free[e as usize]).collect::<Vec<u32>>()).filter(|g| g.len() > 1).collect()
    } else {
        vec![free.iter().map(|&e| e as u32).collect()]
    };
    // walls cannot change thickness faster than from cell to cell
    let mut neigh = crate::topo::neighbours(mesh, Some(s.filter_radius_mm.unwrap_or(1.6 * mesh.h).max(0.5 * spec.cell)));
    neigh.iter_mut().for_each(|v| v.retain(|(o, _)| is_free[*o as usize]));
    let total: Vec<f64> = neigh.iter().map(|v| v.iter().map(|n| n.1).sum::<f64>().max(1e-30)).collect();
    let density = |x: &[f64]| -> Vec<f64> {
        let mut t: Vec<f64> = (0..ne).into_par_iter().map(|e| if is_free[e] { neigh[e].iter().map(|&(o, w)| w * x[o as usize]).sum::<f64>() / total[e] } else { 0.0 }).collect();
        crate::topo::even_out(&mut t, &groups);
        t.iter().map(|t| lo + (hi - lo) * t).collect()
    };
    let back = |g: &[f64]| -> Vec<f64> {
        let mut g: Vec<f64> = (0..ne).map(|e| if is_free[e] { g[e] * (hi - lo) } else { 0.0 }).collect();
        crate::topo::even_out(&mut g, &groups);
        g.iter_mut().zip(&total).for_each(|(g, t)| *g /= t);
        let mut out: Vec<f64> = neigh.par_iter().map(|v| v.iter().map(|&(o, w)| w * g[o as usize]).sum()).collect();
        crate::topo::even_out(&mut out, &groups);
        free.iter().map(|&e| out[e]).collect()
    };
    let vol = (mesh.h * 1e-3).powi(3);
    let own: Vec<f64> = (0..ne).map(|e| if lay.share[e] < 0.0 { 0.0 } else { mesh.materials[mesh.elem_mat[e] as usize].density * vol }).collect();
    let full: f64 = own.iter().sum();
    let by_rho: Vec<f64> = (0..ne).map(|e| own[e] * (1.0 - lay.share[e].max(0.0))).collect();
    let room: f64 = by_rho.iter().sum::<f64>() * (hi - lo);

    let lightest = s.limits.any();
    let mut phys = Physics::new(job.model, mesh, job.cases, &s.limits, &space.void)?;
    phys.law = Law::Lattice(lay.share.clone());
    phys.want_energy = !lightest;
    let start = if lightest { 0.5 } else { ((vf * full - job.mass(&lay)) / room).clamp(0.0, 1.0) };
    let mut x: Vec<f64> = (0..ne).map(|e| if is_free[e] { start } else { 0.0 }).collect();
    let checks = phys.items.iter().map(|i| i.check + 1).max().unwrap_or(0);
    let mut fit = vec![1.0f64; checks];
    let mut fitted = false;
    let (mut warm, mut history, mut first) = (Warm::default(), vec![], None);
    let iters = s.iterations.clamp(5, 300);
    let all = iters + if lightest { ROUNDS * ROUND } else { 0 };
    let mut it = 0;
    for round in 0..=if lightest { ROUNDS } else { 0 } {
        let mut mma = Mma::new(free.len(), 0.2);
        let mut used = vec![0.0f64; checks];
        for _ in 0..if round == 0 { iters } else { ROUND } {
            it += 1;
            lay.rho = density(&x);
            let ev = phys.eval(&lay.rho, &mut warm, job.prog)?;
            let mass = job.mass(&lay);
            let (df, g, dg, shown) = if lightest {
                used.iter_mut().for_each(|u| *u = 0.0);
                let mut plain = vec![0.0f64; checks];
                for (i, u) in phys.items.iter().zip(&ev.uses) {
                    used[i.check] = used[i.check].max(u.smooth);
                    plain[i.check] = plain[i.check].max(u.plain);
                }
                if !fitted {
                    (0..checks).for_each(|c| fit[c] = if used[c] > 0.0 { plain[c] / used[c] } else { 1.0 });
                }
                let scale: Vec<f64> = by_rho.iter().map(|m| 10.0 * m / full).collect();
                (
                    back(&scale),
                    phys.items.iter().zip(&ev.uses).map(|(i, u)| fit[i.check] * u.smooth - 1.0).collect::<Vec<_>>(),
                    phys.items.iter().zip(&ev.uses).map(|(i, u)| back(&u.grad).into_iter().map(|v| v * fit[i.check]).collect()).collect::<Vec<Vec<f64>>>(),
                    mass,
                )
            } else {
                let e0 = *first.get_or_insert(ev.energy.abs().max(1e-300));
                let limit = vf * full;
                (
                    back(&ev.denergy).into_iter().map(|v| 10.0 * v / e0).collect(),
                    vec![mass / limit - 1.0],
                    vec![back(&by_rho).into_iter().map(|v| v / limit).collect()],
                    ev.energy,
                )
            };
            history.push((it, shown, mass / full));
            let xd: Vec<f64> = free.iter().map(|&e| x[e]).collect();
            let new = mma.next(&xd, &vec![0.0; xd.len()], &vec![1.0; xd.len()], &df, &g, &dg);
            let change = new.iter().zip(&xd).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            let over = g.iter().fold(f64::NEG_INFINITY, |m, v| m.max(*v));
            job.prog.report(0.75 * it as f64 / all as f64, &if lightest { format!("lattice iteration {it}: {mass:.4} kg, limits used {:.0}%", (over + 1.0) * 100.0) } else { format!("lattice iteration {it}/{iters}: {shown:.4e}, change {change:.3}") })?;
            free.iter().zip(new).for_each(|(&e, v)| x[e] = v);
            crate::topo::even_out(&mut x, &groups);
            if change < 0.01 && over < 1e-3 || change < 1e-3 {
                break;
            }
        }
        lay.rho = density(&x);
        if !lightest {
            break;
        }
        let f = job.check(&lay)?;
        if round == ROUNDS || f.ok() && f.worst() > 0.98 {
            break;
        }
        fitted = true;
        for c in 0..checks {
            if let Some(u) = f.used.get(c)
                && u.is_finite()
                && used[c] > 0.0
            {
                fit[c] *= (u / (used[c] * fit[c])).clamp(0.25, 4.0);
            }
        }
    }
    if !lightest {
        // hit the weight exactly
        let base = lay.rho.clone();
        let at = |a: f64| -> Vec<f64> { base.iter().map(|r| (r + a).clamp(lo, hi)).collect() };
        let (mut a, mut b) = (lo - hi, hi - lo);
        for _ in 0..40 {
            let m = 0.5 * (a + b);
            lay.rho = at(m);
            if job.mass(&lay) > vf * full { b = m } else { a = m }
        }
        lay.rho = at(a);
        let check = job.check(&lay)?;
        return Ok(Graded { lay, check, history });
    }
    // The limits are judged by the ordinary solvers: move all densities towards the thinnest or the densest
    // lattice until they just pass.
    let base = lay.rho.clone();
    let at = |a: f64| -> Vec<f64> { base.iter().map(|r| if a < 0.0 { r + a * (r - lo) } else { r + a * (hi - r) }).collect() };
    let mut go = |a: f64| -> Result<Finished> {
        lay.rho = at(a);
        job.prog.report(0.77, "checking the lattice")?;
        job.check(&lay)
    };
    let now = go(0.0)?;
    let (mut good, mut bad, end) = if now.ok() { (Some((0.0, now)), -1.0, -1.0) } else { (None, 0.0, 1.0) };
    let far = go(end)?;
    if far.ok() || good.is_none() {
        if !far.ok() || end < 0.0 {
            lay.rho = at(end);
            return Ok(Graded { lay, check: far, history });
        }
        good = Some((end, far));
    }
    let Some((mut a, mut f)) = good else { bail!("the optimiser returned no layout") };
    for _ in 0..BLENDS {
        let m = 0.5 * (a + bad);
        let g = go(m)?;
        if g.ok() { (a, f) = (m, g) } else { bad = m }
    }
    lay.rho = at(a);
    Ok(Graded { lay, check: f, history })
}

/// Grade the lattice, check it, and write it as one closed STL with a picture of a cut beside it.
pub fn make(model: &Model, mesh: &Mesh, s: &TopoSettings, spec: &Spec, stl: &str, prog: fem::Prog) -> Result<Made> {
    use crate::model::AnalysisType;
    if !matches!(model.analysis.kind, AnalysisType::StaticStructural | AnalysisType::SteadyThermal | AnalysisType::ThermalStress) {
        bail!("a lattice needs a Static Structural, Steady Thermal or Thermal Stress setup");
    }
    if !crate::shell::sheet_bodies(&model.bodies).is_empty() {
        bail!("a lattice works in solid bodies only: remove the sheet bodies (shell elements) first");
    }
    let powder = match &s.rules.making.process {
        None | Some(Process::Fdm { .. }) => false,
        Some(Process::Sls) => true,
        Some(_) => bail!("a lattice can only be printed: use process fdm or sls, or none"),
    };
    if s.rules.making.min_member_mm.is_some() || s.rules.making.max_member_mm.is_some() {
        bail!("with a lattice, skin_mm and min_wall_mm set the thickness: leave out min_member_mm and max_member_mm");
    }
    if s.limits.any() && s.volume_fraction.is_some() {
        bail!("give either volume_fraction (the stiffest part of that weight) or limits (the lightest part that meets them), not both");
    }
    let range = spec.range()?;
    crate::gpu::set_mode(model.analysis.compute);
    let cases = limits::cases(model, &s.cases)?;
    let rules = Rules { watch_faces: s.limits.displacement.iter().flat_map(|d| d.faces.clone()).collect(), making: Default::default(), ..s.rules.clone() };
    let space = Space::new(model, mesh, &rules)?;
    prog.report(0.0, "finding the outer surface")?;
    let outer = crate::gyroid::Outer::new(model, mesh, &space, &rules)?;
    let share = shares(mesh, &space, &outer, spec.skin);
    let job = Job { model, mesh, cases: &cases, limits: &s.limits, prog };
    let at = |r: f64| Layout { share: share.clone(), rho: vec![r; mesh.elems.len()] };
    let solid = Layout { share: share.iter().map(|s| if *s < 0.0 { -1.0 } else { 1.0 }).collect(), rho: vec![1.0; mesh.elems.len()] };
    let core: f64 = (0..share.len()).filter(|&e| at(1.0).has_lattice(e)).map(|e| (1.0 - share[e]) * mesh.h.powi(3)).sum();
    if core < spec.cell.powi(3) {
        bail!("no lattice fits: inside the {} mm skin, and away from loads, supports and keep regions, only {core:.0} mm³ is left. The part must be a good deal thicker than {:.0} mm (two skins and one cell); use smaller cells or a thinner skin", spec.skin, 2.0 * spec.skin + spec.cell);
    }
    let (full, least, most) = (job.mass(&solid), job.mass(&at(range.0)), job.mass(&at(range.1)));
    if let Some(v) = s.volume_fraction
        && !(v * full >= least * (1.0 - 1e-9) && v * full <= most * (1.0 + 1e-9))
    {
        bail!("volume_fraction {v} is out of reach: skin, solid regions and a lattice between {:.0}% and {:.0}% dense weigh {:.3} to {:.3} of the solid part", range.0 * 100.0, range.1 * 100.0, least / full, most / full);
    }
    let vf = s.volume_fraction.unwrap_or(0.5 * (least + most) / full);
    let fine = crate::gyroid::Fine::new(spec, &outer, core)?;
    let mut warnings = vec![];
    let cells = share.iter().filter(|s| **s >= 0.0).count() as f64 * mesh.h.powi(3);
    if (cells / outer.volume - 1.0).abs() > 0.03 {
        warnings.push(format!("The elements hold {:.0} mm³ and the part {:.0} mm³, so weight, stiffness and stress are off by a similar share or more. Choose an element size that divides the part's sides.", cells, outer.volume));
    }
    if space.start.is_some() {
        warnings.push("The starting shape is not used with a lattice.".into());
    }
    // half the squeeze at which the thinnest walls wrinkle: the load may also come from a worse side
    let limp = 0.5 * WRINKLE * range.0;
    let inside = at(1.0);
    let mut soft: Vec<&str> = mesh.elem_mat.iter().enumerate().filter(|(e, _)| inside.has_lattice(*e)).map(|(_, m)| &mesh.materials[*m as usize]).filter(|m| m.yield_strength_mpa > limp * m.youngs_modulus_gpa * 1e3).map(|m| m.name.as_str()).collect();
    soft.sort_unstable();
    soft.dedup();
    if !soft.is_empty() {
        warnings.push(format!("{} is so flexible that thin lattice walls may wrinkle before they break. That is not judged: use thicker walls (min_wall_mm) and try a printed sample.", soft.join(", ")));
    }
    let g = grade(&job, s, spec, &space, share.clone(), range, vf)?;
    let lattice = (0..share.len()).filter(|&e| g.lay.has_lattice(e)).count();
    let thin = narrow(mesh, &g.lay, spec.cell);
    if thin * 20 > lattice {
        warnings.push(format!("{:.0}% of the lattice lies where fewer than two cells fit between the skins. Averaged stiffness and strength are unreliable there: use smaller cells or a thicker part.", 100.0 * thin as f64 / lattice as f64));
    }
    // what the drawn part does, for comparison
    let plain = limits::check(model, &averaged(mesh, &solid).0, &cases, &Limits::default(), prog)?;

    prog.report(0.8, "drawing the lattice")?;
    let shape = crate::gyroid::draw(mesh, &g.lay, spec, &outer, &fine, prog)?;
    shape.write_stl(stl)?;
    let picture = std::path::Path::new(stl).with_extension("section.png");
    shape.section(&picture)?;

    // ---------- what to tell ----------
    let mass = job.mass(&g.lay);
    let fill: Vec<f64> = (0..share.len()).map(|e| g.lay.fill(e)).collect();
    let mut results = crate::results::Results::new(model.analysis.kind);
    results.extra.insert(Field::Density, crate::topo::density_field(mesh, &fill));
    let (regions, more, ..) = space.judge(mesh, &fill, 0.01);
    warnings.extend(more);
    let mut f = g.check;
    if powder {
        f.checks.push(LimitCheck { name: "Trapped powder".into(), value: Some(shape.trapped_mm3), limit: 0.0, unit: "mm³".into(), at_least: false, met: shape.trapped_mm3 <= 0.0 });
    }
    let rhos: Vec<f64> = (0..share.len()).filter(|&e| g.lay.has_lattice(e)).map(|e| g.lay.rho[e]).collect();
    results.quantity("Mass of the finished part", mass, "kg");
    results.quantity("Share of the solid part's mass", mass / full * 100.0, "%");
    results.quantity("Lattice density, lowest", rhos.iter().fold(1.0, |m: f64, v| m.min(*v)) * 100.0, "%");
    results.quantity("Lattice density, highest", rhos.iter().fold(0.0, |m: f64, v| m.max(*v)) * 100.0, "%");
    results.quantity("Thinnest lattice wall", thinnest_wall(rhos.iter().fold(1.0, |m: f64, v| m.min(*v))) * spec.cell, "mm");
    results.quantity("Volume in the STL file", shape.volume, "mm³");
    results.quantity("Enclosed empty space", shape.trapped_mm3, "mm³");
    results.quantity("Regions not respected", regions.iter().filter(|r| !r.respected).count() as f64, "");
    results.quantity("Solid part: mass", full, "kg");
    for (n, v, u) in &plain.numbers {
        results.quantity(&format!("Solid part: {}", n.to_lowercase()), *v, u);
    }
    for (n, v, u) in &f.numbers {
        results.quantity(n, *v, u);
    }
    for c in &f.checks {
        if let Some(v) = c.value {
            results.quantity(&c.name, v, &c.unit);
        }
        if !c.met {
            warnings.push(match c.value {
                Some(v) => format!("Limit not met: {} is {} {} and must be {} {}.", c.name, crate::render::fmt_val(v), c.unit, if c.at_least { "at least" } else { "at most" }, crate::render::fmt_val(c.limit)),
                None => format!("Limit not met: {} could not be found.", c.name),
            });
        }
    }
    if !f.checks.is_empty() {
        results.quantity("Limits not met", f.checks.iter().filter(|c| !c.met).count() as f64, "");
    }
    if let Some(e) = &f.error {
        warnings.push(format!("The finished part could not be solved: {e}"));
    }
    warnings.extend(f.notes);
    warnings.extend(shape.notes.iter().cloned());
    results.info.nodes = mesh.nodes.len();
    results.info.elements = mesh.elems.len();
    results.info.element_size_mm = mesh.h;
    results.info.iterations = g.history.len();
    results.info.mass_kg = mass;
    results.info.solver = "Graded lattice (averaged gyroid)".into();
    let kept: Vec<bool> = share.iter().map(|s| *s >= 0.0).collect();
    let loads = space.loads_held(mesh, &kept);
    let label = if s.limits.any() { "Mass [kg]" } else if model.analysis.kind == AnalysisType::SteadyThermal { "Power × temperature rise [W·K]" } else { "Compliance [J]" };
    let tr = TopoResult { density: fill, history: g.history, history_label: label.into(), limits: f.checks, kept_elements: kept.iter().filter(|k| **k).count(), regions, warnings, unsolved: f.error, loads, results };
    Ok(Made { tr, triangles: shape.tris.len(), step_path: None, mass_kg: mass, section_path: Some(picture.to_string_lossy().to_string()) })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curves_and_their_slopes() {
        for i in 0..=34 {
            let (r, d) = (0.12 + 0.02 * i as f64, 1e-6);
            for f in [stiffness, conduction] {
                let s = (f(r + d).0 - f(r - d).0) / (2.0 * d);
                assert!((f(r).1 - s).abs() < 1e-6 && f(r).1 > 0.0 && f(r).0 < r);
            }
            let (a, b, p) = (peak(r + d), peak(r - d), peak(r));
            assert!((p.1 - (a.0 - b.0) / (2.0 * d)).abs() < 1e-6 && (p.3 - (a.2 - b.2) / (2.0 * d)).abs() < 1e-6);
        }
        // values calculated for one cell at the densities 0.291 and 0.591
        for (r, e, k) in [(0.291, 0.1065, 0.1976), (0.5906, 0.32, 0.4514)] {
            assert!((stiffness(r).0 / e - 1.0).abs() < 0.03 && (conduction(r).0 / k - 1.0).abs() < 0.03);
        }
    }

    #[test]
    fn the_level_gives_the_density() {
        const N: usize = 60;
        for r in [0.15, 0.35, 0.6, 0.8] {
            let t = level(r);
            let a: Vec<(f64, f64)> = (0..N).map(|i| ((i as f64 + 0.5) / N as f64 * 2.0 * PI).sin_cos()).collect();
            let mut n = 0;
            for x in &a {
                for y in &a {
                    n += a.iter().filter(|z| (x.0 * y.1 + y.0 * z.1 + z.0 * x.1).abs() < t).count();
                }
            }
            assert!((n as f64 / (N * N * N) as f64 - r).abs() < 0.005, "{r}: {n}");
        }
    }

    #[test]
    fn walls_set_the_lowest_density() {
        let (lo, hi) = Spec::default().range().unwrap();
        assert!((lo - 0.35).abs() < 0.005 && hi == 0.6, "{lo}");
        assert!((thinnest_wall(lo) * 8.0 - 0.8).abs() < 1e-6);
        assert!((Spec { cell: 12.0, ..Default::default() }.range().unwrap().0 - 0.234).abs() < 0.005);
        assert!(Spec { cell: 4.0, ..Default::default() }.range().is_err());
    }
}
