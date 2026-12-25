//! Topology optimization (SIMP): find where material is needed for a stiff part.
//!
//! With load cases the weighted sum of their compliances counts. With limits (stress, displacement,
//! vibration, temperature) the goal turns round: the lightest shape that meets them; with heat alone it is
//! the best heat path. Both are solved by `optimize_general` with the gradients of `limits`.
//!
//! Minimum compliance subject to a volume fraction, element densities ρ ∈ [ρmin, 1] with
//! E(ρ) = Emin + ρᵖ (E − Emin), a distance-weighted sensitivity filter, and the classic
//! optimality-criteria update. Elements under supports and loads are kept solid; `design` adds keep and
//! keep-out regions, a starting shape and symmetry. The result
//! (ρ ≥ 0.5) is exported as a closed STL made of the kept voxels' outer faces.

use crate::design::Space;
use crate::fem;
use crate::manufacture::Mend;
use crate::limits::{self, Case, CaseSpec, Finished, LimitCheck, Limits, Physics, Warm};
use crate::mesh::{CORNER, Mesh};
use crate::mma::Mma;
use crate::model::{AnalysisType, Model};
use crate::results::Field;
use crate::sparse::{NodeSparse, Solver};
use anyhow::{Result, bail};
use rayon::prelude::*;
use std::io::Write;

pub struct TopoSettings {
    /// Share to keep (None: 0.4, or with limits as little as they allow).
    pub volume_fraction: Option<f64>,
    pub iterations: usize,
    pub filter_radius_mm: Option<f64>,
    pub penal: f64,
    pub rules: crate::design::Rules,
    pub cases: Vec<CaseSpec>,
    pub limits: Limits,
    /// Solve the finished shape and report its numbers even without limits.
    pub judge: bool,
    /// Keep the outside and grade a lattice inside instead of removing material.
    pub lattice: Option<crate::lattice::Spec>,
}

pub struct TopoResult {
    pub density: Vec<f64>,
    /// (iteration, `history_label`, volume fraction)
    pub history: Vec<(usize, f64, f64)>,
    pub history_label: String,
    pub limits: Vec<LimitCheck>,
    pub kept_elements: usize,
    pub regions: Vec<crate::design::Region>,
    pub warnings: Vec<String>,
    /// Why the finished shape could not be solved.
    pub unsolved: Option<String>,
    /// Loads that reach a support through the finished shape, and all.
    pub loads: (usize, usize),
    pub results: crate::results::Results,
}

const RHO_MIN: f64 = 1e-3;
/// Elements at or above this density are part of the finished shape.
const SOLID: f64 = 0.5;

pub fn run(model: &Model, mesh: &Mesh, s: &TopoSettings, prog: fem::Prog) -> Result<TopoResult> {
    let kind = model.analysis.kind;
    if !matches!(kind, AnalysisType::StaticStructural | AnalysisType::SteadyThermal | AnalysisType::ThermalStress) {
        bail!("topology optimization works on a Static Structural, Steady Thermal or Thermal Stress setup");
    }
    if !crate::shell::sheet_bodies(&model.bodies).is_empty() {
        bail!("topology optimization works on solid bodies only: remove the sheet bodies (shell elements) first");
    }
    if s.volume_fraction.is_some_and(|v| !(v > 0.02 && v < 0.98)) {
        bail!("volume fraction must be between 0.02 and 0.98");
    }
    if s.limits.any() && s.volume_fraction.is_some() {
        bail!("give either volume_fraction (the stiffest shape of that size) or limits (the lightest shape that meets them), not both");
    }
    let cases = limits::cases(model, &s.cases)?;
    let mut rules = s.rules.clone();
    rules.watch_faces = s.limits.displacement.iter().flat_map(|d| d.faces.clone()).collect();
    if s.limits.any() || s.rules.making.any() || kind != AnalysisType::StaticStructural || cases.iter().any(|c| c.temperature_c.is_some()) {
        return optimize_general(model, mesh, s, &rules, &cases, prog);
    }
    let vf = s.volume_fraction.unwrap_or(0.4);
    if cases.len() > 1 {
        limits::supported(model, mesh)?;
    }
    let h = mesh.h * 1e-3;
    let ne = mesh.elems.len();
    let nn = mesh.nodes.len();
    let (couplings, mut fixed, support_nodes, _) = fem::StructuralCouplings::build(model, mesh)?;
    mesh.release_hanging(&mut fixed, 3);
    let units: Vec<fem::ElemUnit> = mesh.materials.iter().map(|m| fem::hex_elastic_unit(m.poisson_ratio)).collect();
    let n = couplings.total_nodes * 3;
    if support_nodes.is_empty() {
        bail!("add a support before optimizing");
    }
    // passive solid: elements owning supported or loaded faces, and keep regions
    let mut space = Space::new(model, mesh, &rules)?;
    // the part's own weight follows its density; everything else stays
    let mut weightless = mesh.clone();
    weightless.materials.iter_mut().for_each(|m| m.density = 0.0);
    let vol = (mesh.h * 1e-3).powi(3);
    let elem_mass: Vec<f64> = (0..ne).map(|e| if space.void[e] { 0.0 } else { mesh.materials[mesh.elem_mat[e] as usize].density * vol }).collect();
    let pull: Vec<crate::geometry::V3> = cases.iter().map(|c| c.model.loads.iter().fold([0.0; 3], |g, l| match &l.load {
        crate::model::Load::Gravity { acceleration } => crate::geometry::add(g, *acceleration),
        _ => g,
    })).collect();
    let mut f_ext = Vec::new();
    for c in &cases {
        let mut f = fem::external_forces(&c.model, &weightless, None)?;
        if f.iter().all(|v| *v == 0.0) && pull[f_ext.len()] == [0.0; 3] {
            match c.name.as_str() {
                "" => bail!("add a load (force, pressure or gravity) before optimizing"),
                n => bail!("load case '{n}' has nothing acting on the part: add a load (force, pressure or gravity)"),
            }
        }
        f.resize(n, 0.0);
        f_ext.push(f);
    }
    let mut design = designable(&space)?;
    let choices = design.len() as f64;

    let neigh = neighbours(mesh, s.filter_radius_mm);

    let e0: Vec<f64> = mesh.elem_mat.iter().map(|&m| mesh.materials[m as usize].youngs_modulus_gpa * 1e9).collect();
    let emin_ratio = 1e-9;
    let rho_min = RHO_MIN;
    let (inside, outside) = start_density(&space, &design, vf, rho_min);
    let mut rho: Vec<f64> = (0..ne)
        .map(|e| match &space.start {
            _ if space.keep[e] => 1.0,
            _ if space.void[e] => rho_min,
            Some(m) if !m[e] => outside,
            _ => inside,
        })
        .collect();
    let mut free = free_groups(&space);
    even_out(&mut rho, &free);
    let mut history = Vec::new();
    let mut last_u = vec![vec![0.0; n]; cases.len()];
    let asked = s.iterations.clamp(5, 300);
    // iterations so far and planned, and where the last stretch began
    let (mut it, mut iters, mut began) = (0, asked, 0);
    loop {
        it += 1;
        // stiffness for current densities
        let mut k = NodeSparse::new_with_edges(couplings.total_nodes, &mesh.elems, &couplings.extra_edges, 3);
        k.hang = mesh.hang_ctx();
        for (e, en) in mesh.elems.iter().enumerate() {
            let ee = e0[e] * (emin_ratio + rho[e].powf(s.penal) * (1.0 - emin_ratio));
            k.add_element(en, &units[mesh.elem_mat[e] as usize].k, ee * h);
        }
        couplings.apply_elastic_couplings(&mut k);
        // prescribed movements push on the free nodes; the same factorisation serves every case
        let mut held = vec![0.0; n];
        if fixed.iter().flatten().any(|g| *g != 0.0) {
            k.matvec(&fixed.iter().map(|g| g.unwrap_or(0.0)).collect::<Vec<_>>(), &mut held);
        }
        k.apply_dirichlet(&fixed, &mut vec![0.0; n]);
        let solver = Solver::new(&k)?;
        let (mut ce, mut dw) = (vec![0.0; ne], vec![0.0; ne]);
        for (((c, f), u), g) in cases.iter().zip(&f_ext).zip(&mut last_u).zip(&pull) {
            let mut f = f.clone();
            if *g != [0.0; 3] {
                for (e, en) in mesh.elems.iter().enumerate() {
                    let w = elem_mass[e] * limits::heavy(rho[e]).0 / 8.0;
                    en.iter().for_each(|&q| (0..3).for_each(|k| f[q as usize * 3 + k] += w * g[k]));
                }
            }
            let f: Vec<f64> = f.iter().zip(&held).zip(&fixed).map(|((f, h), g)| g.unwrap_or(f - h)).collect();
            for (u, g) in u.iter_mut().zip(&fixed) {
                *u = g.unwrap_or(*u);
            }
            solver.solve(&k, &f, u, 1e-8, &prog.check_scalar())?;
            // element strain energy for the unit modulus
            let own: Vec<f64> = mesh
                .elems
                .par_iter()
                .enumerate()
                .map(|(e, en)| {
                    let ku = &units[mesh.elem_mat[e] as usize].k;
                    let ue: Vec<f64> = (0..24).map(|i| u[en[i / 3] as usize * 3 + i % 3]).collect();
                    let mut s2 = 0.0;
                    for i in 0..24 {
                        let mut row = 0.0;
                        for j in 0..24 {
                            row += ku[i * 24 + j] * ue[j];
                        }
                        s2 += ue[i] * row;
                    }
                    s2 * h
                })
                .collect();
            for (a, b) in ce.iter_mut().zip(own) {
                *a += c.weight * b;
            }
            if *g != [0.0; 3] {
                for (e, en) in mesh.elems.iter().enumerate() {
                    let sag: f64 = en.iter().map(|&q| (0..3).map(|k| u[q as usize * 3 + k] * g[k]).sum::<f64>()).sum();
                    dw[e] += 2.0 * c.weight * elem_mass[e] * limits::heavy(rho[e]).1 / 8.0 * sag;
                }
            }
        }
        let compliance: f64 = (0..ne).map(|e| e0[e] * (emin_ratio + rho[e].powf(s.penal) * (1.0 - emin_ratio)) * ce[e]).sum();
        let dc: Vec<f64> = (0..ne).map(|e| -s.penal * rho[e].powf(s.penal - 1.0) * (1.0 - emin_ratio) * e0[e] * ce[e] + dw[e]).collect();
        // sensitivity filter
        let mut dcf: Vec<f64> = (0..ne)
            .into_par_iter()
            .map(|e| {
                let (mut num, mut den) = (0.0, 0.0);
                for &(o, w) in &neigh[e] {
                    num += w * rho[o as usize] * dc[o as usize];
                    den += w;
                }
                num / (rho[e].max(rho_min) * den.max(1e-30))
            })
            .collect();
        even_out(&mut dcf, &free);
        // optimality criteria with bisection on the volume multiplier
        let target = vf * choices - (choices - design.len() as f64);
        let mv = 0.2;
        let update = |shift: f64| {
            let (mut l1, mut l2) = (1e-30f64, 1e30f64);
            let (mut new, mut vol) = (rho.clone(), 0.0);
            while (l2 - l1) / (l1 + l2) > 1e-6 {
                let lm = (l1 * l2).sqrt();
                for &e in &design {
                    let b = ((shift - dcf[e]) / lm).max(0.0).sqrt();
                    new[e] = (rho[e] * b).clamp((rho[e] - mv).max(rho_min), (rho[e] + mv).min(1.0));
                }
                vol = design.iter().map(|&e| new[e]).sum::<f64>();
                if vol > target {
                    l1 = lm;
                } else {
                    l2 = lm;
                }
            }
            (new, vol)
        };
        let (mut new, vol) = update(0.0);
        // Material whose weight does more harm than its stiffness helps only shrinks. If there is so much of it
        // that the volume cannot be kept, only differences count: count from the most harmful.
        if vol < 0.999 * target {
            new = update(design.iter().map(|&e| dcf[e]).fold(0.0, f64::max)).0;
        }
        let change = design.iter().map(|&e| (new[e] - rho[e]).abs()).fold(0.0, f64::max);
        rho = new;
        let vf = (design.iter().map(|&e| rho[e]).sum::<f64>() + choices - design.len() as f64) / choices;
        history.push((it, compliance, vf));
        prog.report(it as f64 / iters as f64, &format!("topology iteration {it}/{iters}: compliance {compliance:.4e} J, change {change:.3}"))?;
        if it < iters && !(it > began + 10 && change < 0.01) {
            continue;
        }
        // A load that is hardly worth the weight of what carries it may have been cut off: keep a link to it and
        // let the rest settle around that. Every link runs from the load to a support, so this happens once.
        let added = if began == 0 { space.link(mesh, &rho, SOLID) } else { 0 };
        if added == 0 {
            break;
        }
        (0..ne).filter(|&e| space.keep[e]).for_each(|e| rho[e] = 1.0);
        design.retain(|&e| !space.keep[e]);
        free = free_groups(&space);
        if design.is_empty() || (added as f64) >= vf * choices {
            break;
        }
        (began, iters) = (it, it + (asked / 2).max(12));
    }

    let finished = if cases.len() > 1 || s.judge { Some(finish(model, mesh, &space, &rho, &cases, &s.limits, prog)?) } else { None };
    let mut r = summarize(model, mesh, &space, rho, history, finished);
    r.history_label = "Compliance [J]".into();
    let (c0, cf) = (r.history.first().map(|h| h.1).unwrap_or(0.0), r.history.last().map(|h| h.1).unwrap_or(0.0));
    r.results.quantity("Compliance, first iteration", c0, "J");
    r.results.quantity("Compliance, final", cf, "J");
    r.results.disp = Some((0..nn).map(|q| [last_u[0][q * 3] * 1e3, last_u[0][q * 3 + 1] * 1e3, last_u[0][q * 3 + 2] * 1e3]).collect());
    Ok(r)
}

/// Mass of the elements in the finished shape [kg].
fn mass_of(mesh: &Mesh, rho: &[f64]) -> f64 {
    let vol = (mesh.h * 1e-3).powi(3);
    (0..rho.len()).filter(|&e| rho[e] >= SOLID).map(|e| mesh.materials[mesh.elem_mat[e] as usize].density * vol).sum()
}

/// Solve and judge the finished shape: the solid elements that are joined to a support.
fn finish(model: &Model, mesh: &Mesh, space: &Space, rho: &[f64], cases: &[Case], l: &Limits, prog: fem::Prog) -> Result<Finished> {
    let part = limits::finished_mesh(mesh, &space.held(mesh, rho, SOLID));
    if part.elems.is_empty() {
        return Ok(Finished { error: Some("nothing is joined to a support".into()), ..limits::check(model, &part, cases, l, prog)? });
    }
    limits::check(model, &part, cases, l, prog)
}

/// Density field, mass, regions and the finished shape's own numbers.
fn summarize(model: &Model, mesh: &Mesh, space: &Space, rho: Vec<f64>, history: Vec<(usize, f64, f64)>, finished: Option<Finished>) -> TopoResult {
    let (ne, nn) = (mesh.elems.len(), mesh.nodes.len());
    let mut results = crate::results::Results::new(model.analysis.kind);
    results.extra.insert(Field::Density, density_field(mesh, &rho));
    let kept = rho.iter().filter(|r| **r >= SOLID).count();
    results.quantity("Kept material (ρ ≥ 0.5)", kept as f64 / ne as f64 * 100.0, "% of elements");
    let (regions, mut warnings, pieces, held) = space.judge(mesh, &rho, SOLID);
    results.quantity("Mass of the kept shape", mass_of(mesh, &rho), "kg");
    results.quantity("Connected pieces", pieces as f64, "");
    results.quantity("Loads joined to a support", held as f64, "");
    results.quantity("Regions not respected", regions.iter().filter(|r| !r.respected).count() as f64, "");
    let mut checks = vec![];
    let mut unsolved = None;
    if let Some(f) = finished {
        for (name, v, unit) in &f.numbers {
            results.quantity(name, *v, unit);
        }
        for c in &f.checks {
            if let Some(v) = c.value {
                results.quantity(&c.name, v, &c.unit);
            }
            let word = if c.at_least { "at least" } else { "at most" };
            match c.value {
                Some(v) if !c.met => warnings.push(format!("Limit not met: {} is {} {} and must be {word} {}.", c.name, crate::render::fmt_val(v), c.unit, crate::render::fmt_val(c.limit))),
                None => warnings.push(format!("Limit not met: {} could not be found.", c.name)),
                _ => {}
            }
        }
        if !f.checks.is_empty() {
            results.quantity("Limits not met", f.checks.iter().filter(|c| !c.met).count() as f64, "");
        }
        if let Some(e) = &f.error {
            warnings.push(format!("The finished shape could not be solved: {e}"));
        }
        unsolved = f.error;
        warnings.extend(f.notes);
        checks = f.checks;
    }
    let loads = space.loads_held(mesh, &rho.iter().map(|r| *r >= SOLID).collect::<Vec<_>>());
    results.info.nodes = nn;
    results.info.elements = ne;
    results.info.element_size_mm = mesh.h;
    results.info.iterations = history.len();
    results.info.solver = "SIMP topology optimization".into();
    TopoResult { density: rho, history, history_label: String::new(), limits: checks, kept_elements: kept, regions, warnings, unsolved, loads, results }
}

/// Design variables → densities: a weighted mean over the filter radius (nothing thinner than it
/// survives), then a smooth step at one half that grows sharper with `beta`.
struct Shape<'a> {
    space: &'a Space,
    neigh: Vec<Vec<(u32, f64)>>,
    total: Vec<f64>,
    free: Vec<Vec<u32>>,
}

/// Densities and what it takes to carry a gradient back to the filtered values.
struct Layout {
    rho: Vec<f64>,
    slope: Vec<f64>,
    tape: crate::manufacture::Tape,
}

/// Filtered value above which material is solid: as meant, and in the pessimistic layout that the physics
/// sees when members have a smallest size (whatever is thinner than that vanishes there).
const MEANT: f64 = 0.5;
const THINNED: f64 = 0.6;

impl<'a> Shape<'a> {
    fn new(mesh: &Mesh, space: &'a Space, radius: Option<f64>) -> Shape<'a> {
        let mut need = 0.0f64;
        if let Some(r) = &space.rule {
            need = r.spec.min_member_mm.unwrap_or(0.0);
            if let Some(crate::manufacture::Process::Milling { tool_diameter_mm: d, .. }) = &r.spec.process {
                need = need.max(0.5 * d);
            }
        }
        let radius = Some(radius.unwrap_or(1.6 * mesh.h).max(need));
        let mut neigh = neighbours(mesh, radius);
        // emptied space is outside the part: it does not thin material that lies against it
        neigh.iter_mut().for_each(|v| v.retain(|(o, _)| !space.void[*o as usize]));
        let total = neigh.iter().map(|v| v.iter().map(|n| n.1).sum::<f64>().max(1e-30)).collect();
        Shape { space, neigh, total, free: free_groups(space) }
    }
    fn step(t: f64, beta: f64, eta: f64) -> (f64, f64) {
        let (a, den) = ((beta * eta).tanh(), (beta * eta).tanh() + (beta * (1.0 - eta)).tanh());
        let th = (beta * (t - eta)).tanh();
        ((a + th) / den, beta * (1.0 - th * th) / den)
    }
    fn filtered(&self, x: &[f64]) -> Vec<f64> {
        let mut t: Vec<f64> = (0..x.len()).into_par_iter().map(|e| self.neigh[e].iter().map(|&(o, w)| w * x[o as usize]).sum::<f64>() / self.total[e]).collect();
        even_out(&mut t, &self.free);
        t
    }
    fn density(&self, x: &[f64], beta: f64, eta: f64) -> Layout {
        let t = self.filtered(x);
        let (keep, void) = (&self.space.keep, &self.space.void);
        let (v, slope): (Vec<f64>, Vec<f64>) = (0..x.len())
            .map(|e| match (void[e], keep[e]) {
                (true, _) => (0.0, 0.0),
                (_, true) => (1.0, 0.0),
                _ => Self::step(t[e], beta, eta),
            })
            .unzip();
        let (v, tape) = match &self.space.rule {
            Some(r) => r.forward(v, keep, void),
            None => (v, crate::manufacture::Tape::Same),
        };
        Layout { rho: v.into_iter().map(|v| RHO_MIN + (1.0 - RHO_MIN) * v).collect(), slope, tape }
    }
    /// Gradient by the design variables from one by the densities.
    fn back(&self, grad: &[f64], l: &Layout) -> Vec<f64> {
        let mut g: Vec<f64> = grad.iter().map(|a| a * (1.0 - RHO_MIN)).collect();
        if let Some(r) = &self.space.rule {
            g = r.back(&l.tape, g, &self.space.keep, &self.space.void);
        }
        g.iter_mut().zip(&l.slope).for_each(|(a, b)| *a *= b);
        even_out(&mut g, &self.free);
        for (g, t) in g.iter_mut().zip(&self.total) {
            *g /= t;
        }
        let mut out: Vec<f64> = self.neigh.par_iter().map(|v| v.iter().map(|&(o, w)| w * g[o as usize]).sum()).collect();
        even_out(&mut out, &self.free);
        out
    }
}

fn free_groups(space: &Space) -> Vec<Vec<u32>> {
    space.groups.iter().map(|g| g.iter().copied().filter(|&e| !space.keep[e as usize] && !space.void[e as usize]).collect::<Vec<u32>>()).filter(|g| !g.is_empty()).collect()
}

/// How far the finished shape gives way (or how hot it gets) in its worst case.
fn give(f: &Finished) -> f64 {
    let of = |what: &str| f.numbers.iter().filter(|(n, ..)| n.starts_with(what)).map(|n| n.1).fold(0.0, f64::max);
    let moved = of("Largest movement");
    if moved > 0.0 { moved } else { of("Highest temperature") }
}

/// Rounds of "solve the finished shape, correct the optimiser's estimates, go on" and their length.
const ROUNDS: usize = 3;
const ROUND: usize = 15;
/// Finished shapes tried per round to find the lightest that passes.
const CUTS: usize = 6;

/// How far a limit is exceeded, for the optimiser, and the slope. Beyond the limit on a log scale: stress and
/// buckling grow with a power of the thickness taken away, and steps from a straight line would go on
/// thinning a part that is already a hundred times too weak.
fn excess(used: f64) -> (f64, f64) {
    if used > 1.0 { (used.ln(), 1.0 / used) } else { (used - 1.0, 1.0) }
}

/// Lightest shape within limits, or (without limits) the stiffest or best conducting one of a given size.
fn optimize_general(model: &Model, mesh: &Mesh, s: &TopoSettings, rules: &crate::design::Rules, cases: &[Case], prog: fem::Prog) -> Result<TopoResult> {
    crate::gpu::set_mode(model.analysis.compute);
    let ne = mesh.elems.len();
    let space = Space::new(model, mesh, rules)?;
    let design = designable(&space)?;
    if s.limits.buckling_factor.is_some() && s.limits.stress_mpa.is_none() && s.limits.safety_factor.is_none() && s.limits.displacement.is_empty() {
        bail!("buckling_factor needs safety_factor, stress_mpa or displacement beside it: a part that only must not buckle could be thinned until nothing is left to buckle");
    }
    let mut phys = Physics::new(model, mesh, cases, &s.limits, &space.void)?;
    let shape = Shape::new(mesh, &space, s.filter_radius_mm);
    let lightest = s.limits.any();
    phys.want_energy = !lightest;
    let min_size = s.rules.making.min_member_mm.is_some();
    let vf = s.volume_fraction.unwrap_or(if lightest { 0.5 } else { 0.4 });
    let heat_only = model.analysis.kind == AnalysisType::SteadyThermal;

    let (inside, outside) = start_density(&space, &design, vf, 0.0);
    let mut x: Vec<f64> = (0..ne)
        .map(|e| match &space.start {
            _ if space.keep[e] => 1.0,
            _ if space.void[e] => 0.0,
            Some(m) if !m[e] => outside,
            _ => inside,
        })
        .collect();
    even_out(&mut x, &shape.free);
    let elem_mass: Vec<f64> = (0..ne).map(|e| mesh.materials[mesh.elem_mat[e] as usize].density * (mesh.h * 1e-3).powi(3)).collect();
    let full: f64 = design.iter().map(|&e| elem_mass[e]).sum::<f64>().max(1e-30);
    let mut can_move = vec![false; ne];
    design.iter().for_each(|&e| can_move[e] = true);

    let n_checks = phys.items.iter().map(|i| i.check + 1).max().unwrap_or(0);
    // what turns the optimiser's smooth estimate into the value that will be judged, per check
    let mut fit = vec![1.0f64; n_checks];
    let mut calibrated = false;
    let iters = s.iterations.clamp(10, 300);
    let total = iters + if lightest { ROUNDS * ROUND } else { 0 };
    let (mut warm, mut history, mut first) = (Warm::default(), Vec::new(), None);
    let mut longest = 0.15;
    let mut mma = Mma::new(design.len(), longest);
    let mut beta = 1.0;
    let mut best: Option<(Vec<f64>, Finished, f64)> = None;
    let mut it = 0;
    // last accepted point, its worst limit, and how often the step from it was halved
    let mut back: Option<(Vec<f64>, f64, usize)> = None;
    'rounds: for round in 0..=if lightest { ROUNDS } else { 0 } {
        let mut worst_used = vec![0.0f64; n_checks];
        for k in 0..if round == 0 { iters } else { ROUND } {
            // sharpen in steps; each one gets a fresh start of the asymptotes
            let share = k as f64 / iters as f64;
            let want = if round > 0 || share >= 0.85 { 16.0 } else if share >= 0.7 { 8.0 } else if share >= 0.55 { 4.0 } else if share >= 0.4 { 2.0 } else { 1.0 };
            if want != beta {
                beta = want;
                longest = if beta > 4.0 { 0.08 } else { 0.12 };
                mma = Mma::new(design.len(), longest);
                back = None;
            }
            it += 1;
            let meant = shape.density(&x, beta, MEANT);
            // the pessimism comes in along with the sharpness: at once, it would cut the first soft links
            let eta = if round > 0 { THINNED } else { MEANT + (THINNED - MEANT) * ((share - 0.2) / 0.5).clamp(0.0, 1.0) };
            let thinned = min_size.then(|| shape.density(&x, beta, eta));
            let seen = thinned.as_ref().unwrap_or(&meant);
            let rho = &meant.rho;
            let ev = phys.eval(&seen.rho, &mut warm, prog)?;
            let take = |v: &[f64]| -> Vec<f64> { design.iter().map(|&e| v[e]).collect() };
            let volume = design.iter().map(|&e| rho[e]).sum::<f64>() / design.len() as f64;
            let mass = (0..ne).filter(|&e| !space.void[e]).map(|e| elem_mass[e] * rho[e]).sum::<f64>();
            let (df, mut g, mut dg, shown): (Vec<f64>, Vec<f64>, Vec<Vec<f64>>, f64) = if lightest {
                if !calibrated {
                    for c in 0..n_checks {
                        let of = |f: &dyn Fn(&limits::Use) -> f64| phys.items.iter().zip(&ev.uses).filter(|(i, _)| i.check == c).map(|(_, u)| f(u)).fold(0.0, f64::max);
                        // a limit nothing comes near yet (buckling of a pulled part) has no estimate to correct
                        let smooth = of(&|u| u.smooth);
                        let r = if smooth > 0.0 { of(&|u| u.plain) / smooth } else { 1.0 };
                        fit[c] = if it == 1 { r } else { 0.5 * (fit[c] + r) };
                    }
                }
                worst_used.iter_mut().for_each(|w| *w = 0.0);
                for (i, u) in phys.items.iter().zip(&ev.uses) {
                    worst_used[i.check] = worst_used[i.check].max(u.smooth);
                }
                let dm: Vec<f64> = elem_mass.iter().map(|m| 10.0 * m / full).collect();
                let (g, slope): (Vec<f64>, Vec<f64>) = phys.items.iter().zip(&ev.uses).map(|(i, u)| excess(fit[i.check] * u.smooth)).unzip();
                let dg = phys.items.iter().zip(&ev.uses).zip(&slope).map(|((i, u), s)| take(&shape.back(&u.grad, seen)).into_iter().map(|v| v * fit[i.check] * s).collect()).collect();
                (take(&shape.back(&dm, &meant)), g, dg, mass)
            } else {
                let e0 = *first.get_or_insert(ev.energy.abs().max(1e-300));
                let one = vec![1.0 / (design.len() as f64 * vf); ne];
                let df = take(&shape.back(&ev.denergy, seen)).into_iter().map(|v| 10.0 * v / e0).collect();
                (df, vec![volume / vf - 1.0], vec![take(&shape.back(&one, &meant))], ev.energy)
            };
            if let Some((v, d)) = space.rule.as_ref().and_then(|r| r.crowding(rho, &space.keep, &space.void)) {
                g.push(v);
                dg.push(take(&shape.back(&d, &meant)));
            }
            if std::env::var("TT").is_ok() { eprintln!("it {it} b {beta} vol {volume:.4} max {:.2} g {:.3?} fit {fit:.2?}", design.iter().map(|&e| rho[e]).fold(0.0, f64::max), g); }
            if lightest {
                // a step that makes the worst limit twice as bad goes half-way back
                let over = g.iter().fold(0.0f64, |m, v| m.max(*v));
                if let Some((from, was, halved)) = &mut back
                    && over > *was + 2f64.ln()
                    && *halved < 3
                {
                    x.iter_mut().zip(from.iter()).for_each(|(x, f)| *x = 0.5 * (*x + f));
                    *halved += 1;
                    mma.step = (0.6 * mma.step).max(0.1 * longest);
                    history.push((it, shown, volume));
                    prog.report(it as f64 / total as f64, &format!("topology iteration {it}: too large a step, going half-way back"))?;
                    continue;
                }
                mma.step = (1.15 * mma.step).min(longest);
                back = Some((x.clone(), over, 0));
            }
            history.push((it, shown, volume));
            let xd = take(&x);
            let new = mma.next(&xd, &vec![0.0; xd.len()], &vec![1.0; xd.len()], &df, &g, &dg);
            let change = new.iter().zip(&xd).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            let over = g.iter().fold(f64::NEG_INFINITY, |m, v| m.max(*v));
            prog.report(it as f64 / total as f64, &if lightest { format!("topology iteration {it}: {mass:.4} kg, limits used {:.0}%", if over > 0.0 { over.exp() } else { over + 1.0 } * 100.0) } else { format!("topology iteration {it}/{iters}: {shown:.4e}, change {change:.3}") })?;
            for (&e, v) in design.iter().zip(new) {
                x[e] = v;
            }
            even_out(&mut x, &shape.free);
            if beta >= 16.0 && round == 0 && change < 0.01 && over < 1e-3 {
                break;
            }
        }
        // The finished shape: elements above a cut, without loose bits. At one half it is the shape the
        // optimiser meant; with limits, the highest cut (the lightest shape) that passes is looked for,
        // so what is returned has been solved and judged as it is.
        let rho = shape.density(&x, beta, MEANT).rho;
        let t = shape.filtered(&x);
        let mut cut_as = |cut: f64, mend: Mend| -> Result<(bool, bool, Finished)> {
            let mut solid: Vec<bool> = (0..ne).map(|e| space.keep[e] || !space.void[e] && t[e] >= cut).collect();
            let mut had_thin = false;
            // making it possible may leave loose bits, and dropping those may take away what others rest on
            for turn in 0..20 {
                let before = solid.clone();
                if let Some(r) = &space.rule {
                    r.repair(&mut solid, &space.keep, &space.void);
                    if mend == Mend::Drop || turn == 0 {
                        had_thin |= r.mend_thin(&mut solid, &space.keep, &space.void, &space.groups, mend);
                    }
                }
                let held = space.held(mesh, &solid.iter().map(|s| *s as u8 as f64).collect::<Vec<_>>(), SOLID);
                (0..ne).for_each(|e| solid[e] &= held[e] || space.keep[e]);
                if space.rule.is_none() || solid == before {
                    break;
                }
            }
            let r: Vec<f64> = (0..ne)
                .map(|e| match (space.keep[e], space.void[e], solid[e]) {
                    (true, ..) => 1.0,
                    (_, true, _) => RHO_MIN,
                    (.., true) => rho[e].clamp(SOLID, 1.0),
                    _ if t[e] >= cut => RHO_MIN,
                    _ => rho[e].min(SOLID - 0.01),
                })
                .collect();
            let mut f = finish(model, mesh, &space, &r, cases, &s.limits, prog)?;
            if let Some(rule) = &space.rule {
                let (mut checks, notes) = rule.checks(&solid, &space.keep);
                let (n, all) = space.loads_held(mesh, &solid);
                checks.push(LimitCheck { name: "Loads that reach a support".into(), value: Some(n as f64), limit: all as f64, unit: String::new(), at_least: true, met: n == all });
                for c in checks {
                    let v = c.value.unwrap_or(0.0);
                    // how far off, on the scale of the other limits; what is met does not steer the optimiser
                    let used = match (c.met, c.at_least) {
                        (true, _) => 0.0,
                        (_, true) => (c.limit / v.max(1e-3 * c.limit)).max(1.001),
                        _ if c.limit > 0.0 => v / c.limit,
                        _ => 1.5,
                    };
                    if f.error.is_none() {
                        f.used.push(used);
                    }
                    f.checks.push(c);
                }
                f.notes.extend(notes);
            }
            let mass = mass_of(mesh, &r);
            let better = best.as_ref().is_none_or(|(_, b, m)| match (f.ok(), b.ok()) {
                (true, true) if lightest => mass < *m,
                (true, true) => give(&f) * mass.powf(1.5) < give(b) * m.powf(1.5),
                (false, false) => f.worst() < b.worst(),
                (ok, _) => ok,
            });
            let ok = f.ok();
            if better {
                best = Some((r, f.clone(), mass));
            }
            Ok((ok, had_thin, f))
        };
        // where members are too thin, dropping them and thickening them compete
        let mut cut_at = |cut: f64| -> Result<(bool, Finished)> {
            let (ok, thin, f) = cut_as(cut, Mend::Drop)?;
            if !thin {
                return Ok((ok, f));
            }
            let (ok2, _, f2) = cut_as(cut, Mend::Thicken)?;
            if !ok && !ok2 {
                cut_as(cut, Mend::Leave)?;
            }
            Ok(if ok || !ok2 { (ok, f) } else { (ok2, f2) })
        };
        prog.report(it as f64 / total as f64, "checking the finished shape")?;
        let (ok, meant) = cut_at(0.5)?;
        if !lightest {
            // The rules can leave a joint that only touches at a corner. Nothing else would tell, so
            // shapes at cuts close by compete: the one that gives least for its mass is taken.
            if space.rule.is_some() {
                for cut in [0.45, 0.55, 0.4, 0.6, 0.35, 0.65] {
                    cut_at(cut)?;
                }
            }
            break 'rounds;
        }
        let (mut pass, mut fail) = if ok { (0.5, 0.98) } else { (0.02, 0.5) };
        let mut found = ok;
        if !ok {
            // more material than meant: does any of it help?
            found = cut_at(pass)?.0;
        }
        if found {
            for _ in 0..CUTS {
                let c = 0.5 * (pass + fail);
                if cut_at(c)?.0 { pass = c } else { fail = c }
            }
        }
        if round == ROUNDS || meant.ok() && meant.worst() > 0.97 {
            break 'rounds;
        }
        calibrated = true;
        back = None;
        for c in 0..n_checks {
            // half-way on a log scale: the two do not depend on each other smoothly
            fit[c] *= match meant.used.get(c) {
                Some(u) if u.is_finite() && worst_used[c] > 0.0 => (u / (worst_used[c] * fit[c])).clamp(0.25, 4.0).sqrt(),
                // not solvable (fallen apart): ask for more material
                _ => 1.2,
            };
        }
    }
    let Some((rho, f, _)) = best else { bail!("the optimiser returned no shape") };
    let mut r = summarize(model, mesh, &space, rho, history, Some(f));
    if space.rule.is_some() && !lightest {
        let got = design.iter().filter(|&&e| r.density[e] >= SOLID).count() as f64 / design.len() as f64;
        if got > 1.15 * vf + 0.02 {
            r.warnings.push(format!("The manufacturing rules needed {:.0}% of the material that may be removed instead of the {:.0}% asked for. Smaller elements, more iterations or a thinner smallest member bring it down.", got * 100.0, vf * 100.0));
        }
    }
    r.history_label = if lightest { "Mass [kg]" } else if heat_only { "Power × temperature rise [W·K]" } else { "Compliance [J]" }.into();
    if !lightest {
        let (a, b) = (r.history.first().map_or(0.0, |h| h.1), r.history.last().map_or(0.0, |h| h.1));
        let (what, unit) = if heat_only { ("Power × temperature rise", "W·K") } else { ("Compliance", "J") };
        r.results.quantity(&format!("{what}, first iteration"), a, unit);
        r.results.quantity(&format!("{what}, final"), b, unit);
    }
    if model.loads.iter().any(|l| matches!(l.load, crate::model::Load::Convection { .. }) && l.load.applies_to(model.analysis.kind)) {
        r.warnings.push("Only the original surfaces are cooled: new surfaces inside the shape are taken as uncooled, so the real part runs cooler.".into());
    }
    Ok(r)
}

/// Elements the optimiser may change.
fn designable(space: &Space) -> Result<Vec<usize>> {
    let v: Vec<usize> = (0..space.keep.len()).filter(|&e| !space.keep[e] && !space.void[e]).collect();
    if v.is_empty() {
        bail!("every element is under a load or support, makes heat, or is in a keep or keep-out region; nothing left to optimize");
    }
    Ok(v)
}

/// Per element, the elements within the filter radius and their weights.
pub(crate) fn neighbours(mesh: &Mesh, radius_mm: Option<f64>) -> Vec<Vec<(u32, f64)>> {
    let r = radius_mm.unwrap_or(1.6 * mesh.h).max(mesh.h * 1.01);
    let reach = (r / mesh.h).floor() as i64;
    let ne = mesh.elems.len();
    let [nx, ny, _nz] = mesh.dims;
    let cid = |c: [i64; 3]| -> usize { (c[0] as usize) + nx * ((c[1] as usize) + ny * (c[2] as usize)) };
    let mut elem_of = vec![u32::MAX; mesh.dims.iter().product()];
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        elem_of[cid([c[0] as i64, c[1] as i64, c[2] as i64])] = e as u32;
    }
    (0..ne)
        .into_par_iter()
        .map(|e| {
            let c = mesh.elem_cell[e];
            let mut v = Vec::new();
            for dz in -reach..=reach {
                for dy in -reach..=reach {
                    for dx in -reach..=reach {
                        let q = [c[0] as i64 + dx, c[1] as i64 + dy, c[2] as i64 + dz];
                        if (0..3).any(|k| q[k] < 0 || q[k] >= mesh.dims[k] as i64) {
                            continue;
                        }
                        let o = elem_of[cid(q)];
                        if o == u32::MAX {
                            continue;
                        }
                        let w = r - mesh.h * ((dx * dx + dy * dy + dz * dz) as f64).sqrt();
                        if w > 0.0 {
                            v.push((o, w));
                        }
                    }
                }
            }
            v
        })
        .collect()
}

/// Starting densities inside and outside the starting shape, averaging the volume fraction.
fn start_density(space: &Space, design: &[usize], vf: f64, rho_min: f64) -> (f64, f64) {
    let Some(m) = &space.start else { return (vf, vf) };
    let share = design.iter().filter(|&&e| m[e]).count() as f64 / design.len() as f64;
    if share <= 0.0 || share >= 1.0 {
        return (vf, vf);
    }
    // thin material outside, so that the optimiser can still grow there
    let outside = (0.25 * vf).max(rho_min);
    let inside = (vf - outside * (1.0 - share)) / share;
    if inside <= 1.0 { (inside, outside) } else { (1.0, (vf - share) / (1.0 - share)) }
}

/// Give every element of a symmetry group the group's mean.
pub(crate) fn even_out(v: &mut [f64], groups: &[Vec<u32>]) {
    for g in groups {
        let mean = g.iter().map(|&e| v[e as usize]).sum::<f64>() / g.len() as f64;
        for &e in g {
            v[e as usize] = mean;
        }
    }
}

/// A finished shape and its files.
pub struct Made {
    pub tr: TopoResult,
    pub triangles: usize,
    pub step_path: Option<String>,
    pub mass_kg: f64,
    /// Picture of a cut through the lattice.
    pub section_path: Option<String>,
}

/// Bodies without a build direction of their own are printed the way the process says.
fn printed(model: &Model, s: &TopoSettings) -> Model {
    let mut m = model.clone();
    if let Some(crate::manufacture::Process::Fdm { direction: d, .. }) = &s.rules.making.process {
        let mut up = [0.0; 3];
        up[d.axis] = if d.positive { 1.0 } else { -1.0 };
        for b in m.bodies.iter_mut().filter(|b| b.op == crate::geometry::Op::Add) {
            b.build_direction.get_or_insert(up);
        }
    }
    m
}

/// Optimise, then write the shape as an STL and, if asked for, as a STEP solid.
pub fn make(model: &Model, mesh: &Mesh, s: &TopoSettings, stl: &str, step: Option<&str>, prog: fem::Prog) -> Result<Made> {
    if let Some(spec) = &s.lattice {
        if step.is_some() {
            bail!("a lattice has too many surfaces for a STEP file: leave out step");
        }
        // lattice walls run at every angle to the layers, so the weakest strength counts in all of them
        let mut m = model.clone();
        m.bodies.iter_mut().for_each(|b| b.build_direction = None);
        return crate::lattice::make(&m, mesh, s, spec, stl, prog);
    }
    let model = &printed(model, s);
    let mut tr = run(model, mesh, s, prog)?;
    let triangles = write_stl(mesh, &tr.density, SOLID, stl)?;
    let step_path = if let Some(p) = step {
        // never leave an older shape's file behind under this name
        match std::fs::remove_file(p) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => bail!("cannot replace {p}: {e}"),
            _ => {}
        }
        crate::outcome::add_step(model, mesh, s, &mut tr, p, prog)?.then(|| p.to_string())
    } else {
        None
    };
    let mass_kg = tr.results.quantities.iter().find(|q| q.name == "Mass of the kept shape").map_or(0.0, |q| q.value);
    tr.results.info.mass_kg = mass_kg;
    Ok(Made { tr, triangles, step_path, mass_kg, section_path: None })
}

/// Refuse outputs that would replace a file a body was imported from.
pub fn spare_sources(model: &Model, outputs: &[std::path::PathBuf]) -> Result<()> {
    for b in &model.bodies {
        let (crate::geometry::Shape::Stl { path: from, .. } | crate::geometry::Shape::Step { path: from, .. }) = &b.shape else { continue };
        let Ok(from) = std::fs::canonicalize(from) else { continue };
        if outputs.iter().any(|p| std::fs::canonicalize(p).is_ok_and(|p| p == from)) {
            bail!("the export would overwrite {}, which body '{}' was imported from. Choose another export_path", from.display(), b.name);
        }
    }
    Ok(())
}

/// The density field on the nodes, to look at a stored shape.
pub fn density_field(mesh: &Mesh, rho: &[f64]) -> Vec<f64> {
    let mut acc = vec![0.0; mesh.nodes.len()];
    let mut cnt = vec![0u32; mesh.nodes.len()];
    for (e, en) in mesh.elems.iter().enumerate() {
        for &n in en {
            acc[n as usize] += rho[e];
            cnt[n as usize] += 1;
        }
    }
    acc.iter().zip(&cnt).map(|(a, &c)| a / c.max(1) as f64).collect()
}

/// Write the kept voxels (ρ ≥ threshold) as a closed binary STL (mm).
pub fn write_stl(mesh: &Mesh, density: &[f64], threshold: f64, path: &str) -> Result<usize> {
    let [nx, ny, nz] = mesh.dims;
    let cid = |i: usize, j: usize, k: usize| i + nx * (j + ny * k);
    let mut keep = vec![false; nx * ny * nz];
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        if density[e] >= threshold {
            keep[cid(c[0] as usize, c[1] as usize, c[2] as usize)] = true;
        }
    }
    let mut tris: Vec<[[f32; 3]; 4]> = Vec::new(); // normal + 3 vertices
    let h = mesh.h;
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        if density[e] < threshold {
            continue;
        }
        let (i, j, k) = (c[0] as usize, c[1] as usize, c[2] as usize);
        for dir in 0..6usize {
            let a = dir / 2;
            let plus = dir % 2 == 1;
            let mut q = [i as i64, j as i64, k as i64];
            q[a] += if plus { 1 } else { -1 };
            let inside = q[a] >= 0 && (q[a] as usize) < mesh.dims[a];
            if inside && keep[cid(q[0] as usize, q[1] as usize, q[2] as usize)] {
                continue;
            }
            let (b, cax) = ((a + 1) % 3, (a + 2) % 3);
            let corner = |ob: usize, oc: usize| -> [f32; 3] {
                let mut d = [0usize; 3];
                d[a] = plus as usize;
                d[b] = ob;
                d[cax] = oc;
                let _ = CORNER;
                [(mesh.origin[0] + (i + d[0]) as f64 * h) as f32, (mesh.origin[1] + (j + d[1]) as f64 * h) as f32, (mesh.origin[2] + (k + d[2]) as f64 * h) as f32]
            };
            let mut quad = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)];
            if !plus {
                quad.swap(1, 3);
            }
            let mut n = [0f32; 3];
            n[a] = if plus { 1.0 } else { -1.0 };
            tris.push([n, quad[0], quad[1], quad[2]]);
            tris.push([n, quad[0], quad[2], quad[3]]);
        }
    }
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut header = [0u8; 80];
    let tag = b"SimCraft topology optimization";
    header[..tag.len()].copy_from_slice(tag);
    f.write_all(&header)?;
    f.write_all(&(tris.len() as u32).to_le_bytes())?;
    for t in &tris {
        for v in t {
            for c in v {
                f.write_all(&c.to_le_bytes())?;
            }
        }
        f.write_all(&[0, 0])?;
    }
    Ok(tris.len())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missed_limit_grows_on_a_log_scale_without_a_jump() {
        assert_eq!(excess(0.25), (-0.75, 1.0));
        let (v, s) = excess(1.0 + 1e-9);
        assert!(v.abs() < 1e-8 && (s - 1.0).abs() < 1e-8);
        assert!((excess(1000.0).0 - 1000f64.ln()).abs() < 1e-12 && excess(1000.0).1 == 1e-3);
    }
}
