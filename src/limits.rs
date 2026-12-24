//! Load cases, limits and heat for topology optimisation.
//!
//! `Physics` evaluates a design of element densities: its mass, its stiffness or heat path, and how
//! close every limit is, each with exact (adjoint) gradients. `check` solves the finished shape on a
//! mesh of its own with the ordinary solvers: those numbers, not the optimiser's, decide whether a
//! limit is met.

use crate::fem::{self, Prog, StructuralCouplings};
use crate::geometry::{V3, dot, norm, scale};
use crate::mesh::Mesh;
use crate::model::{AnalysisType, Load, Model};
use crate::results::Results;
use crate::sparse::{NodeSparse, Solver, cholesky, dense_inverse, sym_eigen};
use anyhow::{Result, anyhow, bail};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// Weight of a load case, and a uniform part temperature that acts with it.
#[derive(Clone, Debug, Default)]
pub struct CaseSpec {
    pub name: String,
    pub weight: Option<f64>,
    pub temperature_c: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct DisplacementLimit {
    pub faces: Vec<String>,
    /// Movement along this direction, either way (None: total movement).
    pub direction: Option<V3>,
    pub max_mm: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Limits {
    pub stress_mpa: Option<f64>,
    /// Yield strength over stress, per material.
    pub safety_factor: Option<f64>,
    /// Stress within `stress_away_mm` of these faces is not judged.
    pub stress_away_from: Vec<String>,
    pub stress_away_mm: Option<f64>,
    pub displacement: Vec<DisplacementLimit>,
    pub frequency_hz: Option<f64>,
    /// All loads of a case times this must not make the part buckle.
    pub buckling_factor: Option<f64>,
    pub temperature_c: Option<f64>,
}

impl Limits {
    pub fn any(&self) -> bool {
        self.stress() || self.frequency_hz.is_some() || self.buckling_factor.is_some() || self.temperature_c.is_some() || !self.displacement.is_empty()
    }
    fn stress(&self) -> bool {
        self.stress_mpa.is_some() || self.safety_factor.is_some()
    }
    fn validate(&self, kind: AnalysisType) -> Result<()> {
        let pos = |v: Option<f64>, what: &str| match v {
            Some(x) if !(x.is_finite() && x > 0.0) => Err(anyhow!("{what} must be more than 0")),
            _ => Ok(()),
        };
        pos(self.stress_mpa, "stress_mpa")?;
        pos(self.safety_factor, "safety_factor")?;
        pos(self.stress_away_mm, "stress_away_mm")?;
        pos(self.frequency_hz, "frequency_hz")?;
        pos(self.buckling_factor, "buckling_factor")?;
        if self.buckling_factor.is_some_and(|f| f >= NEVER) {
            bail!("buckling_factor must be below {NEVER}, the largest value results report");
        }
        if self.stress_mpa.is_some() && self.safety_factor.is_some() {
            bail!("give either stress_mpa or safety_factor, not both");
        }
        if self.safety_factor.is_some_and(|s| s >= 15.0) {
            bail!("safety_factor must be below 15, the largest value results report");
        }
        if !self.stress_away_from.is_empty() && !self.stress() {
            bail!("stress_away_from needs stress_mpa or safety_factor");
        }
        if self.stress_away_mm.is_some() && self.stress_away_from.is_empty() {
            bail!("stress_away_mm needs stress_away_from");
        }
        if self.temperature_c.is_some_and(|t| !t.is_finite()) {
            bail!("temperature_c must be a number");
        }
        for d in &self.displacement {
            pos(Some(d.max_mm), "a displacement limit's max_mm")?;
            if d.faces.is_empty() {
                bail!("a displacement limit needs faces");
            }
            if d.direction.is_some_and(|v| !(norm(v).is_finite() && norm(v) > 0.0)) {
                bail!("a displacement limit's direction must not be zero");
            }
        }
        let heat = matches!(kind, AnalysisType::SteadyThermal | AnalysisType::ThermalStress);
        if self.temperature_c.is_some() && !heat {
            bail!("a temperature limit needs a Steady Thermal or Thermal Stress analysis");
        }
        if kind == AnalysisType::SteadyThermal && (self.stress() || self.frequency_hz.is_some() || self.buckling_factor.is_some() || !self.displacement.is_empty()) {
            bail!("a Steady Thermal analysis only has a temperature limit: use Thermal Stress to limit stress, movement, vibration or buckling as well");
        }
        Ok(())
    }
}

/// How the finished shape did against one limit.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct LimitCheck {
    pub name: String,
    /// None: the finished shape could not be solved.
    pub value: Option<f64>,
    pub limit: f64,
    pub unit: String,
    /// The value must be at least the limit (else at most).
    pub at_least: bool,
    pub met: bool,
}

/// The loads that act together.
pub struct Case {
    pub name: String,
    pub weight: f64,
    pub temperature_c: Option<f64>,
    /// The model with only this case's loads.
    pub model: Model,
}

impl Case {
    fn of(&self, what: &str) -> String {
        if self.name.is_empty() { what.into() } else { format!("{what} ({})", self.name) }
    }
}

/// Load cases of a model: loads named with the same case act together, loads without a case act in all.
pub fn cases(model: &Model, specs: &[CaseSpec]) -> Result<Vec<Case>> {
    let same = |a: &str, b: &str| a.eq_ignore_ascii_case(b);
    let mut names: Vec<String> = vec![];
    for l in &model.loads {
        if let Some(c) = &l.case
            && l.load.applies_to(model.analysis.kind)
            && !names.iter().any(|n| same(n, c))
        {
            names.push(c.clone());
        }
    }
    for (i, s) in specs.iter().enumerate() {
        if specs[..i].iter().any(|o| same(&o.name, &s.name)) {
            bail!("load case '{}' is given twice", s.name);
        }
        if s.weight.is_some_and(|w| !(w.is_finite() && w > 0.0)) {
            bail!("the weight of load case '{}' must be more than 0", s.name);
        }
        if s.temperature_c.is_some_and(|t| !t.is_finite()) {
            bail!("temperature_c of load case '{}' must be a number", s.name);
        }
        if s.temperature_c.is_some() && model.analysis.kind != AnalysisType::StaticStructural {
            bail!("temperature_c of load case '{}' needs a Static Structural analysis; the others compute the temperature or have none", s.name);
        }
        if !names.iter().any(|n| same(n, &s.name)) {
            if s.temperature_c.is_none() {
                bail!("no load belongs to load case '{}' (cases: {}): set the load's case, or give the case a temperature_c", s.name, if names.is_empty() { "none".into() } else { names.join(", ") });
            }
            names.push(s.name.clone());
        }
    }
    if names.is_empty() {
        names.push(String::new());
    }
    Ok(names
        .into_iter()
        .map(|name| {
            let s = specs.iter().find(|s| same(&s.name, &name));
            let mut m = model.clone();
            m.loads.retain(|l| l.case.as_ref().is_none_or(|c| same(c, &name)));
            Case { weight: s.and_then(|s| s.weight).unwrap_or(1.0), temperature_c: s.and_then(|s| s.temperature_c), model: m, name }
        })
        .collect())
}

// ---------- material laws ----------

const E_MIN: f64 = 1e-9;
const K_MIN: f64 = 1e-6;
/// Exponent of the p-norm that stands in for a maximum.
const P: f64 = 8.0;
/// Lowest modes held above the frequency limit (modes may swap or come in pairs).
const MODES: usize = 3;
/// Load multiplier reported for a part that does not buckle at all.
const NEVER: f64 = 1000.0;

fn stiff(r: f64) -> (f64, f64) {
    (E_MIN + r.powi(3) * (1.0 - E_MIN), 3.0 * r * r * (1.0 - E_MIN))
}
/// How much of its stress thin material counts with in buckling: none below a tenth, where soft material
/// would buckle by itself, all from 0.4 on.
fn slender(r: f64) -> (f64, f64) {
    let t = ((r - 0.1) / 0.3).clamp(0.0, 1.0);
    let (s, ds) = (t * t * (3.0 - 2.0 * t), 6.0 * t * (1.0 - t) / 0.3);
    (r.powi(3) * s, 3.0 * r * r * s + r.powi(3) * ds)
}
fn conduct(r: f64) -> (f64, f64) {
    (K_MIN + r.powi(3) * (1.0 - K_MIN), 3.0 * r * r * (1.0 - K_MIN))
}
/// Mass that vibrates or weighs: nearly none below ρ = 0.1, where soft material would shake or sag by
/// itself (Du & Olhoff 2007).
pub(crate) fn heavy(r: f64) -> (f64, f64) {
    if r > 0.1 { (r, 1.0) } else { (6e5 * r.powi(6) - 5e6 * r.powi(7), 36e5 * r.powi(5) - 35e6 * r.powi(6)) }
}

/// How an element's properties follow its density.
#[derive(Clone, Debug, Default)]
pub enum Law {
    /// Solid or empty; in between is made unattractive.
    #[default]
    Penal,
    /// A gyroid of that density. Per element the share that is solid skin (1: all of it; below 0: empty).
    Lattice(Vec<f64>),
}

impl Law {
    /// Value and slope of a property from the lattice's own curve.
    fn mix(share: f64, empty: f64, own: (f64, f64)) -> (f64, f64) {
        if share < 0.0 { (empty, 0.0) } else { (share + (1.0 - share) * own.0, (1.0 - share) * own.1) }
    }
    pub fn stiff(&self, e: usize, r: f64) -> (f64, f64) {
        match self {
            Law::Penal => stiff(r),
            Law::Lattice(s) => Self::mix(s[e], E_MIN, crate::lattice::stiffness(r)),
        }
    }
    /// Share of the solid's stress that acts in buckling.
    fn slender(&self, e: usize, r: f64) -> (f64, f64) {
        match self {
            Law::Penal => slender(r),
            Law::Lattice(s) => Self::mix(s[e], 0.0, crate::lattice::stiffness(r)),
        }
    }
    pub fn conduct(&self, e: usize, r: f64) -> (f64, f64) {
        match self {
            Law::Penal => conduct(r),
            Law::Lattice(s) => Self::mix(s[e], K_MIN, crate::lattice::conduction(r)),
        }
    }
    pub fn heavy(&self, e: usize, r: f64) -> (f64, f64) {
        match self {
            Law::Penal => heavy(r),
            Law::Lattice(s) => Self::mix(s[e], 0.0, (r, 1.0)),
        }
    }
    /// Share of the surface film: a lattice stays behind its skin.
    fn film(&self, e: usize, r: f64) -> (f64, f64) {
        match self {
            Law::Penal => (r, 1.0),
            Law::Lattice(s) => (if s[e] < 0.0 { K_MIN } else { 1.0 }, 0.0),
        }
    }
    /// Judged stress² = a²·vm² + c²·(E·trε)² of the stress in solid material: (a², slope, c², slope).
    pub fn peak(&self, e: usize, r: f64) -> (f64, f64, f64, f64) {
        match self {
            // eased by √ρ so that thin material may vanish
            Law::Penal => (r, 1.0, 0.0, 0.0),
            Law::Lattice(s) if s[e] < 0.0 => (0.0, 0.0, 0.0, 0.0),
            Law::Lattice(s) if s[e] >= 1.0 => (1.0, 0.0, 0.0, 0.0),
            Law::Lattice(_) => crate::lattice::peak(r),
        }
    }
}

// ---------- the optimiser's model ----------

struct HeatCase {
    /// Only this case's thermal loads, without convection (its film scales with the density).
    model: Model,
    /// element, node, film conductance [W/K], ambient
    film: Vec<(u32, u32, f64, f64)>,
    /// Power into each node [W].
    q: Vec<f64>,
    /// Nodes a temperature limit looks at: the hottest point is always where heat enters or is held.
    watch: Vec<u32>,
    /// Coldest surroundings [°C].
    base: f64,
}

/// What one limit looks at. Several may share a check of the finished shape (`Item::check`).
#[derive(Clone, Copy, Debug, PartialEq)]
enum What {
    Stress { case: usize },
    Move { case: usize, limit: usize },
    Mode(usize),
    Buckle { case: usize, mode: usize },
    Heat { case: usize },
}

pub struct Item {
    what: What,
    /// Index into the list of checks.
    pub check: usize,
}

/// How far a limit is used up (1 = at the limit) and what changes it.
pub struct Use {
    /// Smooth value the optimiser steers by.
    pub smooth: f64,
    /// Plain value of the same design.
    pub plain: f64,
    pub grad: Vec<f64>,
}

pub struct Eval {
    /// Weighted strain energy [J] (or, for heat, Σ power × temperature rise [W·K]) and its gradient.
    pub energy: f64,
    pub denergy: Vec<f64>,
    pub uses: Vec<Use>,
}

/// Warm starts from one design to the next.
#[derive(Default)]
pub struct Warm {
    u: Vec<Vec<f64>>,
    modes: Vec<Vec<f64>>,
    buckled: Vec<Vec<Vec<f64>>>,
}

pub struct Physics<'a> {
    mesh: &'a Mesh,
    pub law: Law,
    pub cases: &'a [Case],
    limits: &'a Limits,
    pub items: Vec<Item>,
    structural: bool,
    /// Whether `Eval::energy` is needed.
    pub want_energy: bool,
    h: f64,
    tref: f64,
    units: Vec<fem::ElemUnit>,
    /// Thermal strain load of the unit cube per material.
    ft: Vec<Vec<f64>>,
    /// Strain at the centre of the unit cube per nodal displacement.
    b0: Vec<[f64; 6]>,
    d: Vec<[[f64; 6]; 6]>,
    couplings: Option<StructuralCouplings>,
    fixed: Vec<Option<f64>>,
    /// Per case: forces that do not change with the design, gravity, conduction.
    forces: Vec<Vec<f64>>,
    gravity: Vec<V3>,
    heat: Vec<HeatCase>,
    /// Stress limit per element [Pa] (infinite: not judged).
    allow: Vec<f64>,
    /// Printed elements with their own strength along and between layers.
    layers: Vec<Option<crate::strength::Layers>>,
    /// Displacement limits: nodes looked at.
    watch: Vec<Vec<u32>>,
}

fn p_norm(v: &[f64]) -> (f64, Vec<f64>) {
    let mx = v.iter().fold(0.0f64, |m, x| m.max(*x));
    if mx <= 0.0 {
        return (0.0, vec![0.0; v.len()]);
    }
    let s: f64 = v.iter().map(|x| (x.max(0.0) / mx).powf(P)).sum();
    let pn = mx * s.powf(1.0 / P);
    (pn, v.iter().map(|x| (x.max(0.0) / pn).powf(P - 1.0)).collect())
}

fn von_mises(s: &[f64; 6]) -> f64 {
    (0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2)) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

/// Nodes within `d` mm of the faces.
pub(crate) fn near_faces(mesh: &Mesh, faces: &[String], d: f64) -> Result<Vec<bool>> {
    if faces.is_empty() {
        return Ok(vec![false; mesh.nodes.len()]);
    }
    let h = mesh.h;
    // faces sorted into cells of size d, so that only neighbours are compared
    let size = d.max(h);
    let cell = |p: &V3| p.map(|v| (v / size).floor() as i64);
    let mut cells: std::collections::HashMap<[i64; 3], Vec<(V3, usize)>> = Default::default();
    for f in mesh.resolve_faces(faces)? {
        let f = &mesh.faces[f as usize];
        cells.entry(cell(&f.center)).or_default().push((f.center, f.dir as usize / 2));
    }
    let reach = ((d + h) / size).ceil() as i64;
    Ok(mesh
        .nodes
        .par_iter()
        .map(|p| {
            let c = cell(p);
            (-reach..=reach).any(|i| {
                (-reach..=reach).any(|j| {
                    (-reach..=reach).any(|k| {
                        cells.get(&[c[0] + i, c[1] + j, c[2] + k]).is_some_and(|v| {
                            v.iter().any(|(q, a)| {
                                let s: f64 = (0..3).map(|k| ((p[k] - q[k]).abs() - if k == *a { 0.0 } else { h / 2.0 }).max(0.0).powi(2)).sum();
                                s.sqrt() <= d * (1.0 + 1e-9)
                            })
                        })
                    })
                })
            })
        })
        .collect())
}

/// Refuse what the optimiser has no gradients for, instead of leaving it out silently.
pub fn supported(model: &Model, mesh: &Mesh) -> Result<()> {
    if !mesh.contacts.is_empty() || !mesh.pretensions.is_empty() {
        bail!("topology optimization with load cases, limits or heat cannot handle contacts or bolt pretension: bond the bodies");
    }
    if model.analysis.kind == AnalysisType::StaticStructural {
        return Ok(());
    }
    if mesh.materials.iter().any(|m| !m.conductivity_table.is_empty()) {
        bail!("topology optimization needs a conductivity that does not change with temperature");
    }
    if let Some(l) = model.loads.iter().find(|l| matches!(l.load, Load::Radiation { .. } | Load::CompactPackage { .. } | Load::PcbJouleHeat { .. })) {
        bail!("topology optimization cannot handle {} #{}: replace it with heat generation, heat flux or convection", l.load.label(), l.id);
    }
    Ok(())
}

impl<'a> Physics<'a> {
    /// `void`: elements that stay empty.
    pub fn new(model: &Model, mesh: &'a Mesh, cases: &'a [Case], limits: &'a Limits, void: &[bool]) -> Result<Physics<'a>> {
        let kind = model.analysis.kind;
        limits.validate(kind)?;
        supported(model, mesh)?;
        let structural = kind != AnalysisType::SteadyThermal;
        let (ne, nn, h) = (mesh.elems.len(), mesh.nodes.len(), mesh.h * 1e-3);
        let (mut couplings, mut fixed) = (None, vec![]);
        let (mut forces, mut gravity) = (vec![], vec![]);
        if structural {
            let (c, mut f, supports, _) = StructuralCouplings::build(model, mesh)?;
            if supports.is_empty() {
                bail!("add a support before optimizing");
            }
            mesh.release_hanging(&mut f, 3);
            // the weight of the part itself changes with the design: left out here, added per element
            let mut weightless = mesh.clone();
            for m in &mut weightless.materials {
                m.density = 0.0;
            }
            for case in cases {
                let mut v = fem::external_forces(&case.model, &weightless, None)?;
                v.resize(c.total_nodes * 3, 0.0);
                forces.push(v);
                let mut g = [0.0; 3];
                for l in &case.model.loads {
                    if let Load::Gravity { acceleration } = &l.load {
                        g = crate::geometry::add(g, *acceleration);
                    }
                }
                gravity.push(g);
            }
            (couplings, fixed) = (Some(c), f);
        }
        let mut heat = vec![];
        if kind != AnalysisType::StaticStructural {
            for case in cases {
                heat.push(HeatCase::new(case, mesh)?);
            }
        }
        if let Some(t) = limits.temperature_c
            && let Some(c) = heat.iter().find(|c| t <= c.base)
        {
            bail!("the temperature limit of {t} °C is not above the surroundings ({} °C)", c.base);
        }
        let mut allow = vec![f64::INFINITY; ne];
        // a stress limit in MPa is a von Mises stress, whatever the direction
        let layers: Vec<_> = (0..ne).map(|e| limits.stress_mpa.is_none().then(|| crate::strength::layers_of(model, mesh, e)).flatten()).collect();
        if limits.stress() {
            let near = near_faces(mesh, &limits.stress_away_from, limits.stress_away_mm.unwrap_or(2.0 * mesh.h))?;
            for e in (0..ne).filter(|&e| !void[e] && !mesh.elems[e].iter().all(|&n| near[n as usize])) {
                let y = layers[e].map_or(mesh.materials[mesh.elem_mat[e] as usize].yield_strength_mpa, |l| l.along);
                allow[e] = 1e6 * limits.stress_mpa.unwrap_or_else(|| y / limits.safety_factor.unwrap_or(1.0));
            }
            if allow.iter().all(|a| a.is_infinite()) {
                bail!("stress_away_from leaves no part of the design to judge: reduce stress_away_mm");
            }
            if allow.iter().any(|a| *a <= 0.0) {
                bail!("a safety factor needs a material with a yield strength");
            }
        }
        let watch = limits.displacement.iter().map(|d| Ok(fem::face_nodes(mesh, &mesh.resolve_faces(&d.faces)?))).collect::<Result<Vec<_>>>()?;
        let mut items = vec![];
        let mut check = 0;
        let mut push = |what: Vec<What>| {
            items.extend(what.into_iter().map(|what| Item { what, check }));
            check += 1;
        };
        // the same order as `check`
        for case in 0..cases.len() {
            if limits.stress() {
                push(vec![What::Stress { case }]);
            }
            for limit in 0..limits.displacement.len() {
                push(vec![What::Move { case, limit }]);
            }
            if limits.buckling_factor.is_some() {
                push((0..MODES).map(|mode| What::Buckle { case, mode }).collect());
            }
            if limits.temperature_c.is_some() {
                push(vec![What::Heat { case }]);
            }
        }
        if limits.frequency_hz.is_some() {
            push((0..MODES).map(What::Mode).collect());
        }
        let p = Physics {
            mesh,
            law: Law::Penal,
            cases,
            limits,
            items,
            structural,
            want_energy: true,
            h,
            tref: model.analysis.reference_temperature,
            units: mesh.materials.iter().map(|m| fem::hex_elastic_unit(m.poisson_ratio)).collect(),
            ft: mesh.materials.iter().map(|m| fem::thermal_load_unit(m.poisson_ratio)).collect(),
            b0: fem::bmat(&fem::center_grads()),
            d: mesh.materials.iter().map(|m| fem::dmat(m.poisson_ratio)).collect(),
            couplings,
            fixed,
            forces,
            gravity,
            heat,
            allow,
            layers,
            watch,
        };
        if structural && limits.frequency_hz.is_none() {
            for (c, case) in cases.iter().enumerate() {
                let hot = case.temperature_c.is_some_and(|t| t != p.tref) || kind == AnalysisType::ThermalStress;
                if !hot && p.gravity[c] == [0.0; 3] && p.forces[c].iter().all(|v| *v == 0.0) && p.fixed.iter().flatten().all(|v| *v == 0.0) {
                    bail!("{}add a load (force, pressure, gravity or heat) before optimizing", if case.name.is_empty() { String::new() } else { format!("load case '{}' has nothing acting on the part: ", case.name) });
                }
            }
        }
        if !structural && p.heat.iter().any(|c| c.q.iter().all(|v| *v == 0.0)) {
            bail!("add a heat source (heat generation in a keep body, or a heat flux) before optimizing: with only fixed temperatures there is no heat path to improve");
        }
        debug_assert_eq!(nn, mesh.nodes.len());
        Ok(p)
    }

    fn gather(&self, e: usize, u: &[f64]) -> [f64; 24] {
        let en = &self.mesh.elems[e];
        std::array::from_fn(|i| u[en[i / 3] as usize * 3 + i % 3])
    }
    fn young(&self, e: usize) -> f64 {
        self.mesh.materials[self.mesh.elem_mat[e] as usize].youngs_modulus_gpa * 1e9
    }
    fn weight_of(&self, e: usize) -> f64 {
        self.mesh.materials[self.mesh.elem_mat[e] as usize].density * self.h.powi(3)
    }
    /// aᵀ k b with the unit stiffness of the element's material.
    fn energy(&self, e: usize, a: &[f64; 24], b: &[f64; 24]) -> f64 {
        let k = &self.units[self.mesh.elem_mat[e] as usize].k;
        (0..24).map(|i| a[i] * (0..24).map(|j| k[i * 24 + j] * b[j]).sum::<f64>()).sum()
    }
    /// E α h² of the thermal-strain load per degree at full density.
    fn swell(&self, e: usize) -> f64 {
        self.young(e) * self.mesh.materials[self.mesh.elem_mat[e] as usize].thermal_expansion * self.h * self.h
    }
    fn warmth(&self, e: usize, t: &[f64]) -> f64 {
        self.mesh.elems[e].iter().map(|&n| t[n as usize]).sum::<f64>() / 8.0 - self.tref
    }

    /// Evaluate a design. `rho`: density per element, 0 < ρ ≤ 1.
    pub fn eval(&self, rho: &[f64], warm: &mut Warm, prog: Prog) -> Result<Eval> {
        let (ne, nn) = (rho.len(), self.mesh.nodes.len());
        let mut out = Eval { energy: 0.0, denergy: vec![0.0; ne], uses: self.items.iter().map(|_| Use { smooth: 0.0, plain: 0.0, grad: vec![] }).collect() };
        // conduction, one system per case (films differ)
        let heat = self.heat.iter().map(|c| c.solve(self.mesh, &self.law, rho, prog)).collect::<Result<Vec<_>>>()?;
        for (i, it) in self.items.iter().enumerate() {
            let What::Heat { case } = it.what else { continue };
            let (c, s) = (&self.heat[case], &heat[case]);
            let span = self.limits.temperature_c.unwrap_or(0.0) - c.base;
            let v: Vec<f64> = c.watch.iter().map(|&n| (s.t[n as usize] - c.base) / span).collect();
            let (pn, d) = p_norm(&v);
            let mut dt = vec![0.0; nn];
            for (&n, d) in c.watch.iter().zip(&d) {
                dt[n as usize] = d / span;
            }
            let mut grad = vec![0.0; ne];
            c.adjoint(self.mesh, &self.law, rho, s, dt, &mut grad, prog)?;
            out.uses[i] = Use { smooth: pn, plain: v.iter().fold(0.0, |m, x| m.max(*x)), grad };
        }
        if !self.structural {
            for ((c, s), case) in self.heat.iter().zip(&heat).zip(self.cases) {
                out.energy += case.weight * c.q.iter().zip(&s.t).map(|(q, t)| q * (t - c.base)).sum::<f64>();
                c.adjoint(self.mesh, &self.law, rho, s, c.q.iter().map(|q| q * case.weight).collect(), &mut out.denergy, prog)?;
            }
            return Ok(out);
        }

        let couplings = self.couplings.as_ref().ok_or_else(|| anyhow!("no structural model"))?;
        let mut k = NodeSparse::new_with_edges(couplings.total_nodes, &self.mesh.elems, &couplings.extra_edges, 3);
        for (e, en) in self.mesh.elems.iter().enumerate() {
            k.add_element(en, &self.units[self.mesh.elem_mat[e] as usize].k, self.young(e) * self.law.stiff(e, rho[e]).0 * self.h);
        }
        couplings.apply_elastic_couplings(&mut k);
        let n = couplings.total_nodes * 3;
        let mut kg = vec![0.0; n];
        if self.fixed.iter().flatten().any(|g| *g != 0.0) {
            k.matvec(&self.fixed.iter().map(|g| g.unwrap_or(0.0)).collect::<Vec<_>>(), &mut kg);
        }
        let k_free = k.clone();
        k.apply_dirichlet(&self.fixed, &mut vec![0.0; n]);
        let solver = Solver::for_many(&k)?;
        let solve = |f: &[f64], held: bool, guess: &[f64]| -> Result<Vec<f64>> {
            let b: Vec<f64> = f.iter().zip(&self.fixed).map(|(v, g)| g.map_or(*v, |g| if held { g } else { 0.0 })).collect();
            let mut x = guess.to_vec();
            solver.solve(&k, &b, &mut x, 1e-9, &prog.check_scalar())?;
            Ok(x)
        };
        if warm.u.len() != self.cases.len() {
            warm.u = vec![vec![0.0; n]; self.cases.len()];
            warm.buckled = vec![vec![]; self.cases.len()];
        }
        for (c, case) in self.cases.iter().enumerate() {
            let t: Option<Vec<f64>> = heat.get(c).map(|s| s.t.clone()).or_else(|| case.temperature_c.map(|t| vec![t; nn]));
            let mut f = self.forces[c].clone();
            let g = self.gravity[c];
            for (e, en) in self.mesh.elems.iter().enumerate() {
                let w = self.weight_of(e) * self.law.heavy(e, rho[e]).0 / 8.0;
                let s = t.as_ref().map_or(0.0, |t| self.swell(e) * self.law.stiff(e, rho[e]).0 * self.warmth(e, t));
                let ft = &self.ft[self.mesh.elem_mat[e] as usize];
                for (a, &nd) in en.iter().enumerate() {
                    for k in 0..3 {
                        f[nd as usize * 3 + k] += w * g[k] + s * ft[a * 3 + k];
                    }
                }
            }
            for (f, k) in f.iter_mut().zip(&kg) {
                *f -= k;
            }
            let u = solve(&f, true, &warm.u[c])?;
            // gradient of any function of u (and of the temperature, `dt`) through the equilibrium
            let through = |du: &[f64], mut dt: Vec<f64>, grad: &mut Vec<f64>| -> Result<()> {
                let l = solve(du, false, &vec![0.0; n])?;
                let parts: Vec<(f64, f64)> = (0..ne)
                    .into_par_iter()
                    .map(|e| {
                        let (le, ue) = (self.gather(e, &l), self.gather(e, &u));
                        let (s, ds) = self.law.stiff(e, rho[e]);
                        let mut v = -self.young(e) * self.h * ds * self.energy(e, &le, &ue);
                        v += self.weight_of(e) * self.law.heavy(e, rho[e]).1 / 8.0 * (0..24).map(|i| le[i] * g[i % 3]).sum::<f64>();
                        let mut push = 0.0;
                        if let Some(t) = &t {
                            let ft = &self.ft[self.mesh.elem_mat[e] as usize];
                            let w = self.swell(e) * (0..24).map(|i| le[i] * ft[i]).sum::<f64>();
                            v += w * ds * self.warmth(e, t);
                            push = w * s / 8.0;
                        }
                        (v, push)
                    })
                    .collect();
                for (g, p) in grad.iter_mut().zip(&parts) {
                    *g += p.0;
                }
                if let Some(s) = heat.get(c) {
                    for (en, p) in self.mesh.elems.iter().zip(&parts) {
                        for &nd in en {
                            dt[nd as usize] += p.1;
                        }
                    }
                    self.heat[c].adjoint(self.mesh, &self.law, rho, s, dt, grad, prog)?;
                }
                Ok(())
            };

            // strain energy uᵀKu (nobody asks for it when the mass is the goal)
            if self.want_energy {
            let mut ku = vec![0.0; n];
            k_free.matvec(&u, &mut ku);
            out.energy += case.weight * dot_n(&ku, &u);
            let own: Vec<f64> = (0..ne)
                .into_par_iter()
                .map(|e| {
                    let ue = self.gather(e, &u);
                    case.weight * self.young(e) * self.h * self.law.stiff(e, rho[e]).1 * self.energy(e, &ue, &ue)
                })
                .collect();
            for (g, v) in out.denergy.iter_mut().zip(&own) {
                *g += v;
            }
            through(&ku.iter().map(|v| 2.0 * case.weight * v).collect::<Vec<_>>(), vec![0.0; nn], &mut out.denergy)?;
            }

            for (i, it) in self.items.iter().enumerate() {
                match it.what {
                    What::Stress { case } if case == c => {
                        // the judged stress at the element centre
                        let sig: Vec<Option<([f64; 6], f64)>> = (0..ne)
                            .into_par_iter()
                            .map(|e| {
                                if self.allow[e].is_infinite() {
                                    return None;
                                }
                                let ue = self.gather(e, &u);
                                let m = &self.mesh.materials[self.mesh.elem_mat[e] as usize];
                                let ath = t.as_ref().map_or(0.0, |t| m.thermal_expansion * self.warmth(e, t));
                                let eps: [f64; 6] = std::array::from_fn(|r| (0..24).map(|i| self.b0[i][r] * ue[i]).sum::<f64>() / self.h - if r < 3 { ath } else { 0.0 });
                                let d = &self.d[self.mesh.elem_mat[e] as usize];
                                let s: [f64; 6] = std::array::from_fn(|r| self.young(e) * (0..6).map(|c| d[r][c] * eps[c]).sum::<f64>());
                                Some((s, self.layers[e].map_or_else(|| von_mises(&s), |l| l.judged2(&s).0.sqrt())))
                            })
                            .collect();
                        let trace = |e: usize, s: &[f64; 6]| (1.0 - 2.0 * self.mesh.materials[self.mesh.elem_mat[e] as usize].poisson_ratio) * (s[0] + s[1] + s[2]);
                        let v: Vec<f64> = (0..ne)
                            .map(|e| {
                                sig[e].map_or(0.0, |(s, vm)| {
                                    let (a, _, c, _) = self.law.peak(e, rho[e]);
                                    (a * vm * vm + c * trace(e, &s).powi(2)).sqrt() / self.allow[e]
                                })
                            })
                            .collect();
                        let (pn, dv) = p_norm(&v);
                        let (mut du, mut dt, mut grad) = (vec![0.0; n], vec![0.0; nn], vec![0.0; ne]);
                        for e in 0..ne {
                            let Some((s, vm)) = sig[e] else { continue };
                            if v[e] <= 0.0 || dv[e] == 0.0 {
                                continue;
                            }
                            let (a, da, c, dc) = self.law.peak(e, rho[e]);
                            let tr = trace(e, &s);
                            // the judged stress [Pa]
                            let q = v[e] * self.allow[e];
                            grad[e] = dv[e] * 0.5 * (da * vm * vm + dc * tr * tr) / (q * self.allow[e]);
                            let w = dv[e] / self.allow[e] * self.young(e) / q;
                            let mean = (s[0] + s[1] + s[2]) / 3.0;
                            let push = c * tr * (1.0 - 2.0 * self.mesh.materials[self.mesh.elem_mat[e] as usize].poisson_ratio);
                            let dev: [f64; 6] = match self.layers[e] {
                                Some(l) => l.judged2(&s).1.map(|v| a * v),
                                None => std::array::from_fn(|r| if r < 3 { a * 1.5 * (s[r] - mean) + push } else { a * 3.0 * s[r] }),
                            };
                            let mi = self.mesh.elem_mat[e] as usize;
                            let dd: [f64; 6] = std::array::from_fn(|c| (0..6).map(|r| self.d[mi][r][c] * dev[r]).sum());
                            let en = &self.mesh.elems[e];
                            for i in 0..24 {
                                du[en[i / 3] as usize * 3 + i % 3] += w / self.h * (0..6).map(|r| self.b0[i][r] * dd[r]).sum::<f64>();
                            }
                            let a = self.mesh.materials[mi].thermal_expansion / 8.0 * w * (dd[0] + dd[1] + dd[2]);
                            for &nd in en {
                                dt[nd as usize] -= a;
                            }
                        }
                        through(&du, dt, &mut grad)?;
                        out.uses[i] = Use { smooth: pn, plain: v.iter().fold(0.0, |m, x| m.max(*x)), grad };
                    }
                    What::Move { case, limit } if case == c => {
                        let l = &self.limits.displacement[limit];
                        let mx = l.max_mm * 1e-3;
                        let dir = l.direction.map(|d| scale(d, 1.0 / norm(d)));
                        let at = |nd: u32| -> V3 { std::array::from_fn(|k| u[nd as usize * 3 + k]) };
                        let v: Vec<f64> = self.watch[limit].iter().map(|&nd| dir.map_or_else(|| norm(at(nd)), |d| dot(d, at(nd)).abs()) / mx).collect();
                        let (pn, dv) = p_norm(&v);
                        let mut du = vec![0.0; n];
                        for ((&nd, dv), v) in self.watch[limit].iter().zip(&dv).zip(&v) {
                            let w = at(nd);
                            for k in 0..3 {
                                du[nd as usize * 3 + k] += dv / mx
                                    * match dir {
                                        Some(d) => d[k] * dot(d, w).signum(),
                                        None if *v > 0.0 => w[k] / (v * mx),
                                        None => 0.0,
                                    };
                            }
                        }
                        let mut grad = vec![0.0; ne];
                        through(&du, vec![0.0; nn], &mut grad)?;
                        out.uses[i] = Use { smooth: pn, plain: v.iter().fold(0.0, |m, x| m.max(*x)), grad };
                    }
                    _ => {}
                }
            }
            if let Some(want) = self.limits.buckling_factor {
                let gr = crate::buckling::grads();
                let bts: Vec<_> = self.units.iter().map(crate::dynamics::btilde).collect();
                // stress of solid material with the element's strain, at the Gauss points
                let sig: Vec<[[f64; 6]; 8]> = (0..ne)
                    .into_par_iter()
                    .map(|e| {
                        let mi = self.mesh.elem_mat[e] as usize;
                        let ath = t.as_ref().map_or(0.0, |t| self.mesh.materials[mi].thermal_expansion * self.warmth(e, t));
                        crate::buckling::strains(&bts[mi], &self.gather(e, &u)).map(|v| {
                            let eps = std::array::from_fn(|r| v[r] / self.h - if r < 3 { ath } else { 0.0 });
                            crate::buckling::times(&self.d[mi], &eps).map(|s| s * self.young(e))
                        })
                    })
                    .collect();
                let parts: Vec<Vec<f64>> = sig.par_iter().map(|s| crate::buckling::geometric(&gr, s, self.h)).collect();
                let mut b = k_free.empty_like();
                for (e, en) in self.mesh.elems.iter().enumerate() {
                    b.add_element(en, &parts[e], -self.law.slender(e, rho[e]).0);
                }
                crate::buckling::empty_rows(&mut b, &self.fixed);
                let (mu, phi) = crate::buckling::modes(&k, &solver, &b, &self.fixed, MODES, std::mem::take(&mut warm.buckled[c]), 1e-9, &mut 0, fem::Progress::cancel_only(prog.cancel))?;
                for (i, it) in self.items.iter().enumerate() {
                    let What::Buckle { case, mode } = it.what else { continue };
                    if case != c {
                        continue;
                    }
                    let (mut grad, m) = (vec![0.0; ne], mode.min(mu.len() - 1));
                    // pulled, not pressed: nothing to hold back
                    if mu[m] > 0.0 {
                        // own share, and what changes the stress: per element displacement and temperature
                        let own: Vec<(f64, [f64; 24], f64)> = (0..ne)
                            .into_par_iter()
                            .map(|e| {
                                let mi = self.mesh.elem_mat[e] as usize;
                                let p = self.gather(e, &phi[m]);
                                let q = crate::buckling::slopes(&gr, &p);
                                let (g, dg) = self.law.slender(e, rho[e]);
                                let work: f64 = sig[e].iter().zip(&q).map(|(s, q)| (0..6).map(|i| s[i] * q[i]).sum::<f64>()).sum();
                                let v = -dg * self.h / 8.0 * work - mu[m] * self.young(e) * self.h * self.law.stiff(e, rho[e]).1 * self.energy(e, &p, &p);
                                let (mut du, mut warmer) = ([0.0; 24], 0.0);
                                for (bt, q) in bts[mi].iter().zip(&q) {
                                    let dq = crate::buckling::times(&self.d[mi], q).map(|v| v * self.young(e));
                                    for (du, col) in du.iter_mut().zip(bt) {
                                        *du -= g / 8.0 * (0..6).map(|r| col[r] * dq[r]).sum::<f64>();
                                    }
                                    warmer += g * self.h / 8.0 * self.mesh.materials[mi].thermal_expansion / 8.0 * (dq[0] + dq[1] + dq[2]);
                                }
                                (v, du, warmer)
                            })
                            .collect();
                        let (mut du, mut dt) = (vec![0.0; n], vec![0.0; nn]);
                        for ((en, o), g) in self.mesh.elems.iter().zip(&own).zip(&mut grad) {
                            *g = want * o.0;
                            for i in 0..24 {
                                du[en[i / 3] as usize * 3 + i % 3] += want * o.1[i];
                            }
                            for &nd in en {
                                dt[nd as usize] += want * o.2;
                            }
                        }
                        through(&du, dt, &mut grad)?;
                    }
                    let v = want * mu[m].max(0.0);
                    out.uses[i] = Use { smooth: v, plain: v, grad };
                }
                warm.buckled[c] = phi;
            }
            warm.u[c] = u;
        }

        if let Some(hz) = self.limits.frequency_hz {
            let mut mass = vec![0.0; n];
            for (e, en) in self.mesh.elems.iter().enumerate() {
                let m = self.weight_of(e) * self.law.heavy(e, rho[e]).0 / 8.0;
                for &nd in en {
                    for c in 0..3 {
                        mass[nd as usize * 3 + c] += m;
                    }
                }
            }
            couplings.apply_mass_diag(&mut mass);
            for (m, g) in mass.iter_mut().zip(&self.fixed) {
                if g.is_some() {
                    *m = 0.0;
                }
            }
            let (lam, phi) = lowest_modes(&k, &solver, &mass, std::mem::take(&mut warm.modes), prog)?;
            let want = (2.0 * std::f64::consts::PI * hz).powi(2);
            for (i, it) in self.items.iter().enumerate() {
                let What::Mode(m) = it.what else { continue };
                let m = m.min(lam.len() - 1);
                let v = (want / lam[m]).sqrt();
                let grad = (0..ne)
                    .into_par_iter()
                    .map(|e| {
                        let p = self.gather(e, &phi[m]);
                        let dl = self.young(e) * self.h * self.law.stiff(e, rho[e]).1 * self.energy(e, &p, &p) - lam[m] * self.weight_of(e) * self.law.heavy(e, rho[e]).1 / 8.0 * p.iter().map(|v| v * v).sum::<f64>();
                        -0.5 * v / lam[m] * dl
                    })
                    .collect();
                out.uses[i] = Use { smooth: v, plain: v, grad };
            }
            warm.modes = phi;
        }
        Ok(out)
    }
}

fn dot_n(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Lowest eigenvalues λ of K φ = λ M φ and mass-normalised shapes, from `x` if it holds a start.
fn lowest_modes(k: &NodeSparse, solver: &Solver, mass: &[f64], mut x: Vec<Vec<f64>>, prog: Prog) -> Result<(Vec<f64>, Vec<Vec<f64>>)> {
    let n = mass.len();
    let p = (2 * MODES).min(mass.iter().filter(|m| **m > 0.0).count());
    if p == 0 {
        bail!("nothing in the design can vibrate");
    }
    if x.len() != p {
        let mut seed = 0x2545F4914F6CDD1Du64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        x = (0..p).map(|_| (0..n).map(|_| rnd()).collect()).collect();
    }
    let mut lam = vec![f64::INFINITY; p];
    for it in 0..60 {
        let one = |v: &Vec<f64>| -> Result<(Vec<f64>, Vec<f64>)> {
            let b: Vec<f64> = v.iter().zip(mass).map(|(a, m)| a * m).collect();
            let mut y = vec![0.0; n];
            solver.solve(k, &b, &mut y, 1e-9, &prog.check_scalar())?;
            Ok((y, b))
        };
        // a finished factorisation serves several right-hand sides at once
        let y = if matches!(solver, Solver::Direct(_)) { x.par_iter().map(one).collect::<Result<Vec<_>>>()? } else { x.iter().map(one).collect::<Result<Vec<_>>>()? };
        // Rayleigh–Ritz: K y = M x, so yᵢᵀ K yⱼ = yᵢᵀ (M xⱼ)
        let (mut ka, mut ma) = (vec![0.0; p * p], vec![0.0; p * p]);
        for i in 0..p {
            for j in i..p {
                let a = 0.5 * (dot_n(&y[i].0, &y[j].1) + dot_n(&y[j].0, &y[i].1));
                let b: f64 = y[i].0.iter().zip(&y[j].0).zip(mass).map(|((a, b), m)| a * b * m).sum();
                (ka[i * p + j], ka[j * p + i]) = (a, a);
                (ma[i * p + j], ma[j * p + i]) = (b, b);
            }
        }
        let li = dense_inverse(&cholesky(&ma, p)?, p);
        let mul = |a: &dyn Fn(usize, usize) -> f64, b: &dyn Fn(usize, usize) -> f64| -> Vec<f64> { (0..p * p).map(|q| (0..p).map(|r| a(q / p, r) * b(r, q % p)).sum()).collect() };
        let t = mul(&|i, j| li[i * p + j], &|i, j| ka[i * p + j]);
        let c = mul(&|i, j| t[i * p + j], &|i, j| li[j * p + i]);
        let (ev, vecs) = sym_eigen(&c, p);
        let q = mul(&|i, j| li[j * p + i], &|i, j| vecs[i * p + j]);
        let mut order: Vec<usize> = (0..p).collect();
        order.sort_by(|&a, &b| ev[a].total_cmp(&ev[b]));
        x = order
            .iter()
            .map(|&o| {
                let mut v = vec![0.0; n];
                for (r, y) in y.iter().enumerate() {
                    for (v, y) in v.iter_mut().zip(&y.0) {
                        *v += q[r * p + o] * y;
                    }
                }
                v
            })
            .collect();
        let new: Vec<f64> = order.iter().map(|&o| ev[o]).collect();
        let done = (0..MODES.min(p)).all(|i| ((new[i] - lam[i]) / new[i]).abs() < 1e-8);
        lam = new;
        if done && it > 0 {
            break;
        }
    }
    if !(lam[0] > 0.0) {
        bail!("the supports do not hold the part: it can move without bending");
    }
    Ok((lam, x))
}

struct HeatState {
    t: Vec<f64>,
    k: NodeSparse,
    solver: Solver,
    fixed: Vec<Option<f64>>,
}

impl HeatCase {
    fn new(case: &Case, mesh: &Mesh) -> Result<HeatCase> {
        let mut model = case.model.clone();
        model.loads.retain(|l| l.load.is_thermal());
        let (mut film, mut watch) = (vec![], vec![]);
        let mut base = f64::INFINITY;
        for l in &model.loads {
            match &l.load {
                Load::Convection { faces, coefficient, ambient } => {
                    for &fi in &mesh.resolve_faces(faces)? {
                        let a = fem::face_shares(mesh, fi as usize).1;
                        let f = &mesh.faces[fi as usize];
                        film.extend((0..4).map(|j| (f.elem, f.nodes[j], coefficient * a[j], *ambient)));
                    }
                    base = base.min(*ambient);
                }
                Load::Temperature { faces, value } => {
                    watch.extend(fem::face_nodes(mesh, &mesh.resolve_faces(faces)?));
                    base = base.min(*value);
                }
                Load::HeatFlux { faces, .. } => watch.extend(fem::face_nodes(mesh, &mesh.resolve_faces(faces)?)),
                Load::HeatGeneration { .. } => {
                    for e in fem::heat_source(&model, mesh, &l.load)?.0 {
                        watch.extend(mesh.elems[e]);
                    }
                }
                _ => {}
            }
        }
        if base.is_infinite() {
            bail!("{}add a fixed temperature or convection before optimizing: the heat has nowhere to go", if case.name.is_empty() { String::new() } else { format!("load case '{}': ", case.name) });
        }
        watch.sort_unstable();
        watch.dedup();
        if watch.is_empty() {
            watch = (0..mesh.nodes.len() as u32).collect();
        }
        model.loads.retain(|l| !matches!(l.load, Load::Convection { .. }));
        let q = fem::assemble_thermal_k(&model, mesh, None, None, None)?.f;
        Ok(HeatCase { model, film, q, watch, base })
    }

    fn solve(&self, mesh: &Mesh, law: &Law, rho: &[f64], prog: Prog) -> Result<HeatState> {
        let ks: Vec<f64> = rho.iter().enumerate().map(|(e, r)| law.conduct(e, *r).0).collect();
        let s = fem::assemble_thermal_k(&self.model, mesh, None, None, Some(&ks))?;
        let (mut k, mut f) = (s.k, s.f);
        for &(e, n, c, ambient) in &self.film {
            let c = c * law.film(e as usize, rho[e as usize]).0;
            k.add_diag(n as usize, c);
            f[n as usize] += c * ambient;
        }
        k.apply_dirichlet(&s.fixed, &mut f);
        let solver = Solver::for_many(&k)?;
        let mut t: Vec<f64> = s.fixed.iter().map(|g| g.unwrap_or(self.base)).collect();
        solver.solve(&k, &f, &mut t, 1e-10, &prog.check_scalar())?;
        Ok(HeatState { t, k, solver, fixed: s.fixed })
    }

    /// Add the gradient of a function of the temperature, given its derivative `dt` per node.
    #[allow(clippy::too_many_arguments)]
    fn adjoint(&self, mesh: &Mesh, law: &Law, rho: &[f64], s: &HeatState, mut dt: Vec<f64>, grad: &mut [f64], prog: Prog) -> Result<()> {
        for (d, g) in dt.iter_mut().zip(&s.fixed) {
            if g.is_some() {
                *d = 0.0;
            }
        }
        let mut m = vec![0.0; dt.len()];
        s.solver.solve(&s.k, &dt, &mut m, 1e-10, &prog.check_scalar())?;
        let axes = fem::hex_conduction_unit_axes();
        let h = mesh.h * 1e-3;
        grad.par_iter_mut().enumerate().for_each(|(e, g)| {
            let en = &mesh.elems[e];
            let mat = &mesh.materials[mesh.elem_mat[e] as usize];
            let v: f64 = (0..3).map(|a| mat.k_axis(a) * (0..64).map(|q| axes[a][q] * m[en[q / 8] as usize] * s.t[en[q % 8] as usize]).sum::<f64>()).sum();
            *g -= law.conduct(e, rho[e]).1 * h * v;
        });
        for &(e, n, c, ambient) in &self.film {
            grad[e as usize] -= c * law.film(e as usize, rho[e as usize]).1 * (s.t[n as usize] - ambient) * m[n as usize];
        }
        Ok(())
    }
}

// ---------- the finished shape ----------

/// The kept elements as a mesh of their own.
pub fn finished_mesh(mesh: &Mesh, keep: &[bool]) -> Mesh {
    let mut m = Mesh::empty(mesh.h, &mesh.materials);
    (m.origin, m.dims, m.bbox, m.with_enclosure) = (mesh.origin, mesh.dims, mesh.bbox, mesh.with_enclosure);
    (m.patches, m.body_names, m.patch_src) = (mesh.patches.clone(), mesh.body_names.clone(), mesh.patch_src.clone());
    let mut node = vec![u32::MAX; mesh.nodes.len()];
    let mut elem = vec![u32::MAX; mesh.elems.len()];
    for e in (0..mesh.elems.len()).filter(|&e| keep[e]) {
        elem[e] = m.elems.len() as u32;
        m.elems.push(mesh.elems[e].map(|n| {
            let id = &mut node[n as usize];
            if *id == u32::MAX {
                *id = m.nodes.len() as u32;
                m.nodes.push(mesh.nodes[n as usize]);
            }
            *id
        }));
        m.elem_mat.push(mesh.elem_mat[e]);
        m.elem_region.push(mesh.elem_region[e]);
        m.elem_body.push(mesh.elem_body[e]);
        m.elem_cell.push(mesh.elem_cell[e]);
    }
    for f in &mesh.faces {
        if elem.get(f.elem as usize).is_some_and(|e| *e != u32::MAX) {
            let mut f = f.clone();
            f.elem = elem[f.elem as usize];
            f.nodes = f.nodes.map(|n| node[n as usize]);
            m.faces.push(f);
        }
    }
    m
}

#[derive(Clone, Debug, Default)]
pub struct Finished {
    pub checks: Vec<LimitCheck>,
    /// Used-up share of each limit (1 = at the limit), in the order of `checks`.
    pub used: Vec<f64>,
    /// Name, value, unit: what the shape does in every case, limits or not.
    pub numbers: Vec<(String, f64, String)>,
    pub notes: Vec<String>,
    /// Why it could not be solved.
    pub error: Option<String>,
}

impl Finished {
    pub fn ok(&self) -> bool {
        self.error.is_none() && self.checks.iter().all(|c| c.met)
    }
    pub fn worst(&self) -> f64 {
        if self.error.is_some() { f64::INFINITY } else { self.used.iter().fold(0.0, |m, x| m.max(*x)) }
    }
}

/// Solve the finished shape in every case with the ordinary solvers and judge the limits.
pub fn check(model: &Model, mesh: &Mesh, cases: &[Case], limits: &Limits, prog: Prog) -> Result<Finished> {
    check_with(model, mesh, cases, limits, None, prog)
}

/// What turns the stress of an averaged element into the peak in its walls.
#[derive(Clone, Copy, Debug)]
pub struct Peak {
    /// Stiffness as a share of the solid's.
    pub stiff: f64,
    /// a² and c² of `Law::peak`.
    pub a: f64,
    pub c: f64,
    /// Elements of one kind share nodal means: solid, skin with lattice, lattice.
    pub kind: u8,
}

/// Highest judged stress at each node [MPa], averaged between elements of one kind.
fn peaks(model: &Model, mesh: &Mesh, disp: &[V3], temps: Option<&[f64]>, how: &[Peak]) -> Vec<f64> {
    let sig = fem::corner_stresses(mesh, disp, temps, model.analysis.reference_temperature);
    let mut out = vec![0.0f64; mesh.nodes.len()];
    for kind in 0..3 {
        let mut acc = vec![([0.0f64; 9], 0u32); mesh.nodes.len()];
        for (e, p) in how.iter().enumerate().filter(|(_, p)| p.kind == kind) {
            let nu = mesh.materials[mesh.elem_mat[e] as usize].poisson_ratio;
            for (s, &n) in sig[e].iter().zip(&mesh.elems[e]) {
                let s = s.map(|v| v / p.stiff);
                let a = &mut acc[n as usize];
                let tr = (1.0 - 2.0 * nu) * (s[0] + s[1] + s[2]);
                for (x, v) in a.0.iter_mut().zip(s.iter().chain(&[tr, p.a, p.c])) {
                    *x += v;
                }
                a.1 += 1;
            }
        }
        for (n, (v, k)) in acc.iter().enumerate().filter(|(_, a)| a.1 > 0) {
            let v = v.map(|x| x / *k as f64);
            let s: [f64; 6] = std::array::from_fn(|i| v[i]);
            let q = (v[7] * von_mises(&s).powi(2) + v[8] * v[6] * v[6]).sqrt();
            // an invalid stress stays, whatever the other kinds hold
            if q.is_nan() || q > out[n] {
                out[n] = q;
            }
        }
    }
    out
}

/// As `check`; with `walls`, stress is the peak inside skin and lattice walls.
pub fn check_with(model: &Model, mesh: &Mesh, cases: &[Case], limits: &Limits, walls: Option<&[Peak]>, prog: Prog) -> Result<Finished> {
    let mut out = Finished::default();
    match check_inner(model, mesh, cases, limits, walls, prog, &mut out) {
        Err(e) if e.is::<fem::Cancelled>() => Err(e),
        Err(e) => {
            out = Finished { error: Some(format!("{e:#}")), ..Default::default() };
            let mut add = |name: String, limit: f64, unit: &str, at_least: bool| out.checks.push(LimitCheck { name, value: None, limit, unit: unit.into(), at_least, met: false });
            for c in cases {
                if let Some(s) = limits.stress_mpa {
                    add(c.of("Highest stress"), s, "MPa", false);
                }
                if let Some(s) = limits.safety_factor {
                    add(c.of("Lowest safety factor"), s, "", true);
                }
                for d in &limits.displacement {
                    add(c.of(&format!("Movement of {}", d.faces.join(", "))), d.max_mm, "mm", false);
                }
                if let Some(f) = limits.buckling_factor {
                    add(c.of("Load until buckling"), f, "×", true);
                }
                if let Some(t) = limits.temperature_c {
                    add(c.of("Highest temperature"), t, "°C", false);
                }
            }
            if let Some(f) = limits.frequency_hz {
                add("First natural frequency".into(), f, "Hz", true);
            }
            Ok(out)
        }
        Ok(()) => Ok(out),
    }
}

fn check_inner(model: &Model, mesh: &Mesh, cases: &[Case], limits: &Limits, walls: Option<&[Peak]>, prog: Prog, out: &mut Finished) -> Result<()> {
    let kind = model.analysis.kind;
    let near = near_faces(mesh, &limits.stress_away_from, limits.stress_away_mm.unwrap_or(2.0 * mesh.h))?;
    let judge = |out: &mut Finished, name: String, value: f64, limit: f64, unit: &str, at_least: bool, used: f64| {
        // a value that is not a number never passes
        let met = value.is_finite() && if at_least { value >= limit } else { value <= limit };
        out.checks.push(LimitCheck { name, value: value.is_finite().then_some(value), limit, unit: unit.into(), at_least, met });
        out.used.push(if used.is_finite() { used } else { f64::INFINITY });
    };
    for c in cases {
        prog.check()?;
        let quiet = fem::Progress::cancel_only(prog.cancel);
        let mut res = Results::new(kind);
        if kind != AnalysisType::StaticStructural {
            fem::thermal(&c.model, mesh, None, quiet, &mut res)?;
        }
        let temps = res.temp.clone().or_else(|| c.temperature_c.map(|t| vec![t; mesh.nodes.len()]));
        if kind != AnalysisType::SteadyThermal {
            res.reactions.clear();
            fem::structural(&c.model, mesh, temps.as_deref(), quiet, &mut res)?;
            if let (Some(w), Some(d)) = (walls, &res.disp) {
                res.vm = Some(peaks(model, mesh, d, temps.as_deref(), w));
            }
            let vm = res.vm.as_ref().ok_or_else(|| anyhow!("the solver returned no stress"))?;
            // NaN counts as the highest
            let top = |ok: &dyn Fn(usize) -> bool| (0..vm.len()).filter(|&n| ok(n)).max_by(|&a, &b| vm[a].total_cmp(&vm[b]));
            let all = top(&|_| true).map_or(f64::NAN, |n| vm[n]);
            let judged = top(&|n| !near[n]);
            let away = !limits.stress_away_from.is_empty();
            if let Some(l) = limits.stress_mpa {
                let v = judged.map_or(f64::NAN, |n| vm[n]);
                judge(out, c.of("Highest stress"), v, l, "MPa", false, v / l);
            }
            if let Some(l) = limits.safety_factor {
                let sf = match (walls, &res.safety) {
                    (None, Some(s)) if s.len() == vm.len() => s.clone(),
                    // inside lattice walls layers cross the load at every angle: the weakest strength counts
                    _ => {
                        let mut plain = model.clone();
                        plain.bodies.iter_mut().for_each(|b| b.build_direction = None);
                        crate::strength::safety(&plain, mesh, &[], vm, false, |m| m.yield_strength_mpa)
                    }
                };
                let v = (0..vm.len()).filter(|&n| !near[n]).map(|n| sf[n]).fold(15.0, |m: f64, v| if v.is_nan() || m.is_nan() { f64::NAN } else { m.min(v) });
                judge(out, c.of("Lowest safety factor"), v, l, "", true, l / v);
            }
            // a case without loads (only a vibration limit) has nothing to tell
            let idle = all == 0.0;
            if (limits.stress_mpa.is_none() || away) && !idle {
                out.numbers.push((c.of(if away { "Highest stress anywhere" } else { "Highest stress" }), all, "MPa".into()));
            }
            if limits.stress()
                && !out.checks.last().is_some_and(|c| c.met)
                && let Some(n) = judged
                && c.model.loads.iter().filter(|l| matches!(l.load, Load::FixedSupport { .. } | Load::Displacement { .. })).any(|l| near_faces(mesh, l.load.faces(), mesh.h).is_ok_and(|v| v[n]))
            {
                out.notes.push(format!("{} is at a support, where it keeps growing as elements shrink. Leave the support out with stress_away_from if it is only a modelling corner.", c.of("The highest stress")));
            }
            let disp = res.disp.as_ref().ok_or_else(|| anyhow!("the solver returned no displacement"))?;
            for d in &limits.displacement {
                let dir = d.direction.map(|v| scale(v, 1.0 / norm(v)));
                let v = fem::face_nodes(mesh, &mesh.resolve_faces(&d.faces)?).iter().map(|&n| dir.map_or_else(|| norm(disp[n as usize]), |a| dot(a, disp[n as usize]).abs())).fold(0.0, |m: f64, v| if v.is_nan() || m.is_nan() { f64::NAN } else { m.max(v) });
                judge(out, c.of(&format!("Movement of {}", d.faces.join(", "))), v, d.max_mm, "mm", false, v / d.max_mm);
            }
            if let Some(l) = limits.buckling_factor {
                let v = crate::buckling::multiplier(&c.model, mesh, disp, temps.as_deref(), quiet)?.map_or(NEVER, |v| v.min(NEVER));
                judge(out, c.of("Load until buckling"), v, l, "×", true, l / v);
            }
            let moved = (c.of("Largest movement"), disp.iter().map(|d| norm(*d)).fold(0.0, f64::max), "mm".into());
            if !idle {
                out.numbers.push(moved);
            }
        }
        if let Some(t) = &res.temp {
            let v = t.iter().fold(f64::NEG_INFINITY, |m, v| if v.is_nan() || m.is_nan() { f64::NAN } else { m.max(*v) });
            match limits.temperature_c {
                Some(l) => {
                    let base = HeatCase::new(c, mesh)?.base;
                    judge(out, c.of("Highest temperature"), v, l, "°C", false, (v - base) / (l - base));
                }
                None => out.numbers.push((c.of("Highest temperature"), v, "°C".into())),
            }
        }
    }
    if let Some(l) = limits.frequency_hz {
        let b = fem::modal_basis(model, mesh, MODES, fem::Progress::cancel_only(prog.cancel), &mut Results::new(kind))?;
        let v = b.omega.first().map_or(f64::NAN, |w| w / (2.0 * std::f64::consts::PI));
        judge(out, "First natural frequency".into(), v, l, "Hz", true, l / v);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::new_core;
    use serde_json::{Value, json};

    fn setup(kind: &str, loads: &[(&str, Value)]) -> (Model, std::sync::Arc<Mesh>) {
        let c = new_core();
        let mut steps = vec![
            ("add_box", json!({"name": "A", "size": [8, 4, 4], "material": "Aluminum 6061-T6"})),
            ("add_box", json!({"name": "B", "min": [8, 0, 0], "size": [2, 4, 4], "material": "Copper"})),
            ("set_mesh", json!({"element_size_mm": 1})),
            ("set_analysis", json!({"type": kind, "compute": "cpu"})),
        ];
        steps.extend(loads.iter().cloned());
        for (t, a) in steps {
            c.call(t, &a).unwrap_or_else(|e| panic!("{t}: {e:#}"));
        }
        let mut s = c.session.lock().unwrap();
        let mesh = s.ensure_mesh().unwrap();
        (s.model.clone(), mesh)
    }

    /// Compare every gradient with central differences in elements spread over the part.
    fn gradients(model: &Model, mesh: &Mesh, specs: &[CaseSpec], limits: &Limits) {
        let cs = cases(model, specs).unwrap();
        let mut p = Physics::new(model, mesh, &cs, limits, &vec![false; mesh.elems.len()]).unwrap();
        gradients_of(&p, mesh);
        // skin of any share, some elements solid all through
        p.law = Law::Lattice((0..mesh.elems.len()).map(|e| ((e * 31) % 7) as f64 / 6.0).collect());
        gradients_of(&p, mesh);
    }

    fn gradients_of(p: &Physics, mesh: &Mesh) {
        let rho: Vec<f64> = (0..mesh.elems.len()).map(|e| 0.35 + 0.6 * ((e * 7919) % 101) as f64 / 101.0).collect();
        let run = |r: &[f64]| p.eval(r, &mut Warm::default(), fem::Progress::noop()).unwrap();
        let at = run(&rho);
        for e in [0, 37, 77, 111, 158] {
            let d = 1e-4;
            let (mut a, mut b) = (rho.clone(), rho.clone());
            a[e] += d;
            b[e] -= d;
            let (a, b) = (run(&a), run(&b));
            let same = |what: &str, got: f64, hi: f64, lo: f64, size: f64| {
                let want = (hi - lo) / (2.0 * d);
                assert!((got - want).abs() < 1e-4 * want.abs() + 1e-7 * size, "{what} at element {e}: {got} instead of {want}");
            };
            same("energy", at.denergy[e], a.energy, b.energy, at.energy);
            for (i, u) in at.uses.iter().enumerate() {
                same(&format!("{:?}", p.items[i].what), u.grad[e], a.uses[i].smooth, b.uses[i].smooth, u.smooth);
            }
        }
    }

    fn all_limits() -> Limits {
        Limits {
            safety_factor: Some(2.0),
            displacement: vec![
                DisplacementLimit { faces: vec!["B.xmax".into()], direction: None, max_mm: 0.01 },
                DisplacementLimit { faces: vec!["B.xmax".into()], direction: Some([0.0, 0.0, 1.0]), max_mm: 0.01 },
            ],
            frequency_hz: Some(5000.0),
            ..Default::default()
        }
    }

    #[test]
    fn gradients_with_forces_gravity_springs_and_a_warm_case() {
        let (m, mesh) = setup(
            "static_structural",
            &[
                ("add_displacement", json!({"faces": ["A.xmin"], "x": 0.001, "y": 0, "z": 0})),
                ("add_force", json!({"faces": ["B.xmax"], "vector": [0, 30, -50], "case": "push"})),
                ("add_gravity", json!({"acceleration": [0, 0, -9.81e4], "case": "push"})),
                ("add_spring", json!({"faces": ["B.zmax"], "stiffness_n_per_mm": 500})),
                ("add_point_mass", json!({"faces": ["B.xmax"], "mass_kg": 0.001})),
            ],
        );
        gradients(&m, &mesh, &[CaseSpec { name: "warm".into(), weight: Some(2.0), temperature_c: Some(60.0) }], &all_limits());
    }

    /// Pressed, bent and heated, so that stress, own share and temperature all play a part.
    #[test]
    fn gradients_of_buckling() {
        let limits = Limits { buckling_factor: Some(3.0), ..Default::default() };
        let held = ("add_fixed_support", json!({"faces": ["A.xmin"]}));
        let push = ("add_force", json!({"faces": ["B.xmax"], "vector": [-400, 30, -50]}));
        let (m, mesh) = setup("static_structural", &[held.clone(), push.clone(), ("add_gravity", json!({"acceleration": [-9.81e4, 0, 0]}))]);
        gradients(&m, &mesh, &[], &limits);
        let (m, mesh) = setup("static_structural", &[held.clone(), ("add_displacement", json!({"faces": ["B.xmax"], "x": 0, "case": "hot"}))]);
        gradients(&m, &mesh, &[CaseSpec { name: "hot".into(), weight: None, temperature_c: Some(80.0) }], &limits);
        let heat = [("add_temperature", json!({"faces": ["A.xmin"], "value": 40})), ("add_heat_flux", json!({"faces": ["B.xmax"], "value": 200000}))];
        let (m, mesh) = setup("thermal_stress", &[held, push, heat[0].clone(), heat[1].clone()]);
        gradients(&m, &mesh, &[], &limits);
    }

    /// Printed bodies, judged along and between tilted layers.
    #[test]
    fn gradients_with_layers() {
        let (mut m, mut mesh) = setup("static_structural", &[("add_fixed_support", json!({"faces": ["A.xmin"]})), ("add_force", json!({"faces": ["B.xmax"], "vector": [30, 30, -50]}))]);
        let mesh = std::sync::Arc::make_mut(&mut mesh);
        for x in &mut mesh.materials {
            (x.yield_strength_mpa, x.strength_along_layers_mpa) = (22.0, Some(38.0));
        }
        let cs = cases(&m, &[]).unwrap();
        let limits = Limits { safety_factor: Some(2.0), ..Default::default() };
        let plain = Physics::new(&m, mesh, &cs, &limits, &vec![false; mesh.elems.len()]).unwrap();
        assert!(plain.layers.iter().all(|l| l.is_none()));
        for d in [[0.0, 0.0, 1.0], [0.8, 0.0, 0.6], [1.0, 0.0, 0.0]] {
            m.bodies.iter_mut().for_each(|b| b.build_direction = Some(d));
            gradients_of(&Physics::new(&m, mesh, &cs, &limits, &vec![false; mesh.elems.len()]).unwrap(), mesh);
        }
    }

    #[test]
    fn gradients_with_conducted_heat_and_thermal_stress() {
        let loads = [
            ("add_fixed_support", json!({"faces": ["A.xmin"]})),
            ("add_force", json!({"faces": ["B.xmax"], "vector": [0, 0, -20]})),
            ("add_temperature", json!({"faces": ["A.xmin"], "value": 40})),
            ("add_convection", json!({"faces": ["A.zmax", "B.zmax"], "coefficient": 2000, "ambient": 25})),
            ("add_heat_flux", json!({"faces": ["B.xmax"], "value": 200000})),
            ("add_heat_generation", json!({"body": "B", "power": 2})),
        ];
        let (m, mesh) = setup("thermal_stress", &loads);
        gradients(&m, &mesh, &[], &Limits { temperature_c: Some(60.0), ..all_limits() });
        let (m, mesh) = setup("steady_thermal", &loads[2..]);
        gradients(&m, &mesh, &[], &Limits { temperature_c: Some(60.0), ..Default::default() });
    }

    /// A lattice's peak stress of the averaged check matches the optimiser's own estimate where stress is even.
    #[test]
    fn lattice_peaks_of_an_evenly_pulled_block() {
        let (m, mesh) = setup("static_structural", &[("add_symmetry", json!({"faces": ["A.xmin", "A.ymin", "A.zmin", "B.ymin", "B.zmin"]})), ("add_force", json!({"faces": ["B.xmax"], "vector": [160, 0, 0]}))]);
        let mut mesh = (*mesh).clone();
        mesh.materials = mesh.materials.iter().map(|_| mesh.materials[0].clone()).collect();
        let cs = cases(&m, &[]).unwrap();
        let l = Limits { stress_mpa: Some(1000.0), ..Default::default() };
        let ne = mesh.elems.len();
        let mut p = Physics::new(&m, &mesh, &cs, &l, &vec![false; ne]).unwrap();
        p.law = Law::Lattice(vec![0.0; ne]);
        let v = p.eval(&vec![0.4; ne], &mut Warm::default(), fem::Progress::noop()).unwrap();
        // 10 MPa on average; the calculated peak at 40 % is about 7.3 times that
        assert!((v.uses[0].plain * 1000.0 / 73.0 - 1.0).abs() < 0.12, "{}", v.uses[0].plain * 1000.0);
        let (a, _, c, _) = p.law.peak(0, 0.4);
        let k = p.law.stiff(0, 0.4).0;
        let mut soft = mesh.clone();
        soft.materials.iter_mut().for_each(|m| m.youngs_modulus_gpa *= k);
        let f = check_with(&m, &soft, &cs, &l, Some(&vec![Peak { stiff: k, a, c, kind: 2 }; ne]), fem::Progress::noop()).unwrap();
        assert!((f.used[0] / v.uses[0].plain - 1.0).abs() < 1e-5, "{} {}", f.used[0], v.uses[0].plain);
    }

    #[test]
    fn an_invalid_wall_stress_is_not_hidden_by_a_valid_one() {
        let (m, mesh) = setup("static_structural", &[("add_fixed_support", json!({"faces": ["A.xmin"]}))]);
        // the first element is solid with an invalid factor, its neighbours are lattice
        let how: Vec<Peak> = (0..mesh.elems.len()).map(|e| Peak { stiff: 1.0, a: if e == 0 { f64::NAN } else { 1.0 }, c: 0.0, kind: if e == 0 { 0 } else { 2 } }).collect();
        let v = peaks(&m, &mesh, &vec![[0.0; 3]; mesh.nodes.len()], None, &how);
        assert!(mesh.elems[0].iter().all(|n| v[*n as usize].is_nan()));
    }

    /// At full density the optimiser's model and the ordinary solvers must agree.
    #[test]
    fn a_solid_design_matches_the_ordinary_solvers() {
        let (m, mesh) = setup(
            "static_structural",
            &[("add_fixed_support", json!({"faces": ["A.xmin"]})), ("add_force", json!({"faces": ["B.xmax"], "vector": [-80, 0, -50]})), ("add_gravity", json!({"acceleration": [0, 0, -9.81e4]}))],
        );
        let cs = cases(&m, &[]).unwrap();
        let l = Limits { safety_factor: None, buckling_factor: Some(3.0), ..all_limits() };
        let ne = mesh.elems.len();
        let p = Physics::new(&m, &mesh, &cs, &l, &vec![false; ne]).unwrap();
        let v = p.eval(&vec![1.0; ne], &mut Warm::default(), fem::Progress::noop()).unwrap();
        let f = check(&m, &finished_mesh(&mesh, &vec![true; ne]), &cs, &l, fem::Progress::noop()).unwrap();
        assert!(f.error.is_none() && f.used.len() == 4, "{f:?}");
        for it in 0..p.items.len() {
            if matches!(p.items[it].what, What::Mode(i) | What::Buckle { mode: i, .. } if i > 0) {
                continue;
            }
            let (a, b) = (v.uses[it].plain, f.used[p.items[it].check]);
            assert!((a / b - 1.0).abs() < 1e-5, "{:?}: {a} and {b}", p.items[it].what);
        }
    }
}
