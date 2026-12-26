//! Parameter studies and design optimization.
//!
//! * Parameters point at numbers in the model with readable targets: `Bracket.size.z`,
//!   `Hole.radius`, `load2.vector.z`, `element_size`.
//! * Responses are results: `mass`, `volume`, `max:von_mises`, `min:safety_factor`,
//!   `frequency:1`, `load_multiplier:1`, `reaction:1:z`, `quantity:Capacitance`.
//! * A study evaluates designs on copies of the model (the user's model is never changed until a
//!   design is applied). Optimization = Latin-hypercube exploration followed by a bounded
//!   Nelder–Mead search with quadratic penalties for constraints.

use crate::fem;
use crate::geometry::{Shape, load_stl};
use crate::mesh;
use crate::model::{Load, Model};
use anyhow::{Context, Result, anyhow, bail};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;

/// Targets that belong to the motor section.
const MOTOR: &str = "motor.";

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Parameter {
    pub target: String,
    pub min: f64,
    pub max: f64,
    /// Grid points for a parameter study (default 5).
    #[serde(default)]
    pub steps: Option<usize>,
    /// Only use multiples of this, e.g. 0.5 mm, or 1 for a count.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub round_to: Option<f64>,
}

impl Parameter {
    /// The nearest allowed value.
    fn allowed(&self, x: f64) -> f64 {
        let x = x.clamp(self.min, self.max);
        match self.round_to {
            Some(r) => {
                let (lo, hi) = ((self.min / r - 1e-9).ceil(), (self.max / r + 1e-9).floor());
                let k = (x / r).round().clamp(lo, hi);
                // 0.1 has no exact value: 3 × 0.1 should still read 0.3
                let v = k * r;
                (v * 1e9).round() / 1e9
            }
            None if self.target.trim().strip_prefix(MOTOR).is_some_and(|f| crate::motor::spec::COUNTS.contains(&f)) => x.round().clamp(self.min.ceil(), self.max.floor()),
            // a CAD file with 5.199560035803942 in it helps nobody
            None if self.target.trim().starts_with(crate::cad::PREFIX) => {
                let r = 10f64.powi(4 - (self.max - self.min).log10().floor() as i32);
                ((x * r).round() / r).clamp(self.min, self.max)
            }
            None => x,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Objective {
    pub response: String,
    /// "minimize" or "maximize"
    #[serde(default = "minimize")]
    pub goal: String,
}
fn minimize() -> String {
    "minimize".into()
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Constraint {
    pub response: String,
    /// "<=" or ">="
    pub op: String,
    pub value: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct Run {
    pub values: Vec<f64>,
    pub responses: Vec<Option<f64>>,
    #[serde(default)]
    pub feasible: bool,
    #[serde(default)]
    pub error: Option<String>,
    /// "doe" or "search"
    #[serde(default)]
    pub phase: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct ConvergenceStep {
    pub element_size_mm: f64,
    pub elements: usize,
    pub dofs: usize,
    pub responses: Vec<Option<f64>>,
    #[serde(default)]
    pub error: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct ConvergenceReport {
    pub response: String,
    pub values: Vec<Option<f64>>,
    pub extrapolated: Option<f64>,
    pub observed_order: Option<f64>,
    pub order_used: Option<f64>,
    pub fine_error_pct: Option<f64>,
    pub gci_fine_pct: Option<f64>,
    pub recommended_size_mm: Option<f64>,
    pub monotonic: bool,
    pub note: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct Study {
    /// "parameter_study", "optimization", "surrogate_optimization", "topology", "outcomes" or "convergence"
    pub kind: String,
    pub parameters: Vec<Parameter>,
    pub responses: Vec<String>,
    #[serde(default)]
    pub objective: Option<Objective>,
    #[serde(default)]
    pub constraints: Vec<Constraint>,
    pub runs: Vec<Run>,
    #[serde(default)]
    pub best: Option<usize>,
    #[serde(default)]
    pub message: String,
    /// Topology optimization: exported shape.
    #[serde(default)]
    pub stl_path: Option<String>,
    /// The finished shape as a CAD solid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_path: Option<String>,
    /// Picture of a cut through a lattice.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_path: Option<String>,
    /// How the optimised shape is to be printed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub build_direction: Option<[f64; 3]>,
    /// Topology optimization: (iteration, `history_label`, volume fraction).
    #[serde(default)]
    pub history: Vec<(usize, f64, f64)>,
    /// Topology optimization: what the second number of `history` is (empty: compliance).
    #[serde(default)]
    pub history_label: String,
    /// Topology optimization: how the finished shape did against each limit.
    #[serde(default)]
    pub limits: Vec<crate::limits::LimitCheck>,
    /// Topology optimization: keep and keep-out regions, and what to know about the shape.
    #[serde(default)]
    pub regions: Vec<crate::design::Region>,
    #[serde(default)]
    pub warnings: Vec<String>,
    /// One per mix of material and process.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outcomes: Vec<crate::explore::Outcome>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub terms: Option<crate::explore::Terms>,
    #[serde(default)]
    pub convergence_steps: Vec<ConvergenceStep>,
    #[serde(default)]
    pub convergence: Vec<ConvergenceReport>,
    #[serde(default)]
    pub target_error_pct: Option<f64>,
    #[serde(default)]
    pub recommended_size_mm: Option<f64>,
    #[serde(default)]
    pub seconds: f64,
}

// ------------------------------------------------------------------ parameter targets

fn shape_fields(shape: &Shape) -> Vec<String> {
    let v3 = |n: &str| ["x", "y", "z"].iter().map(|c| format!("{n}.{c}")).collect::<Vec<_>>();
    match shape {
        Shape::Box { .. } => [v3("min"), v3("size")].concat(),
        Shape::Cylinder { .. } => [v3("base"), vec!["radius".into(), "height".into()]].concat(),
        Shape::Sphere { .. } => [v3("center"), vec!["radius".into()]].concat(),
        Shape::Step { data: Some(d), .. } if d.sheet => [vec!["scale".into()], v3("offset"), vec!["thickness".into()]].concat(),
        Shape::Stl { .. } | Shape::Step { .. } => [vec!["scale".into()], v3("offset")].concat(),
        Shape::Pcb { .. } => v3("offset"),
        Shape::Plate { .. } => [v3("origin"), v3("u"), v3("v"), vec!["thickness".into()]].concat(),
        Shape::CylShell { .. } => [v3("base"), ["radius", "length", "start_deg", "span_deg", "thickness"].map(String::from).to_vec()].concat(),
    }
}

fn load_fields(l: &Load) -> Vec<String> {
    let v3 = |n: &str| ["x", "y", "z"].iter().map(|c| format!("{n}.{c}")).collect::<Vec<_>>();
    match l {
        Load::Displacement { .. } => vec!["x".into(), "y".into(), "z".into()],
        Load::Force { .. } => v3("vector"),
        Load::Pressure { .. } => vec!["value_mpa".into()],
        Load::Gravity { .. } => v3("acceleration"),
        Load::Temperature { .. } | Load::HeatFlux { .. } | Load::HeatGeneration { .. } | Load::Voltage { .. } | Load::Current { .. } => vec!["value".into()],
        Load::Convection { .. } => vec!["coefficient".into(), "ambient".into()],
        Load::Radiation { .. } => vec!["emissivity".into(), "ambient".into()],
        Load::Coil { .. } => vec!["current_density".into()],
        Load::Magnet { .. } => v3("remanence"),
        Load::Inlet { .. } => vec!["velocity".into()],
        Load::Outlet { .. } => vec!["pressure".into()],
        Load::BoltPretension { force_n, adjustment_mm, .. } => {
            if force_n.is_some() { vec!["force_n".into()] } else if adjustment_mm.is_some() { vec!["adjustment_mm".into()] } else { vec![] }
        }
        Load::Spring { .. } => vec!["stiffness_n_per_mm".into(), "preload_n".into()],
        Load::RemoteForce { .. } => v3("force").into_iter().chain(v3("moment")).collect(),
        Load::RemoteDisplacement { .. } => vec!["x".into(), "y".into(), "z".into(), "rx".into(), "ry".into(), "rz".into()],
        Load::PointMass { .. } => vec!["mass_kg".into()],
        _ => vec![],
    }
}

/// Every numeric target in the model, with its current value.
pub fn list_targets(model: &Model) -> Vec<(String, f64)> {
    let mut out: Vec<(String, f64)> = model.cad.iter().flat_map(|c| &c.values).map(|(k, v)| (format!("{}{k}", crate::cad::PREFIX), *v)).collect();
    if model.motor.is_some() {
        for f in crate::motor::spec::NUMERIC {
            let t = format!("{MOTOR}{f}");
            if let Ok(v) = get_value(model, &t) {
                out.push((t, v));
            }
        }
    }
    for b in &model.bodies {
        for f in shape_fields(&b.shape) {
            let t = format!("{}.{f}", b.name);
            if let Ok(v) = get_value(model, &t) {
                out.push((t, v));
            }
        }
    }
    for l in &model.loads {
        for f in load_fields(&l.load) {
            let t = format!("load{}.{f}", l.id);
            out.push((t.clone(), get_value(model, &t).unwrap_or(0.0)));
        }
    }
    out.push(("element_size".into(), model.element_size.unwrap_or_else(|| mesh::auto_size(&model.bodies, model.mesh_with_enclosure()))));
    out
}

/// JSON path (into the serialized model) for a readable target.
fn path_of(model: &Model, target: &str) -> Result<Vec<Value>> {
    let t = target.trim();
    if t.eq_ignore_ascii_case("element_size") {
        return Ok(vec![json!("element_size")]);
    }
    if let (Some(k), Some(link)) = (t.strip_prefix(crate::cad::PREFIX), &model.cad) {
        if !link.values.contains_key(k) {
            bail!("the linked part has no parameter '{k}'; it has: {}", link.values.keys().cloned().collect::<Vec<_>>().join(", "));
        }
        return Ok(vec![json!("cad"), json!("values"), json!(k)]);
    }
    if let (Some(f), Some(_)) = (t.strip_prefix(MOTOR), &model.motor) {
        if !crate::motor::spec::NUMERIC.contains(&f) {
            bail!("the motor has no numeric field '{f}'; it has: {}", crate::motor::spec::NUMERIC.join(", "));
        }
        return Ok(vec![json!("motor"), json!(f)]);
    }
    let comp = |s: &str| -> Option<usize> {
        match s {
            "x" | "0" => Some(0),
            "y" | "1" => Some(1),
            "z" | "2" => Some(2),
            _ => None,
        }
    };
    let parts: Vec<&str> = t.split('.').collect();
    if let Some(id) = parts[0].strip_prefix("load").and_then(|n| n.trim_start_matches('#').parse::<u32>().ok()) {
        let j = model.loads.iter().position(|l| l.id == id).ok_or_else(|| anyhow!("no load with id {id}"))?;
        let field = parts.get(1).ok_or_else(|| anyhow!("target '{t}' needs a field, e.g. load{id}.vector.z"))?;
        if !load_fields(&model.loads[j].load).iter().any(|f| f.split('.').next() == Some(*field)) {
            bail!("load {id} ({}) has no numeric field '{field}'; options: {:?}", model.loads[j].load.label(), load_fields(&model.loads[j].load));
        }
        let mut p = vec![json!("loads"), json!(j), json!(field)];
        if let Some(c) = parts.get(2) {
            p.push(json!(comp(c).ok_or_else(|| anyhow!("component must be x, y or z"))?));
        }
        return Ok(p);
    }
    let i = model.bodies.iter().position(|b| b.name.eq_ignore_ascii_case(parts[0])).ok_or_else(|| {
        anyhow!("'{}' is not a body, load (loadN) or element_size; bodies: {:?}", parts[0], model.bodies.iter().map(|b| b.name.clone()).collect::<Vec<_>>())
    })?;
    let field = parts.get(1).ok_or_else(|| anyhow!("target '{t}' needs a field, e.g. {}.size.z", parts[0]))?;
    let fields = shape_fields(&model.bodies[i].shape);
    if !fields.iter().any(|f| f.split('.').next() == Some(*field)) {
        bail!("body '{}' has no field '{field}'; options: {fields:?}", model.bodies[i].name);
    }
    let mut p = vec![json!("bodies"), json!(i), json!("shape"), json!(field)];
    if let Some(c) = parts.get(2) {
        p.push(json!(comp(c).ok_or_else(|| anyhow!("component must be x, y or z"))?));
    }
    Ok(p)
}

fn walk<'a>(v: &'a mut Value, path: &[Value]) -> Option<&'a mut Value> {
    let mut cur = v;
    for k in path {
        cur = match k {
            Value::String(s) => cur.get_mut(s.as_str())?,
            Value::Number(n) => cur.get_mut(n.as_u64()? as usize)?,
            _ => return None,
        };
    }
    Some(cur)
}

pub fn get_value(model: &Model, target: &str) -> Result<f64> {
    let path = path_of(model, target)?;
    let mut v = serde_json::to_value(model)?;
    walk(&mut v, &path).and_then(|x| x.as_f64()).ok_or_else(|| anyhow!("target '{target}' has no numeric value"))
}

/// Copy of `model` with the parameters set to `values`.
pub fn apply(model: &Model, params: &[Parameter], values: &[f64]) -> Result<Model> {
    let mut m = set_values(model, params, values)?;
    if m.cad != model.cad {
        build_cad(&mut m, None, &fem::NEVER_CANCEL)?;
    }
    Ok(m)
}

/// Build the linked CAD part with the values the model asks for; with a folder, also write it there.
pub fn build_cad(m: &mut Model, dir: Option<&std::path::Path>, cancel: &AtomicBool) -> Result<Vec<std::path::PathBuf>> {
    let link = m.cad.clone().ok_or_else(|| anyhow!("no CAD part is linked"))?;
    let built = link.build(&link.values, cancel)?;
    let files = match dir {
        Some(d) => link.export(&built, d)?,
        None => vec![],
    };
    crate::cad::install(m, &built, dir, cancel)?;
    if let Some(l) = &mut m.cad {
        l.values = built.values;
    }
    Ok(files)
}

/// Copy of the model with the numbers changed; a linked CAD part still has its old shape.
pub fn set_values(model: &Model, params: &[Parameter], values: &[f64]) -> Result<Model> {
    let mut v = serde_json::to_value(model)?;
    for (p, x) in params.iter().zip(values) {
        let path = path_of(model, &p.target)?;
        let slot = walk(&mut v, &path).ok_or_else(|| anyhow!("cannot set '{}'", p.target))?;
        *slot = json!(x);
    }
    let mut m: Model = serde_json::from_value(v).context("applying parameters")?;
    // STL / STEP data is not serialized: carry it over, reloading/translating when scale/offset changed
    for (nb, ob) in m.bodies.iter_mut().zip(&model.bodies) {
        match (&mut nb.shape, &ob.shape) {
            (Shape::Stl { path, scale, offset, data }, Shape::Stl { scale: os, offset: oo, data: od, .. }) => {
                *data = if scale == os && offset == oo { od.clone() } else { Some(Arc::new(load_stl(path, *scale, *offset)?)) };
            }
            (
                Shape::Step { path, part_index, scale, offset, data, .. },
                Shape::Step { scale: os, offset: oo, data: od, .. },
            ) => {
                *data = if scale == os && offset == oo {
                    od.clone()
                } else if scale == os {
                    od.as_ref().map(|d| Arc::new(d.translated([offset[0] - oo[0], offset[1] - oo[1], offset[2] - oo[2]])))
                } else {
                    Some(Arc::new(crate::step::load_step_part(path, *part_index, *scale, *offset)?))
                };
            }
            _ => {}
        }
    }
    Ok(m)
}

// ------------------------------------------------------------------ responses

/// Responses that make sense for the model's current analysis.
pub fn suggested_responses(model: &Model) -> Vec<String> {
    use crate::model::AnalysisType::*;
    let mut r = vec!["mass".to_string(), "volume".into()];
    let k = model.analysis.kind;
    if k == Motor {
        r.pop(); // a section has no volume
    }
    let f = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    r.extend(match k {
        StaticStructural | TransientStructural | NonlinearStructural | ThermalStress => f(&["max:von_mises", "min:safety_factor", "max:total_deformation", "min:deformation_z", "max:max_principal", "max:hoop_stress", "min:radial_stress", "max:axial_stress"]),
        DropTest => f(&["max:von_mises", "min:safety_factor", "quantity:Highest force on the floor", "quantity:Permanent bending", "quantity:Highest plastic strain"]),
        Modal => f(&["frequency:1", "frequency:2", "frequency:3"]),
        LinearBuckling => f(&["load_multiplier:1", "max:von_mises"]),
        HarmonicResponse => f(&["quantity:Peak displacement amplitude", "quantity:Peak response frequency", "max:von_mises"]),
        ResponseSpectrum => f(&["max:total_deformation", "max:von_mises", "quantity:Cumulative effective mass"]),
        RandomVibration => f(&["quantity:3σ max displacement", "quantity:3σ max von Mises", "quantity:Zero-crossing frequency"]),
        SteadyThermal | TransientThermal => f(&["max:temperature", "min:temperature", "max:heat_flux"]),
        Electrostatic => f(&["quantity:Capacitance (from energy)", "max:electric_field"]),
        CurrentFlow | ThermalElectric => f(&["quantity:Resistance", "quantity:Total Joule heating power", "max:current_density", "max:temperature"]),
        Magnetostatic => f(&["quantity:Peak |B| in solids", "quantity:Stored magnetic energy", "max:magnetic_flux_density"]),
        EddyCurrent => f(&["quantity:Eddy-current loss", "quantity:Coil inductance factor A_L", "quantity:Coil AC resistance factor", "max:current_density"]),
        InductionHeating => f(&["max:temperature", "min:temperature", "quantity:Eddy-current loss", "quantity:Temperature spread"]),
        FullWaveEm => f(&["quantity:Absorbed power", "quantity:Absorbed fraction", "max:electric_field", "max:absorbed_power"]),
        BroadbandEm => f(&["quantity:Minimum |S11|", "quantity:Worst emission margin", "max:electric_field"]),
        MicrowaveHeating => f(&["max:temperature", "min:temperature", "quantity:Absorbed power", "quantity:Temperature spread"]),
        ConjugateHeatTransfer => f(&["max:temperature", "quantity:Heat carried away by the flow", "max:velocity", "quantity:Inlet pressure"]),
        Motor => f(&["quantity:Average torque", "quantity:Cogging torque", "quantity:Torque ripple", "quantity:Torque constant", "quantity:Copper loss", "quantity:Efficiency", "quantity:Back-EMF, first harmonic"]),
        Fluid => f(&["quantity:Force on solids X (drag)", "max:velocity", "max:fluid_pressure"]),
    });
    for l in model.loads.iter().filter(|l| l.load.is_support()) {
        r.push(format!("reaction:{}", l.id));
    }
    r
}

/// Extract a response from a solved design (summary JSON from Results::summary).
pub fn response(summary: &Value, mass: f64, volume_mm3: f64, key: &str) -> Result<f64> {
    let k = key.trim();
    let bad = || anyhow!("unknown response '{k}' (e.g. mass, max:von_mises, min:safety_factor, frequency:1, load_multiplier:1, reaction:1, quantity:<name>)");
    if k == "mass" {
        return Ok(mass);
    }
    if k == "volume" {
        return Ok(volume_mm3);
    }
    let (kind, rest) = k.split_once(':').ok_or_else(bad)?;
    match kind {
        "max" | "min" => summary["fields"][rest][kind].as_f64().ok_or_else(|| anyhow!("field '{rest}' is not in the results of this analysis")),
        "frequency" | "load_multiplier" => {
            let i: usize = rest.parse().map_err(|_| bad())?;
            let key = if kind == "frequency" { "frequency_hz" } else { "load_multiplier" };
            summary["modes"].get(i.saturating_sub(1)).and_then(|m| m[key].as_f64()).ok_or_else(|| anyhow!("no {kind} for mode {i}"))
        }
        "quantity" => summary["quantities"]
            .as_array()
            .and_then(|q| q.iter().find(|x| x["name"].as_str().is_some_and(|n| n.to_lowercase().starts_with(&rest.to_lowercase()))))
            .and_then(|x| x["value"].as_f64())
            .ok_or_else(|| anyhow!("quantity '{rest}' not reported by this analysis")),
        "reaction" => {
            let (id, comp) = match rest.split_once(':') {
                Some((a, b)) => (a, Some(b)),
                None => (rest, None),
            };
            let id: u64 = id.parse().map_err(|_| bad())?;
            let r = summary["reactions"].as_array().and_then(|a| a.iter().find(|x| x["load_id"].as_u64() == Some(id))).ok_or_else(|| anyhow!("no reaction for load {id}"))?;
            match comp {
                None => r["magnitude_n"].as_f64().or_else(|| r["heat_flow_w"].as_f64()).or_else(|| r["current_a"].as_f64()).ok_or_else(bad),
                Some(c) => {
                    let idx = match c {
                        "x" => 0,
                        "y" => 1,
                        "z" => 2,
                        _ => return Err(bad()),
                    };
                    r["force_n"][idx].as_f64().ok_or_else(bad)
                }
            }
        }
        _ => Err(bad()),
    }
}

/// Solve one design and return its responses.
pub fn evaluate(model: &Model, responses: &[String]) -> Result<Vec<Option<f64>>> {
    evaluate_with(model, responses, &fem::NEVER_CANCEL)
}

/// Mass [kg] and volume [mm³] of a model with a linked CAD part, from the shapes themselves. The mesh is
/// about 1 % off, which hides small changes of a dimension. None when bodies overlap or cut each other.
fn cad_size(model: &Model, meshed: f64) -> Option<(f64, f64)> {
    model.cad.as_ref()?;
    let (mut mass, mut volume) = (0.0, 0.0);
    for b in model.bodies.iter().filter(|b| b.role.is_solid()) {
        if b.op != crate::geometry::Op::Add {
            return None;
        }
        let v = b.shape.volume()?;
        volume += v;
        mass += v * 1e-9 * model.materials().iter().find(|m| m.name == b.material)?.density;
    }
    ((volume - meshed).abs() < 0.06 * meshed).then_some((mass, volume))
}

pub(crate) fn evaluate_detail_with(model: &Model, responses: &[String], cancel: &AtomicBool) -> Result<(usize, usize, Vec<Option<f64>>)> {
    if model.analysis.kind == crate::model::AnalysisType::Motor {
        let spec = model.motor.as_ref().ok_or_else(|| anyhow!("no motor yet; describe it with set_motor"))?;
        let r = crate::motor::run::run(spec, &model.materials(), fem::Progress::cancel_only(cancel))?;
        let (sum, mass) = (r.summary(), r.get("Active mass").unwrap_or(f64::NAN));
        return Ok((r.mesh.tris.len(), r.mesh.nodes.len(), responses.iter().map(|k| if k.trim() == "volume" { None } else { response(&sum, mass, 0.0, k).ok() }).collect()));
    }
    let h = model.element_size.unwrap_or_else(|| mesh::auto_size(&model.bodies, model.mesh_with_enclosure()));
    let m = mesh::build_for_cancellable(model, h, mesh::max_cells_for(model), cancel)?;
    let res = fem::solve(model, &m, fem::Progress::cancel_only(cancel))?;
    let sum = res.summary(&m);
    let (mass, volume) = cad_size(model, m.volume_mm3()).unwrap_or((res.info.mass_kg, m.volume_mm3()));
    let vals = responses.iter().map(|k| response(&sum, mass, volume, k).ok()).collect();
    Ok((res.info.elements.max(m.elems.len()), res.info.dofs.max(m.nodes.len()), vals))
}

fn evaluate_with(model: &Model, responses: &[String], cancel: &AtomicBool) -> Result<Vec<Option<f64>>> {
    Ok(evaluate_detail_with(model, responses, cancel)?.2)
}

fn validate(model: &Model, params: &[Parameter]) -> Result<()> {
    if params.is_empty() {
        bail!("add at least one parameter");
    }
    for p in params {
        path_of(model, &p.target)?;
        if !(p.max > p.min) {
            bail!("parameter '{}': max must be greater than min", p.target);
        }
        if p.target.trim().strip_prefix(MOTOR).is_some_and(|f| crate::motor::spec::COUNTS.contains(&f)) && p.min.ceil() > p.max.floor() {
            bail!("parameter '{}' is a whole number; none lies between {} and {}", p.target, p.min, p.max);
        }
        if p.target.eq_ignore_ascii_case("element_size") && p.min <= 0.0 {
            bail!("element_size must be positive");
        }
        if let Some(r) = p.round_to {
            if !(r > 0.0) || !r.is_finite() {
                bail!("parameter '{}': round_to must be positive", p.target);
            }
            if !(p.allowed(p.max) > p.allowed(p.min)) || p.allowed(p.min) < p.min - 1e-9 {
                bail!("parameter '{}': fewer than two multiples of {r} lie between {} and {}", p.target, p.min, p.max);
            }
        }
    }
    Ok(())
}

pub type StudyProg<'a> = fem::Progress<'a>;

/// Geometry is meshed with cubes, so dimensions effectively change in whole-element steps.
fn snap_note(model: &Model, params: &[Parameter]) -> String {
    let geometric = model.analysis.kind != crate::model::AnalysisType::Motor && params.iter().any(|p| !p.target.starts_with("load") && !p.target.eq_ignore_ascii_case("element_size"));
    if !geometric || model.mesh_fitted() {
        return String::new();
    }
    let h = model.element_size.unwrap_or_else(|| mesh::auto_size(&model.bodies, model.mesh_with_enclosure()));
    format!(". Note: dimensions are meshed in whole elements of {} mm, so nearby values can give identical results; use a smaller element size for finer steps", crate::results::float(h))
}

fn eval_run(model: &Model, params: &[Parameter], values: Vec<f64>, responses: &[String], phase: &str, cancel: &AtomicBool) -> Result<Run> {
    let design = || {
        let mut m = set_values(model, params, &values)?;
        if m.cad != model.cad {
            build_cad(&mut m, None, cancel)?;
        }
        evaluate_with(&m, responses, cancel)
    };
    match design() {
        Ok(r) => Ok(Run { values, responses: r, feasible: true, error: None, phase: phase.into() }),
        Err(e) if e.is::<fem::Cancelled>() => Err(e),
        Err(e) => Ok(Run { values, responses: vec![None; responses.len()], feasible: false, error: Some(format!("{e:#}")), phase: phase.into() }),
    }
}

/// Combine a sampler's built-in seed with the user's: 0 keeps the built-in samples.
fn mix(base: u64, seed: u64) -> u64 {
    match base ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) {
        0 => base, // xorshift would stay at 0
        s => s,
    }
}

/// Latin-hypercube samples in [0,1]^n (deterministic).
fn lhs(n: usize, m: usize, seed: u64) -> Vec<Vec<f64>> {
    let mut s = seed;
    let mut rnd = move || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut cols: Vec<Vec<f64>> = (0..n)
        .map(|_| {
            let mut c: Vec<f64> = (0..m).map(|i| (i as f64 + 0.5) / m as f64).collect();
            for i in (1..m).rev() {
                let j = (rnd() * (i + 1) as f64) as usize;
                c.swap(i, j.min(i));
            }
            c
        })
        .collect();
    (0..m).map(|i| cols.iter_mut().map(|c| c[i]).collect()).collect()
}

fn denorm(params: &[Parameter], u: &[f64]) -> Vec<f64> {
    params.iter().zip(u).map(|(p, x)| p.allowed(p.min + (p.max - p.min) * x.clamp(0.0, 1.0))).collect()
}

/// An automatic element size follows the size of the model. With a CAD part it stays the same for every
/// design, so that a coarser mesh is not taken for a better part.
fn fixed_mesh(model: &Model, params: &[Parameter]) -> Model {
    let mut m = model.clone();
    if m.element_size.is_none() && params.iter().any(|p| p.target.trim().starts_with(crate::cad::PREFIX)) {
        m.element_size = Some(mesh::auto_size(&m.bodies, m.mesh_with_enclosure()));
    }
    m
}

/// Nothing to learn from more designs when none can be built or solved.
fn all_failed(runs: &[Run]) -> Result<()> {
    if !runs.is_empty() && runs.iter().all(|r| r.error.is_some()) {
        bail!("none of the first {} designs could be solved. The first one: {}", runs.len(), runs[0].error.as_deref().unwrap_or(""));
    }
    Ok(())
}

/// Parameter study: full grid (≤ 400 designs) or Latin hypercube with `samples` designs.
pub fn parameter_study(model: &Model, params: Vec<Parameter>, responses: Vec<String>, samples: Option<usize>, seed: u64, prog: StudyProg) -> Result<Study> {
    validate(model, &params)?;
    let model = &fixed_mesh(model, &params);
    if responses.is_empty() {
        bail!("add at least one response (e.g. max:von_mises)");
    }
    let t0 = std::time::Instant::now();
    let designs: Vec<Vec<f64>> = match samples {
        Some(m) => lhs(params.len(), m.clamp(2, 400), mix(0x5EED, seed)).into_iter().map(|u| denorm(&params, &u)).collect(),
        None => {
            let steps: Vec<usize> = params.iter().map(|p| p.steps.unwrap_or(if params.len() == 1 { 6 } else { 4 }).clamp(2, 50)).collect();
            let total: usize = steps.iter().product();
            if total > 400 {
                bail!("{total} designs is too many for a grid; reduce steps or use samples (Latin hypercube)");
            }
            let mut out = Vec::with_capacity(total);
            for mut k in 0..total {
                let mut u = Vec::new();
                for &s in &steps {
                    u.push((k % s) as f64 / (s - 1) as f64);
                    k /= s;
                }
                // rounding can make neighbours equal
                let d = denorm(&params, &u);
                if !out.contains(&d) {
                    out.push(d);
                }
            }
            out
        }
    };
    let mut runs = Vec::new();
    let n = designs.len();
    for (i, d) in designs.into_iter().enumerate() {
        prog.report(i as f64 / n as f64, &format!("design {}/{n}", i + 1))?;
        runs.push(eval_run(model, &params, d, &responses, "doe", prog.cancel)?);
    }
    let ok = runs.iter().filter(|r| r.error.is_none()).count();
    Ok(Study {
        kind: "parameter_study".into(),
        message: format!("{ok} of {n} designs solved{}", snap_note(model, &params)),
        parameters: params,
        responses,
        runs,
        seconds: t0.elapsed().as_secs_f64(),
        ..Default::default()
    })
}

fn violation(c: &[Constraint], vals: &[Option<f64>], offset: usize) -> Option<f64> {
    let mut v = 0.0;
    for (i, ct) in c.iter().enumerate() {
        let x = vals[offset + i]?;
        let scale = ct.value.abs().max(1e-12);
        let g = match ct.op.as_str() {
            "<=" | "<" => (x - ct.value) / scale,
            _ => (ct.value - x) / scale,
        };
        v += g.max(0.0).powi(2);
    }
    Some(v)
}

/// Design optimization with constraints.
pub fn optimize(model: &Model, params: Vec<Parameter>, objective: Objective, constraints: Vec<Constraint>, max_evals: usize, seed: u64, prog: StudyProg) -> Result<Study> {
    validate(model, &params)?;
    let model = &fixed_mesh(model, &params);
    for c in &constraints {
        if !matches!(c.op.as_str(), "<=" | ">=" | "<" | ">") {
            bail!("constraint operator must be <= or >=");
        }
    }
    let sign = match objective.goal.as_str() {
        "minimize" | "min" => 1.0,
        "maximize" | "max" => -1.0,
        g => bail!("goal must be minimize or maximize (got '{g}')"),
    };
    let t0 = std::time::Instant::now();
    let n = params.len();
    let budget = max_evals.clamp(n + 3, 400);
    let mut responses = vec![objective.response.clone()];
    responses.extend(constraints.iter().map(|c| c.response.clone()));
    let mut runs: Vec<Run> = Vec::new();
    let mut scale = None::<f64>;

    // merit: objective (normalised) + quadratic constraint penalty
    let merit = |run: &Run, scale: f64| -> f64 {
        match (run.responses[0], violation(&constraints, &run.responses, 1)) {
            (Some(o), Some(v)) => sign * o / scale + 1e3 * v,
            _ => f64::INFINITY,
        }
    };
    let mut cache: Vec<(Vec<f64>, f64)> = Vec::new();
    let mut eval = |u: &[f64], phase: &str, runs: &mut Vec<Run>, scale: &mut Option<f64>| -> Result<f64> {
        let mut u: Vec<f64> = u.iter().map(|x| x.clamp(0.0, 1.0)).collect();
        if params.iter().any(|p| p.round_to.is_some()) {
            u = norm_values(&params, &denorm(&params, &u));
        }
        if let Some((_, f)) = cache.iter().find(|(c, _)| c.iter().zip(&u).all(|(a, b)| (a - b).abs() < 1e-9)) {
            return Ok(*f);
        }
        let i = runs.len();
        prog.report(i as f64 / budget as f64, &format!("design {}/{budget}", i + 1))?;
        let mut run = eval_run(model, &params, denorm(&params, &u), &responses, phase, prog.cancel)?;
        run.feasible = run.error.is_none() && run.responses[0].is_some_and(|v| v.is_finite()) && violation(&constraints, &run.responses, 1).is_some_and(|v| v <= 1e-9);
        if scale.is_none()
            && let Some(o) = run.responses[0] {
                *scale = Some(o.abs().max(1e-12));
            }
        let f = merit(&run, scale.unwrap_or(1.0));
        runs.push(run);
        cache.push((u, f));
        Ok(f)
    };

    // 1. exploration
    let m0 = (2 * n + 2).max(5).min(budget / 2).max(2);
    let mut best: (Vec<f64>, f64) = (vec![0.5; n], f64::INFINITY);
    for u in lhs(n, m0, mix(0xC0FFEE, seed)) {
        let f = eval(&u, "doe", &mut runs, &mut scale)?;
        if f < best.1 {
            best = (u, f);
        }
    }
    all_failed(&runs)?;
    // 2. bounded Nelder–Mead from the best sample
    let mut simplex: Vec<(Vec<f64>, f64)> = vec![best.clone()];
    for i in 0..n {
        let mut u = best.0.clone();
        u[i] = if u[i] + 0.2 <= 1.0 { u[i] + 0.2 } else { u[i] - 0.2 };
        let f = eval(&u, "search", &mut runs, &mut scale)?;
        simplex.push((u, f));
    }
    // rounded parameters can lead back to known designs, which cost nothing: bound the steps too
    let mut steps = 0;
    while runs.len() < budget && steps < 4 * budget {
        steps += 1;
        simplex.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
        let size: f64 = simplex.iter().skip(1).map(|(u, _)| u.iter().zip(&simplex[0].0).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)).fold(0.0, f64::max);
        if size < 2e-3 {
            break;
        }
        let worst = simplex[n].clone();
        let centroid: Vec<f64> = (0..n).map(|k| simplex[..n].iter().map(|(u, _)| u[k]).sum::<f64>() / n as f64).collect();
        let pt = |t: f64| -> Vec<f64> { centroid.iter().zip(&worst.0).map(|(c, w)| (c + t * (c - w)).clamp(0.0, 1.0)).collect() };
        let xr = pt(1.0);
        let fr = eval(&xr, "search", &mut runs, &mut scale)?;
        if fr < simplex[0].1 {
            let xe = pt(2.0);
            let fe = if runs.len() < budget { eval(&xe, "search", &mut runs, &mut scale)? } else { f64::INFINITY };
            simplex[n] = if fe < fr { (xe, fe) } else { (xr, fr) };
        } else if fr < simplex[n - 1].1 {
            simplex[n] = (xr, fr);
        } else {
            let xc = pt(if fr < worst.1 { 0.5 } else { -0.5 });
            let fc = eval(&xc, "search", &mut runs, &mut scale)?;
            if fc < worst.1.min(fr) {
                simplex[n] = (xc, fc);
            } else {
                // shrink towards the best
                let b = simplex[0].0.clone();
                for j in 1..=n {
                    if runs.len() >= budget {
                        break;
                    }
                    let u: Vec<f64> = simplex[j].0.iter().zip(&b).map(|(x, y)| y + 0.5 * (x - y)).collect();
                    let f = eval(&u, "search", &mut runs, &mut scale)?;
                    simplex[j] = (u, f);
                }
            }
        }
    }

    // best feasible design (or least-violating one)
    let s = scale.unwrap_or(1.0);
    let best_idx = runs
        .iter()
        .enumerate()
        .filter(|(_, r)| r.feasible)
        .min_by(|a, b| (sign * a.1.responses[0].unwrap()).total_cmp(&(sign * b.1.responses[0].unwrap())))
        .map(|(i, _)| i)
        .or_else(|| runs.iter().enumerate().min_by(|a, b| merit(a.1, s).partial_cmp(&merit(b.1, s)).unwrap_or(std::cmp::Ordering::Equal)).map(|(i, _)| i));
    let feasible = best_idx.is_some_and(|i| runs[i].feasible);
    let message = match best_idx {
        Some(i) => {
            let vals: Vec<String> = params.iter().zip(&runs[i].values).map(|(p, v)| format!("{} = {}", p.target, crate::results::float(*v))).collect();
            format!(
                "{} design after {} evaluations: {} → {} = {}",
                if feasible { "Best feasible" } else { "No design met every constraint; least-violating" },
                runs.len(),
                vals.join(", "),
                objective.response,
                runs[i].responses[0].map(crate::results::float).map(|v| v.to_string()).unwrap_or("?".into())
            ) + &snap_note(model, &params)
        }
        None => "no design could be evaluated".into(),
    };
    Ok(Study {
        kind: "optimization".into(),
        parameters: params,
        responses,
        objective: Some(objective),
        constraints,
        runs,
        best: best_idx,
        message,
        seconds: t0.elapsed().as_secs_f64(),
        ..Default::default()
    })
}

// ------------------------------------------------------------------ surrogates

/// Gaussian-process response surfaces fitted to a study's solved designs.
pub struct SurrogateSet {
    pub parameters: Vec<Parameter>,
    pub responses: Vec<String>,
    /// one GP per response (None when fewer than 3 designs have that response)
    pub gps: Vec<Option<crate::surrogate::Gp>>,
    pub n_runs: usize,
}

fn norm_values(params: &[Parameter], v: &[f64]) -> Vec<f64> {
    params.iter().zip(v).map(|(p, x)| (x - p.min) / (p.max - p.min)).collect()
}

pub fn fit_surrogates(st: &Study) -> Result<SurrogateSet> {
    if st.kind == "topology" || st.parameters.is_empty() {
        bail!("surrogates need a parameter study or optimization (run_parameter_study / optimize_design / surrogate_optimize) first");
    }
    let mut gps = Vec::new();
    for ri in 0..st.responses.len() {
        let pts: Vec<(Vec<f64>, f64)> = st
            .runs
            .iter()
            .filter(|r| r.error.is_none())
            .filter_map(|r| r.responses.get(ri).copied().flatten().map(|y| (norm_values(&st.parameters, &r.values), y)))
            .filter(|(_, y)| y.is_finite())
            .collect();
        // drop duplicate designs (keep the first)
        let mut x: Vec<Vec<f64>> = Vec::new();
        let mut y = Vec::new();
        for (u, v) in pts {
            if !x.iter().any(|w| w.iter().zip(&u).all(|(a, b)| (a - b).abs() < 1e-9)) {
                x.push(u);
                y.push(v);
            }
        }
        gps.push(if x.len() >= 3 { Some(crate::surrogate::Gp::fit(x, &y)?) } else { None });
    }
    Ok(SurrogateSet { parameters: st.parameters.clone(), responses: st.responses.clone(), gps, n_runs: st.runs.len() })
}

impl SurrogateSet {
    /// (mean, std) per response for real parameter values.
    pub fn predict(&self, values: &[f64]) -> Vec<Option<(f64, f64)>> {
        let u = norm_values(&self.parameters, values);
        self.gps.iter().map(|g| g.as_ref().map(|g| g.predict(&u))).collect()
    }
}

/// Bayesian (surrogate-based) optimisation: Gaussian processes on the objective and every
/// constraint, next design = argmax expected improvement × probability of feasibility, each
/// proposal verified with a real solve. `prior` runs (same parameters) are reused.
pub fn surrogate_optimize(model: &Model, params: Vec<Parameter>, objective: Objective, constraints: Vec<Constraint>, max_solves: usize, prior: Vec<Run>, seed: u64, prog: StudyProg) -> Result<Study> {
    use crate::surrogate::{Gp, big_phi, expected_improvement, nelder_mead};
    validate(model, &params)?;
    let model = &fixed_mesh(model, &params);
    for c in &constraints {
        if !matches!(c.op.as_str(), "<=" | ">=" | "<" | ">") {
            bail!("constraint operator must be <= or >=");
        }
    }
    let sign = match objective.goal.as_str() {
        "minimize" | "min" => 1.0,
        "maximize" | "max" => -1.0,
        g => bail!("goal must be minimize or maximize (got '{g}')"),
    };
    let t0 = std::time::Instant::now();
    let n = params.len();
    let mut responses = vec![objective.response.clone()];
    responses.extend(constraints.iter().map(|c| c.response.clone()));
    let budget = max_solves.clamp(2, 200);
    let mut runs: Vec<Run> = prior;
    let mut solved = 0usize;
    let feasible = |r: &Run| r.error.is_none() && violation(&constraints, &r.responses, 1).is_some_and(|v| v <= 1e-9);
    let solve = |u: &[f64], phase: &str, runs: &mut Vec<Run>, solved: &mut usize| -> Result<()> {
        prog.report(*solved as f64 / budget as f64, &format!("verifying design {}/{budget} with a real solve", *solved + 1))?;
        let mut r = eval_run(model, &params, denorm(&params, u), &responses, phase, prog.cancel)?;
        r.feasible = feasible(&r);
        runs.push(r);
        *solved += 1;
        Ok(())
    };
    let known = |runs: &[Run], u: &[f64]| {
        let u = norm_values(&params, &denorm(&params, u));
        runs.iter().any(|r| norm_values(&params, &r.values).iter().zip(&u).all(|(a, b)| (a - b).abs() < 1e-3))
    };
    // initial design if there is too little data
    let ok_runs = |runs: &Vec<Run>| runs.iter().filter(|r| r.error.is_none()).count();
    if ok_runs(&runs) < n + 2 {
        let m0 = (2 * n + 2).min(budget.saturating_sub(1)).max(2);
        for u in lhs(n, m0, mix(0xBA7E5, seed)) {
            if solved >= budget {
                break;
            }
            if !known(&runs, &u) {
                solve(&u, "doe", &mut runs, &mut solved)?;
            }
        }
        all_failed(&runs)?;
    }
    let mut note = String::new();
    while solved < budget {
        // fit surrogates to every verified design
        let data: Vec<&Run> = runs.iter().filter(|r| r.error.is_none() && r.responses.iter().all(|v| v.is_some())).collect();
        if data.len() < 3 {
            let Some(u) = lhs(n, 64, mix(0xF00D + solved as u64, seed)).into_iter().find(|u| !known(&runs, u)) else { break };
            solve(&u, "doe", &mut runs, &mut solved)?;
            continue;
        }
        let x: Vec<Vec<f64>> = data.iter().map(|r| norm_values(&params, &r.values)).collect();
        let fobj = Gp::fit(x.clone(), &data.iter().map(|r| sign * r.responses[0].unwrap()).collect::<Vec<_>>())?;
        let fcon: Vec<Gp> = (0..constraints.len()).map(|k| Gp::fit(x.clone(), &data.iter().map(|r| r.responses[k + 1].unwrap()).collect::<Vec<_>>())).collect::<Result<_>>()?;
        let best_feasible = data.iter().filter(|r| feasible(r)).map(|r| sign * r.responses[0].unwrap()).fold(f64::INFINITY, f64::min);
        // stay away from where a design could not be built or solved
        let failed: Vec<Vec<f64>> = runs.iter().filter(|r| r.error.is_some()).map(|r| norm_values(&params, &r.values)).collect();
        let acq = |u: &[f64]| -> f64 {
            let mut pof: f64 = failed.iter().map(|f| 1.0 - (-f.iter().zip(u).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / 0.02).exp()).product();
            for (c, g) in constraints.iter().zip(&fcon) {
                let (m, s) = g.predict(u);
                let s = s.max(1e-12);
                pof *= match c.op.as_str() {
                    "<=" | "<" => big_phi((c.value - m) / s),
                    _ => big_phi((m - c.value) / s),
                };
            }
            if best_feasible.is_finite() {
                let (m, s) = fobj.predict(u);
                expected_improvement(m, s, best_feasible) * pof
            } else {
                pof
            }
        };
        // candidates: space-filling set, then local refinement of the best few
        let mut cands: Vec<(Vec<f64>, f64)> = lhs(n, 1500, mix(0xACE + solved as u64, seed)).into_iter().map(|u| {
            let a = acq(&u);
            (u, a)
        }).collect();
        cands.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
        let mut best = cands[0].clone();
        for c in cands.iter().take(3) {
            let (u, f) = nelder_mead(&|u: &[f64]| -acq(u), &c.0, 0.05, 0.0, 1.0, 120 * n);
            if -f > best.1 {
                best = (u, -f);
            }
        }
        let scale = if best_feasible.is_finite() { best_feasible.abs().max(1e-12) } else { 1.0 };
        if best_feasible.is_finite() && best.1 < 1e-7 * scale {
            note = format!(" Converged: expected improvement below 1e-7 after {solved} solves.");
            break;
        }
        // never re-solve (nearly) the same design
        let u = if known(&runs, &best.0) {
            match cands.iter().find(|c| !known(&runs, &c.0)) {
                Some(c) => c.0.clone(),
                None => {
                    note = format!(" Every design the rounding allows was tried after {solved} solves.");
                    break;
                }
            }
        } else {
            best.0
        };
        solve(&u, "search", &mut runs, &mut solved)?;
    }
    let best_idx = runs
        .iter()
        .enumerate()
        .filter(|(_, r)| r.feasible)
        .min_by(|a, b| (sign * a.1.responses[0].unwrap()).total_cmp(&(sign * b.1.responses[0].unwrap())))
        .map(|(i, _)| i);
    let message = match best_idx {
        Some(i) => {
            let vals: Vec<String> = params.iter().zip(&runs[i].values).map(|(p, v)| format!("{} = {}", p.target, crate::results::float(*v))).collect();
            format!(
                "Best verified design after {solved} real solves ({} designs in total): {} → {} = {}.{note}",
                runs.len(),
                vals.join(", "),
                objective.response,
                runs[i].responses[0].map(crate::results::float).map(|v| v.to_string()).unwrap_or("?".into())
            ) + &snap_note(model, &params)
        }
        None => format!("No verified design met every constraint after {solved} solves; widen the ranges or relax the constraints.{note}"),
    };
    Ok(Study {
        kind: "surrogate_optimization".into(),
        parameters: params,
        responses,
        objective: Some(objective),
        constraints,
        runs,
        best: best_idx,
        message,
        seconds: t0.elapsed().as_secs_f64(),
        ..Default::default()
    })
}

// ------------------------------------------------------------------ mesh convergence & Richardson extrapolation

/// General 3-grid Richardson extrapolation for arbitrary step ratios `hs[0] > hs[1] > hs[2] > 0`.
pub fn richardson_extrapolate(hs: [f64; 3], fs: [f64; 3], target_err_pct: f64, response: impl Into<String>) -> ConvergenceReport {
    let name = response.into();
    let values = fs.iter().copied().map(Some).collect();
    if !(hs[0] > hs[1] && hs[1] > hs[2] && hs[2] > 0.0) || fs.iter().any(|v| !v.is_finite()) {
        return ConvergenceReport { response: name, values, note: "invalid mesh sizes or non-finite values".into(), ..Default::default() };
    }
    let target = target_err_pct.clamp(1e-3, 50.0);
    let (r21, r32) = (hs[0] / hs[1], hs[1] / hs[2]);
    let (d1, d2) = (fs[1] - fs[0], fs[2] - fs[1]);
    let scale = fs[2].abs().max(1.0);
    let fl = crate::results::float;

    if d1.abs() <= 1e-12 * scale && d2.abs() <= 1e-12 * scale {
        return ConvergenceReport {
            response: name,
            values,
            extrapolated: Some(fl(fs[2])),
            observed_order: Some(2.0),
            order_used: Some(2.0),
            fine_error_pct: Some(0.0),
            gci_fine_pct: Some(0.0),
            recommended_size_mm: Some(fl(hs[2])),
            monotonic: true,
            note: "already converged across all three meshes".into(),
        };
    }

    let monotone = d1 * d2 > 0.0 && d2.abs() < d1.abs();
    let (obs_p, p_used, note_extra) = if monotone && d2.abs() > 1e-14 * scale {
        let ratio = d1 / d2;
        let min_r = r21.ln() / r32.ln();
        if ratio <= min_r {
            (Some(0.5), 0.5, "slow asymptotic convergence (using p = 0.5)")
        } else {
            // Solve (h1^p - h2^p) / (h2^p - h3^p) = ratio, i.e. r32^p * (r21^p - 1) / (r32^p - 1) = ratio.
            let eval = |p: f64| r32.powf(p) * (r21.powf(p) - 1.0) / (r32.powf(p) - 1.0) - ratio;
            let (mut lo, mut hi) = (0.05f64, 12.0f64);
            if eval(hi) < 0.0 {
                (Some(12.0), 4.0, "rapid convergence (order clamped to 4)")
            } else {
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if eval(mid) < 0.0 { lo = mid; } else { hi = mid; }
                }
                let p = 0.5 * (lo + hi);
                (Some(fl(p)), p.clamp(0.5, 4.0), "monotonic Richardson extrapolation")
            }
        }
    } else if monotone {
        (Some(2.0), 2.0, "fine-grid difference negligible")
    } else {
        (None, 2.0, "non-monotonic convergence (e.g. voxel snapping); conservative 2nd-order estimate")
    };

    let rp = r32.powf(p_used);
    let ext = (rp * fs[2] - fs[1]) / (rp - 1.0);
    let ext_denom = if ext.abs() > 1e-9 * scale { ext.abs() } else { fs[2].abs().max(1e-12) };
    let fine_denom = fs[2].abs().max(ext_denom).max(1e-12);
    let fine_err_pct = if monotone {
        100.0 * (ext - fs[2]).abs() / ext_denom
    } else {
        100.0 * (fs[2] - fs[1]).abs().max((ext - fs[2]).abs()) / (rp - 1.0).max(1.0) / ext_denom
    };
    let gci_fine_pct = 125.0 * (fs[2] - fs[1]).abs() / (fine_denom * (rp - 1.0));
    let rec_h = if fine_err_pct <= target {
        hs[2]
    } else {
        (hs[2] * (target / fine_err_pct.max(1e-9)).powf(1.0 / p_used)).max(hs[2] * 0.1)
    };
    let note = if fine_err_pct <= target {
        format!("{note_extra}; fine mesh {:.3} mm already meets {target}% target", fl(hs[2]))
    } else {
        format!("{note_extra}; refine to <= {:.3} mm for {target}% target", fl(rec_h))
    };

    ConvergenceReport {
        response: name,
        values,
        extrapolated: Some(fl(ext)),
        observed_order: obs_p,
        order_used: Some(fl(p_used)),
        fine_error_pct: Some(fl(fine_err_pct)),
        gci_fine_pct: Some(fl(gci_fine_pct)),
        recommended_size_mm: Some(fl(rec_h)),
        monotonic: monotone,
        note,
    }
}

/// Solve at `h`, `h / 1.4` and `h / 2.0`, Richardson-extrapolate responses and estimate accuracy.
pub fn mesh_convergence(model: &Model, responses: Vec<String>, base_h: Option<f64>, target_error_pct: f64, prog: StudyProg) -> Result<Study> {
    if model.analysis.kind == crate::model::AnalysisType::Motor {
        bail!("mesh_convergence works on 3D models; for a motor, solve again with mesh_quality fine and compare");
    }
    if let Some(h) = base_h
        && (!h.is_finite() || h <= 0.0) {
            bail!("base_element_size_mm must be finite and positive");
        }
    if !target_error_pct.is_finite() || target_error_pct <= 0.0 || target_error_pct > 50.0 {
        bail!("target_error_pct must be between 0 and 50");
    }
    let mut responses = responses;
    if responses.is_empty() {
        responses = suggested_responses(model)
            .into_iter()
            .filter(|r| r != "mass" && r != "volume")
            .take(3)
            .collect();
        if responses.is_empty() {
            responses = vec!["mass".into()];
        }
    }
    let h0 = base_h.or(model.graded_em().then(|| model.em_cell())).unwrap_or_else(|| model.element_size.unwrap_or_else(|| mesh::auto_size(&model.bodies, model.mesh_with_enclosure())));
    let hs = [h0, h0 / 1.4, h0 / 2.0];
    let t0 = std::time::Instant::now();
    let mut steps = Vec::with_capacity(3);
    let mut runs = Vec::with_capacity(3);

    for (i, &hi) in hs.iter().enumerate() {
        prog.report(i as f64 / 3.0, &format!("convergence {}/3: solving at h = {:.3} mm", i + 1, hi))?;
        let mut m = model.clone();
        m.element_size = Some(hi);
        match evaluate_detail_with(&m, &responses, prog.cancel) {
            Ok((elements, dofs, vals)) => {
                steps.push(ConvergenceStep { element_size_mm: crate::results::float(hi), elements, dofs, responses: vals.clone(), error: None });
                runs.push(Run { values: vec![crate::results::float(hi)], responses: vals, feasible: true, error: None, phase: "convergence".into() });
            }
            Err(e) if e.is::<fem::Cancelled>() => return Err(e),
            Err(e) => {
                let msg = format!("{e:#}");
                steps.push(ConvergenceStep { element_size_mm: crate::results::float(hi), elements: 0, dofs: 0, responses: vec![None; responses.len()], error: Some(msg.clone()) });
                runs.push(Run { values: vec![crate::results::float(hi)], responses: vec![None; responses.len()], feasible: false, error: Some(msg), phase: "convergence".into() });
            }
        }
    }

    if steps.iter().all(|s| s.error.is_some()) {
        bail!("all three meshes failed (last error: {})", steps.last().and_then(|s| s.error.as_deref()).unwrap_or("unknown"));
    }

    let mut convergence = Vec::with_capacity(responses.len());
    for (ri, rname) in responses.iter().enumerate() {
        let col: [Option<f64>; 3] = [steps[0].responses[ri], steps[1].responses[ri], steps[2].responses[ri]];
        if let [Some(a), Some(b), Some(c)] = col {
            convergence.push(richardson_extrapolate(hs, [a, b, c], target_error_pct, rname.clone()));
        } else {
            convergence.push(ConvergenceReport {
                response: rname.clone(),
                values: col.to_vec(),
                note: "could not evaluate all three meshes".into(),
                ..Default::default()
            });
        }
    }

    let rec = convergence.iter().filter_map(|c| c.recommended_size_mm).fold(f64::INFINITY, f64::min);
    let recommended_size_mm = rec.is_finite().then(|| crate::results::float(rec));
    let summary_parts: Vec<String> = convergence
        .iter()
        .filter_map(|c| {
            let ext = c.extrapolated?;
            let err = c.fine_error_pct?;
            Some(format!("{} -> {} ({}% err at {} mm)", c.response, crate::results::float(ext), crate::results::float(err), crate::results::float(hs[2])))
        })
        .collect();
    let rec_msg = recommended_size_mm.map(|r| format!(" Recommended <= {r} mm for {target_error_pct}% accuracy.")).unwrap_or_default();
    let message = format!("Mesh convergence h = [{:.3}, {:.3}, {:.3}] mm: {}.{rec_msg}", hs[0], hs[1], hs[2], summary_parts.join("; "));
    prog.report(1.0, "done")?;

    Ok(Study {
        kind: "convergence".into(),
        parameters: vec![Parameter { target: "element_size".into(), min: hs[2], max: hs[0], steps: Some(3), round_to: None }],
        responses,
        runs,
        best: None,
        message,
        convergence_steps: steps,
        convergence,
        target_error_pct: Some(target_error_pct),
        recommended_size_mm,
        seconds: t0.elapsed().as_secs_f64(),
        ..Default::default()
    })
}

#[cfg(test)]
mod convergence_tests {
    use super::*;

    #[test]
    fn richardson_recovers_exact_order_two_and_limit() {
        // f(h) = 100.0 + 0.5 * h^2 at h = [4.0, 4.0/1.4, 2.0]
        let hs = [4.0, 4.0 / 1.4, 2.0];
        let fs = hs.map(|h| 100.0 + 0.5 * h * h);
        let rep = richardson_extrapolate(hs, fs, 0.5, "test");
        assert!(rep.monotonic);
        assert!((rep.extrapolated.unwrap() - 100.0).abs() < 1e-6);
        assert!((rep.observed_order.unwrap() - 2.0).abs() < 1e-4);
        // error at h=2 is 2.0 / 100.0 = 2%; for 0.5% error, h_rec = 2 * sqrt(0.5/2) = 1.0 mm
        assert!((rep.fine_error_pct.unwrap() - 2.0).abs() < 1e-4);
        assert!((rep.recommended_size_mm.unwrap() - 1.0).abs() < 1e-3);
    }
}
