//! Many outcomes: one topology optimisation for every mix of material and process, with rough cost and time, and
//! the mixes that no other one beats.

use crate::cost::{self, Cost, Rates, ShapeNumbers};
use crate::fem;
use crate::geometry::{Op, Role};
use crate::limits::LimitCheck;
use crate::mesh::Mesh;
use crate::model::{AnalysisType, Model};
use crate::study::Study;
use crate::topo::{self, TopoSettings};
use anyhow::{Context, Result, anyhow, bail};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};

/// More would run for hours.
pub const MAX_OUTCOMES: usize = 40;
pub const GOALS: [&str; 5] = ["mass", "cost", "time", "displacement", "temperature"];
/// Arguments of topology_optimize that hold for every mix.
pub const SHARED: [&str; 11] = ["limits", "volume_fraction", "iterations", "filter_radius_mm", "load_cases", "keep_faces", "keep_depth_mm", "mirror", "repeat", "manufacturing", "step"];
const OWN: [&str; 8] = ["mixes", "strictness", "goals", "quantity", "rates", "currency", "folder", "resume"];
const INDEX: &str = "outcomes.json";

/// How the outcomes were compared and priced.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Terms {
    pub goals: Vec<String>,
    pub quantity: f64,
    pub currency: String,
    pub rates: Rates,
    pub folder: String,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Outcome {
    pub name: String,
    pub material: String,
    /// "" when the mix has none.
    pub process: String,
    pub strictness: f64,
    /// Meets every limit.
    pub valid: bool,
    /// No other valid outcome is at least as good on every goal and better on one.
    pub best: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub beaten_by: Option<String>,
    /// Why it is not valid.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reasons: Vec<String>,
    pub mass_kg: Option<f64>,
    /// Largest movement over all load cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub displacement_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temperature_c: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cost: Option<Cost>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<ShapeNumbers>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limits: Vec<LimitCheck>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub quantities: Vec<(String, f64, String)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
    /// Files in the folder.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stl: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density: Option<String>,
    /// What it was made from; the same key gives the same shape.
    #[serde(default)]
    pub key: String,
    /// The cells it lies on.
    #[serde(default)]
    pub cells: String,
    /// Taken over from an earlier run.
    #[serde(default)]
    pub reused: bool,
    #[serde(default)]
    pub seconds: f64,
}

impl Outcome {
    pub fn goal(&self, g: &str) -> Option<f64> {
        match g {
            "mass" => self.mass_kg,
            "cost" => self.cost?.total,
            "time" => Some(self.cost?.machine_hours),
            "displacement" => self.displacement_mm,
            _ => self.temperature_c,
        }
    }
}

/// Name and unit of a goal.
pub fn goal_label(g: &str, currency: &str) -> String {
    match g {
        "mass" => "Mass [kg]".into(),
        "cost" => format!("Cost [{currency}]"),
        "time" => "Machine time [h]".into(),
        "displacement" => "Movement [mm]".into(),
        _ => "Temperature [°C]".into(),
    }
}

pub fn process_label(p: &str) -> &str {
    match p {
        "fdm" => "FDM print",
        "sls" => "SLS print",
        "milling" => "milled",
        "extrusion" => "extruded",
        "sheet" => "sheet",
        _ => "any process",
    }
}

struct Run {
    name: String,
    file: String,
    material: String,
    process: String,
    strictness: f64,
    args: Value,
    settings: TopoSettings,
}

pub struct Plan {
    runs: Vec<Run>,
    pub terms: Terms,
    step: bool,
    resume: bool,
}

/// Bodies made of the mix's material: what is designed, and keep bodies of the same material. Others are inserts.
pub fn made(model: &Model) -> Vec<bool> {
    let materials = model.materials();
    let part = |b: &crate::geometry::Body| b.op == Op::Add && !b.shape.is_sheet() && !crate::material::find(&materials, &b.material).is_some_and(|m| m.is_fluid);
    let design: Vec<&str> = model.bodies.iter().filter(|b| b.role == Role::Solid && part(b)).map(|b| b.material.as_str()).collect();
    model.bodies.iter().map(|b| part(b) && matches!(b.role, Role::Solid | Role::Keep) && design.contains(&b.material.as_str())).collect()
}

pub fn with_material(model: &Model, material: &str) -> Model {
    let mut m = model.clone();
    for (b, on) in m.bodies.iter_mut().zip(made(model)) {
        if on {
            b.material = material.into();
        }
    }
    m
}

fn numbers(a: &Value, key: &str) -> Result<Vec<f64>> {
    let bad = || anyhow!("{key} must be a number above 0 or a list of them");
    let v: Vec<f64> = match a.get(key) {
        None | Some(Value::Null) => return Ok(vec![]),
        Some(Value::Array(v)) => v.iter().map(|x| x.as_f64().ok_or_else(bad)).collect::<Result<_>>()?,
        Some(x) => vec![x.as_f64().ok_or_else(bad)?],
    };
    if v.is_empty() || v.iter().any(|x| !(x.is_finite() && *x > 0.0)) {
        return Err(bad());
    }
    let mut out: Vec<f64> = vec![];
    v.into_iter().for_each(|x| if !out.contains(&x) { out.push(x) });
    Ok(out)
}

/// The limits, `s` times harder to meet. Temperature is not scaled.
fn stricter(limits: &mut Map<String, Value>, s: f64) {
    if s == 1.0 {
        return;
    }
    let scale = |v: &mut Value, f: f64| {
        if let Some(x) = v.as_f64() {
            *v = json!(x * f);
        }
    };
    for (k, v) in limits.iter_mut() {
        match k.as_str() {
            "safety_factor" | "frequency_hz" | "buckling_factor" => scale(v, s),
            "stress_mpa" => scale(v, 1.0 / s),
            "displacement" => v.as_array_mut().into_iter().flatten().filter_map(|d| d.get_mut("max_mm")).for_each(|m| scale(m, 1.0 / s)),
            _ => {}
        }
    }
}

fn file_name(name: &str) -> String {
    let s: String = name.replace('×', "x").replace('%', "pct").chars().map(|c| if c.is_alphanumeric() || "-_.".contains(c) { c } else { '-' }).collect();
    s.split('-').filter(|p| !p.is_empty()).collect::<Vec<_>>().join("-").trim_start_matches(['.', '-']).to_string()
}

/// Read the arguments. Everything that can be wrong with them is said here, before anything is solved.
pub fn plan(model: &Model, a: &Value, folder: &Path) -> Result<Plan> {
    if let Some(k) = a.as_object().into_iter().flat_map(|o| o.keys()).find(|k| !SHARED.contains(&k.as_str()) && !OWN.contains(&k.as_str())) {
        bail!("explore_outcomes has no '{k}' (it has: {})", [&OWN[..], &SHARED[..]].concat().join(", "));
    }
    let mixes = a.get("mixes").and_then(|v| v.as_array()).filter(|v| !v.is_empty()).ok_or_else(|| anyhow!("mixes must be a list of {{\"name\", \"material\", \"manufacturing\", \"limits\"}} with at least one entry"))?;
    if !made(model).contains(&true) {
        bail!("there is no design body to change the material of");
    }
    let thermal = model.analysis.kind == AnalysisType::SteadyThermal;
    let goals: Vec<String> = match a.get("goals") {
        None | Some(Value::Null) => ["mass", "cost", if thermal { "temperature" } else { "displacement" }].map(String::from).to_vec(),
        Some(Value::Array(v)) if !v.is_empty() => v.iter().map(|g| g.as_str().filter(|g| GOALS.contains(g)).map(String::from).ok_or_else(|| anyhow!("goals must be of {}, got {g}", GOALS.join(", ")))).collect::<Result<_>>()?,
        _ => bail!("goals must be a list of {}", GOALS.join(", ")),
    };
    for (g, on) in [("displacement", !thermal), ("temperature", matches!(model.analysis.kind, AnalysisType::SteadyThermal | AnalysisType::ThermalStress))] {
        if !on && goals.iter().any(|x| x == g) {
            bail!("the goal '{g}' does not exist in a {} analysis", model.analysis.kind.label());
        }
    }
    let quantity = match a.get("quantity") {
        None | Some(Value::Null) => 1.0,
        Some(v) => v.as_u64().filter(|q| *q > 0).ok_or_else(|| anyhow!("quantity must be a whole number of at least 1"))? as f64,
    };
    let text = |k: &str, or: &str| match a.get(k) {
        None | Some(Value::Null) => Ok(or.to_string()),
        Some(v) => v.as_str().map(String::from).ok_or_else(|| anyhow!("{k} must be text")),
    };
    let flag = |k: &str, or: bool| match a.get(k) {
        None | Some(Value::Null) => Ok(or),
        Some(v) => v.as_bool().ok_or_else(|| anyhow!("{k} must be true or false")),
    };
    let terms = Terms { goals, quantity, currency: text("currency", "INR")?, rates: Rates::with(a.get("rates"))?, folder: folder.to_string_lossy().into() };
    let strictness = numbers(a, "strictness")?;
    let fractions = numbers(a, "volume_fraction")?;
    let materials = model.materials();
    let priced = terms.goals.iter().any(|g| g == "cost");
    let mut runs: Vec<Run> = vec![];
    for (i, mix) in mixes.iter().enumerate() {
        let what = format!("mixes[{i}]");
        let o = mix.as_object().ok_or_else(|| anyhow!("{what} must be an object"))?;
        if let Some(k) = o.keys().find(|k| !["name", "material", "manufacturing", "limits"].contains(&k.as_str())) {
            bail!("{what} has no '{k}' (it has: name, material, manufacturing, limits)");
        }
        let wanted = mix["material"].as_str().ok_or_else(|| anyhow!("{what} needs a \"material\""))?;
        let material = crate::material::find(&materials, wanted).ok_or_else(|| anyhow!("{what}: unknown material '{wanted}' (add it with define_material)"))?;
        if material.is_fluid {
            bail!("{what}: '{}' is a fluid", material.name);
        }
        let making = mix.get("manufacturing").or_else(|| a.get("manufacturing")).filter(|v| !v.is_null()).cloned();
        let process = making.as_ref().and_then(|m| m["process"].as_str()).unwrap_or("").to_string();
        if process.is_empty() && terms.goals.iter().any(|g| g == "cost" || g == "time") {
            bail!("{what} has no process, so its cost and time are not known: give manufacturing.process, or choose goals without cost and time");
        }
        if priced && cost::price(&material).is_none() {
            return Err(cost::no_price(&material.name)).context(what);
        }
        let name = match mix.get("name") {
            None | Some(Value::Null) => format!("{} {}", material.name, if process.is_empty() { "free" } else { &process }),
            Some(v) => v.as_str().map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| anyhow!("name of {what} must be text"))?.to_string(),
        };
        // the mix's limits are laid over the common ones; its strength limit replaces theirs
        let mut limits = Map::new();
        for l in [a.get("limits"), mix.get("limits")].into_iter().flatten().filter(|l| !l.is_null()) {
            let l = l.as_object().ok_or_else(|| anyhow!("limits must be an object ({what})"))?;
            if l.contains_key("stress_mpa") || l.contains_key("safety_factor") {
                limits.remove("stress_mpa");
                limits.remove("safety_factor");
            }
            limits.extend(l.iter().map(|(k, v)| (k.clone(), v.clone())));
        }
        limits.retain(|_, v| !v.is_null());
        if limits.is_empty() && !strictness.is_empty() {
            bail!("strictness scales limits, and {what} has none; without limits give a list of volume_fraction");
        }
        let levels: Vec<(f64, Option<f64>)> = if fractions.is_empty() {
            if strictness.is_empty() { vec![(1.0, None)] } else { strictness.iter().map(|s| (*s, None)).collect() }
        } else {
            fractions.iter().map(|f| (1.0, Some(*f))).collect()
        };
        for (s, vf) in &levels {
            let name = match vf {
                _ if levels.len() == 1 => name.clone(),
                Some(f) => format!("{name} {}%", crate::results::float(f * 100.0)),
                None if *s == 1.0 => name.clone(),
                None => format!("{name} ×{s}"),
            };
            let mut args = Map::new();
            for k in SHARED {
                if let Some(v) = a.get(k).filter(|v| !v.is_null() && !["limits", "volume_fraction", "manufacturing", "step"].contains(&k)) {
                    args.insert(k.into(), v.clone());
                }
            }
            if !limits.is_empty() {
                let mut l = limits.clone();
                stricter(&mut l, *s);
                args.insert("limits".into(), Value::Object(l));
            }
            if let Some(f) = vf {
                args.insert("volume_fraction".into(), json!(f));
            }
            if let Some(m) = &making {
                args.insert("manufacturing".into(), m.clone());
            }
            let args = Value::Object(args);
            let mut settings = crate::session::topology_settings(&args).with_context(|| format!("mix '{name}'"))?;
            settings.judge = true;
            let file = file_name(&name);
            if file.is_empty() {
                bail!("'{name}' gives no file name: use letters or digits");
            }
            if let Some(r) = runs.iter().find(|r| r.file.to_lowercase() == file.to_lowercase()) {
                bail!("'{}' and '{name}' would write the same files: give the mixes different names", r.name);
            }
            runs.push(Run { name, file, material: material.name.clone(), process: process.clone(), strictness: *s, args, settings });
        }
    }
    if runs.len() > MAX_OUTCOMES {
        bail!("{} outcomes asked for, at most {MAX_OUTCOMES} are solved in one run", runs.len());
    }
    let outputs: Vec<PathBuf> = runs.iter().flat_map(|r| ["stl", "step"].map(|x| folder.join(format!("{}.{x}", r.file)))).collect();
    topo::spare_sources(model, &outputs)?;
    Ok(Plan { runs, terms, step: flag("step", false)?, resume: flag("resume", true)? })
}

/// Which valid rows are best, and for the others the name of a best one that beats them.
pub fn judge(rows: &mut [Outcome], goals: &[String]) {
    let v: Vec<Option<Vec<f64>>> = rows.iter().map(|o| o.valid.then(|| goals.iter().map(|g| o.goal(g).unwrap_or(f64::INFINITY)).collect())).collect();
    let beats = |a: usize, b: usize| match (&v[a], &v[b]) {
        (Some(a), Some(b)) => a.iter().zip(b).all(|(x, y)| x <= y) && a.iter().zip(b).any(|(x, y)| x < y),
        _ => false,
    };
    let best: Vec<bool> = (0..v.len()).map(|b| v[b].is_some() && !(0..v.len()).any(|a| beats(a, b))).collect();
    let by: Vec<Option<String>> = (0..v.len()).map(|b| (0..v.len()).find(|&a| best[a] && beats(a, b)).map(|a| rows[a].name.clone())).collect();
    for ((o, best), by) in rows.iter_mut().zip(best).zip(by) {
        (o.best, o.beaten_by) = (best, by);
    }
}

/// Numbers over all outcomes: name, value, unit.
pub fn totals(st: &Study) -> Vec<(String, f64, String)> {
    let ok = || st.outcomes.iter().filter(|o| o.valid);
    let mut out = vec![("Valid outcomes".to_string(), ok().count() as f64, String::new()), ("Best trade-offs".into(), ok().filter(|o| o.best).count() as f64, String::new())];
    let cur = st.terms.as_ref().map_or(String::new(), |t| t.currency.clone());
    for (n, g, u) in [("Lowest mass", "mass", "kg".to_string()), ("Lowest cost", "cost", cur), ("Shortest time", "time", "h".into())] {
        if let Some(v) = ok().filter_map(|o| o.goal(g)).min_by(f64::total_cmp) {
            out.push((n.into(), crate::results::float(v), u));
        }
    }
    out
}

fn hex(h: Sha256) -> String {
    h.finalize().iter().map(|b| format!("{b:02x}")).collect()
}

/// The cells of a mesh and who owns them.
pub fn cells_key(mesh: &Mesh) -> String {
    let mut h = Sha256::new();
    mesh.origin.iter().chain([&mesh.h]).for_each(|v| h.update(v.to_le_bytes()));
    mesh.dims.iter().for_each(|v| h.update((*v as u64).to_le_bytes()));
    mesh.elem_cell.iter().flatten().for_each(|v| h.update(v.to_le_bytes()));
    mesh.elem_body.iter().for_each(|v| h.update(v.to_le_bytes()));
    hex(h)
}

fn run_key(model: &Model, mesh: &Mesh, cells: &str, args: &Value) -> Result<String> {
    // only the materials in use count, and a price changes no shape
    let all = model.materials();
    let mut m = model.clone();
    m.custom_materials = vec![];
    for b in &model.bodies {
        if !m.custom_materials.iter().any(|x| x.name == b.material) {
            m.custom_materials.extend(all.iter().find(|x| x.name == b.material).map(|x| crate::material::Material { price_per_kg: None, ..x.clone() }));
        }
    }
    let mut h = Sha256::new();
    for part in [env!("CARGO_PKG_VERSION"), cells, &serde_json::to_string(&m)?, &args.to_string()] {
        h.update((part.len() as u64).to_le_bytes());
        h.update(part);
    }
    // named faces of imported parts may move while the cells stay
    for p in &mesh.patches {
        h.update(serde_json::to_string(&p.name)?);
    }
    for f in &mesh.faces {
        h.update(f.elem.to_le_bytes());
        h.update([f.dir]);
        h.update((f.patch as u64).to_le_bytes());
    }
    Ok(hex(h))
}

#[derive(Serialize, Deserialize)]
struct Index {
    simcraft: String,
    terms: Terms,
    outcomes: Vec<Outcome>,
}

/// The finished outcomes of a folder.
pub fn read_folder(folder: &Path) -> Result<(Terms, Vec<Outcome>)> {
    let p = folder.join(INDEX);
    let s = std::fs::read_to_string(&p).with_context(|| format!("reading {}", p.display()))?;
    let i: Index = serde_json::from_str(&s).with_context(|| format!("{} is not a list of outcomes", p.display()))?;
    Ok((i.terms, i.outcomes))
}

/// Write beside and rename, so that a stop in between leaves the old file.
fn write_whole(p: &Path, bytes: &[u8]) -> Result<()> {
    let tmp = p.with_extension("part");
    std::fs::write(&tmp, bytes).and_then(|()| std::fs::rename(&tmp, p)).with_context(|| format!("cannot write {}", p.display()))
}

pub fn read_density(folder: &Path, o: &Outcome) -> Result<Vec<f64>> {
    // the name comes from a file: only a plain name is followed
    let name = o.density.as_deref().filter(|n| Path::new(n).file_name().is_some_and(|f| f == *n)).ok_or_else(|| anyhow!("outcome '{}' has no shape", o.name))?;
    let p = folder.join(name);
    let b = std::fs::read(&p).with_context(|| format!("reading {}", p.display()))?;
    if b.len() % 8 != 0 {
        bail!("{} is damaged", p.display());
    }
    Ok(b.as_chunks::<8>().0.iter().map(|c| f64::from_le_bytes(*c)).collect())
}

/// The shape of a stored outcome on its model: the model in its material, the mesh and what to show.
pub fn shape(model: &Model, h: f64, folder: &Path, o: &Outcome) -> Result<(Model, Mesh, crate::results::Results)> {
    let rho = read_density(folder, o)?;
    let material = crate::material::find(&model.materials(), &o.material).ok_or_else(|| anyhow!("material '{}' is not in this model any more", o.material))?.name;
    let m = with_material(model, &material);
    let mesh = crate::mesh::build_mesh_max(&m.bodies, h, &m.materials(), m.mesh_with_enclosure(), crate::mesh::MAX_CELLS)?;
    if cells_key(&mesh) != o.cells || rho.len() != mesh.elems.len() {
        bail!("the geometry or the element size changed since '{}' was made, so its shape no longer fits the model; its files are in {}", o.name, folder.display());
    }
    let mut r = crate::results::Results::new(m.analysis.kind);
    r.extra.insert(crate::results::Field::Density, topo::density_field(&mesh, &rho));
    o.quantities.iter().for_each(|(n, v, u)| r.quantity(n, *v, u));
    r.info.nodes = mesh.nodes.len();
    r.info.elements = mesh.elems.len();
    r.info.element_size_mm = mesh.h;
    r.info.mass_kg = o.mass_kg.unwrap_or(0.0);
    r.info.solver = "SIMP topology optimization".into();
    Ok((m, mesh, r))
}

fn solve(model: &Model, mesh: &Mesh, run: &Run, folder: &Path, step: bool, prog: fem::Prog) -> Result<Outcome> {
    let file = |x: &str| format!("{}.{x}", run.file);
    let at = |x: &str| folder.join(file(x)).to_string_lossy().to_string();
    let m = topo::make(model, mesh, &run.settings, &at("stl"), step.then(|| at("step")).as_deref(), prog)?;
    let bytes: Vec<u8> = m.tr.density.iter().flat_map(|v| v.to_le_bytes()).collect();
    write_whole(&folder.join(file("density")), &bytes)?;
    let q = &m.tr.results.quantities;
    let worst = |what: &str| {
        let of = format!("{what} (");
        q.iter().filter(|q| q.name == what || q.name.starts_with(&of)).map(|q| q.value).max_by(f64::total_cmp)
    };
    let mut reasons: Vec<String> = m.tr.limits.iter().filter(|l| !l.met).map(why).collect();
    if let Some(e) = &m.tr.unsolved {
        reasons.push(format!("the finished shape could not be solved: {e}"));
    }
    let (held, all) = m.tr.loads;
    if held < all && !m.tr.limits.iter().any(|l| l.name == "Loads that reach a support") {
        reasons.push(format!("only {held} of {all} loads reach a support"));
    }
    reasons.extend(m.tr.regions.iter().filter(|r| !r.respected).map(|r| format!("the {} region '{}' is not respected", r.role.replace('_', "-"), r.name)));
    let made = made(model);
    Ok(Outcome {
        valid: reasons.is_empty(),
        reasons,
        mass_kg: Some(m.mass_kg),
        displacement_mm: worst("Largest movement"),
        temperature_c: worst("Highest temperature"),
        shape: Some(ShapeNumbers::of(mesh, &m.tr.density, &|e| made[mesh.elem_body[e] as usize])),
        quantities: q.iter().map(|q| (q.name.clone(), q.value, q.unit.clone())).collect(),
        limits: m.tr.limits,
        warnings: m.tr.warnings,
        stl: Some(file("stl")),
        step: m.step_path.map(|_| file("step")),
        density: Some(file("density")),
        ..Default::default()
    })
}

fn why(l: &LimitCheck) -> String {
    let n = crate::render::fmt_val;
    let unit = if l.unit.is_empty() { String::new() } else { format!(" {}", l.unit) };
    match l.value {
        Some(v) => format!("{} is {}{unit}, must be at {} {}{unit}", l.name, n(v), if l.at_least { "least" } else { "most" }, n(l.limit)),
        None => format!("{} could not be found", l.name),
    }
}

/// Solve one run after another. `show` gets the table after each; when stopped, what is finished stays in it.
pub fn run(model: &Model, h: f64, plan: &Plan, prog: fem::Prog, show: &dyn Fn(Study)) -> Result<Study> {
    let folder = Path::new(&plan.terms.folder);
    std::fs::create_dir_all(folder).with_context(|| format!("cannot create {}", folder.display()))?;
    let before = read_folder(folder).map_or(vec![], |x| x.1);
    let old: &[Outcome] = if plan.resume { &before } else { &[] };
    let t0 = std::time::Instant::now();
    let n = plan.runs.len();
    let mut rows: Vec<Outcome> = vec![];
    let mut meshed: Option<(String, Model, Mesh, String)> = None;
    let study = |rows: &[Outcome], stopped: bool| Study { kind: "outcomes".into(), message: message(rows, n, stopped, &plan.terms), outcomes: rows.to_vec(), terms: Some(plan.terms.clone()), seconds: t0.elapsed().as_secs_f64(), ..Default::default() };
    show(study(&rows, false));
    for (i, r) in plan.runs.iter().enumerate() {
        let t = std::time::Instant::now();
        let mut one = || -> Result<Outcome> {
            if meshed.as_ref().is_none_or(|m| m.0 != r.material) {
                prog.report(i as f64 / n as f64, "meshing")?;
                let m = with_material(model, &r.material);
                let mesh = crate::mesh::build_mesh_ex_cancellable(&m.bodies, h, &m.materials(), m.mesh_with_enclosure(), crate::mesh::MAX_CELLS, false, prog.cancel)?;
                let cells = cells_key(&mesh);
                meshed = Some((r.material.clone(), m, mesh, cells));
            }
            let (_, m, mesh, cells) = meshed.as_ref().unwrap();
            let key = run_key(m, mesh, cells, &r.args)?;
            let there = |f: &Option<String>| f.as_ref().is_some_and(|f| folder.join(f).is_file());
            let mut o = match old.iter().find(|o| o.key == key && o.name == r.name && there(&o.stl) && (!plan.step || there(&o.step)) && read_density(folder, o).is_ok_and(|d| d.len() == mesh.elems.len())) {
                Some(o) => Outcome { reused: true, ..o.clone() },
                None => {
                    // an older shape of this name must not be taken for the new one if this run fails
                    if before.iter().any(|o| o.name == r.name) {
                        for x in ["stl", "step", "density"] {
                            let _ = std::fs::remove_file(folder.join(format!("{}.{x}", r.file)));
                        }
                    }
                    let say = |f: f64, msg: &str| {
                        let _ = prog.report((i as f64 + f.clamp(0.0, 1.0)) / n as f64, &format!("{} ({} of {n}): {msg}", r.name, i + 1));
                    };
                    let mut o = solve(m, mesh, r, folder, plan.step, fem::Progress::new(prog.cancel, &say))?;
                    o.seconds = t.elapsed().as_secs_f64();
                    o
                }
            };
            (o.key, o.cells) = (key, cells.clone());
            if let (Some(p), Some(s)) = (&r.settings.rules.making.process, &o.shape) {
                let mat = crate::material::find(&m.materials(), &r.material).ok_or_else(|| anyhow!("unknown material '{}'", r.material))?;
                o.cost = Some(cost::estimate(s, p, &mat, &plan.terms.rates, plan.terms.quantity));
            }
            Ok(o)
        };
        let o = match one() {
            Ok(o) => o,
            Err(e) if e.is::<fem::Cancelled>() => {
                show(study(&rows, true));
                return Err(e);
            }
            Err(e) => Outcome { reasons: vec![format!("{e:#}")], ..Default::default() },
        };
        rows.push(Outcome { name: r.name.clone(), material: r.material.clone(), process: r.process.clone(), strictness: r.strictness, ..o });
        judge(&mut rows, &plan.terms.goals);
        // finished outcomes that this run has not come to yet stay in the list, for the next try
        let mut all = rows.clone();
        all.extend(old.iter().filter(|o| plan.runs[i + 1..].iter().any(|r| r.name == o.name)).cloned());
        write_whole(&folder.join(INDEX), &serde_json::to_vec_pretty(&Index { simcraft: env!("CARGO_PKG_VERSION").into(), terms: plan.terms.clone(), outcomes: all })?)?;
        show(study(&rows, false));
    }
    Ok(study(&rows, false))
}

fn message(rows: &[Outcome], n: usize, stopped: bool, t: &Terms) -> String {
    let valid = rows.iter().filter(|o| o.valid).count();
    let best: Vec<&str> = rows.iter().filter(|o| o.best).map(|o| o.name.as_str()).collect();
    let state = match (stopped, rows.len() == n) {
        (true, _) => format!("Stopped after {} of {n} outcomes. ", rows.len()),
        (_, false) => format!("{} of {n} outcomes finished. ", rows.len()),
        _ => String::new(),
    };
    let goals = t.goals.iter().map(|g| if g == "displacement" { "movement" } else { g }).collect::<Vec<_>>().join(", ");
    format!("{state}{valid} of {} meet every limit. Best trade-offs of {goals}: {}. Files are in {}. Cost and time are rough, to compare mixes, not quotes.", rows.len(), if best.is_empty() { "none".into() } else { best.join(", ") }, t.folder)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn best_trade_offs_agree_with_brute_force() {
        let mut x = 12345u64;
        let mut next = || {
            x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (x >> 33) % 5
        };
        let goals: Vec<String> = ["mass", "displacement", "temperature"].map(String::from).to_vec();
        let mut ties = 0;
        for _ in 0..300 {
            let mut rows: Vec<Outcome> = (0..9)
                .map(|i| Outcome { name: format!("o{i}"), valid: next() > 0, mass_kg: Some(next() as f64), displacement_mm: Some(next() as f64), temperature_c: if next() == 0 { None } else { Some(next() as f64) }, ..Default::default() })
                .collect();
            judge(&mut rows, &goals);
            let val = |o: &Outcome| [o.mass_kg.unwrap(), o.displacement_mm.unwrap(), o.temperature_c.unwrap_or(1e9)];
            let worse = |a: &Outcome, b: &Outcome| b.valid && (0..3).all(|k| val(b)[k] <= val(a)[k]) && val(a) != val(b);
            for o in &rows {
                assert_eq!(o.best, o.valid && !rows.iter().any(|b| worse(o, b)), "{o:?}");
                ties += (o.best && rows.iter().any(|b| b.best && b.name != o.name && val(b) == val(o))) as usize;
                match &o.beaten_by {
                    Some(n) => {
                        let b = rows.iter().find(|r| r.name == *n).unwrap();
                        assert!(b.best && worse(o, b));
                    }
                    None => assert!(o.best || !o.valid),
                }
            }
        }
        assert!(ties > 10);
    }

    #[test]
    fn stricter_limits() {
        let mut l = json!({"safety_factor": 2, "stress_mpa": 30, "frequency_hz": 100, "buckling_factor": 4, "temperature_c": 60, "stress_away_mm": 3, "displacement": [{"faces": ["A"], "max_mm": 0.3}]});
        stricter(l.as_object_mut().unwrap(), 1.5);
        assert_eq!(l["safety_factor"], json!(3.0));
        assert!((l["stress_mpa"].as_f64().unwrap() - 20.0).abs() < 1e-12 && (l["displacement"][0]["max_mm"].as_f64().unwrap() - 0.2).abs() < 1e-12);
        assert_eq!(l["buckling_factor"], json!(6.0));
        assert_eq!((&l["frequency_hz"], &l["temperature_c"], &l["stress_away_mm"]), (&json!(150.0), &json!(60), &json!(3)));
    }

    #[test]
    fn file_names_stay_in_the_folder() {
        for (n, f) in [("PETG (printed) fdm", "PETG-printed-fdm"), ("petg ×1.5", "petg-x1.5"), ("a 40%", "a-40pct"), ("../../etc/x", "etc-x"), ("..", ""), ("../x", "x"), ("a/b\\c", "a-b-c")] {
            assert!(!file_name(n).contains(['/', '\\']) && !file_name(n).starts_with('.'), "{n}");
            if n != "../../etc/x" {
                assert_eq!(file_name(n), f);
            }
        }
    }
}
