//! `simcraft run`: solve a case file without a window or a server and write a repeatable result.
//!
//! A case is an ordered list of tool calls ("steps"), the same tools MCP and Python use, plus checks
//! with limits. Faces can be picked by selectors (normal, centroid, facing …) so a case survives a CAD
//! rebuild that renumbers them. The result file names the solver version and commit and the SHA-256 of
//! everything that was read, so a caller can tell when it is out of date.

use crate::gpu::ComputeMode;
use crate::mesh::PatchInfo;
use crate::session::{Core, Session, Shared};
use anyhow::{Context, Result, anyhow, bail};
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
/// Git commit SimCraft was built from ("-dirty" with uncommitted changes, "unknown" without git).
pub const COMMIT: &str = env!("SIMCRAFT_COMMIT");
const FORMAT: &str = "simcraft-run/1";
const MAX_CASE_BYTES: u64 = 16 * 1024 * 1024;

pub struct Options {
    pub case: PathBuf,
    pub out: PathBuf,
    /// Paths a case reads are relative to this directory.
    pub root: PathBuf,
    pub gpu: bool,
    /// Linked CAD parts may run their build scripts.
    pub scripts: bool,
}

pub struct Outcome {
    /// 0 = every check passed, 1 = a check failed, 2 = the run could not complete.
    pub exit_code: i32,
    pub result: Value,
}

/// Tools that read a file given by "path".
const READS: [&str; 16] = ["pcb_check", "pcb_eyes", "pcb_emissions", "pcb_supply", "pcb_signals", "pcb_power", "pcb_rails", "motion_fatigue", "fit_to_tests", "suggest_test", "import_step", "import_stl", "import_kicad", "open_project", "pcb_dc", "pcb_nets"];
/// Tools that write a file: (tool, argument, default file name after the case id).
const WRITES: [(&str, &str, &str); 7] =
    [("print_warp", "export_path", "-bent.stl"), ("record_test", "path", "-tests.json"), ("make_test_kit", "folder", "-test-kit"), ("export_vtk", "path", ".vtk"), ("save_project", "path", ".simcraft"), ("make_report", "path", "-report.html"), ("topology_optimize", "export_path", "-topology.stl")];
/// Tools that only make sense with a window or a chat.
const INTERACTIVE: [&str; 10] = ["pcb_check_map", "pcb_eyes_map", "pcb_emissions_map", "pcb_supply_map", "pcb_signals_map", "pcb_power_map", "screenshot_gui", "plan_simulation", "list_local_models", "cancel"];
/// Tools that need no model and answer with quantities.
const BY_NUMBERS: [&str; 9] = ["pcb_check", "pcb_eyes", "pcb_emissions", "pcb_supply", "pcb_signals", "pcb_power", "design_gears", "bearing_life", "design_joint"];
/// Tools whose answer is the solution that checks look at.
const RESULT: [&str; 4] = ["board_bending", "print_warp", "solve", "motion_fatigue"];
/// Tools that solve something (skipped by `--estimate`).
const SOLVES: [&str; 16] = ["pcb_check", "pcb_eyes", "pcb_emissions", "pcb_supply", "pcb_signals", "pcb_power", "board_bending", "print_warp", "motion_fatigue", "explore_outcomes", "solve", "run_parameter_study", "optimize_design", "surrogate_optimize", "topology_optimize", "mesh_convergence"];
/// Read-only or model-building tools that need no solution; everything else is skipped by `--estimate`.
const NEEDS_RESULT: [&str; 10] = ["open_outcome", "compare_build_directions", "get_results", "render_image", "probe", "plot_path", "export_vtk", "make_report", "fatigue_life", "fit_surrogate"];
const SEEDED: [&str; 3] = ["run_parameter_study", "optimize_design", "surrogate_optimize"];

const CASE_KEYS: [&str; 18] = [
    "id", "title", "description", "assumptions", "steps", "post", "solve", "checks", "render", "view", "report_fields", "tier", "parts", "seed", "excitation_hz", "separation", "above_factor", "notes",
];

// ---------- the case file ----------

struct Step {
    op: String,
    args: Map<String, Value>,
}

enum What {
    Field { field: String, max: bool, material: Option<String> },
    Quantity(String),
    Convergence(String),
}

struct Check {
    name: String,
    what: What,
    at_least: bool,
    limit: f64,
}

struct Case {
    id: String,
    raw: Map<String, Value>,
    steps: Vec<Step>,
    post: Vec<Step>,
    checks: Vec<Check>,
    solve: bool,
    seed: u64,
    warnings: Vec<String>,
}

fn text(m: &Map<String, Value>, k: &str) -> Option<String> {
    m.get(k).and_then(|v| v.as_str()).map(String::from)
}

fn parse_steps(raw: &Map<String, Value>, key: &str, tools: &BTreeMap<String, Vec<String>>, warnings: &mut Vec<String>) -> Result<Vec<Step>> {
    let list = match raw.get(key) {
        None | Some(Value::Null) => return Ok(vec![]),
        Some(Value::Array(v)) => v,
        _ => bail!("'{key}' must be a list of steps"),
    };
    let mut out = Vec::new();
    for (i, v) in list.iter().enumerate() {
        let at = format!("{key}[{i}]");
        let mut args = v.as_object().cloned().ok_or_else(|| anyhow!("{at} must be an object like {{\"op\": \"add_box\", …}}"))?;
        let op = match args.remove("op") {
            Some(Value::String(s)) => s,
            _ => bail!("{at} has no \"op\" (the tool to call)"),
        };
        if args.contains_key("tag") {
            bail!("{at} ({op}) uses a physics tag: fill tags in with the caller's own runner first, simcraft run does not read them");
        }
        if INTERACTIVE.contains(&op.as_str()) {
            bail!("{at}: '{op}' does not work in a batch run");
        }
        let known = tools.get(&op).ok_or_else(|| anyhow!("{at}: unknown tool '{op}' (see `simcraft schema`)"))?;
        for k in args.keys().filter(|k| !known.contains(k)) {
            warnings.push(format!("{at} ({op}): argument '{k}' is not known and was ignored"));
        }
        out.push(Step { op, args });
    }
    Ok(out)
}

fn parse_check(i: usize, v: &Value) -> Result<Check> {
    let c = v.as_object().ok_or_else(|| anyhow!("checks[{i}] must be an object"))?;
    let name = text(c, "name").unwrap_or_else(|| format!("check {}", i + 1));
    let at = format!("checks[{i}] ({name})");
    if c.contains_key("value_from") {
        bail!("{at} uses value_from: put the number in \"value\" first, simcraft run does not read requirements files");
    }
    let limit = c.get("value").and_then(|v| v.as_f64()).filter(|v| v.is_finite()).ok_or_else(|| anyhow!("{at} needs a number in \"value\""))?;
    let at_least = match text(c, "op").as_deref() {
        Some(">=") => true,
        Some("<=") => false,
        o => bail!("{at}: op must be \">=\" or \"<=\", got {o:?}"),
    };
    let what = match (text(c, "field"), text(c, "quantity"), text(c, "convergence")) {
        (Some(field), None, None) => {
            let max = match text(c, "stat").as_deref() {
                Some("max") => true,
                Some("min") => false,
                o => bail!("{at}: stat must be \"min\" or \"max\", got {o:?}"),
            };
            What::Field { field, max, material: text(c, "material") }
        }
        (None, Some(q), None) => What::Quantity(q),
        (None, None, Some(r)) => What::Convergence(r),
        _ => bail!("{at} needs exactly one of \"field\", \"quantity\" or \"convergence\""),
    };
    Ok(Check { name, what, at_least, limit })
}

fn parse_case(raw: Value, stem: &str) -> Result<Case> {
    let Value::Object(raw) = raw else { bail!("the case file must hold one object with \"steps\"") };
    let tools: BTreeMap<String, Vec<String>> = crate::session::tool_defs()
        .iter()
        .filter_map(|t| Some((t["name"].as_str()?.to_string(), t["inputSchema"]["properties"].as_object().map(|p| p.keys().cloned().collect()).unwrap_or_default())))
        .collect();
    let mut warnings = Vec::new();
    if raw.contains_key("excitation_from") {
        bail!("the case uses excitation_from: put the frequencies in \"excitation_hz\" first, simcraft run does not read requirements files");
    }
    for k in raw.keys().filter(|k| !CASE_KEYS.contains(&k.as_str())) {
        warnings.push(format!("case key '{k}' is not known and was ignored"));
    }
    let id = text(&raw, "id").unwrap_or_else(|| stem.to_string());
    if id.is_empty() || id.starts_with('.') || !id.chars().all(|c| c.is_alphanumeric() || "-_.".contains(c)) {
        bail!("case id '{id}' is used in file names: use letters, digits, '-', '_' and '.' only");
    }
    let steps = parse_steps(&raw, "steps", &tools, &mut warnings)?;
    let post = parse_steps(&raw, "post", &tools, &mut warnings)?;
    // gears and bearings need no model
    if steps.is_empty() && !(raw.get("solve") == Some(&Value::Bool(false)) && !post.is_empty()) {
        bail!("the case has no \"steps\"");
    }
    let checks = match raw.get("checks") {
        None | Some(Value::Null) => vec![],
        Some(Value::Array(v)) => v.iter().enumerate().map(|(i, c)| parse_check(i, c)).collect::<Result<Vec<_>>>()?,
        _ => bail!("'checks' must be a list"),
    };
    let seed = match raw.get("seed") {
        None | Some(Value::Null) => 0,
        Some(v) => v.as_u64().ok_or_else(|| anyhow!("'seed' must be a whole number ≥ 0"))?,
    };
    // a mesh-convergence case solves its own meshes
    let tier = text(&raw, "tier").unwrap_or_default();
    let convergence = tier.trim_start_matches("fea.") == "convergence" || (tier.is_empty() && post.iter().any(|s| s.op == "mesh_convergence"));
    let solve = match raw.get("solve") {
        None | Some(Value::Null) => !(convergence && !post.is_empty()),
        Some(Value::Bool(b)) => *b,
        _ => bail!("'solve' must be true or false"),
    };
    if checks.is_empty() && !raw.contains_key("excitation_hz") && !post.iter().any(|s| s.op == "explore_outcomes") {
        warnings.push("the case has no checks: it passes if it solves".into());
    }
    Ok(Case { id, raw, steps, post, checks, solve, seed, warnings })
}

/// Read a JSON or YAML file.
fn read_value(path: &Path) -> Result<Value> {
    let len = std::fs::metadata(path).with_context(|| format!("cannot read case {}", path.display()))?.len();
    if len > MAX_CASE_BYTES {
        bail!("case {} is too large ({} MB)", path.display(), len / 1_000_000);
    }
    let s = std::fs::read_to_string(path).with_context(|| format!("cannot read case {}", path.display()))?;
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if matches!(ext.as_str(), "yaml" | "yml") { serde_yaml_ng::from_str(&s).with_context(|| format!("{} is not valid YAML", path.display())) } else { serde_json::from_str(&s).with_context(|| format!("{} is not valid JSON", path.display())) }
}

// ---------- face selectors ----------

fn opt_coords(sel: &Value, k: &str) -> Result<Option<[Option<f64>; 3]>> {
    let Some(v) = sel.get(k) else { return Ok(None) };
    let a = v.as_array().filter(|a| a.len() == 3 && a.iter().all(|x| x.is_null() || x.is_number())).ok_or_else(|| anyhow!("selector '{k}' must be [x, y, z] (null = any): {sel}"))?;
    Ok(Some([a[0].as_f64(), a[1].as_f64(), a[2].as_f64()]))
}

/// Does a face match a selector object? Keys: body, normal, centroid (± tol), min_area, facing, away_from.
pub fn match_face(f: &PatchInfo, sel: &Value) -> Result<bool> {
    let obj = sel.as_object().ok_or_else(|| anyhow!("face selector must be a name or an object: {sel}"))?;
    if let Some(k) = obj.keys().find(|k| !["body", "normal", "centroid", "tol", "min_area", "facing", "away_from", "exclude"].contains(&k.as_str())) {
        bail!("unknown key '{k}' in face selector {sel}");
    }
    let num = |k: &str, d: f64| match obj.get(k) {
        None => Ok(d),
        Some(v) => v.as_f64().ok_or_else(|| anyhow!("selector '{k}' must be a number: {sel}")),
    };
    if let Some(b) = obj.get("body") {
        let b = b.as_str().ok_or_else(|| anyhow!("selector 'body' must be a name: {sel}"))?;
        if !f.name.strip_prefix(b).is_some_and(|r| r.starts_with('.')) {
            return Ok(false);
        }
    }
    let within = |want: Option<[Option<f64>; 3]>, got: &[f64; 3], tol: f64| want.is_none_or(|w| w.iter().zip(got).all(|(w, g)| w.is_none_or(|w| (w - g).abs() <= tol)));
    if !within(opt_coords(sel, "normal")?, &f.normal, 0.05) || !within(opt_coords(sel, "centroid")?, &f.centroid, num("tol", 0.5)?) || f.area_mm2 < num("min_area", 0.0)? {
        return Ok(false);
    }
    // the outward normal points toward / away from a point (|cos| > 0.3)
    for (k, sign) in [("facing", 1.0), ("away_from", -1.0)] {
        if let Some(p) = opt_coords(sel, k)? {
            let [Some(x), Some(y), Some(z)] = p else { bail!("selector '{k}' needs three numbers: {sel}") };
            let v = [x - f.centroid[0], y - f.centroid[1], z - f.centroid[2]];
            let len = v.iter().map(|c| c * c).sum::<f64>().sqrt().max(1e-9);
            let cos = v.iter().zip(&f.normal).map(|(a, b)| a * b).sum::<f64>() / len;
            if sign * cos < 0.3 {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Replace selector objects by the names of the faces they match.
pub fn resolve_faces(spec: &[Value], faces: &[PatchInfo]) -> Result<Vec<String>> {
    let mut out: Vec<String> = Vec::new();
    for item in spec {
        if let Some(s) = item.as_str() {
            out.push(s.to_string());
            continue;
        }
        let pick = |sel: &Value| -> Result<Vec<String>> { Ok(faces.iter().map(|f| Ok(match_face(f, sel)?.then(|| f.name.clone()))).collect::<Result<Vec<_>>>()?.into_iter().flatten().collect()) };
        let mut hits = pick(item)?;
        for ex in item.get("exclude").and_then(|v| v.as_array()).into_iter().flatten() {
            let drop = pick(ex)?;
            if drop.is_empty() {
                bail!("exclude selector matched nothing: {ex}");
            }
            hits.retain(|h| !drop.contains(h));
        }
        if hits.is_empty() {
            bail!("face selector matched nothing: {item}");
        }
        out.extend(hits);
    }
    let mut seen = BTreeSet::new();
    out.retain(|f| seen.insert(f.clone()));
    Ok(out)
}

// ---------- running ----------

fn sha256(path: &Path) -> Result<String> {
    let mut f = std::fs::File::open(path).with_context(|| format!("cannot read {}", path.display()))?;
    let mut h = Sha256::new();
    std::io::copy(&mut f, &mut h).with_context(|| format!("cannot read {}", path.display()))?;
    Ok(h.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

fn lock(core: &Core) -> std::sync::MutexGuard<'_, Session> {
    core.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

struct Runner<'a> {
    core: Shared,
    opts: &'a Options,
    root: PathBuf,
    id: String,
    seed: u64,
    inputs: BTreeMap<String, String>,
    input_files: BTreeSet<PathBuf>,
    files: Vec<String>,
    warnings: Vec<String>,
    estimate: bool,
}

impl Runner<'_> {
    fn note_input(&mut self, key: &str, path: &Path) -> Result<()> {
        if let Ok(c) = std::fs::canonicalize(path) {
            self.input_files.insert(c);
        }
        if !self.inputs.contains_key(key) {
            let h = sha256(path)?;
            self.inputs.insert(key.to_string(), h);
        }
        Ok(())
    }

    /// Key for a file found by its full path: relative to the root when it lies inside.
    fn key(&self, path: &Path) -> String {
        let full = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
        full.strip_prefix(&self.root).unwrap_or(&full).to_string_lossy().to_string()
    }

    /// An output file name inside the output directory; never one of the inputs.
    fn output(&mut self, name: &str) -> Result<PathBuf> {
        let p = self.opts.out.join(name);
        if std::fs::canonicalize(&p).is_ok_and(|c| self.input_files.contains(&c)) {
            bail!("output {} would overwrite an input of this case", p.display());
        }
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d).with_context(|| format!("cannot create {}", d.display()))?;
        }
        self.files.push(name.to_string());
        Ok(p)
    }

    /// Full paths for link_cad, and everything a rebuild depends on as inputs.
    fn cad_inputs(&mut self, args: &mut Map<String, Value>) -> Result<()> {
        for k in ["path", "params", "folder"] {
            let Some(p) = text(args, k) else { continue };
            let full = self.root.join(&p);
            if k != "folder" {
                self.note_input(&p, &full)?;
            }
            args.insert(k.into(), json!(full.to_string_lossy()));
        }
        let Some(source) = text(args, "path").map(PathBuf::from) else { return Ok(()) };
        if source.extension().is_some_and(|e| e.eq_ignore_ascii_case("fcstd")) {
            let has_part = lock(&self.core).model.bodies.iter().any(|b| matches!(b.shape, crate::geometry::Shape::Step { .. }));
            if !has_part {
                let name = text(args, "step").unwrap_or_else(|| format!("{}.step", self.id));
                let p = self.output(&name)?;
                args.insert("step".into(), json!(p.to_string_lossy()));
            }
            return Ok(());
        }
        // a script may import its neighbours
        for e in source.parent().into_iter().flat_map(|d| std::fs::read_dir(d).into_iter().flatten()).flatten() {
            let p = e.path();
            if p.is_file() && p.extension().is_some_and(|x| ["py", "json", "yaml", "yml", "toml", "csv"].iter().any(|k| x.eq_ignore_ascii_case(k))) {
                let k = self.key(&p);
                self.note_input(&k, &p)?;
            }
        }
        Ok(())
    }

    fn set_compute(&self) {
        if !self.opts.gpu {
            lock(&self.core).model.analysis.compute = ComputeMode::Cpu;
        }
    }

    fn call(&mut self, label: &str, step: &Step) -> Result<Value> {
        let op = step.op.as_str();
        if self.estimate && op == "apply_design" && lock(&self.core).study.is_none() {
            return Ok(Value::Null);
        }
        if self.estimate && (SOLVES.contains(&op) || NEEDS_RESULT.contains(&op) || op == "save_project") {
            return Ok(Value::Null);
        }
        eprintln!("  {label} {op}");
        let mut args = step.args.clone();
        if READS.contains(&op)
            && let Some(p) = text(&args, "path")
        {
            let full = self.root.join(&p);
            self.note_input(&p, &full)?;
            args.insert("path".into(), json!(full.to_string_lossy()));
        }
        if let Some((_, key, default)) = WRITES.iter().find(|w| w.0 == op) {
            let name = text(&args, key).unwrap_or_else(|| format!("{}{default}", self.id));
            let p = self.output(&name)?;
            args.insert(key.to_string(), json!(p.to_string_lossy()));
            if op == "topology_optimize" && args.get("lattice").is_some_and(|v| v.is_object() || v.as_bool() == Some(true)) {
                self.output(&std::path::Path::new(&name).with_extension("section.png").to_string_lossy())?;
            }
            if op == "topology_optimize" && args.get("step").and_then(|v| v.as_bool()) == Some(true) {
                self.output(&std::path::Path::new(&name).with_extension("step").to_string_lossy())?;
            }
        }
        if op == "link_cad" {
            self.cad_inputs(&mut args)?;
        }
        let cad_dir = if op == "apply_design" && lock(&self.core).model.cad.is_some() {
            let name = text(&args, "export_dir").unwrap_or_else(|| format!("{}-design", self.id));
            let p = self.output(&name)?;
            self.files.pop(); // the files in it are listed instead
            args.insert("export_dir".into(), json!(p.to_string_lossy()));
            Some(name)
        } else {
            None
        };
        if op == "design_gears"
            && let Some(f) = text(&args, "stl_folder")
        {
            let p = self.output(&f)?;
            self.files.pop(); // a folder
            args.insert("stl_folder".into(), json!(p.to_string_lossy()));
        }
        let outcomes = if op == "explore_outcomes" {
            let name = text(&args, "folder").unwrap_or_else(|| format!("{}-outcomes", self.id));
            let p = self.output(&name)?;
            self.files.pop(); // the files in it are listed instead
            args.insert("folder".into(), json!(p.to_string_lossy()));
            Some(name)
        } else {
            None
        };
        if op == "open_outcome"
            && let Some(f) = text(&args, "folder")
        {
            args.insert("folder".into(), json!(self.opts.out.join(f).to_string_lossy()));
        }
        if SEEDED.contains(&op) && !args.contains_key("seed") {
            args.insert("seed".into(), json!(self.seed));
        }
        if !self.opts.gpu && args.get("compute").and_then(|v| v.as_str()).is_some_and(|c| c != "cpu") {
            self.warnings.push(format!("{label} asks for compute '{}', but the run stays on the CPU without --gpu", args["compute"].as_str().unwrap_or("")));
        }
        for k in ["faces", "to_faces", "keep_faces", "away_from"] {
            if let Some(Value::Array(list)) = args.get(k)
                && list.iter().any(|f| !f.is_string())
            {
                let mesh = lock(&self.core).ensure_mesh()?;
                let names = resolve_faces(list, &mesh.patches)?;
                args.insert(k.into(), json!(names));
            }
        }
        // where the loads of a motion act
        for v in args.get_mut("places").and_then(|p| p.as_object_mut()).into_iter().flat_map(|p| p.values_mut()) {
            if let Value::Array(list) = v
                && list.iter().any(|f| !f.is_string())
            {
                let mesh = lock(&self.core).ensure_mesh()?;
                *v = json!(resolve_faces(list, &mesh.patches)?);
            }
        }
        // faces inside the limits of an optimisation, common ones and those of each mix
        let mut limits: Vec<&mut Value> = vec![];
        for (k, v) in args.iter_mut() {
            match (k.as_str(), v) {
                ("limits", v) => limits.push(v),
                ("mixes", Value::Array(m)) => limits.extend(m.iter_mut().filter_map(|x| x.get_mut("limits"))),
                _ => {}
            }
        }
        for l in limits {
            let mut lists: Vec<&mut Value> = vec![];
            if let Some(l) = l.as_object_mut() {
                for (k, v) in l.iter_mut() {
                    match (k.as_str(), v) {
                        ("stress_away_from", v) => lists.push(v),
                        ("displacement", Value::Array(d)) => lists.extend(d.iter_mut().filter_map(|x| x.get_mut("faces"))),
                        _ => {}
                    }
                }
            }
            for v in lists {
                if let Value::Array(list) = v
                    && list.iter().any(|f| !f.is_string())
                {
                    let mesh = lock(&self.core).ensure_mesh()?;
                    *v = json!(resolve_faces(list, &mesh.patches)?);
                }
            }
        }
        let out = self.core.call(op, &Value::Object(args))?;
        // project files may ask for the GPU
        self.set_compute();
        if let Some(png) = &out.image_png {
            let name = format!("{}_{}.png", self.id, label.replace(['[', ']'], ""));
            let p = self.output(&name)?;
            std::fs::write(&p, png).with_context(|| format!("cannot write {}", p.display()))?;
        }
        let reply: Option<Value> = serde_json::from_str(&out.text).ok().filter(|v: &Value| v.is_object());
        if let (Some(dir), Some(r)) = (&cad_dir, &reply) {
            for f in r["files"].as_array().into_iter().flatten().filter_map(|f| Path::new(f.as_str()?).file_name()) {
                self.files.push(Path::new(dir).join(f).to_string_lossy().into());
            }
        }
        if let (Some(dir), Some(r)) = (&outcomes, &reply) {
            let of = |o: &Value| ["stl", "step", "density"].iter().filter_map(|k| o[k].as_str().map(String::from)).collect::<Vec<_>>();
            for f in r["outcomes"].as_array().into_iter().flatten().flat_map(of).chain(["outcomes.json".to_string()]) {
                self.files.push(Path::new(dir).join(f).to_string_lossy().into());
            }
        }
        let written: BTreeSet<PathBuf> = self.files.iter().filter_map(|f| std::fs::canonicalize(self.opts.out.join(f)).ok()).collect();
        // CAD a project refers to is an input as well
        let used: Vec<String> = lock(&self.core)
            .model
            .bodies
            .iter()
            .filter_map(|b| match &b.shape {
                crate::geometry::Shape::Stl { path, .. } | crate::geometry::Shape::Step { path, .. } | crate::geometry::Shape::Pcb { path, .. } => Some(path.clone()),
                _ => None,
            })
            .collect();
        for p in used {
            let path = PathBuf::from(&p);
            if !std::fs::canonicalize(&path).is_ok_and(|c| self.input_files.contains(&c) || written.contains(&c)) {
                let k = self.key(&path);
                self.note_input(&k, &path)?;
            }
        }
        Ok(reply.unwrap_or_else(|| json!({"message": out.text})))
    }

    fn steps(&mut self, key: &str, steps: &[Step]) -> Result<Vec<Value>> {
        let mut out = Vec::new();
        for (i, s) in steps.iter().enumerate() {
            let label = format!("{key}[{i}]");
            let v = self.call(&label, s).with_context(|| format!("{label} ({})", s.op))?;
            out.push(v);
        }
        Ok(out)
    }
}

/// Min and max of every field over the nodes of each material: {material: {field: {min, max, …_at_mm}}}.
fn by_material(s: &Session) -> Value {
    let (Some(mesh), Some(res)) = (&s.mesh, &s.results) else { return json!({}) };
    let mut nodes: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
    for (e, &m) in mesh.elems.iter().zip(&mesh.elem_mat) {
        nodes.entry(m as usize).or_default().extend(e);
    }
    for q in &mesh.shell.quads {
        nodes.entry(q.mat as usize).or_default().extend(q.nodes);
    }
    let last = res.n_steps().saturating_sub(1);
    let fields: Vec<_> = res
        .available_fields()
        .into_iter()
        .filter(|f| res.modes.is_empty() || !f.is_deformation())
        .filter_map(|f| res.scalar(f, last).filter(|v| v.len() == mesh.nodes.len()).map(|v| (f, v)))
        .collect();
    let mut out = Map::new();
    for (m, mut ids) in nodes {
        ids.sort_unstable();
        ids.dedup();
        let at = |i: u32| mesh.nodes[i as usize].map(|c| (c * 100.0).round() / 100.0);
        let mut stats = Map::new();
        for (f, v) in &fields {
            let (mut lo, mut hi) = (ids[0], ids[0]);
            for &i in &ids {
                if v[i as usize] < v[lo as usize] {
                    lo = i;
                }
                if v[i as usize] > v[hi as usize] {
                    hi = i;
                }
            }
            stats.insert(f.key(), json!({"min": v[lo as usize], "min_at_mm": at(lo), "max": v[hi as usize], "max_at_mm": at(hi)}));
        }
        out.insert(mesh.materials.get(m).map(|m| m.name.clone()).unwrap_or_else(|| format!("material#{m}")), Value::Object(stats));
    }
    Value::Object(out)
}

/// A field with NaN means the solve broke down. It must not reach the checks: comparisons skip NaN, and
/// the safety factor of a NaN stress reads as its upper cap.
fn reject_nan(s: &Session) -> Result<()> {
    let Some(res) = &s.results else { return Ok(()) };
    let last = res.n_steps().saturating_sub(1);
    for f in res.available_fields() {
        if res.scalar(f, last).is_some_and(|v| v.iter().any(|x| x.is_nan())) {
            bail!("the solution is not valid: field '{}' contains values that are not numbers", f.key());
        }
    }
    Ok(())
}

fn judge(c: &Check, solved: &Value, post: &[Value], materials: &Value) -> Value {
    let mut out = json!({"name": c.name, "op": if c.at_least { ">=" } else { "<=" }, "limit": c.limit, "limit_source": "literal", "at_mm": null});
    let keys = |v: &Value| v.as_object().map(|o| o.keys().cloned().collect::<Vec<_>>().join(", ")).unwrap_or_default();
    let (value, missing) = match &c.what {
        What::Field { field, max, material } => {
            let stat = if *max { "max" } else { "min" };
            out["field"] = json!(field);
            out["stat"] = json!(stat);
            out["material"] = json!(material);
            let (src, missing) = match material {
                Some(m) if materials.get(m).is_none() => (&Value::Null, format!("no elements of material '{m}' (found: {})", keys(materials))),
                Some(m) => (&materials[m][field], format!("no field '{field}' in the results (found: {})", keys(&materials[m]))),
                None => (&solved["fields"][field], format!("no field '{field}' in the results (found: {})", keys(&solved["fields"]))),
            };
            out["at_mm"] = src[format!("{stat}_at_mm")].clone();
            (src[stat].as_f64(), missing)
        }
        What::Quantity(q) => {
            out["field"] = json!(q);
            out["stat"] = json!("value");
            let v = post.iter().chain([solved]).filter_map(|o| o["quantities"].as_array()).flatten().find(|x| x["name"] == json!(q)).and_then(|x| x["value"].as_f64());
            (v, format!("no quantity '{q}' in the results"))
        }
        What::Convergence(r) => {
            out["field"] = json!(format!("discretisation error of {r} [%]"));
            out["stat"] = json!("value");
            let v = post.iter().filter_map(|o| o["convergence"].as_array()).flatten().find(|x| x["response"] == json!(r)).and_then(|x| x["fine_error_pct"].as_f64());
            (v, format!("no mesh convergence of '{r}' in the results"))
        }
    };
    let value = value.filter(|v| v.is_finite());
    out["value"] = json!(value);
    out["pass"] = json!(value.is_some_and(|v| if c.at_least { v >= c.limit } else { v <= c.limit }));
    if value.is_none() {
        out["error"] = json!(missing);
    }
    out
}

/// Natural frequencies clear of the excitation frequencies.
fn modal_check(raw: &Map<String, Value>, modes: &[f64]) -> Result<Option<Value>> {
    let exc: Vec<f64> = match raw.get("excitation_hz") {
        None | Some(Value::Null) => return Ok(None),
        Some(Value::Array(v)) => v.iter().filter_map(|x| x.as_f64()).collect(),
        Some(v) => v.as_f64().into_iter().collect(),
    };
    if exc.is_empty() || exc.iter().any(|e| !(*e > 0.0)) {
        bail!("excitation_hz must be one or more frequencies > 0");
    }
    let get = |k: &str, d: f64| raw.get(k).and_then(|v| v.as_f64()).unwrap_or(d);
    let (sep, above) = (get("separation", 0.2), get("above_factor", 1.4));
    let limit = above * exc.iter().fold(0.0, |a: f64, b| a.max(*b));
    let near: Vec<Value> = modes.iter().flat_map(|f| exc.iter().filter(|e| (f - **e).abs() / **e < sep).map(|e| json!({"mode_hz": *f, "excitation_hz": *e})).collect::<Vec<_>>()).collect();
    let pass = modes.first().is_some_and(|f| *f >= limit || near.is_empty());
    let mut v = json!({"name": "modes clear of excitation", "field": "frequency", "stat": "first", "value": modes.first(), "at_mm": null, "op": ">=", "limit": limit, "pass": pass,
        "excitation_hz": exc, "near": near, "limit_source": format!("first mode >= {above}x the highest excitation, or every mode >= {:.0}% from each", sep * 100.0)});
    if modes.is_empty() {
        v["error"] = json!("the solve returned no modes");
    }
    Ok(Some(v))
}

/// Take out what differs between identical runs (solve times).
fn drop_times(v: &mut Value) {
    match v {
        Value::Object(o) => {
            o.retain(|k, _| k != "seconds" && k != "reused" && !k.ends_with("_seconds"));
            o.values_mut().for_each(drop_times);
        }
        Value::Array(a) => a.iter_mut().for_each(drop_times),
        _ => {}
    }
}

/// Peak memory of this process so far [GB] (Linux).
pub fn peak_memory_gb() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    let kb: f64 = s.lines().find_map(|l| l.strip_prefix("VmHWM:"))?.split_whitespace().next()?.parse().ok()?;
    Some((kb * 1024.0 / 1e9 * 100.0).round() / 100.0)
}

fn base(opts: &Options) -> Value {
    json!({
        "format": FORMAT,
        "simcraft": {"version": VERSION, "commit": COMMIT},
        "compute": if opts.gpu { "gpu allowed" } else { "cpu" },
    })
}

fn load<'a>(opts: &'a Options, result: &mut Value, estimate: bool) -> Result<(Case, Runner<'a>)> {
    let root = std::fs::canonicalize(&opts.root).with_context(|| format!("--root {} is not a directory", opts.root.display()))?;
    let stem = opts.case.file_stem().and_then(|s| s.to_str()).unwrap_or("case").to_string();
    result["id"] = json!(stem);
    let mut r = Runner { core: crate::session::new_core(), opts, root, id: stem.clone(), seed: 0, inputs: BTreeMap::new(), input_files: BTreeSet::new(), files: vec![], warnings: vec![], estimate };
    if opts.scripts {
        r.core.allow_scripts();
    }
    let k = r.key(&opts.case);
    r.note_input(&k, &opts.case)?;
    result["inputs"] = json!(r.inputs);
    let case = parse_case(read_value(&opts.case)?, &stem)?;
    r.id = case.id.clone();
    r.seed = case.seed;
    r.warnings = case.warnings.clone();
    for k in ["id", "title", "description", "assumptions", "tier", "parts"] {
        if let Some(v) = case.raw.get(k) {
            result[k] = v.clone();
        }
    }
    result["seed"] = json!(case.seed);
    Ok((case, r))
}

fn run_inner(opts: &Options, result: &mut Value) -> Result<bool> {
    let (case, mut r) = load(opts, result, false)?;
    let done = execute(&case, &mut r, result);
    // on an error too: what was read and warned about so far
    result["inputs"] = json!(r.inputs);
    result["warnings"] = json!(r.warnings);
    // a STEP solid that could not be written is reported, not listed
    r.files.retain(|f| !f.ends_with("-topology.step") || r.opts.out.join(f).exists());
    result["files"] = json!(r.files);
    done
}

fn execute(case: &Case, r: &mut Runner, result: &mut Value) -> Result<bool> {
    let modal = modal_check(&case.raw, &[])?.is_some(); // reject bad frequencies before solving
    r.set_compute();
    let mut solved = Value::Null;
    let outs = r.steps("steps", &case.steps)?;
    if case.solve {
        solved = if case.steps.last().is_some_and(|s| RESULT.contains(&s.op.as_str())) { outs.last().cloned().unwrap_or(Value::Null) } else { r.call("solve", &Step { op: "solve".into(), args: Map::new() }).context("solve")? };
    } else if let Some(i) = case.steps.iter().rposition(|s| RESULT.contains(&s.op.as_str())) {
        solved = outs[i].clone();
    }
    let mut post = r.steps("post", &case.post)?;
    for (s, v) in case.post.iter().zip(&mut post) {
        v["op"] = json!(s.op);
    }
    reject_nan(&lock(&r.core))?;
    let materials = by_material(&lock(&r.core));
    let modes: Vec<f64> = solved["modes"].as_array().into_iter().flatten().filter_map(|m| m["frequency_hz"].as_f64()).collect();
    let mut checks: Vec<Value> = if modal { modal_check(&case.raw, &modes)?.into_iter().collect() } else { vec![] };
    // parts found by numbers can also come before the model
    let known: Vec<Value> = post.iter().cloned().chain(case.steps.iter().zip(&outs).filter(|(s, _)| BY_NUMBERS.contains(&s.op.as_str())).map(|(_, v)| v.clone())).collect();
    checks.extend(case.checks.iter().map(|c| judge(c, &solved, &known, &materials)));
    for (i, f) in case.raw.get("render").and_then(|v| v.as_array()).into_iter().flatten().enumerate() {
        let field = f.as_str().ok_or_else(|| anyhow!("render[{i}] must be a field name"))?;
        eprintln!("  render {field}");
        let view = case.raw.get("view").cloned().unwrap_or(json!("iso"));
        let img = r.core.call("render_image", &json!({"field": field, "view": view, "width": 900, "height": 700})).with_context(|| format!("render[{i}]"))?;
        let p = r.output(&format!("{}_{field}.png", case.id))?;
        std::fs::write(&p, img.image_png.unwrap_or_default()).with_context(|| format!("cannot write {}", p.display()))?;
    }
    for w in solved["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()) {
        r.warnings.push(w.to_string());
    }
    for (s, v) in case.post.iter().zip(&post).filter(|(s, _)| s.op == "topology_optimize") {
        // limits of the optimisation are checks as well: an unmet one fails the case
        for l in v["limits"].as_array().into_iter().flatten() {
            checks.push(json!({"name": format!("limit: {}", l["name"].as_str().unwrap_or("")), "op": if l["at_least"] == json!(true) { ">=" } else { "<=" }, "limit": l["limit"], "limit_source": "topology_optimize", "at_mm": null, "field": l["name"], "stat": "value", "value": l["value"], "pass": l["met"]}));
        }
        r.warnings.extend(v["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()).map(|w| format!("{}: {w}", s.op)));
    }
    for (s, v) in case.post.iter().zip(&post).filter(|(s, _)| BY_NUMBERS.contains(&s.op.as_str())) {
        r.warnings.extend(v["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()).map(|w| format!("{}: {w}", s.op)));
    }
    for (i, (_, v)) in case.post.iter().zip(&post).filter(|(s, _)| s.op == "explore_outcomes").enumerate() {
        // nothing to choose from is a failure, whatever else is checked
        let valid = v["quantities"].as_array().into_iter().flatten().find(|q| q["name"] == json!("Valid outcomes")).and_then(|q| q["value"].as_f64());
        checks.push(json!({"name": if i == 0 { "at least one valid outcome".to_string() } else { format!("at least one valid outcome ({})", i + 1) }, "op": ">=", "limit": 1.0, "limit_source": "explore_outcomes", "at_mm": null, "field": "Valid outcomes", "stat": "value", "value": valid, "pass": valid.is_some_and(|n| n >= 1.0)}));
        for o in v["outcomes"].as_array().into_iter().flatten() {
            r.warnings.extend(o["warnings"].as_array().into_iter().flatten().chain(o["mass_kg"].is_null().then(|| &o["reasons"][0])).filter_map(|w| w.as_str()).map(|w| format!("{}: {w}", o["name"].as_str().unwrap_or(""))));
        }
    }
    for v in post.iter_mut().chain([&mut solved]) {
        drop_times(v);
    }
    for k in ["analysis", "note", "fields", "reactions", "modes", "quantities", "s_parameters", "curves"] {
        if let Some(v) = solved.get(k) {
            result[k] = v.clone();
        }
    }
    result["mesh"] = solved.get("info").cloned().unwrap_or(Value::Null);
    if let Some(st) = lock(&r.core).study.as_ref().filter(|st| !st.parameters.is_empty() && st.kind != "convergence") {
        let mut v = crate::session::study_json(st);
        drop_times(&mut v);
        result["study"] = v;
    }
    for (s, v) in case.steps.iter().zip(&outs).chain(case.post.iter().zip(&post)).filter(|(s, _)| s.op == "apply_design") {
        if v["values"].is_object() {
            result["design"] = json!({"op": s.op, "applied": v["applied"], "values": v["values"]});
        }
    }
    result["by_material"] = materials;
    result["post"] = json!(post);
    let pass = checks.iter().all(|c| c["pass"] == json!(true));
    result["checks"] = json!(checks);
    Ok(pass)
}

/// Run a case and write `<out>/result.json`.
pub fn run(opts: &Options) -> Outcome {
    let t0 = std::time::Instant::now();
    let mut result = base(opts);
    let path = opts.out.join("result.json");
    let fail = |result: &mut Value, e: anyhow::Error| {
        result["status"] = json!("error");
        result["pass"] = json!(false);
        result["error"] = json!(format!("{e:#}"));
        2
    };
    // an old result must never pass for this run's
    let ready = (|| -> Result<()> {
        std::fs::create_dir_all(&opts.out).with_context(|| format!("cannot create {}", opts.out.display()))?;
        if std::fs::canonicalize(&path).is_ok_and(|p| std::fs::canonicalize(&opts.case).is_ok_and(|c| c == p)) {
            bail!("the case file is {}, which this run would overwrite", path.display());
        }
        match std::fs::remove_file(&path) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e).with_context(|| format!("cannot replace {}", path.display())),
            _ => Ok(()),
        }
    })();
    if let Err(e) = ready {
        let exit_code = fail(&mut result, e);
        return Outcome { exit_code, result };
    }
    let mut exit_code = match run_inner(opts, &mut result) {
        Ok(pass) => {
            result["status"] = json!(if pass { "pass" } else { "fail" });
            result["pass"] = json!(pass);
            !pass as i32
        }
        Err(e) => fail(&mut result, e),
    };
    result["run"] = json!({"finished_utc": crate::report::now_utc(), "seconds": (t0.elapsed().as_secs_f64() * 100.0).round() / 100.0, "peak_memory_gb": peak_memory_gb()});
    let write = || -> Result<()> {
        let mut t = tempfile::NamedTempFile::new_in(&opts.out)?;
        std::io::Write::write_all(&mut t, (serde_json::to_string_pretty(&result)? + "\n").as_bytes())?;
        #[cfg(unix)]
        std::fs::set_permissions(t.path(), std::os::unix::fs::PermissionsExt::from_mode(0o644))?;
        t.persist(&path)?;
        Ok(())
    };
    if let Err(e) = write() {
        exit_code = fail(&mut result, e.context(format!("cannot write {}", path.display())));
    }
    Outcome { exit_code, result }
}

/// Memory a solve needs [GB]: (RAM, GPU). Upper estimates: bytes per node were measured over mesh sizes
/// for each kind of analysis (peak resident memory, `tests/batch.rs` checks some) and rounded up.
fn memory_need(model: &crate::model::Model, mesh: &crate::mesh::Mesh, gpu: bool, refine: f64) -> (f64, f64) {
    use crate::model::AnalysisType::*;
    let nodes = mesh.nodes.len() as f64 * refine;
    let cells = mesh.elems.len() as f64 * refine;
    let kind = model.analysis.kind;
    // full-wave grids add the absorbing layer on every side
    let grid = mesh.dims.iter().map(|d| (d + 2 * crate::fdtd::NPML) as f64).product::<f64>() * refine;
    let grid = if model.graded_em() { crate::board_em::count(model).map_or(grid, |n| n as f64 * refine) } else { grid };
    let modes = model.analysis.modes.max(1) as f64;
    // (kB per node, unknowns per node of an assembled matrix; 0 = none)
    let (kb, dof) = match kind {
        StaticStructural if model.analysis.large_deflection => (9.0, 3.0),
        StaticStructural | ThermalStress if refine == 1.0 && crate::fem::use_multigrid(model, mesh) => (2.5, 0.0),
        StaticStructural | ThermalStress => (5.5, 3.0),
        NonlinearStructural => (9.0, 3.0),
        DropTest => (2.5, 0.0),
        Modal | LinearBuckling | HarmonicResponse | ResponseSpectrum | RandomVibration | TransientStructural => (6.5 + 0.1 * modes, 3.0),
        SteadyThermal | TransientThermal | Electrostatic | CurrentFlow | ThermalElectric => (3.0, 1.0),
        Magnetostatic => (10.5, 0.0),
        EddyCurrent | InductionHeating => (19.0, 0.0),
        Fluid | ConjugateHeatTransfer => (4.0, 0.0),
        FullWaveEm | MicrowaveHeating | BroadbandEm | Motor => (0.0, 0.0),
    };
    let em = matches!(kind, FullWaveEm | MicrowaveHeating | BroadbandEm);
    let mut ram = kb * 1e3 * nodes;
    let mut vram = 0.0;
    if em {
        ram = if kind == BroadbandEm { 2000.0 } else { 1000.0 } * grid + 500.0 * cells;
        vram = 108.0 * grid;
    }
    if dof > 0.0 {
        let n = dof * nodes;
        // the direct solver is used up to a fixed amount of work, which bounds its factor (Cauchy–Schwarz)
        let factor = (n * crate::sparse::DIRECT_MAX_FLOPS).sqrt().min(crate::sparse::DIRECT_MAX as f64);
        ram = ram.max(12.0 * factor);
        if n >= crate::sparse::GPU_AUTO_MIN as f64 {
            vram = (27.0 * dof * 12.0 + 56.0) * n;
        }
    }
    let gb = |b: f64, floor: f64| (b / 1e9 + floor).max(0.0);
    (gb(ram, 0.1), if gpu && vram > 0.0 { gb(vram, 0.3) } else { 0.0 })
}

/// Memory of one motor position while it is solved, measured with room to spare.
const MOTOR_BYTES_PER_NODE: f64 = 3000.0;

/// Build the model and mesh of a case and estimate the memory a run needs, without solving.
pub fn estimate(opts: &Options) -> Result<Value> {
    let mut out = base(opts);
    let (case, mut r) = load(opts, &mut out, true)?;
    r.set_compute();
    r.steps("steps", &case.steps)?;
    r.steps("post", &case.post)?;
    let motor = lock(&r.core).model.clone();
    if motor.analysis.kind == crate::model::AnalysisType::Motor {
        let spec = motor.motor.as_ref().ok_or_else(|| anyhow!("no motor yet; describe it with set_motor"))?;
        let m = crate::motor::mesh::build(spec)?;
        // each rotor position solved at the same time keeps its matrix and factor; the fields stay in memory
        let rings = if spec.flux == crate::motor::Flux::Axial { spec.slices as usize } else { 1 };
        let at_once = rayon::current_num_threads().min(m.steps * rings) as f64;
        let ram = 0.15 + m.nodes.len() as f64 * (at_once * MOTOR_BYTES_PER_NODE + 2.0 * 8.0 * (m.steps * rings) as f64) / 1e9;
        out["analysis"] = json!(motor.analysis.kind.label());
        out["elements"] = json!(m.tris.len() * rings);
        out["nodes"] = json!(m.nodes.len() * rings);
        out["ram_gb"] = json!((ram.max(peak_memory_gb().unwrap_or(0.0)) * 100.0).ceil() / 100.0);
        out["gpu_gb"] = json!(0.0);
        out["gpu_need"] = Value::Null;
        out["notes"] = json!(["Upper estimate for this process; the motor analysis does not use the GPU."]);
        out["warnings"] = json!(r.warnings);
        return Ok(out);
    }
    let mut s = lock(&r.core);
    let mesh = s.ensure_mesh()?;
    let mut notes = vec!["Upper estimate; runs usually need less. RAM is for this process, GPU memory is only used with --gpu.".to_string()];
    let has = |op: &str| case.steps.iter().chain(&case.post).any(|s| s.op == op);
    // the convergence study halves the element size
    let refine = if has("mesh_convergence") {
        notes.push("Includes the finest mesh of mesh_convergence (half the element size, 8 times the elements).".into());
        8.0
    } else {
        1.0
    };
    if s.model.mesh.adaptive_passes > 0 {
        notes.push("Adaptive refinement adds elements during the solve; they are not included.".into());
    }
    if ["run_parameter_study", "optimize_design", "surrogate_optimize"].iter().any(|o| has(o)) {
        notes.push("Designs of a study may need larger meshes than the starting one; they are not included.".into());
    }
    let (mut ram, vram) = memory_need(&s.model, &mesh, opts.gpu, refine);
    if has("topology_optimize") || has("explore_outcomes") {
        // always assembles the matrix; member sizes add lists of the elements within reach
        let size = |k: &str| case.post.iter().flat_map(|p| p.args.get("mixes").and_then(|m| m.as_array()).into_iter().flatten().filter_map(|m| m.get("manufacturing")).chain(p.args.get("manufacturing"))).filter_map(|m| m.get(k)?.as_f64()).fold(0.0, f64::max) / mesh.h;
        let near = 16.0 * 4.19 * size("min_member_mm").powi(3) + 4.0 * 4.19 * (0.5 * size("max_member_mm")).powi(3);
        ram = ram.max((9e3 + near) * mesh.nodes.len() as f64 / 1e9 + 0.1);
    }
    // meshing has just happened in this process: never report less
    ram = ram.max(peak_memory_gb().unwrap_or(0.0));
    let up = |x: f64| (x * 100.0).ceil() / 100.0;
    out["analysis"] = json!(s.model.analysis.kind.label());
    out["elements"] = json!(mesh.elems.len());
    out["nodes"] = json!(mesh.nodes.len());
    out["ram_gb"] = json!(up(ram));
    out["gpu_gb"] = json!(up(vram));
    // ready for `gpu-lock run --need`
    out["gpu_need"] = if vram > 0.0 { json!(format!("{}G", vram.ceil() as u64)) } else { Value::Null };
    out["notes"] = json!(notes);
    out["warnings"] = json!(r.warnings);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_result_with_nan_is_refused() {
        let core = crate::session::new_core();
        for (t, a) in [
            ("add_box", json!({"name": "B", "size": [10, 10, 10]})),
            ("add_fixed_support", json!({"faces": ["B.xmin"]})),
            ("add_force", json!({"faces": ["B.xmax"], "vector": [1, 0, 0]})),
            ("solve", json!({})),
        ] {
            core.call(t, &a).unwrap();
        }
        let mut s = lock(&core);
        reject_nan(&s).unwrap();
        let mut r = (**s.results.as_ref().unwrap()).clone();
        r.vm.as_mut().unwrap()[3] = f64::NAN;
        s.results = Some(std::sync::Arc::new(r));
        assert!(reject_nan(&s).unwrap_err().to_string().contains("von_mises"));
    }
}
