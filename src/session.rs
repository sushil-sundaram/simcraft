//! Shared application state and the tool API used by both the GUI and the MCP server.

use crate::fem;
use crate::geometry::*;
use crate::material::{self, Material};
use crate::mesh::{self, Mesh};
use crate::model::*;
use crate::render::{self, Camera, Display};
use crate::results::{Field, Results};
use anyhow::{Context, Result, anyhow, bail};
use serde_json::{Value, json};
use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

pub struct Session {
    /// Test hook: GUI state requested by the hidden `__ui` tool (consumed by the window).
    pub ui_request: Option<Value>,
    /// Model snapshots before each change (newest last) and undone ones, for undo / redo.
    pub undo: Vec<Model>,
    pub redo: Vec<Model>,
    undo_revs: Vec<u64>,
    redo_revs: Vec<u64>,
    /// Monotonic revision tag of the current `Model` and the last saved revision (None if recovered/unsaved).
    pub model_rev: u64,
    next_model_rev: u64,
    saved_rev: Option<u64>,
    pub model: Model,
    pub mesh: Option<Arc<Mesh>>,
    mesh_rev: u64,
    mesh_mode: (bool, bool),
    pub geom_rev: u64,
    pub results: Option<Arc<Results>>,
    pub results_stale: bool,
    /// Last solved motor section; it does not touch the 3D results.
    pub motor: Option<Arc<crate::motor::MotorResult>>,
    /// Bumped on every change; the GUI uses it to refresh.
    pub revision: u64,
    pub display: Display,
    /// View preset requested through the API, consumed by the GUI.
    pub view_request: Option<String>,
    pub selection: Vec<String>,
    pub log: Vec<String>,
    pub project_path: Option<String>,
    pub last_error: Option<String>,
    /// To-do list from the simulation planner.
    pub plan: Option<crate::assistant::Plan>,
    /// Surrogates fitted to the current study: (runs, parameters, responses) key and the set.
    pub surrogate: Option<((usize, Vec<crate::study::Parameter>, Vec<String>), Arc<crate::study::SurrogateSet>)>,
    /// Last parameter study / optimization / topology run.
    pub study: Option<crate::study::Study>,
    /// Last answer of `design_joint`, for its housing.
    pub joint: Option<Value>,
    /// Last answer of `pcb_power`, for its maps.
    pub power: Option<Arc<crate::kicad::power::Power>>,
    /// Last answer of `pcb_signals`, for its maps.
    pub signals: Option<Arc<crate::kicad::signals::Signals>>,
    /// Last answer of `pcb_supply`, for its maps.
    pub supply: Option<Arc<crate::kicad::supply::Supply>>,
    /// Last answer of `pcb_emissions`, for its maps.
    pub emissions: Option<Arc<crate::kicad::emissions::Emissions>>,
    /// Last answer of `pcb_eyes`, for its maps.
    pub eyes: Option<Arc<crate::kicad::eyes::Eyes>>,
    /// Last run of `pcb_check`: its board, and the checks that could not run.
    pub checkup: Option<Arc<crate::kicad::checkup::Run>>,
}

impl Default for Session {
    fn default() -> Self {
        Session {
            model: Model::default(),
            mesh: None,
            mesh_rev: u64::MAX,
            mesh_mode: (false, false),
            geom_rev: 0,
            results: None,
            results_stale: false,
            motor: None,
            revision: 1,
            display: Display::default(),
            view_request: None,
            selection: vec![],
            log: vec!["SimCraft ready.".into()],
            project_path: None,
            last_error: None,
            plan: None,
            undo: Vec::new(),
            ui_request: None,
            redo: Vec::new(),
            undo_revs: Vec::new(),
            redo_revs: Vec::new(),
            model_rev: 0,
            next_model_rev: 1,
            saved_rev: Some(0),
            study: None,
            joint: None,
            power: None,
            signals: None,
            supply: None,
            checkup: None,
            emissions: None,
            eyes: None,
            surrogate: None,
        }
    }
}

impl Session {
    fn bump_model_rev(&mut self) {
        self.model_rev = self.next_model_rev;
        self.next_model_rev += 1;
    }
    pub fn invalidate_geometry(&mut self) {
        self.geom_rev += 1;
        self.results = None;
        self.results_stale = false;
        self.display.show_results = false;
        self.selection.clear();
        self.revision += 1;
    }
    pub fn touch_geometry(&mut self) {
        self.invalidate_geometry();
        self.bump_model_rev();
    }
    pub fn touch_setup(&mut self) {
        if self.results.is_some() {
            self.results_stale = true;
        }
        self.revision += 1;
        self.bump_model_rev();
    }
    pub fn motor_stale(&self) -> bool {
        self.motor.as_ref().is_some_and(|r| r.stale(self.model.motor.as_ref(), &self.model.materials()))
    }
    fn is_motor(&self) -> bool {
        self.model.analysis.kind == AnalysisType::Motor
    }
    pub fn mesh_key(&self) -> (u64, bool, bool, u64) {
        (self.geom_rev, self.model.mesh_with_enclosure(), self.model.mesh_fitted(), self.element_size().to_bits())
    }
    pub fn install_mesh(&mut self, m: Mesh, rev: u64, mode: (bool, bool)) -> Option<Arc<Mesh>> {
        if self.geom_rev != rev || mode.0 != self.model.mesh_with_enclosure() {
            return None;
        }
        let m = Arc::new(m);
        if self.results.as_ref().is_some_and(|r| r.node_len().is_some_and(|n| n != m.nodes.len())) {
            self.results = None;
        }
        self.mesh_mode = mode;
        self.mesh = Some(m.clone());
        self.mesh_rev = self.geom_rev;
        self.revision += 1;
        Some(m)
    }
    pub fn log(&mut self, s: impl Into<String>) {
        let s = s.into();
        self.log.push(s);
        if self.log.len() > 300 {
            self.log.remove(0);
        }
        self.revision += 1;
    }
    pub fn element_size(&self) -> f64 {
        self.model.element_size.unwrap_or_else(|| {
            if self.model.graded_em() {
                return self.model.em_cell();
            }
            let geo = mesh::auto_size(&self.model.bodies, self.model.mesh_with_enclosure());
            // imported boards need ≥ 2 cells through their thickness
            let pcb_t = self.model.bodies.iter().filter_map(|b| match &b.shape {
                Shape::Pcb { data: Some(d), .. } => Some(d.thickness),
                _ => None,
            }).fold(f64::INFINITY, f64::min);
            let geo = if pcb_t.is_finite() { geo.min(((pcb_t / 2.0) * 20.0).floor() / 20.0) } else { geo };
            if !self.fdtd() {
                return geo;
            }
            // full-wave: ≥ 10 cells per wavelength in the densest dielectric, ≤ ~8 M cells
            let mats = self.model.materials();
            let f = self.model.analysis.frequency_hz;
            let eps = self
                .model
                .bodies
                .iter()
                .filter_map(|b| crate::material::find(&mats, &b.material))
                .filter(|m| m.electrical_conductivity < 1e4)
                .map(|m| m.relative_permittivity)
                .fold(1.0, f64::max);
            let lam = 299_792_458.0 / (f * eps.sqrt()) * 1e3;
            let (lo, hi) = mesh::domain_bounds(&self.model.bodies, self.model.mesh_with_enclosure());
            let vol = (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]);
            let floor = (vol / 8e6).cbrt();
            let h = (lam / 10.0).max(floor);
            (h * 10.0).floor() / 10.0
        })
    }
    fn fdtd(&self) -> bool {
        matches!(self.model.analysis.kind, AnalysisType::FullWaveEm | AnalysisType::MicrowaveHeating)
    }
    /// File of the first imported KiCad board.
    /// The board file that 'path' names, or that of the imported board.
    fn board_file(&self, a: &Value, workspace: Option<&std::path::Path>) -> Result<String> {
        let raw = match opt_str(a, "path") {
            Some(p) => p.to_string(),
            None => self.pcb_path().ok_or_else(|| anyhow!("give 'path' (.kicad_pcb) or import a board first"))?,
        };
        Ok(resolve_io_path(&raw, workspace, false, &["kicad_pcb"])?.to_string_lossy().to_string())
    }
    /// The last answers of the board checks.
    pub fn found(&self) -> crate::kicad::checkup::Found {
        crate::kicad::checkup::Found { power: self.power.clone(), signals: self.signals.clone(), eyes: self.eyes.clone(), supply: self.supply.clone(), emissions: self.emissions.clone() }
    }
    pub fn pcb_path(&self) -> Option<String> {
        self.model.bodies.iter().find_map(|b| match &b.shape {
            Shape::Pcb { path, .. } => Some(path.clone()),
            _ => None,
        })
    }
    /// Whether the mesh belongs to the current geometry: the one a solve would use, or the plain voxel
    /// mesh that the results on show live on (topology).
    pub fn mesh_valid(&self) -> bool {
        self.solve_mesh_valid()
            || self.mesh_rev == self.geom_rev
                && self.mesh_mode == (self.model.mesh_with_enclosure(), false)
                && self.mesh.as_ref().is_some_and(|m| m.fitted.is_empty() && self.results.as_ref().is_some_and(|r| r.has(Field::Density) && r.node_len() == Some(m.nodes.len())))
    }
    /// Whether the mesh is the one a solve of the current analysis would use.
    fn solve_mesh_valid(&self) -> bool {
        self.mesh.as_ref().is_some_and(|m| m.elems.len() <= mesh::max_cells_for(&self.model)) && self.mesh_rev == self.geom_rev && self.mesh_mode == (self.model.mesh_with_enclosure(), self.model.mesh_fitted())
    }
    /// Error unless a body of that name (case-insensitive) exists.
    pub fn find_body(&self, name: &str) -> Result<()> {
        if self.model.bodies.iter().any(|b| b.name.eq_ignore_ascii_case(name.trim())) {
            Ok(())
        } else {
            bail!("no body named '{name}' (bodies: {})", self.model.bodies.iter().map(|b| b.name.as_str()).collect::<Vec<_>>().join(", "))
        }
    }
    pub fn ensure_mesh(&mut self) -> Result<Arc<Mesh>> {
        if self.mesh_valid() {
            return Ok(self.mesh.clone().unwrap());
        }
        let h = self.element_size();
        let mode = (self.model.mesh_with_enclosure(), self.model.mesh_fitted());
        let limit = mesh::max_cells_for(&self.model);
        let rev = self.geom_rev;
        let m = mesh::build_for(&self.model, h, limit)?;
        Ok(self.install_mesh(m, rev, mode).expect("session lock held"))
    }
    /// Plain voxel mesh (no boundary fitting), e.g. for topology optimisation on the voxel grid.
    /// Becomes the session mesh so results display on it; the next fitted solve rebuilds.
    pub fn ensure_plain_mesh(&mut self) -> Result<Arc<Mesh>> {
        let m = self.ensure_mesh()?;
        if m.fitted.is_empty() {
            return Ok(m);
        }
        let h = self.element_size();
        let m = Arc::new(mesh::build_mesh_max(&self.model.bodies, h, &self.model.materials(), self.model.mesh_with_enclosure(), mesh::MAX_CELLS)?);
        if self.results.as_ref().is_some_and(|r| r.node_len().is_some_and(|n| n != m.nodes.len())) {
            self.results = None;
        }
        self.mesh_mode = (self.model.mesh_with_enclosure(), false);
        self.mesh = Some(m.clone());
        self.mesh_rev = self.geom_rev;
        self.revision += 1;
        Ok(m)
    }
    fn unique_name(&self, base: &str) -> String {
        let clean: String = base.chars().map(|c| if c.is_alphanumeric() || c == '_' || c == '-' { c } else { '_' }).collect();
        let clean = if clean.is_empty() { "Body".to_string() } else { clean };
        if !self.model.bodies.iter().any(|b| b.name.eq_ignore_ascii_case(&clean)) {
            return clean;
        }
        (2..).map(|i| format!("{clean}{i}")).find(|n| !self.model.bodies.iter().any(|b| b.name.eq_ignore_ascii_case(n))).unwrap()
    }
    fn default_name(&self, kind: &str) -> String {
        let n = self.model.bodies.len() + 1;
        self.unique_name(&format!("{kind}{n}"))
    }
    pub fn add_body(&mut self, name: Option<&str>, kind: &str, shape: Shape, op: Op, material: Option<&str>) -> Result<String> {
        self.add_body_role(name, kind, shape, op, material, Role::Solid)
    }
    pub fn add_body_role(&mut self, name: Option<&str>, kind: &str, shape: Shape, op: Op, material: Option<&str>, role: Role) -> Result<String> {
        shape.validate()?;
        let name = match name {
            Some(n) if !n.trim().is_empty() => self.unique_name(n),
            _ => self.default_name(kind),
        };
        let material = match material {
            Some(m) => self.resolve_material(m)?.name,
            None => self
                .model
                .bodies
                .iter()
                .rev()
                .find(|b| b.op == Op::Add && b.role.is_solid())
                .map(|b| b.material.clone())
                .unwrap_or_else(default_material),
        };
        self.model.bodies.push(Body { name: name.clone(), shape, op, material, role, clearance_mm: 0.0, build_direction: None });
        self.touch_geometry();
        self.log(format!("Added body '{name}' ({})", if op == Op::Add { "add" } else { "subtract" }));
        Ok(name)
    }
    /// Add a body with the operation, material, role and clearance of a tool call.
    fn add_body_args(&mut self, a: &Value, name: Option<&str>, kind: &str, shape: Shape) -> Result<String> {
        let (op, role, clearance_mm) = (op(a)?, role(a)?.unwrap_or_default(), opt_num(a, "clearance_mm").unwrap_or(0.0));
        check_role(&shape, op, role, clearance_mm)?;
        let n = self.add_body_role(name, kind, shape, op, opt_str(a, "material"), role)?;
        let up = build_direction(a)?.flatten();
        let b = self.model.bodies.last_mut().unwrap();
        (b.clearance_mm, b.build_direction) = (clearance_mm, up);
        Ok(n)
    }
    pub fn resolve_material(&self, name: &str) -> Result<Material> {
        let lib = self.model.materials();
        material::find(&lib, name).ok_or_else(|| {
            anyhow!("unknown material '{name}'. Available: {:?}", lib.iter().map(|m| m.name.clone()).collect::<Vec<_>>())
        })
    }
    /// Add a material to the model, in place of one with the same name.
    pub fn install_material(&mut self, m: Material) {
        self.model.custom_materials.retain(|x| x.name != m.name);
        self.model.custom_materials.push(m);
        self.touch_geometry();
    }
    pub fn add_load(&mut self, load: Load) -> Result<u32> {
        // validate faces against the current mesh
        if !load.faces().is_empty() {
            let m = self.ensure_mesh()?;
            m.resolve_faces(load.faces())?;
        }
        if let Some(b) = load.body()
            && !self.model.bodies.iter().any(|x| x.name.eq_ignore_ascii_case(b) && x.role.is_solid()) {
                bail!("no solid body named '{b}' (bodies: {:?})", self.model.bodies.iter().map(|x| x.name.clone()).collect::<Vec<_>>());
            }
        let id = self.model.next_id.max(1);
        self.model.next_id = id + 1;
        let label = load.label();
        let summary = load.summary();
        let needs_remesh = matches!(load, Load::BoltPretension { .. });
        self.model.loads.push(LoadItem { id, case: None, load });
        if needs_remesh {
            self.touch_geometry();
        } else {
            self.touch_setup();
        }
        self.log(format!("Added {label} #{id}: {summary}"));
        Ok(id)
    }

    pub fn model_json(&self) -> Value {
        let bodies: Vec<Value> = self
            .model
            .bodies
            .iter()
            .map(|b| json!({"name": b.name, "operation": b.op, "role": b.role.label(), "clearance_mm": b.clearance_mm, "build_direction": b.build_direction, "material": b.material, "shape": b.shape}))
            .collect();
        let loads: Vec<Value> = self
            .model
            .loads
            .iter()
            .map(|l| json!({"id": l.id, "type": l.load.label(), "case": l.case, "summary": l.load.summary(), "definition": l.load}))
            .collect();
        let contacts: Vec<Value> = self
            .model
            .contacts
            .iter()
            .map(|c| json!({"id": c.id, "summary": c.summary(), "definition": c}))
            .collect();
        let mesh = if self.mesh_valid() {
            let m = self.mesh.as_ref().unwrap();
            json!({"element_size_mm": m.h, "elements": m.elems.len(), "shell_elements": m.shell.quads.len(), "nodes": m.nodes.len(), "faces": m.patches.len(), "volume_mm3": m.volume_mm3(), "warnings": m.warnings})
        } else {
            json!({"element_size_mm": self.model.element_size, "status": "not generated (generated automatically on solve)"})
        };
        json!({
            "units": "mm, N, MPa, N·m, °C, s",
            "bodies": bodies,
            "contacts": contacts,
            "analysis": {"type": self.model.analysis.kind, "label": self.model.analysis.kind.label(), "modes": self.model.analysis.modes, "reference_temperature_c": self.model.analysis.reference_temperature},
            "loads": loads,
            "mesh": mesh,
            "results": if self.results.is_some() { if self.results_stale { "available (stale: setup changed since solve)" } else { "available" } } else { "none" },
            "motor": self.model.motor,
            "motor_results": match (&self.motor, self.motor_stale()) { (None, _) => "none", (_, true) => "available (stale: the motor changed since the solve)", _ => "available" },
            "display": self.display,
            "gui_selection": self.selection,
            "project_path": self.project_path,
        })
    }

    /// True when the model differs from the last saved / opened / new one.
    pub fn is_dirty(&self) -> bool {
        self.saved_rev != Some(self.model_rev)
    }
    pub fn mark_saved(&mut self) {
        self.saved_rev = Some(self.model_rev);
    }
    /// Write the model to the autosave file (does not change the project path or saved state).
    pub fn autosave(&self) -> Result<()> {
        let p = autosave_path();
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d)?;
        }
        self.save(&p.to_string_lossy())
    }
    pub fn save(&self, path: &str) -> Result<()> {
        let v = json!({"simcraft": 1, "model": self.model, "display": self.display, "plan": self.plan});
        std::fs::write(path, serde_json::to_string_pretty(&v)?)?;
        Ok(())
    }
    pub fn open(&mut self, path: &str) -> Result<()> {
        self.open_in_workspace(path, None)
    }

    pub fn open_in_workspace(&mut self, path: &str, workspace: Option<&std::path::Path>) -> Result<()> {
        let resolved = resolve_io_path(path, workspace, false, &["simcraft", "json"])?;
        let txt = std::fs::read_to_string(&resolved).with_context(|| format!("reading {path}"))?;
        let v: Value = serde_json::from_str(&txt)?;
        let mut model: Model = serde_json::from_value(v.get("model").cloned().unwrap_or(v.clone()))?;
        load_shapes(&mut model, workspace)?;
        self.model = model;
        if let Some(d) = v.get("display")
            && let Ok(d) = serde_json::from_value::<Display>(d.clone()) {
                let dark = self.display.dark;
                self.display = d;
                self.display.dark = dark; // keep the user's theme, not the one saved with the file
            }
        self.plan = v.get("plan").and_then(|p| serde_json::from_value(p.clone()).ok());
        self.mesh = None;
        self.motor = None;
        self.touch_geometry();
        self.project_path = Some(resolved.to_string_lossy().to_string());
        self.view_request = Some("fit".into());
        self.log(format!("Opened {path}"));
        Ok(())
    }
}

#[derive(Default, Clone)]
pub struct Progress {
    pub running: bool,
    pub fraction: f64,
    pub message: String,
}

pub struct Output {
    pub text: String,
    pub image_png: Option<Vec<u8>>,
}
impl Output {
    fn json(v: Value) -> Output {
        Output { text: serde_json::to_string_pretty(&v).unwrap(), image_png: None }
    }
    fn text(s: impl Into<String>) -> Output {
        Output { text: s.into(), image_png: None }
    }
}

/// Read the shapes that a project file only names (STL, STEP, KiCad).
fn load_shapes(model: &mut Model, workspace: Option<&std::path::Path>) -> Result<()> {
    let mut step_cache: std::collections::HashMap<(String, u64), Vec<crate::step::StepData>> = Default::default();
    for b in model.bodies.iter_mut() {
        if let Shape::Stl { path: sp, scale, offset, data } = &mut b.shape {
            let asset = resolve_io_path(sp, workspace, false, &["stl"])?;
            *data = Some(Arc::new(load_stl(&asset.to_string_lossy(), *scale, *offset)?));
        }
        if let Shape::Step { path: sp, part_index, scale, offset, data, .. } = &mut b.shape {
            let asset = resolve_io_path(sp, workspace, false, &["step", "stp"])?;
            let key_path = asset.to_string_lossy().to_string();
            let parts = match step_cache.entry((key_path.clone(), scale.to_bits())) {
                std::collections::hash_map::Entry::Occupied(e) => e.into_mut(),
                std::collections::hash_map::Entry::Vacant(e) => {
                    e.insert(crate::step::load_step_bodies(&key_path, *scale, [0.0; 3], None)?)
                }
            };
            let part = parts.get(*part_index).ok_or_else(|| {
                anyhow!("STEP '{sp}' only has {} part(s) (missing part_index {part_index})", parts.len())
            })?;
            *data = Some(Arc::new(part.translated(*offset)));
        }
        if let Shape::Pcb { path: pp, data, .. } = &mut b.shape {
            let asset = resolve_io_path(pp, workspace, false, &["kicad_pcb"])?;
            *data = Some(Arc::new(crate::kicad::PcbData::load(&asset.to_string_lossy())?));
        }
    }
    Ok(())
}

pub const MAX_PROJECT_BYTES: u64 = 64 * 1024 * 1024;

/// Resolve and validate a file path for read/write tools.
/// Checks for NUL bytes, validates the file extension against `allowed_exts` (when non-empty),
/// and enforces containment inside `workspace` (resolving symlinks and `..`) when set.
pub fn resolve_io_path(raw: &str, workspace: Option<&std::path::Path>, write: bool, allowed_exts: &[&str]) -> Result<std::path::PathBuf> {
    if raw.is_empty() || raw.contains('\0') {
        bail!("invalid file path");
    }
    let candidate = std::path::Path::new(raw);
    if !allowed_exts.is_empty() {
        let ext = candidate.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        if !allowed_exts.iter().any(|a| *a == ext) {
            bail!("unsupported file extension for '{raw}' (expected: {})", allowed_exts.iter().map(|e| format!(".{e}")).collect::<Vec<_>>().join(", "));
        }
    }
    let Some(root) = workspace else {
        return Ok(candidate.to_path_buf());
    };
    let canon_root = std::fs::canonicalize(root).with_context(|| format!("invalid workspace directory {}", root.display()))?;
    let joined = if candidate.is_absolute() { candidate.to_path_buf() } else { canon_root.join(candidate) };
    if !write {
        let canon = std::fs::canonicalize(&joined).with_context(|| format!("reading {raw}"))?;
        if !canon.starts_with(&canon_root) {
            bail!("path '{raw}' is outside workspace {}", canon_root.display());
        }
        return Ok(canon);
    }
    if let Ok(meta) = std::fs::symlink_metadata(&joined)
        && meta.file_type().is_symlink() {
            let target = std::fs::canonicalize(&joined).with_context(|| format!("resolving {raw}"))?;
            if !target.starts_with(&canon_root) {
                bail!("path '{raw}' points outside workspace {}", canon_root.display());
            }
        }
    // Walk up to the deepest existing ancestor so we can canonicalize it and validate relative tail.
    let mut existing = joined.as_path();
    let mut tail: Vec<std::ffi::OsString> = Vec::new();
    while !existing.exists() {
        let Some(name) = existing.file_name() else {
            bail!("invalid output path '{raw}'");
        };
        tail.push(name.to_os_string());
        let Some(p) = existing.parent() else {
            bail!("invalid output path '{raw}'");
        };
        existing = p;
    }
    let mut out = std::fs::canonicalize(existing).with_context(|| format!("resolving parent of {raw}"))?;
    if !out.starts_with(&canon_root) {
        bail!("path '{raw}' is outside workspace {}", canon_root.display());
    }
    for comp in tail.into_iter().rev() {
        if comp == ".." {
            bail!("path '{raw}' contains invalid traversal");
        }
        out.push(comp);
    }
    Ok(out)
}

/// External STL / KiCad PCB paths referenced inside a `.simcraft` project that lie outside the
/// project's own directory (or its subdirectories).
pub fn external_assets(project_path: &str) -> Result<Vec<String>> {
    let p = std::path::Path::new(project_path);
    let meta = std::fs::metadata(p).with_context(|| format!("reading {project_path}"))?;
    if meta.len() > MAX_PROJECT_BYTES {
        bail!("project file '{project_path}' is too large ({} MB)", meta.len() / (1024 * 1024));
    }
    let txt = std::fs::read_to_string(p).with_context(|| format!("reading {project_path}"))?;
    let v: Value = serde_json::from_str(&txt)?;
    let model: Model = serde_json::from_value(v.get("model").cloned().unwrap_or(v))?;
    let base = p.parent().and_then(|d| std::fs::canonicalize(d).ok());
    let mut out = Vec::new();
    for b in &model.bodies {
        let asset = match &b.shape {
            Shape::Stl { path, .. } | Shape::Step { path, .. } | Shape::Pcb { path, .. } => Some(path.as_str()),
            _ => None,
        };
        if let Some(ap) = asset {
            let ap_path = std::path::Path::new(ap);
            let inside = match (&base, std::fs::canonicalize(ap_path).ok()) {
                (Some(dir), Some(canon)) => canon.starts_with(dir),
                (Some(dir), None) if !ap_path.is_absolute() => !ap_path.components().any(|c| matches!(c, std::path::Component::ParentDir)) && dir.join(ap_path).starts_with(dir),
                _ => false,
            };
            if !inside && !out.iter().any(|x| x == ap) {
                out.push(ap.to_string());
            }
        }
    }
    Ok(out)
}

pub struct Core {
    pub session: Mutex<Session>,
    pub progress: Mutex<Progress>,
    /// The part of a longer job that runs now: where it starts and ends on the progress bar, and its name.
    stage: Mutex<Option<(f64, f64, String)>>,
    busy: AtomicBool,
    /// Set by `cancel` (Stop button): the running job stops at its next progress update.
    cancel: AtomicBool,
    pub notify: Mutex<Option<Box<dyn Fn() + Send + Sync>>>,
    /// Set by the GUI so `screenshot_gui` can capture the window.
    pub gui_ctx: Mutex<Option<eframe::egui::Context>>,
    /// Optional root directory confining file-taking tools (`SIMCRAFT_WORKSPACE` / `--workspace`).
    workspace: Mutex<Option<std::path::PathBuf>>,
    /// May linked CAD parts run build scripts? Set with `--allow-scripts`.
    scripts: AtomicBool,
    /// Scripts the user chose in the window.
    chosen_scripts: Mutex<Vec<String>>,
}

impl Core {
    pub fn set_workspace(&self, dir: Option<std::path::PathBuf>) {
        *self.workspace.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = dir;
    }
    /// Let linked CAD parts run their build scripts.
    pub fn allow_scripts(&self) {
        self.scripts.store(true, Ordering::SeqCst);
    }
    /// Let this one script run: the user picked it.
    pub fn allow_script(&self, source: &std::path::Path) {
        let p = std::fs::canonicalize(source).unwrap_or_else(|_| source.to_path_buf()).to_string_lossy().to_string();
        self.chosen_scripts.lock().unwrap_or_else(std::sync::PoisonError::into_inner).push(p);
    }
    /// A script or command runs only with the user's permission: a project file, a case or a chat could name any program.
    fn check_script(&self, source: &str, command: &[String]) -> Result<()> {
        let document = std::path::Path::new(source).extension().is_some_and(|e| e.eq_ignore_ascii_case("fcstd"));
        if document && command.is_empty() || self.scripts.load(Ordering::SeqCst) {
            return Ok(());
        }
        let chosen = command.is_empty() && self.chosen_scripts.lock().unwrap_or_else(std::sync::PoisonError::into_inner).iter().any(|s| s == source);
        if !chosen {
            bail!("this would run a program ({}), which needs the user's permission: start SimCraft with --allow-scripts, or choose the script in the window (GEOMETRY ▸ Link CAD)", if command.is_empty() { source.to_string() } else { command.join(" ") });
        }
        Ok(())
    }
    /// The model's linked part may be built now: allowed, inside the workspace and not changed since.
    fn check_link(&self, model: &Model) -> Result<()> {
        let link = model.cad.as_ref().ok_or_else(|| anyhow!("no CAD part is linked (link_cad)"))?;
        self.check_script(&link.source, &link.command)?;
        let ws = self.workspace_dir();
        for p in [&link.source, &link.folder].into_iter().chain(&link.params) {
            resolve_io_path(p, ws.as_deref(), false, &[])?;
        }
        link.check_unchanged()
    }
    pub fn workspace_dir(&self) -> Option<std::path::PathBuf> {
        self.workspace.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone()
    }
}

pub type Shared = Arc<Core>;

/// Shape moved by d [mm].
fn shift_shape(shape: &Shape, d: [f64; 3]) -> Result<Shape> {
    let add = |p: [f64; 3]| [p[0] + d[0], p[1] + d[1], p[2] + d[2]];
    Ok(match shape.clone() {
        Shape::Box { min, size } => Shape::Box { min: add(min), size },
        Shape::Cylinder { base, axis, radius, height } => Shape::Cylinder { base: add(base), axis, radius, height },
        Shape::Sphere { center, radius } => Shape::Sphere { center: add(center), radius },
        Shape::Stl { path, scale, offset, .. } => {
            let offset = add(offset);
            let data = Some(Arc::new(load_stl(&path, scale, offset)?));
            Shape::Stl { path, scale, offset, data }
        }
        Shape::Step { path, part_index, part_name, scale, offset, thickness, data } => {
            let new_off = add(offset);
            let data = match data {
                Some(prev) => Some(Arc::new(prev.translated(d))),
                None => Some(Arc::new(crate::step::load_step_part(&path, part_index, scale, new_off)?)),
            };
            Shape::Step { path, part_index, part_name, scale, offset: new_off, thickness, data }
        }
        Shape::Pcb { path, offset, data } => Shape::Pcb { path, offset: add(offset), data },
        Shape::Plate { origin, u, v, thickness } => Shape::Plate { origin: add(origin), u, v, thickness },
        Shape::CylShell { base, axis, radius, length, start_deg, span_deg, thickness } => Shape::CylShell { base: add(base), axis, radius, length, start_deg, span_deg, thickness },
    })
}

/// Shape mirrored across the plane {axis = at}.
fn mirror_shape(shape: &Shape, a: usize, at: f64) -> Result<Shape> {
    Ok(match shape.clone() {
        Shape::Box { mut min, size } => {
            min[a] = 2.0 * at - (min[a] + size[a]);
            Shape::Box { min, size }
        }
        Shape::Cylinder { mut base, axis, radius, height } => {
            base[a] = 2.0 * at - base[a] - if axis.idx() == a { height } else { 0.0 };
            Shape::Cylinder { base, axis, radius, height }
        }
        Shape::Sphere { mut center, radius } => {
            center[a] = 2.0 * at - center[a];
            Shape::Sphere { center, radius }
        }
        Shape::Plate { mut origin, mut u, mut v, thickness } => {
            // mirror the corner and the edge vectors, then swap them so the normal stays u × v
            origin[a] = 2.0 * at - origin[a];
            u[a] = -u[a];
            v[a] = -v[a];
            Shape::Plate { origin, u: v, v: u, thickness }
        }
        _ => bail!("mirroring works on boxes, cylinders, spheres and plates (STL, STEP parts and boards cannot be mirrored)"),
    })
}

fn config_dir() -> std::path::PathBuf {
    crate::bridge::token_path().parent().map(|p| p.to_path_buf()).unwrap_or_else(std::env::temp_dir)
}
/// Autosave file (crash recovery).
pub fn autosave_path() -> std::path::PathBuf {
    config_dir().join("autosave.simcraft")
}
/// Recently opened / saved projects, newest first (existing files only).
pub fn recent_files() -> Vec<String> {
    std::fs::read_to_string(config_dir().join("recent.json"))
        .ok()
        .and_then(|t| serde_json::from_str::<Vec<String>>(&t).ok())
        .unwrap_or_default()
        .into_iter()
        .filter(|p| std::path::Path::new(p).exists())
        .collect()
}
fn push_recent(path: &str) {
    let abs = std::fs::canonicalize(path).map(|p| p.to_string_lossy().to_string()).unwrap_or_else(|_| path.to_string());
    let mut v: Vec<String> = recent_files().into_iter().filter(|p| *p != abs).collect();
    v.insert(0, abs);
    v.truncate(10);
    let _ = std::fs::create_dir_all(config_dir());
    let _ = std::fs::write(config_dir().join("recent.json"), serde_json::to_string_pretty(&v).unwrap_or_default());
}

/// Clears the busy flag and the progress bar when a job ends — also when it panics or is cancelled.
struct JobGuard<'a>(&'a Core);
impl Drop for JobGuard<'_> {
    fn drop(&mut self) {
        self.0.busy.store(false, Ordering::SeqCst);
        self.0.cancel.store(false, Ordering::SeqCst);
        *self.0.stage.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = None;
        self.0.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner).running = false;
        self.0.changed();
    }
}

pub fn new_core() -> Shared {
    let workspace = std::env::var_os("SIMCRAFT_WORKSPACE").filter(|v| !v.is_empty()).map(std::path::PathBuf::from);
    Arc::new(Core { session: Mutex::new(Session::default()), progress: Mutex::new(Progress::default()), stage: Mutex::new(None), busy: AtomicBool::new(false), cancel: AtomicBool::new(false), notify: Mutex::new(None), gui_ctx: Mutex::new(None), workspace: Mutex::new(workspace), scripts: AtomicBool::new(std::env::var_os("SIMCRAFT_ALLOW_SCRIPTS").is_some_and(|v| v == "1")), chosen_scripts: Mutex::new(vec![]) })
}

// ---------- argument helpers ----------
fn v3(a: &Value, k: &str) -> Result<V3> {
    let v = a.get(k).ok_or_else(|| anyhow!("missing '{k}' ([x, y, z])"))?;
    let arr = v.as_array().ok_or_else(|| anyhow!("'{k}' must be an array [x, y, z]"))?;
    if arr.len() != 3 {
        bail!("'{k}' must have 3 numbers");
    }
    let mut o = [0.0; 3];
    for i in 0..3 {
        let x = arr[i].as_f64().ok_or_else(|| anyhow!("'{k}' must contain finite numbers"))?;
        if !x.is_finite() {
            bail!("'{k}' must contain finite numbers");
        }
        o[i] = x;
    }
    Ok(o)
}
fn v3_or(a: &Value, k: &str, d: V3) -> Result<V3> {
    if a.get(k).is_some_and(|v| !v.is_null()) { v3(a, k) } else { Ok(d) }
}
fn num(a: &Value, k: &str) -> Result<f64> {
    let x = a.get(k).and_then(|v| v.as_f64()).ok_or_else(|| anyhow!("missing number '{k}'"))?;
    if !x.is_finite() {
        bail!("'{k}' must be finite");
    }
    Ok(x)
}
fn opt_num(a: &Value, k: &str) -> Option<f64> {
    a.get(k).and_then(|v| v.as_f64()).filter(|x| x.is_finite())
}
fn opt_str<'a>(a: &'a Value, k: &str) -> Option<&'a str> {
    a.get(k).and_then(|v| v.as_str())
}
fn faces(a: &Value) -> Result<Vec<String>> {
    match a.get("faces") {
        Some(Value::String(s)) => Ok(vec![s.clone()]),
        Some(Value::Array(v)) => {
            let f: Vec<String> = v.iter().filter_map(|x| x.as_str().map(String::from)).collect();
            if f.is_empty() {
                bail!("'faces' is empty");
            }
            Ok(f)
        }
        _ => bail!("missing 'faces' (array of face names from list_faces)"),
    }
}
fn op(a: &Value) -> Result<Op> {
    match opt_str(a, "operation").unwrap_or("add") {
        "add" | "union" | "join" => Ok(Op::Add),
        "subtract" | "cut" | "remove" => Ok(Op::Subtract),
        o => bail!("operation must be 'add' or 'subtract', got '{o}'"),
    }
}
/// Tools whose load can belong to one load case.
const CASE_TOOLS: [&str; 8] = ["add_force", "add_pressure", "add_gravity", "add_remote_force", "add_temperature", "add_heat_flux", "add_convection", "add_heat_generation"];

/// The "case" argument: not given, or a load case (empty text: every case).
fn case_arg(a: &Value) -> Result<Option<Option<String>>> {
    match a.get("case") {
        None => Ok(None),
        Some(Value::Null) => Ok(Some(None)),
        Some(Value::String(s)) => Ok(Some(Some(s.trim().to_string()).filter(|s| !s.is_empty()))),
        _ => bail!("case must be the name of a load case"),
    }
}

/// An argument that must be an object with known keys.
fn known_keys<'a>(v: &'a Value, what: &str, keys: &[&str]) -> Result<&'a serde_json::Map<String, Value>> {
    let o = v.as_object().ok_or_else(|| anyhow!("{what} must be an object with {}", keys.join(", ")))?;
    if let Some(k) = o.keys().find(|k| !keys.contains(&k.as_str())) {
        bail!("{what} has no '{k}' (it has: {})", keys.join(", "));
    }
    Ok(o)
}

/// A number that may be left out, but must be a number when given.
fn number(v: &Value, k: &str, what: &str) -> Result<Option<f64>> {
    match v.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(x) => x.as_f64().map(Some).ok_or_else(|| anyhow!("{k} of {what} must be a number")),
    }
}

fn face_list(v: &Value, k: &str, what: &str) -> Result<Vec<String>> {
    match v.get(k) {
        None | Some(Value::Null) => Ok(vec![]),
        Some(Value::Array(l)) => l.iter().map(|f| f.as_str().map(String::from).ok_or_else(|| anyhow!("{k} of {what} must be face names"))).collect(),
        _ => bail!("{k} of {what} must be a list of face names"),
    }
}

fn load_cases(a: &Value) -> Result<Vec<crate::limits::CaseSpec>> {
    match a.get("load_cases") {
        None | Some(Value::Null) => Ok(vec![]),
        Some(Value::Array(v)) => v
            .iter()
            .map(|c| {
                known_keys(c, "a load case", &["name", "weight", "temperature_c"])?;
                let name = c["name"].as_str().map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| anyhow!("a load case needs a \"name\""))?;
                Ok(crate::limits::CaseSpec { name: name.into(), weight: number(c, "weight", "a load case")?, temperature_c: number(c, "temperature_c", "a load case")? })
            })
            .collect(),
        _ => bail!("load_cases must be a list of {{\"name\", \"weight\", \"temperature_c\"}}"),
    }
}

fn topology_limits(a: &Value) -> Result<crate::limits::Limits> {
    let Some(l) = a.get("limits").filter(|v| !v.is_null()) else { return Ok(Default::default()) };
    known_keys(l, "limits", &["stress_mpa", "safety_factor", "stress_away_from", "stress_away_mm", "displacement", "frequency_hz", "buckling_factor", "temperature_c"])?;
    let mut displacement = vec![];
    match l.get("displacement") {
        None | Some(Value::Null) => {}
        Some(Value::Array(v)) => {
            for d in v {
                let what = "a displacement limit";
                known_keys(d, what, &["faces", "direction", "max_mm"])?;
                displacement.push(crate::limits::DisplacementLimit {
                    faces: face_list(d, "faces", what)?,
                    direction: match d.get("direction") {
                        None | Some(Value::Null) => None,
                        Some(Value::String(s)) => Some(match s.as_str() {
                            "x" => [1.0, 0.0, 0.0],
                            "y" => [0.0, 1.0, 0.0],
                            "z" => [0.0, 0.0, 1.0],
                            _ => bail!("direction of {what} must be \"x\", \"y\", \"z\" or a vector"),
                        }),
                        Some(_) => Some(v3(d, "direction")?),
                    },
                    max_mm: number(d, "max_mm", what)?.ok_or_else(|| anyhow!("{what} needs max_mm"))?,
                });
            }
        }
        _ => bail!("displacement must be a list of {{\"faces\", \"max_mm\", \"direction\"}}"),
    }
    Ok(crate::limits::Limits {
        stress_mpa: number(l, "stress_mpa", "limits")?,
        safety_factor: number(l, "safety_factor", "limits")?,
        stress_away_from: face_list(l, "stress_away_from", "limits")?,
        stress_away_mm: number(l, "stress_away_mm", "limits")?,
        displacement,
        frequency_hz: number(l, "frequency_hz", "limits")?,
        buckling_factor: number(l, "buckling_factor", "limits")?,
        temperature_c: number(l, "temperature_c", "limits")?,
    })
}

/// Arguments of topology_optimize that decide the shape.
pub(crate) fn topology_settings(a: &Value) -> Result<crate::topo::TopoSettings> {
    let limits = topology_limits(a)?;
    let rules = design_rules(a)?;
    let lattice = lattice(a)?;
    Ok(crate::topo::TopoSettings {
        volume_fraction: opt_num(a, "volume_fraction"),
        iterations: opt_num(a, "iterations").map_or(if lattice.is_none() && (limits.any() || rules.making.any()) { 80 } else { 40 }, |v| v as usize),
        filter_radius_mm: opt_num(a, "filter_radius_mm"),
        penal: 3.0,
        rules,
        cases: load_cases(a)?,
        limits,
        judge: false,
        lattice,
    })
}

/// `lattice` of topology_optimize: `true` or its settings.
fn lattice(a: &Value) -> Result<Option<crate::lattice::Spec>> {
    use crate::lattice::{Openings, Spec};
    let d = Spec::default();
    let l = match a.get("lattice") {
        None | Some(Value::Null | Value::Bool(false)) => return Ok(None),
        Some(Value::Bool(true)) => return Ok(Some(d)),
        Some(l) if l.is_object() => l,
        _ => bail!("lattice must be true or {{\"cell_mm\", \"skin_mm\", \"min_wall_mm\", \"max_density\", \"graded\", \"openings\"}}"),
    };
    let what = "lattice";
    known_keys(l, what, &["cell_mm", "skin_mm", "min_wall_mm", "max_density", "graded", "openings"])?;
    let openings = match l.get("openings") {
        None | Some(Value::Null) => None,
        Some(o) if o.is_object() => {
            known_keys(o, "lattice openings", &["faces", "diameter_mm"])?;
            Some(Openings { faces: face_list(o, "faces", "lattice openings")?, diameter: number(o, "diameter_mm", "lattice openings")?.unwrap_or(5.0) })
        }
        _ => bail!("lattice openings must be {{\"faces\": [...], \"diameter_mm\": 5}}"),
    };
    let graded = match l.get("graded") {
        None | Some(Value::Null) => d.graded,
        Some(v) => v.as_bool().ok_or_else(|| anyhow!("lattice graded must be true or false"))?,
    };
    Ok(Some(Spec {
        cell: number(l, "cell_mm", what)?.unwrap_or(d.cell),
        skin: number(l, "skin_mm", what)?.unwrap_or(d.skin),
        min_wall: number(l, "min_wall_mm", what)?.unwrap_or(d.min_wall),
        max_density: number(l, "max_density", what)?.unwrap_or(d.max_density),
        graded,
        openings,
    }))
}

/// Design-space arguments of topology_optimize that are not bodies.
fn design_rules(a: &Value) -> Result<crate::design::Rules> {
    let ax = |v: &Value, what: &str| match v["axis"].as_str() {
        Some("x") => Ok(0),
        Some("y") => Ok(1),
        Some("z") => Ok(2),
        _ => Err(anyhow!("{what} needs \"axis\": \"x\", \"y\" or \"z\"")),
    };
    let mut r = crate::design::Rules { keep_depth_mm: opt_num(a, "keep_depth_mm"), ..Default::default() };
    match a.get("keep_faces") {
        None | Some(Value::Null) => {
            if r.keep_depth_mm.is_some() {
                bail!("keep_depth_mm needs keep_faces");
            }
        }
        Some(Value::Array(v)) => r.keep_faces = v.iter().map(|f| f.as_str().map(String::from).ok_or_else(|| anyhow!("keep_faces must be face names"))).collect::<Result<_>>()?,
        _ => bail!("keep_faces must be a list of face names"),
    }
    match a.get("mirror") {
        None | Some(Value::Null) => {}
        Some(Value::Array(v)) => {
            for m in v {
                r.mirror.push((ax(m, "a mirror plane")?, m["at"].as_f64().ok_or_else(|| anyhow!("a mirror plane needs \"at\": its position in mm"))?));
            }
        }
        _ => bail!("mirror must be a list of {{\"axis\", \"at\"}}"),
    }
    match a.get("repeat") {
        None | Some(Value::Null) => {}
        Some(v) => {
            let count = v["count"].as_u64().ok_or_else(|| anyhow!("repeat needs a whole \"count\""))? as usize;
            r.repeat = Some(crate::design::Repeat { axis: ax(v, "repeat")?, center: v3(v, "center")?, count });
        }
    }
    r.making = manufacturing(a)?;
    Ok(r)
}
/// `manufacturing` of topology_optimize.
fn manufacturing(a: &Value) -> Result<crate::manufacture::Manufacturing> {
    use crate::manufacture::{Dir, Manufacturing, Process};
    let Some(m) = a.get("manufacturing").filter(|v| !v.is_null()) else { return Ok(Default::default()) };
    let what = "manufacturing";
    let process = match m.get("process") {
        None | Some(Value::Null) => "",
        Some(v) => v.as_str().ok_or_else(|| anyhow!("process must be fdm, sls, milling, extrusion or sheet"))?,
    };
    let own: &[&str] = match process {
        "" | "sls" => &[],
        "fdm" => &["direction", "max_overhang_deg"],
        "milling" => &["directions", "tool_diameter_mm"],
        "extrusion" => &["axis"],
        "sheet" => &["axis", "thickness_mm", "at_mm"],
        p => bail!("process must be fdm, sls, milling, extrusion or sheet, got '{p}'"),
    };
    let label = if process.is_empty() { "manufacturing without a process".to_string() } else { format!("manufacturing by {process}") };
    known_keys(m, &label, &[&["process", "min_member_mm", "max_member_mm"], own].concat())?;
    let dir = |v: &Value| v.as_str().and_then(Dir::parse).ok_or_else(|| anyhow!("a direction must be \"+x\", \"-x\", \"+y\", \"-y\", \"+z\" or \"-z\", got {v}"));
    let axis = || match m["axis"].as_str() {
        Some("x") => Ok(0),
        Some("y") => Ok(1),
        Some("z") => Ok(2),
        _ => Err(anyhow!("{process} needs \"axis\": \"x\", \"y\" or \"z\"")),
    };
    let process = match process {
        "fdm" => Some(Process::Fdm { direction: m.get("direction").filter(|v| !v.is_null()).map_or(Ok(Dir { axis: 2, positive: true }), dir)?, max_overhang_deg: number(m, "max_overhang_deg", what)?.unwrap_or(45.0) }),
        "sls" => Some(Process::Sls),
        "milling" => {
            let mut directions = vec![];
            for d in m["directions"].as_array().ok_or_else(|| anyhow!("milling needs directions: the sides the tool comes from, e.g. [\"+z\", \"-z\"]"))? {
                let d = dir(d)?;
                if !directions.contains(&d) {
                    directions.push(d);
                }
            }
            Some(Process::Milling { directions, tool_diameter_mm: number(m, "tool_diameter_mm", what)?.unwrap_or(0.0) })
        }
        "extrusion" => Some(Process::Extrusion { axis: axis()? }),
        "sheet" => Some(Process::Sheet { axis: axis()?, thickness_mm: number(m, "thickness_mm", what)?.ok_or_else(|| anyhow!("sheet needs thickness_mm"))?, at_mm: number(m, "at_mm", what)? }),
        _ => None,
    };
    Ok(Manufacturing { min_member_mm: number(m, "min_member_mm", what)?, max_member_mm: number(m, "max_member_mm", what)?, process })
}
fn role(a: &Value) -> Result<Option<Role>> {
    Ok(Some(match opt_str(a, "role") {
        None => return Ok(None),
        Some("design" | "solid") => Role::Solid,
        Some("keep") => Role::Keep,
        Some("keep_out") => Role::KeepOut,
        Some("start") => Role::Start,
        Some(r) => bail!("role must be design, keep, keep_out or start, got '{r}'"),
    }))
}
/// `build_direction` of a tool call: a side, a vector, or "none".
fn build_direction(a: &Value) -> Result<Option<Option<V3>>> {
    match a.get("build_direction") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if s == "none" => Ok(Some(None)),
        Some(Value::String(s)) => {
            let d = crate::manufacture::Dir::parse(s).or_else(|| crate::manufacture::Dir::parse(&format!("+{s}"))).ok_or_else(|| anyhow!("build_direction must be \"+x\" to \"-z\", a vector [x, y, z] or \"none\", got \"{s}\""))?;
            Ok(Some(Some(std::array::from_fn(|i| if i != d.axis { 0.0 } else if d.positive { 1.0 } else { -1.0 }))))
        }
        Some(_) => {
            let v = v3(a, "build_direction")?;
            let l = crate::geometry::norm(v);
            if !(l.is_finite() && l > 1e-9) {
                bail!("build_direction must not be zero");
            }
            Ok(Some(Some(v.map(|x| x / l))))
        }
    }
}
fn check_role(shape: &Shape, op: Op, role: Role, clearance_mm: f64) -> Result<()> {
    if op == Op::Subtract && !matches!(role, Role::Solid) {
        bail!("only added bodies have a role: a '{}' body cannot also subtract", role.label());
    }
    if shape.is_sheet() && role != Role::Solid {
        bail!("a sheet body (shell elements) encloses no space, so it cannot be a '{}' region", role.label());
    }
    if !(clearance_mm.is_finite() && clearance_mm >= 0.0) {
        bail!("clearance_mm must be 0 or more");
    }
    if clearance_mm > 0.0 && role != Role::KeepOut {
        bail!("clearance_mm only applies to a keep_out body");
    }
    Ok(())
}
fn axis(a: &Value) -> Result<Axis> {
    match opt_str(a, "axis").unwrap_or("z").to_lowercase().as_str() {
        "x" => Ok(Axis::X),
        "y" => Ok(Axis::Y),
        "z" => Ok(Axis::Z),
        o => bail!("axis must be x, y or z, got '{o}'"),
    }
}
fn field_arg(a: &Value) -> Result<Option<Field>> {
    match opt_str(a, "field") {
        None => Ok(None),
        Some(s) => serde_json::from_value(json!(s)).map(Some).map_err(|_| {
            anyhow!("unknown field '{s}'. Use one of {:?}", Field::all().iter().map(|f| f.key()).collect::<Vec<_>>())
        }),
    }
}

/// Tools that read the 3D mesh and its results.
const THREE_D_TOOLS: [&str; 8] = ["board_bending", "print_warp", "motion_fatigue", "probe", "compare_build_directions", "plot_path", "export_vtk", "fatigue_life"];

fn tool_may_mutate(tool: &str) -> bool {
    matches!(
        tool,
        "new_model" | "joint_housing" | "add_box" | "add_cylinder" | "add_sphere" | "add_plate" | "add_cylinder_shell" | "import_stl" | "import_step" | "import_kicad" | "link_cad" | "unlink_cad"
            | "add_enclosure" | "remove_body" | "define_material" | "fit_to_tests" | "set_material"
            | "set_analysis" | "set_motor" | "set_mesh" | "edit_body" | "edit_load" | "transform_body"
            | "remove_load" | "clear_loads" | "apply_design" | "open_outcome" | "open_project"
            | "add_fixed_support" | "add_displacement" | "add_force" | "add_pressure"
            | "add_gravity" | "add_temperature" | "add_heat_flux" | "add_convection"
            | "add_radiation" | "add_heat_generation" | "add_compression_only_support"
            | "add_symmetry" | "add_voltage" | "add_current" | "add_coil" | "add_magnet"
            | "add_inlet" | "add_moving_wall" | "add_port" | "add_outlet"
            | "add_contact" | "remove_contact" | "clear_contacts"
            | "add_bolt_pretension" | "add_spring" | "add_remote_force"
            | "add_remote_displacement" | "add_point_mass" | "add_porous_medium" | "add_grille" | "add_fan" | "add_compact_package" | "add_pcb_copper_loss"
            | "add_lumped_port"
    )
}

impl Core {
    fn changed(&self) {
        if let Some(f) = self.notify.lock().unwrap_or_else(std::sync::PoisonError::into_inner).as_ref() {
            f();
        }
    }

    pub fn is_busy(&self) -> bool {
        self.busy.load(Ordering::SeqCst)
    }

    /// Execute a tool by name. Used by the GUI, the TCP bridge and the MCP server.
    pub fn call(&self, tool: &str, args: &Value) -> Result<Output> {
        // Explicit command-level snapshot (O(1) dirty check; skips read-only queries and solvers).
        let before = if tool_may_mutate(tool) {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            Some((s.model_rev, s.model.clone()))
        } else {
            None
        };
        let r = self.call_inner(tool, args);
        {
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if let (Ok(_), Some((rev_before, model_before))) = (&r, before)
                && s.model_rev != rev_before {
                    if tool == "open_project" {
                        s.undo.clear();
                        s.undo_revs.clear();
                    } else {
                        s.undo.push(model_before);
                        s.undo_revs.push(rev_before);
                        if s.undo.len() > 100 {
                            s.undo.remove(0);
                            s.undo_revs.remove(0);
                        }
                    }
                    s.redo.clear();
                    s.redo_revs.clear();
                }
            match &r {
                Ok(_) => s.last_error = None,
                Err(e) => {
                    s.last_error = Some(format!("{e:#}"));
                    s.log(format!("Error in {tool}: {e:#}"));
                }
            }
        }
        self.changed();
        r
    }

    fn call_inner(&self, tool: &str, a: &Value) -> Result<Output> {
        let a = if a.is_null() { &json!({}) } else { a };
        if tool == "solve" {
            return self.solve();
        }
        if tool == "import_step" {
            return self.import_step_job(a);
        }
        if tool == "link_cad" {
            return self.run_job("CAD link", || self.link_cad(a));
        }
        if tool == "apply_design" {
            let cad = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).study.as_ref().is_some_and(|st| st.parameters.iter().any(|p| p.target.trim().starts_with(crate::cad::PREFIX)));
            if cad {
                return self.run_job("CAD design", || self.apply_cad_design(a));
            }
        }
        if tool == "__panic" && std::env::var_os("SIMCRAFT_TEST_HOOKS").is_some() {
            // test hook: a solver that panics half-way
            return self.run_job("solve", || -> Result<Output> {
                let v: Vec<f64> = vec![];
                let i = v.len() + 3;
                Ok(Output::text(format!("{}", v[i])))
            });
        }
        if tool == "__ui" && std::env::var_os("SIMCRAFT_TEST_HOOKS").is_some() {
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            s.ui_request = Some(a.clone());
            s.revision += 1;
            drop(s);
            self.changed();
            return Ok(Output::text("ok"));
        }
        if tool == "cancel" {
            if !self.is_busy() {
                return Ok(Output::text("Nothing is running."));
            }
            self.cancel.store(true, Ordering::SeqCst);
            return Ok(Output::text("Stopping the running job at its next progress step…"));
        }
        if tool == "screenshot_gui" {
            return self.screenshot_gui();
        }
        if matches!(tool, "run_parameter_study" | "optimize_design" | "topology_optimize" | "surrogate_optimize" | "mesh_convergence") {
            return self.study_job(tool, a);
        }
        if tool == "explore_outcomes" {
            return self.run_job(tool, || self.explore(a));
        }
        if matches!(tool, "make_test_kit" | "record_test" | "fit_to_tests" | "suggest_test") {
            return self.run_job(tool, || self.real_tests(tool, a));
        }
        if tool == "board_bending" {
            return self.run_job(tool, || self.board_bending(a));
        }
        if tool == "pcb_check" {
            return self.run_job(tool, || self.board_check(a));
        }
        if tool == "pcb_power" {
            return self.run_job(tool, || self.board_power(a));
        }
        if tool == "pcb_signals" {
            return self.run_job(tool, || self.board_signals(a));
        }
        if tool == "pcb_supply" {
            return self.run_job(tool, || self.board_supply(a));
        }
        if tool == "pcb_emissions" {
            return self.run_job(tool, || self.board_emissions(a));
        }
        if tool == "pcb_eyes" {
            return self.run_job(tool, || self.board_eyes(a));
        }
        if tool == "print_warp" {
            return self.run_job(tool, || self.print_warp(a));
        }
        if tool == "motion_fatigue" {
            return self.run_job(tool, || self.motion_fatigue(a));
        }
        if tool == "design_joint" {
            return self.run_job(tool, || {
                let ask: crate::joint::Ask = serde_json::from_value(a.clone()).map_err(|e| anyhow!("design_joint: {e}"))?;
                let lib = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).model.materials();
                let cb = |f: f64, m: &str| self.say(f, m);
                let out = crate::joint::design(&ask, &lib, fem::Progress::new(&self.cancel, &cb))?;
                self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).joint = Some(out.clone());
                Ok(Output::json(out))
            });
        }
        if tool == "joint_housing" {
            let h: crate::joint::Housing = serde_json::from_value(a.clone()).map_err(|e| anyhow!("joint_housing: {e}"))?;
            let joint = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).joint.clone().ok_or_else(|| anyhow!("run design_joint first: the housing is built for one of its offers"))?;
            let (calls, optimise) = crate::joint::housing(&joint, &h)?;
            for (t, args) in &calls {
                self.call_inner(t, args)?;
            }
            self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).joint = Some(joint);
            return Ok(Output::json(json!({"built": calls.len(), "optimise": optimise, "next": "solve shows the solid housing; topology_optimize with the arguments in 'optimise' finds the lightest one"})));
        }
        if tool == "plan_simulation" {
            return self.plan_simulation(a);
        }
        if tool == "list_local_models" {
            let models = crate::assistant::list_models()?;
            return Ok(Output::json(json!({"server": crate::assistant::base_url(), "models": models, "default": crate::assistant::default_model(&models)})));
        }
        if self.is_busy() && !matches!(tool, "get_model" | "get_help" | "get_results" | "list_faces" | "list_materials" | "list_tools" | "render_image" | "probe" | "plot_path" | "get_status" | "set_display" | "get_selection" | "get_plan" | "set_plan_step" | "get_study" | "list_parameter_targets" | "preflight") {
            bail!("a solve is running; wait for it to finish (use get_status)");
        }
        if THREE_D_TOOLS.contains(&tool) && self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).is_motor() {
            bail!("{tool} works on 3D results; the analysis is a 2D motor section. Use get_results, render_image or make_report, or choose a 3D analysis with set_analysis");
        }
        if CASE_TOOLS.contains(&tool)
            && let Some(case) = case_arg(a)?
        {
            let mut plain = a.clone();
            plain.as_object_mut().map(|o| o.remove("case"));
            let out = self.call_inner(tool, &plain)?;
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if let Some(l) = s.model.loads.last_mut() {
                l.case = case;
            }
            return Ok(out);
        }
        let ws = self.workspace_dir();
        let ws_ref = ws.as_deref();
        let mut guard = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let s = &mut *guard;
        match tool {
            "get_model" => Ok(Output::json(s.model_json())),
            "list_tools" => Ok(Output::json(json!(tool_defs()))),
            "get_status" => {
                let p = self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone();
                Ok(Output::json(json!({"solving": p.running, "progress": p.fraction, "message": p.message, "last_error": s.last_error, "unsaved_changes": s.is_dirty(), "project": s.project_path, "recent_log": s.log.iter().rev().take(8).rev().collect::<Vec<_>>()})))
            }
            "preflight" => {
                let mesh_opt = if s.mesh_valid() { s.mesh.as_deref() } else { None };
                let items = crate::model::preflight_check(&s.model, mesh_opt, s.element_size());
                let ready = !items.iter().any(|x| x.status == crate::model::PreflightStatus::Fail);
                Ok(Output::json(json!({"ready": ready, "items": items})))
            }
            "new_model" => {
                let rev = s.revision;
                let next = s.next_model_rev;
                let empty = s.model_rev == 0 && s.model.bodies.is_empty() && s.model.loads.is_empty() && s.model.contacts.is_empty() && s.model.custom_materials.is_empty() && s.model.motor.is_none() && s.model.element_size.is_none();
                // the theme and edge display are user preferences, not part of the model
                let (dark, show_mesh) = (s.display.dark, s.display.show_mesh);
                let plan = s.plan.take();
                *s = Session::default();
                s.plan = plan;
                s.display.dark = dark;
                s.display.show_mesh = show_mesh;
                s.revision = rev + 1;
                s.geom_rev = rev + 1;
                if empty {
                    s.next_model_rev = next;
                } else {
                    s.model_rev = next;
                    s.next_model_rev = next + 1;
                    s.saved_rev = Some(next);
                }
                s.view_request = Some("fit".into());
                s.log("New model");
                Ok(Output::text("Started a new empty model."))
            }
            "add_box" => {
                let shape = Shape::Box { min: v3_or(a, "min", [0.0; 3])?, size: v3(a, "size")? };
                let n = s.add_body_args(a, opt_str(a, "name"), "Box", shape)?;
                s.view_request = Some("fit".into());
                Ok(Output::text(format!("Added box '{n}'. Its faces are {n}.xmin, {n}.xmax, {n}.ymin, {n}.ymax, {n}.zmin, {n}.zmax.")))
            }
            "add_cylinder" => {
                let shape = Shape::Cylinder { base: v3_or(a, "base", [0.0; 3])?, axis: axis(a)?, radius: num(a, "radius")?, height: num(a, "height")? };
                let n = s.add_body_args(a, opt_str(a, "name"), "Cylinder", shape)?;
                s.view_request = Some("fit".into());
                Ok(Output::text(format!("Added cylinder '{n}'. Its faces are {n}.side, {n}.bottom, {n}.top.")))
            }
            "add_plate" => {
                let u = v3(a, "u")?;
                let v = v3(a, "v")?;
                let shape = Shape::Plate { origin: v3_or(a, "origin", [0.0; 3])?, u, v, thickness: num(a, "thickness")? };
                let n = s.add_body(opt_str(a, "name"), "Plate", shape, Op::Add, opt_str(a, "material"))?;
                s.view_request = Some("fit".into());
                Ok(Output::text(format!(
                    "Added plate '{n}' (shell elements). Surface {n}.face (normal u × v); edges {n}.edge0 (along u from the corner), {n}.edge1, {n}.edge2, {n}.edge3 (along v from the corner); corners {n}.corner0..3."
                )))
            }
            "add_cylinder_shell" => {
                let shape = Shape::CylShell {
                    base: v3_or(a, "base", [0.0; 3])?,
                    axis: axis(a)?,
                    radius: num(a, "radius")?,
                    length: num(a, "length")?,
                    start_deg: opt_num(a, "start_deg").unwrap_or(0.0),
                    span_deg: opt_num(a, "span_deg").unwrap_or(360.0),
                    thickness: num(a, "thickness")?,
                };
                let closed = matches!(shape, Shape::CylShell { span_deg, .. } if span_deg >= 360.0 - 1e-9);
                let n = s.add_body(opt_str(a, "name"), "Shell", shape, Op::Add, opt_str(a, "material"))?;
                s.view_request = Some("fit".into());
                Ok(Output::text(if closed {
                    format!("Added cylindrical sheet '{n}' (closed tube, shell elements). Surface {n}.face; end edges {n}.edge0 (at the base) and {n}.edge2.")
                } else {
                    format!("Added cylindrical sheet '{n}' (shell elements). Surface {n}.face; edges {n}.edge0 (base arc), {n}.edge1 (end line), {n}.edge2 (far arc), {n}.edge3 (start line); corners {n}.corner0..3.")
                }))
            }
            "add_sphere" => {
                let shape = Shape::Sphere { center: v3_or(a, "center", [0.0; 3])?, radius: num(a, "radius")? };
                let n = s.add_body_args(a, opt_str(a, "name"), "Sphere", shape)?;
                s.view_request = Some("fit".into());
                Ok(Output::text(format!("Added sphere '{n}'. Its face is {n}.surface.")))
            }
            "import_stl" => {
                let raw = opt_str(a, "path").ok_or_else(|| anyhow!("missing 'path'"))?;
                let resolved = resolve_io_path(raw, ws_ref, false, &["stl"])?;
                let path = resolved.to_string_lossy().to_string();
                let sc = opt_num(a, "scale").unwrap_or(1.0);
                let off = v3_or(a, "offset", [0.0; 3])?;
                let data = Arc::new(load_stl(&path, sc, off)?);
                let nseg = data.n_segments;
                let ntri = data.tris.len();
                let stem = resolved.file_stem().and_then(|x| x.to_str()).unwrap_or("Part").to_string();
                let shape = Shape::Stl { path: path.clone(), scale: sc, offset: off, data: Some(data) };
                let n = s.add_body_args(a, Some(opt_str(a, "name").unwrap_or(&stem)), "Part", shape)?;
                s.view_request = Some("fit".into());
                Ok(Output::text(format!("Imported '{path}' as body '{n}' ({ntri} triangles, {nseg} smooth faces). Use list_faces to see face names.")))
            }
            "pcb_nets" => {
                let path = s.board_file(a, ws_ref)?;
                let nets = crate::kicad::dc::net_pads(&path)?;
                Ok(Output::json(json!({"path": path, "nets": nets.iter().map(|(n, p)| json!({"net": n, "pads": p})).collect::<Vec<_>>()})))
            }
            "pcb_dc" => {
                let path = s.board_file(a, ws_ref)?;
                let from = opt_str(a, "from").ok_or_else(|| anyhow!("missing 'from' (pad as REFERENCE.PAD, e.g. U1.3)"))?;
                let to = opt_str(a, "to").ok_or_else(|| anyhow!("missing 'to' (pad as REFERENCE.PAD, e.g. J1.1)"))?;
                let current = opt_num(a, "current").unwrap_or(1.0);
                let temp = opt_num(a, "temperature_c").unwrap_or(20.0);
                let r = crate::kicad::dc::dc_drop(&path, opt_str(a, "net"), from, to, current, temp)?;
                Ok(Output::json(r))
            }
            "pcb_rails" => {
                let path = s.board_file(a, ws_ref)?;
                let mut v = crate::kicad::power::suggest(&path)?;
                v["path"] = json!(path);
                Ok(Output::json(v))
            }
            "pcb_check_map" => {
                let path = s.checkup.as_ref().ok_or_else(|| anyhow!("run pcb_check first"))?.path.clone();
                let r = s.found().of(&path);
                let (_, layers) = r.board().ok_or_else(|| anyhow!("run pcb_check first"))?;
                let layer = match opt_str(a, "layer") {
                    Some(l) => layers.iter().position(|x| x.eq_ignore_ascii_case(l)).ok_or_else(|| anyhow!("no layer '{l}'; the board has {}", layers.join(", ")))?,
                    None => 0,
                };
                let w = opt_num(a, "width").unwrap_or(1000.0).clamp(200.0, 2400.0) as usize;
                let h = opt_num(a, "height").unwrap_or(700.0).clamp(150.0, 2400.0) as usize;
                let text = format!("{} of {path}: the problems that all checks found, on every layer, numbered as in the pcb_check answer; red: to fix.{}", layers[layer], if s.pcb_path().is_some_and(|p| p != path) { " The board in the model is another one." } else { "" });
                Ok(Output { text, image_png: r.picture(layer, w, h, s.display.dark).map(|p| p.png()).transpose()? })
            }
            "pcb_power_map" => {
                use crate::kicad::power::Show;
                let r = s.power.clone().ok_or_else(|| anyhow!("run pcb_power first"))?;
                let raw = opt_str(a, "show").unwrap_or("voltage");
                let show = Show::parse(raw).ok_or_else(|| anyhow!("show must be voltage, current or heat, got '{raw}'"))?;
                let layer = match opt_str(a, "layer") {
                    Some(l) => r.layers.iter().position(|x| x.eq_ignore_ascii_case(l)).ok_or_else(|| anyhow!("no layer '{l}'; the board has {}", r.layers.join(", ")))?,
                    None => r.busiest_layer(),
                };
                let w = opt_num(a, "width").unwrap_or(1000.0).clamp(200.0, 2400.0) as usize;
                let h = opt_num(a, "height").unwrap_or(700.0).clamp(150.0, 2400.0) as usize;
                let what = match show {
                    Show::Drop => "voltage lost on the way (on the ground: voltage above its zero) [mV]",
                    Show::Current => "current density [A/mm²]",
                    Show::Heat => "board temperature [°C]",
                };
                let mut text = format!("{} of {}: {what}. Solved nets: {}. Numbered: weak spots of the pcb_power answer.", r.layers[layer], r.path, r.nets.join(", "));
                if s.pcb_path().is_some_and(|p| p != r.path) {
                    text += " The board in the model is another one.";
                }
                Ok(Output { text, image_png: Some(r.draw(show, layer, w, h, true, s.display.dark).png()?) })
            }
            "pcb_signals_map" => {
                use crate::kicad::signals::Show;
                let r = s.signals.clone().ok_or_else(|| anyhow!("run pcb_signals first"))?;
                let raw = opt_str(a, "show").unwrap_or("impedance");
                let show = Show::parse(raw).ok_or_else(|| anyhow!("show must be impedance or crosstalk, got '{raw}'"))?;
                let layer = match opt_str(a, "layer") {
                    Some(l) => r.layers.iter().position(|x| x.eq_ignore_ascii_case(l)).ok_or_else(|| anyhow!("no layer '{l}'; the board has {}", r.layers.join(", ")))?,
                    None => r.busiest_layer(),
                };
                let w = opt_num(a, "width").unwrap_or(1000.0).clamp(200.0, 2400.0) as usize;
                let h = opt_num(a, "height").unwrap_or(700.0).clamp(150.0, 2400.0) as usize;
                let what = match show {
                    Show::Impedance => "impedance of each track alone [Ω]; violet: no ground or supply near, or in a fill",
                    Show::Crosstalk => "largest noise from all neighbours on each net [% of its swing]",
                };
                let mut text = format!("{} of {}: {what}. Numbered: weak spots of the pcb_signals answer.", r.layers[layer], r.path);
                if s.pcb_path().is_some_and(|p| p != r.path) {
                    text += " The board in the model is another one.";
                }
                Ok(Output { text, image_png: Some(r.draw(show, layer, w, h, true, s.display.dark).png()?) })
            }
            "pcb_supply_map" => {
                let r = s.supply.clone().ok_or_else(|| anyhow!("run pcb_supply first"))?;
                let w = opt_num(a, "width").unwrap_or(1000.0).clamp(200.0, 2400.0) as usize;
                let h = opt_num(a, "height").unwrap_or(700.0).clamp(150.0, 2400.0) as usize;
                let other = if s.pcb_path().is_some_and(|p| p != r.path) { " The board in the model is another one." } else { "" };
                let net = opt_str(a, "net");
                if let Some(part) = opt_str(a, "part") {
                    let i = r.row(part, net).ok_or_else(|| anyhow!("no chip '{part}'{} in the last pcb_supply", net.map_or(String::new(), |n| format!(" on '{n}'"))))?;
                    let q = &r.rows[i];
                    let text = format!("Impedance that {} sees on {} over frequency (blue), and what it may have at most up to where the board counts (red).{other}", q.part, q.net);
                    return Ok(Output { text, image_png: Some(r.curve(i, w, h, s.display.dark).png()?) });
                }
                let net = net.map(|n| r.rows.iter().map(|q| &q.net).find(|x| x.eq_ignore_ascii_case(n)).ok_or_else(|| anyhow!("no supply '{n}' with chips in the last pcb_supply"))).transpose()?;
                let layer = match opt_str(a, "layer") {
                    Some(l) => r.layers.iter().position(|x| x.eq_ignore_ascii_case(l)).ok_or_else(|| anyhow!("no layer '{l}'; the board has {}", r.layers.join(", ")))?,
                    None => r.busiest_layer(),
                };
                let text = format!("{} of {}: supply copper (orange), chips coloured by the noise on their supply [% of it], grey: not judged; capacitors white. Numbered: weak spots of the pcb_supply answer.{other}", r.layers[layer], r.path);
                Ok(Output { text, image_png: Some(r.draw(layer, net.map(|n| n.as_str()), w, h, true, s.display.dark).png()?) })
            }
            "pcb_emissions_map" => {
                let r = s.emissions.clone().ok_or_else(|| anyhow!("run pcb_emissions first"))?;
                let w = opt_num(a, "width").unwrap_or(1000.0).clamp(200.0, 2400.0) as usize;
                let h = opt_num(a, "height").unwrap_or(700.0).clamp(150.0, 2400.0) as usize;
                let other = if s.pcb_path().is_some_and(|p| p != r.path) { " The board in the model is another one." } else { "" };
                let net = opt_str(a, "net").map(|n| r.row(n).ok_or_else(|| anyhow!("no switching signal '{n}' in the last pcb_emissions"))).transpose()?;
                if net.is_some() || opt_str(a, "show") == Some("spectrum") {
                    let blue = net.map_or(String::new(), |i| format!(", of {} (blue)", r.rows[i].name));
                    let text = format!("Field at 3 m [dBµV/m] from 30 MHz to 1 GHz of all signals together (grey){blue}, and the limit (red).{other}");
                    return Ok(Output { text, image_png: Some(r.spectrum(net, w, h, s.display.dark).png()?) });
                }
                let layer = match opt_str(a, "layer") {
                    Some(l) => r.layers.iter().position(|x| x.eq_ignore_ascii_case(l)).ok_or_else(|| anyhow!("no layer '{l}'; the board has {}", r.layers.join(", ")))?,
                    None => r.busiest_layer(),
                };
                let text = format!("{} of {}: tracks coloured by how far their signal is over the limit [dB, less than 0: below it], grey: does not switch; connectors with a cable outlined. Numbered: weak spots of the pcb_emissions answer.{other}", r.layers[layer], r.path);
                Ok(Output { text, image_png: Some(r.draw(layer, w, h, true, s.display.dark).png()?) })
            }
            "pcb_eyes_map" => {
                let r = s.eyes.clone().ok_or_else(|| anyhow!("run pcb_eyes first"))?;
                let w = opt_num(a, "width").unwrap_or(1000.0).clamp(200.0, 2400.0) as usize;
                let h = opt_num(a, "height").unwrap_or(700.0).clamp(150.0, 2400.0) as usize;
                let other = if s.pcb_path().is_some_and(|p| p != r.path) { " The board in the model is another one." } else { "" };
                if let Some(n) = opt_str(a, "net") {
                    let i = r.row(n).ok_or_else(|| anyhow!("no fast signal '{n}' in the last pcb_eyes"))?;
                    let q = &r.rows[i];
                    let text = format!("Eye of {} at {}, voltage [mV] over two bits: all bits of a pattern of 127 (blue), the edge of the worst pattern with noise and jitter (orange), what the receiver needs free (red: {:.0} mV, {:.0} % of a bit).{other}", q.name, q.to, q.need.0, 100.0 * q.need.1);
                    return Ok(Output { text, image_png: Some(r.diagram(i, w, h, s.display.dark).png()?) });
                }
                let layer = match opt_str(a, "layer") {
                    Some(l) => r.layers.iter().position(|x| x.eq_ignore_ascii_case(l)).ok_or_else(|| anyhow!("no layer '{l}'; the board has {}", r.layers.join(", ")))?,
                    None => r.busiest_layer(),
                };
                let text = format!("{} of {}: tracks coloured by how open their eye is [% of what the receiver needs, less than 100: too small], grey: not looked at. Numbered: weak spots of the pcb_eyes answer.{other}", r.layers[layer], r.path);
                Ok(Output { text, image_png: Some(r.draw(layer, w, h, true, s.display.dark).png()?) })
            }
            "import_kicad" => {
                let raw = opt_str(a, "path").ok_or_else(|| anyhow!("missing 'path' (.kicad_pcb file)"))?;
                let resolved = resolve_io_path(raw, ws_ref, false, &["kicad_pcb"])?;
                let path = resolved.to_string_lossy().to_string();
                let data = std::sync::Arc::new(crate::kicad::PcbData::load(&path)?);
                let off = v3_or(a, "offset", [0.0; 3])?;
                let bname = s.add_body(Some(opt_str(a, "name").unwrap_or("Board")), "Board", Shape::Pcb { path: path.clone(), offset: off, data: Some(data.clone()) }, Op::Add, Some(opt_str(a, "material").unwrap_or("FR-4 (PCB laminate)")))?;
                let with_parts = a.get("components").and_then(|v| v.as_bool()).unwrap_or(true);
                let h_default = opt_num(a, "component_height_mm").unwrap_or(1.0);
                let min_area = opt_num(a, "min_component_area_mm2").unwrap_or(4.0);
                let heights = a.get("heights").and_then(|v| v.as_object()).cloned().unwrap_or_default();
                let powers = a.get("power").and_then(|v| v.as_object()).cloned().unwrap_or_default();
                let mut created = Vec::new();
                let mut skipped = 0usize;
                let mut loads = Vec::new();
                if with_parts {
                    for fp in &data.footprints {
                        let size = [fp.hi[0] - fp.lo[0], fp.hi[1] - fp.lo[1]];
                        let listed = heights.contains_key(&fp.reference) || powers.contains_key(&fp.reference);
                        if size[0] <= 0.0 || size[1] <= 0.0 || (!listed && size[0] * size[1] < min_area) {
                            skipped += 1;
                            continue;
                        }
                        let ht = heights.get(&fp.reference).and_then(|v| v.as_f64()).unwrap_or(h_default).max(0.05);
                        let z = if fp.bottom { off[2] - ht } else { off[2] + data.thickness };
                        let shape = Shape::Box { min: [off[0] + fp.lo[0], off[1] + fp.lo[1], z], size: [size[0], size[1], ht] };
                        let n = s.add_body(Some(&fp.reference), "Part", shape, Op::Add, Some("IC Package (mold compound)"))?;
                        if let Some(p) = powers.get(&fp.reference).and_then(|v| v.as_f64()) {
                            let id = s.add_load(Load::HeatGeneration { value: 0.0, body: Some(n.clone()), power: Some(p) })?;
                            loads.push(json!({"id": id, "body": n, "power_w": p}));
                        }
                        created.push(json!({"body": n, "value": fp.value, "footprint": fp.footprint, "side": if fp.bottom { "bottom" } else { "top" }, "size_mm": [crate::results::float(size[0]), crate::results::float(size[1]), ht]}));
                    }
                }
                let missing: Vec<&String> = powers.keys().filter(|r| !data.footprints.iter().any(|f| &f.reference == *r)).collect();
                s.view_request = Some("fit".into());
                s.log(format!("Imported KiCad board '{path}' ({} components)", created.len()));
                let mut out = data.summary();
                out["board_body"] = json!(bname);
                out["components"] = json!(created);
                out["small_footprints_skipped"] = json!(skipped);
                out["heat_loads"] = json!(loads);
                if !missing.is_empty() {
                    out["power_references_not_found"] = json!(missing);
                }
                out["note"] = json!(format!("Board faces: {bname}.top, {bname}.bottom, {bname}.edge. Copper is homogenised into orthotropic conductivity per cell — use an element size ≤ half the board thickness ({:.2} mm) through the board, e.g. set_mesh 0.8 for a 1.6 mm board. Thermal analyses (steady/transient thermal, conjugate heat transfer) use it; add_heat_generation with power on component bodies. broadband_em (S-parameters, radiated emissions) draws the copper itself: set_mesh is then the cell size across the board, and ports go from pad to plane at each layer's height_mm.", data.thickness / 2.0));
                Ok(Output::json(out))
            }
            "remove_body" => {
                let name = opt_str(a, "name").ok_or_else(|| anyhow!("missing 'name'"))?;
                let before = s.model.bodies.len();
                s.model.bodies.retain(|b| !b.name.eq_ignore_ascii_case(name));
                if s.model.bodies.len() == before {
                    bail!("no body named '{name}'");
                }
                s.display.hidden_bodies.retain(|x| !x.eq_ignore_ascii_case(name));
                s.display.ghost_bodies.retain(|x| !x.eq_ignore_ascii_case(name));
                s.touch_geometry();
                s.log(format!("Removed body '{name}'"));
                Ok(Output::text(format!("Removed body '{name}'. Note: loads that referenced its faces may now fail; check get_model.")))
            }
            "list_materials" => {
                let lib = s.model.materials();
                Ok(Output::json(json!(lib)))
            }
            "define_material" => {
                let name = opt_str(a, "name").ok_or_else(|| anyhow!("missing 'name'"))?;
                let base = opt_str(a, "based_on").map(|b| s.resolve_material(b)).transpose()?.unwrap_or_else(|| material::library()[0].clone());
                let mut m = base;
                m.name = name.to_string();
                m.tested = None; // the tests were of the other numbers
                let (old_yield, old_young) = (m.yield_strength_mpa, m.youngs_modulus_gpa);
                let set = |k: &str, f: &mut f64| {
                    if let Some(v) = opt_num(a, k) {
                        *f = v;
                    }
                };
                set("youngs_modulus_gpa", &mut m.youngs_modulus_gpa);
                set("poisson_ratio", &mut m.poisson_ratio);
                set("density", &mut m.density);
                set("yield_strength_mpa", &mut m.yield_strength_mpa);
                set("ultimate_strength_mpa", &mut m.ultimate_strength_mpa);
                set("thermal_conductivity", &mut m.thermal_conductivity);
                set("thermal_expansion", &mut m.thermal_expansion);
                set("specific_heat", &mut m.specific_heat);
                set("fatigue_strength_coefficient_mpa", &mut m.fatigue_strength_coefficient_mpa);
                set("fatigue_exponent", &mut m.fatigue_exponent);
                set("endurance_limit_mpa", &mut m.endurance_limit_mpa);
                set("relative_permittivity", &mut m.relative_permittivity);
                set("electrical_conductivity", &mut m.electrical_conductivity);
                set("relative_permeability", &mut m.relative_permeability);
                set("loss_tangent", &mut m.loss_tangent);
                set("tangent_modulus_gpa", &mut m.tangent_modulus_gpa);
                // the slope after yield of another metal says nothing about this one: back to 1 % of E
                if opt_num(a, "tangent_modulus_gpa").is_none() && m.youngs_modulus_gpa != old_young {
                    m.tangent_modulus_gpa = 0.0;
                }
                // 0 takes a layer strength away; a new weakest strength without them makes those of the base wrong
                if opt_num(a, "yield_strength_mpa").is_some_and(|y| y != old_yield) {
                    (m.strength_along_layers_mpa, m.layer_shear_strength_mpa) = (None, None);
                }
                for (k, f) in [("strength_along_layers_mpa", &mut m.strength_along_layers_mpa), ("layer_shear_strength_mpa", &mut m.layer_shear_strength_mpa)] {
                    if let Some(v) = number(a, k, "define_material")? {
                        if v < 0.0 {
                            bail!("{k} must be 0 (not known) or more");
                        }
                        *f = (v > 0.0).then_some(v);
                    }
                }
                if m.strength_along_layers_mpa.is_some_and(|v| v < m.yield_strength_mpa) {
                    bail!("strength_along_layers_mpa must be at least yield_strength_mpa, which is the strength between layers (the weakest one)");
                }
                // an edited material keeps its price; that of the one it is based on would be a wrong guess for a new one
                let known = s.model.materials().into_iter().find(|x| x.name == name).and_then(|x| x.price_per_kg);
                m.price_per_kg = number(a, "price_per_kg", "define_material")?.or(known);
                if m.price_per_kg.is_some_and(|p| !(p.is_finite() && p >= 0.0)) {
                    bail!("price_per_kg must be 0 or more");
                }
                let table = |k: &str| -> Result<Option<Vec<[f64; 2]>>> {
                    let Some(v) = a.get(k) else { return Ok(None) };
                    let rows: Vec<[f64; 2]> = serde_json::from_value(v.clone()).map_err(|_| anyhow!("{k} must be [[temperature °C, value], …]"))?;
                    if rows.iter().any(|r| !r[0].is_finite() || !r[1].is_finite() || !(r[1] > 0.0)) || rows.windows(2).any(|w| w[1][0] <= w[0][0]) {
                        bail!("{k}: temperatures must increase and values must be finite and > 0");
                    }
                    Ok(Some(rows))
                };
                if let Some(t) = table("conductivity_table")? {
                    if let Some(first) = t.first()
                        && !t.iter().any(|r| r[1] == m.thermal_conductivity) {
                            m.thermal_conductivity = first[1];
                        }
                    m.conductivity_table = t;
                }
                if let Some(t) = table("specific_heat_table")? {
                    m.specific_heat_table = t;
                }
                if let Some(v) = a.get("bh_curve") {
                    m.bh_curve = serde_json::from_value(v.clone()).map_err(|_| anyhow!("bh_curve must be [[H in A/m, B in T], …]"))?;
                    crate::motor::steel::Steel::new(&m, 1.0)?;
                }
                if let Some(v) = a.get("iron_loss") {
                    m.iron_loss = serde_json::from_value(v.clone()).map_err(|e| anyhow!("iron_loss must be {{k_h, beta, k_e}}: {e}"))?;
                    if m.iron_loss.is_some_and(|l| !(l.k_h >= 0.0 && l.k_e >= 0.0 && l.beta >= 0.5 && l.beta <= 4.0)) {
                        bail!("iron_loss: k_h and k_e must not be negative and beta must be from 0.5 to 4");
                    }
                }
                // rubber-like (hyperelastic) behaviour: constants, or a fit to test data
                let mut fit_note = None;
                let hm = opt_str(a, "hyperelastic_model");
                if hm == Some("none") {
                    m.hyperelastic = None;
                } else {
                    let rows = |k: &str| -> Result<Vec<[f64; 2]>> {
                        match a.get(k) {
                            None => Ok(vec![]),
                            Some(v) => serde_json::from_value(v.clone()).map_err(|_| anyhow!("{k} must be [[stretch, nominal stress MPa], …]")),
                        }
                    };
                    let (uni, bi) = (rows("uniaxial_data")?, rows("biaxial_data")?);
                    let consts = ["c10_mpa", "c01_mpa", "c20_mpa", "c30_mpa"].iter().any(|k| a.get(*k).is_some());
                    if !uni.is_empty() || !bi.is_empty() {
                        let model = hm.unwrap_or("yeoh");
                        let (h, rms) = material::fit_hyperelastic(model, &uni, &bi)?;
                        fit_note = Some(json!({"model": model, "points": uni.len() + bi.len(), "rms_relative_error": (rms * 1e4).round() / 1e4}));
                        m.hyperelastic = Some(h);
                    } else if hm.is_some() || consts {
                        let mut h = m.hyperelastic.clone().unwrap_or(material::Hyperelastic { model: "neo_hookean".into(), c10_mpa: 0.0, c01_mpa: 0.0, c20_mpa: 0.0, c30_mpa: 0.0 });
                        if let Some(v) = hm {
                            h.model = v.to_string();
                        }
                        set("c10_mpa", &mut h.c10_mpa);
                        set("c01_mpa", &mut h.c01_mpa);
                        set("c20_mpa", &mut h.c20_mpa);
                        set("c30_mpa", &mut h.c30_mpa);
                        match h.model.as_str() {
                            "neo_hookean" => (h.c01_mpa, h.c20_mpa, h.c30_mpa) = (0.0, 0.0, 0.0),
                            "mooney_rivlin" => (h.c20_mpa, h.c30_mpa) = (0.0, 0.0),
                            _ => h.c01_mpa = 0.0,
                        }
                        h.validate()?;
                        m.hyperelastic = Some(h);
                    }
                    if let Some(h) = &m.hyperelastic {
                        // linear analyses use the initial modulus
                        m.youngs_modulus_gpa = 2.0 * h.mu0() * (1.0 + m.poisson_ratio) * 1e-3;
                    }
                }
                let finite_ok = [
                    m.youngs_modulus_gpa, m.poisson_ratio, m.density, m.yield_strength_mpa, m.ultimate_strength_mpa,
                    m.thermal_conductivity, m.thermal_expansion, m.specific_heat, m.relative_permittivity,
                    m.electrical_conductivity, m.relative_permeability, m.loss_tangent, m.tangent_modulus_gpa,
                ].iter().all(|v| v.is_finite());
                if !finite_ok {
                    bail!("invalid material: all numeric properties must be finite");
                }
                if m.relative_permittivity < 1.0 || m.electrical_conductivity < 0.0 || m.relative_permeability <= 0.0 || m.loss_tangent < 0.0 {
                    bail!("invalid electromagnetic properties: need εr ≥ 1, σ ≥ 0, μr > 0, tan δ ≥ 0");
                }
                if !(m.poisson_ratio > -1.0 && m.poisson_ratio < 0.5) || m.youngs_modulus_gpa <= 0.0 {
                    bail!("invalid material: need E > 0 and -1 < poisson < 0.5");
                }
                if !(0.0..m.youngs_modulus_gpa).contains(&m.tangent_modulus_gpa) {
                    bail!("tangent_modulus_gpa is the slope after yield: it must be 0 (= 1 % of E) or more, and below youngs_modulus_gpa");
                }
                s.install_material(m.clone());
                match fit_note {
                    Some(f) => Ok(Output::json(json!({"defined": m, "fit": f}))),
                    None => Ok(Output::json(json!({"defined": m}))),
                }
            }
            "set_material" => {
                let m = s.resolve_material(opt_str(a, "material").ok_or_else(|| anyhow!("missing 'material'"))?)?;
                let targets: Option<Vec<String>> = a.get("bodies").and_then(|b| b.as_array()).map(|v| v.iter().filter_map(|x| x.as_str().map(|s| s.to_lowercase())).collect());
                let mut n = 0;
                let mut changed = false;
                for b in s.model.bodies.iter_mut() {
                    if targets.as_ref().is_none_or(|t| t.contains(&b.name.to_lowercase())) {
                        if b.material != m.name {
                            b.material = m.name.clone();
                            changed = true;
                        }
                        n += 1;
                    }
                }
                if n == 0 {
                    bail!("no matching bodies");
                }
                if changed {
                    s.touch_geometry();
                }
                s.log(format!("Material '{}' assigned to {n} body(ies)", m.name));
                Ok(Output::text(format!("Assigned {} to {n} body(ies).", m.name)))
            }
            "set_analysis" => {
                if let Some(t) = opt_str(a, "type") {
                    s.model.analysis.kind = serde_json::from_value(json!(t)).map_err(|_| anyhow!("type must be one of {:?}", AnalysisType::all().iter().map(|a| a.key()).collect::<Vec<_>>()))?;
                }
                let st = &mut s.model.analysis;
                if let Some(v) = opt_num(a, "end_time") {
                    st.end_time = v.max(1e-9);
                }
                if let Some(v) = opt_num(a, "time_steps") {
                    st.time_steps = (v as usize).clamp(1, 5000);
                }
                if let Some(v) = opt_num(a, "initial_temperature") {
                    st.initial_temperature = v;
                }
                if let Some(v) = opt_num(a, "damping_ratio") {
                    st.damping_ratio = v.clamp(0.0, 1.0);
                }
                if let Some(v) = opt_num(a, "load_steps") {
                    st.load_steps = (v as usize).clamp(1, 200);
                }
                if let Some(v) = a.get("large_deflection").and_then(|v| v.as_bool()) {
                    st.large_deflection = v;
                }
                if let Some(v) = opt_num(a, "max_iterations") {
                    st.max_iterations = (v as usize).clamp(50, 100_000);
                }
                if let Some(v) = opt_num(a, "freq_min") {
                    st.freq_min = if v > 0.0 { Some(v) } else { None };
                }
                if let Some(v) = opt_num(a, "freq_max") {
                    st.freq_max = if v > 0.0 { Some(v) } else { None };
                }
                if let Some(v) = opt_num(a, "freq_min_ghz") {
                    st.freq_min = if v > 0.0 { Some(v * 1e9) } else { None };
                }
                if let Some(v) = opt_num(a, "freq_max_ghz") {
                    st.freq_max = if v > 0.0 { Some(v * 1e9) } else { None };
                }
                if let Some(v) = opt_num(a, "freq_steps") {
                    st.freq_steps = (v as usize).clamp(20, 5000);
                }
                if let Some(v) = opt_str(a, "flow_time") {
                    if !matches!(v, "steady" | "transient") {
                        bail!("flow_time must be steady or transient");
                    }
                    st.flow_time = v.to_string();
                }
                if let Some(v) = opt_num(a, "drop_height_mm") {
                    if !(v > 0.0 && v <= 1e6) {
                        bail!("drop_height_mm must be larger than 0, at most 1000000 (1 km)");
                    }
                    (st.drop_height_mm, st.impact_speed) = (v, 0.0);
                }
                if let Some(v) = opt_num(a, "impact_speed") {
                    if !(0.0..=1000.0).contains(&v) {
                        bail!("impact_speed must be 0 to 1000 m/s (0 = from drop_height_mm)");
                    }
                    st.impact_speed = v;
                }
                if a.get("drop_direction").is_some_and(|v| !v.is_null()) {
                    let v = v3(a, "drop_direction")?;
                    if !(v.iter().all(|c| c.is_finite()) && crate::geometry::norm(v) > 1e-9) {
                        bail!("drop_direction must point somewhere, e.g. [0, 0, -1]");
                    }
                    st.drop_direction = v;
                }
                if let Some(v) = opt_num(a, "floor_friction") {
                    if !(0.0..=5.0).contains(&v) {
                        bail!("floor_friction must be 0 to 5");
                    }
                    st.floor_friction = v;
                }
                if let Some(v) = opt_num(a, "drop_time_ms") {
                    if !(0.0..=1e4).contains(&v) {
                        bail!("drop_time_ms must be 0 (until the part has left the floor) to 10000");
                    }
                    st.drop_time_ms = v;
                }
                if let Some(v) = opt_num(a, "inner_iterations") {
                    st.inner_iterations = (v as usize).clamp(3, 500);
                }
                if let Some(v) = opt_num(a, "average_from") {
                    if !(0.0..1.0).contains(&v) {
                        bail!("average_from must be a fraction 0..1 of the end time");
                    }
                    st.average_from = v;
                }
                if let Some(v) = a.get("ground_plane").and_then(|v| v.as_bool()) {
                    st.ground_plane = v;
                }
                if let Some(v) = opt_num(a, "eut_height_m") {
                    if !(0.0..=10.0).contains(&v) {
                        bail!("eut_height_m must be 0..10 m");
                    }
                    st.eut_height_m = v;
                }
                if let Some(t) = a.get("table") {
                    let pts: Vec<[f64; 2]> = serde_json::from_value(t.clone()).map_err(|_| anyhow!("table must be [[frequency_hz, value], ...]"))?;
                    if pts.iter().any(|p| p[0] <= 0.0 || p[1] < 0.0) {
                        bail!("table frequencies must be > 0 and values ≥ 0");
                    }
                    st.table = pts;
                }
                if let Some(d) = opt_str(a, "direction") {
                    st.direction = serde_json::from_value(json!(d.to_lowercase())).map_err(|_| anyhow!("direction must be x, y or z"))?;
                }
                if let Some(c) = opt_str(a, "combination") {
                    if !matches!(c.to_lowercase().as_str(), "srss" | "cqc") {
                        bail!("combination must be srss or cqc");
                    }
                    st.combination = c.to_lowercase();
                }
                if let Some(b) = a.get("boundary_fit").and_then(|v| v.as_bool()) {
                    st.boundary_fit = b;
                }
                if let Some(t) = opt_str(a, "cfd_scheme") {
                    let t = t.to_lowercase();
                    if !matches!(t.as_str(), "auto" | "simple" | "projection") {
                        bail!("cfd_scheme must be auto, simple or projection");
                    }
                    st.cfd_scheme = t;
                }
                if let Some(t) = opt_str(a, "turbulence") {
                    let t = t.to_lowercase();
                    if !matches!(t.as_str(), "laminar" | "lvel" | "sst") {
                        bail!("turbulence must be laminar or lvel");
                    }
                    st.turbulence = t;
                }
                if let Some(v) = opt_num(a, "frequency_hz") {
                    if !(v > 0.0) {
                        bail!("frequency_hz must be > 0");
                    }
                    if matches!(st.kind, AnalysisType::EddyCurrent | AnalysisType::InductionHeating) {
                        st.ac_frequency_hz = v;
                    } else {
                        st.frequency_hz = v;
                    }
                }
                if let Some(v) = opt_num(a, "ac_frequency_hz") {
                    if !(v > 0.0) {
                        bail!("ac_frequency_hz must be > 0");
                    }
                    st.ac_frequency_hz = v;
                }
                if let Some(v) = opt_num(a, "frequency_ghz") {
                    if !(v > 0.0) {
                        bail!("frequency_ghz must be > 0");
                    }
                    st.frequency_hz = v * 1e9;
                }
                if let Some(b) = opt_str(a, "em_boundary") {
                    let b = b.to_lowercase();
                    if !matches!(b.as_str(), "pec" | "open") {
                        bail!("em_boundary must be pec (closed metal cavity) or open (absorbing)");
                    }
                    st.em_boundary = b;
                }
                if let Some(v) = opt_num(a, "max_periods") {
                    st.max_periods = (v as usize).clamp(24, 20_000);
                }
                if let Some(v) = opt_str(a, "compute") {
                    st.compute = serde_json::from_value(json!(v)).map_err(|_| anyhow!("compute must be auto, cpu or gpu"))?;
                }
                if let Some(m) = opt_num(a, "modes") {
                    s.model.analysis.modes = (m as usize).clamp(1, 20);
                }
                if let Some(t) = opt_num(a, "reference_temperature") {
                    s.model.analysis.reference_temperature = t;
                }
                s.touch_setup();
                s.results = None;
                s.display.show_results = false;
                let l = s.model.analysis.kind.label();
                s.log(format!("Analysis set to {l}"));
                let mut note = String::new();
                if s.model.analysis.kind.requires_enclosure() && !s.model.has_enclosure() {
                    note = " It needs an enclosure (air/fluid box): call add_enclosure.".into();
                }
                Ok(Output::json(json!({"analysis": l, "settings": s.model.analysis, "note": note})))
            }
            "set_motor" => {
                let mut v = serde_json::to_value(s.model.motor.clone().unwrap_or_default())?;
                for (k, x) in a.as_object().ok_or_else(|| anyhow!("set_motor needs named values"))? {
                    if !x.is_null() {
                        v[k] = x.clone();
                    }
                }
                let m: crate::motor::MotorSpec = serde_json::from_value(v).map_err(|e| anyhow!("set_motor: {e}"))?;
                m.check()?;
                let steel = s.resolve_material(&m.steel)?;
                crate::motor::steel::Steel::new(&steel, m.stacking_factor)?;
                let m = crate::motor::MotorSpec { steel: steel.name, ..m };
                let w = m.winding()?;
                s.model.motor = Some(m.clone());
                s.model.analysis.kind = AnalysisType::Motor;
                s.touch_setup();
                s.log(format!("Motor: {} slots, {} poles", m.slots, m.poles));
                Ok(Output::json(json!({"motor": m, "winding_factor": crate::results::float(w.factor), "coils_per_phase": w.coils_per_phase, "slot_area_mm2": crate::results::float(m.coil_space()?), "next": "solve, then get_results and render_image"})))
            }
            "list_faces" => {
                let m = s.ensure_mesh()?;
                Ok(Output::json(json!({
                    "faces": m.patches,
                    "bbox_mm": {"min": m.bbox.0, "max": m.bbox.1},
                    "note": "Use these names in 'faces'. Also accepted: bbox.xmin|xmax|ymin|ymax|zmin|zmax (extreme planar faces), a body name (all its faces), or 'all'."
                })))
            }
            "add_fixed_support" => Ok(load_out(s.add_load(Load::FixedSupport { faces: faces(a)? })?)),
            "add_displacement" => {
                let l = Load::Displacement { faces: faces(a)?, x: opt_num(a, "x"), y: opt_num(a, "y"), z: opt_num(a, "z") };
                Ok(load_out(s.add_load(l)?))
            }
            "add_force" => Ok(load_out(s.add_load(Load::Force { faces: faces(a)?, vector: v3(a, "vector")? })?)),
            "add_pressure" => Ok(load_out(s.add_load(Load::Pressure { faces: faces(a)?, value_mpa: num(a, "value_mpa")? })?)),
            "add_gravity" => Ok(load_out(s.add_load(Load::Gravity { acceleration: v3_or(a, "acceleration", [0.0, 0.0, -9.80665])? })?)),
            "add_temperature" => Ok(load_out(s.add_load(Load::Temperature { faces: faces(a)?, value: num(a, "value")? })?)),
            "add_heat_flux" => Ok(load_out(s.add_load(Load::HeatFlux { faces: faces(a)?, value: num(a, "value")? })?)),
            "add_convection" => {
                let l = Load::Convection { faces: faces(a)?, coefficient: num(a, "coefficient")?, ambient: opt_num(a, "ambient").unwrap_or(22.0) };
                Ok(load_out(s.add_load(l)?))
            }
            "add_radiation" => {
                let eps = opt_num(a, "emissivity").unwrap_or(0.9);
                if !(eps > 0.0 && eps <= 1.0) {
                    bail!("emissivity must be in (0, 1] (polished metal ≈ 0.05, anodised / painted ≈ 0.8–0.95)");
                }
                let l = Load::Radiation { faces: faces(a)?, emissivity: eps, ambient: opt_num(a, "ambient").unwrap_or(22.0), enclosure: a.get("enclosure").and_then(|v| v.as_bool()).unwrap_or(false) };
                Ok(load_out(s.add_load(l)?))
            }
            "add_heat_generation" => {
                let power = opt_num(a, "power");
                let value = match (opt_num(a, "value"), power) {
                    (Some(v), _) => v,
                    (None, Some(_)) => 0.0,
                    (None, None) => bail!("give 'power' (W) or 'value' (W/m³)"),
                };
                if power.is_some_and(|p| p < 0.0) {
                    bail!("power must be ≥ 0");
                }
                Ok(load_out(s.add_load(Load::HeatGeneration { value, body: opt_str(a, "body").filter(|b| !b.is_empty()).map(String::from), power })?))
            }
            "add_compression_only_support" => Ok(load_out(s.add_load(Load::CompressionOnly { faces: faces(a)? })?)),
            "add_symmetry" => Ok(load_out(s.add_load(Load::Symmetry { faces: faces(a)? })?)),
            "add_voltage" => Ok(load_out(s.add_load(Load::Voltage { faces: faces(a)?, value: num(a, "value")? })?)),
            "add_current" => Ok(load_out(s.add_load(Load::Current { faces: faces(a)?, value: num(a, "value")? })?)),
            "add_coil" => {
                let mode = match opt_str(a, "mode").unwrap_or("circumferential") {
                    "axial" => CoilMode::Axial,
                    "circumferential" => CoilMode::Circumferential,
                    o => bail!("mode must be 'axial' or 'circumferential', got '{o}'"),
                };
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body'"))?.to_string();
                let center = if a.get("center").is_some_and(|v| !v.is_null()) { Some(v3(a, "center")?) } else { None };
                Ok(load_out(s.add_load(Load::Coil { body, current_density: num(a, "current_density")?, axis: axis(a)?, mode, center })?))
            }
            "add_magnet" => {
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body'"))?.to_string();
                Ok(load_out(s.add_load(Load::Magnet { body, remanence: v3(a, "remanence")? })?))
            }
            "add_inlet" => Ok(load_out(s.add_load(Load::Inlet { faces: faces(a)?, velocity: num(a, "velocity")?, temperature: opt_num(a, "temperature") })?)),
            "add_moving_wall" => Ok(load_out(s.add_load(Load::MovingWall { faces: faces(a)?, velocity: v3(a, "velocity")? })?)),
            "add_port" => {
                let power = num(a, "power")?;
                if !(power > 0.0) {
                    bail!("power must be > 0 W");
                }
                let pol = opt_str(a, "polarization").ok_or_else(|| anyhow!("missing 'polarization' (x, y or z: the E-field direction, lying in the port face)"))?;
                let polarization = serde_json::from_value(json!(pol.to_lowercase())).map_err(|_| anyhow!("polarization must be x, y or z"))?;
                let profile = opt_str(a, "profile").unwrap_or("te10").to_lowercase();
                if !matches!(profile.as_str(), "te10" | "uniform") {
                    bail!("profile must be te10 or uniform");
                }
                Ok(load_out(s.add_load(Load::Port { faces: faces(a)?, power, polarization, profile })?))
            }
            "add_porous_medium" => {
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body'"))?.to_string();
                s.find_body(&body)?;
                let k = opt_num(a, "permeability_m2");
                let c2 = opt_num(a, "inertial_coeff").unwrap_or(0.0);
                if k.is_some_and(|k| !(k > 0.0)) || !(c2 >= 0.0) || (k.is_none() && c2 == 0.0) {
                    bail!("give permeability_m2 > 0 (Darcy) and/or inertial_coeff > 0 (Forchheimer, 1/m)");
                }
                Ok(load_out(s.add_load(Load::PorousMedium { body, permeability_m2: k, inertial_coeff: c2 })?))
            }
            "add_grille" => {
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body' (a thin plate body across the flow)"))?.to_string();
                s.find_body(&body)?;
                let f = num(a, "open_area")?;
                if !(f > 0.0 && f < 1.0) {
                    bail!("open_area must be between 0 and 1 (fraction of the plate that is open)");
                }
                Ok(load_out(s.add_load(Load::Grille { body, open_area: f })?))
            }
            "add_fan" => {
                let curve: Vec<[f64; 2]> = serde_json::from_value(a.get("curve").cloned().unwrap_or(Value::Null)).map_err(|_| anyhow!("curve must be [[flow m³/h, pressure Pa], …]"))?;
                crate::cfd::FanCurve::new(&curve)?;
                let body = opt_str(a, "body").map(String::from);
                if let Some(b) = &body {
                    s.find_body(b)?;
                }
                let faces = if body.is_none() { faces(a)? } else { Vec::new() };
                let direction = match a.get("direction") {
                    Some(v) if !v.is_null() => Some(v3(a, "direction")?),
                    _ => None,
                };
                Ok(load_out(s.add_load(Load::Fan { faces, body, curve, direction, temperature: opt_num(a, "temperature") })?))
            }
            "add_pcb_copper_loss" => {
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body' (the imported KiCad board)"))?.to_string();
                let b = s.model.bodies.iter().find(|b| b.name.eq_ignore_ascii_case(&body)).ok_or_else(|| anyhow!("no body named '{body}'"))?;
                if !matches!(b.shape, Shape::Pcb { .. }) {
                    bail!("'{body}' is not an imported KiCad board (import_kicad)");
                }
                let from = opt_str(a, "from").ok_or_else(|| anyhow!("missing 'from' (pad REFERENCE.PAD, e.g. U1.3)"))?.to_string();
                let to = opt_str(a, "to").ok_or_else(|| anyhow!("missing 'to' (pad REFERENCE.PAD)"))?.to_string();
                let current = num(a, "current")?;
                if !(current > 0.0 && current.is_finite()) {
                    bail!("current must be > 0 A");
                }
                Ok(load_out(s.add_load(Load::PcbJouleHeat { body, from, to, current, net: opt_str(a, "net").map(String::from) })?))
            }
            "add_compact_package" => {
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body' (the package)"))?.to_string();
                s.find_body(&body)?;
                let power = num(a, "power")?;
                let jc = num(a, "theta_jc")?;
                let jb = num(a, "theta_jb")?;
                if !(power >= 0.0) || !(jc > 0.0) || !(jb > 0.0) {
                    bail!("power must be ≥ 0 W and theta_jc, theta_jb > 0 K/W");
                }
                let side = opt_str(a, "board_side").unwrap_or("zmin").to_lowercase();
                if !["xmin", "xmax", "ymin", "ymax", "zmin", "zmax"].contains(&side.as_str()) {
                    bail!("board_side must be xmin, xmax, ymin, ymax, zmin or zmax");
                }
                Ok(load_out(s.add_load(Load::CompactPackage { body, power, theta_jc: jc, theta_jb: jb, board_side: side })?))
            }
            "add_lumped_port" => {
                let from = v3(a, "from")?;
                let to = v3(a, "to")?;
                let impedance = opt_num(a, "impedance").unwrap_or(50.0);
                let voltage = opt_num(a, "voltage").unwrap_or(1.0);
                if !(impedance > 0.0 && impedance.is_finite()) {
                    bail!("impedance must be > 0 Ω");
                }
                if !voltage.is_finite() || voltage < 0.0 {
                    bail!("voltage must be ≥ 0 V (0 = passive termination)");
                }
                if from.iter().zip(&to).filter(|(x, y)| (*x - *y).abs() > 1e-9).count() != 1 {
                    bail!("'from' and 'to' must differ along exactly one axis (the port is a straight line across the gap, parallel to x, y or z)");
                }
                Ok(load_out(s.add_load(Load::LumpedPort { from, to, impedance, voltage })?))
            }
            "add_outlet" => Ok(load_out(s.add_load(Load::Outlet { faces: faces(a)?, pressure: opt_num(a, "pressure").unwrap_or(0.0) })?)),
            "add_contact" => {
                let kind_str = opt_str(a, "kind").unwrap_or("bonded").to_lowercase();
                let kind: crate::model::ContactKind = serde_json::from_value(json!(kind_str)).map_err(|_| {
                    anyhow!("contact kind must be bonded, no_separation, frictionless, or frictional")
                })?;
                let faces_a = a.get("faces_a").and_then(|v| v.as_array()).map(|arr| {
                    arr.iter().filter_map(|x| x.as_str().map(String::from)).collect::<Vec<_>>()
                }).unwrap_or_default();
                let faces_b = a.get("faces_b").and_then(|v| v.as_array()).map(|arr| {
                    arr.iter().filter_map(|x| x.as_str().map(String::from)).collect::<Vec<_>>()
                }).unwrap_or_default();
                let body_a = opt_str(a, "body_a").map(String::from).unwrap_or_else(|| {
                    faces_a.first().and_then(|f| f.split('.').next()).unwrap_or("").to_string()
                });
                let body_b = opt_str(a, "body_b").map(String::from).unwrap_or_else(|| {
                    faces_b.first().and_then(|f| f.split('.').next()).unwrap_or("").to_string()
                });
                if body_a.is_empty() || body_b.is_empty() || body_a.eq_ignore_ascii_case(&body_b) {
                    bail!("give two distinct solid bodies ('body_a' and 'body_b', or 'faces_a' and 'faces_b')");
                }
                for bn in [&body_a, &body_b] {
                    if !s.model.bodies.iter().any(|b| b.name.eq_ignore_ascii_case(bn) && b.role.is_solid()) {
                        bail!("no solid body named '{bn}'");
                    }
                }
                let friction = opt_num(a, "friction").unwrap_or(0.2);
                let offset_mm = opt_num(a, "offset_mm").unwrap_or(0.0);
                if !friction.is_finite() || friction < 0.0 {
                    bail!("friction must be finite and ≥ 0");
                }
                if !offset_mm.is_finite() {
                    bail!("offset_mm must be finite");
                }
                let id = s.model.next_id.max(1);
                s.model.next_id = id + 1;
                let cp = crate::model::ContactPair { id, body_a, body_b, faces_a, faces_b, kind, friction, offset_mm };
                let sum = cp.summary();
                let splits = cp.kind.splits_mesh();
                s.model.contacts.push(cp);
                if splits {
                    s.touch_geometry();
                } else {
                    s.touch_setup();
                }
                s.log(format!("Added Contact #{id}: {sum}"));
                Ok(Output::text(format!("Added contact #{id}: {sum}.")))
            }
            "remove_contact" => {
                let id = num(a, "id")? as u32;
                let idx = s.model.contacts.iter().position(|c| c.id == id).ok_or_else(|| anyhow!("no contact with id {id}"))?;
                let splits = s.model.contacts[idx].kind.splits_mesh();
                s.model.contacts.remove(idx);
                if splits {
                    s.touch_geometry();
                } else {
                    s.touch_setup();
                }
                s.log(format!("Removed contact #{id}"));
                Ok(Output::text(format!("Removed contact #{id}.")))
            }
            "clear_contacts" => {
                if !s.model.contacts.is_empty() {
                    let had_split = s.model.contacts.iter().any(|c| c.kind.splits_mesh());
                    s.model.contacts.clear();
                    if had_split {
                        s.touch_geometry();
                    } else {
                        s.touch_setup();
                    }
                }
                Ok(Output::text("All contact pairs removed."))
            }
            "add_bolt_pretension" => {
                let body = opt_str(a, "body").ok_or_else(|| anyhow!("missing 'body'"))?.to_string();
                let force_n = opt_num(a, "force_n");
                let adjustment_mm = opt_num(a, "adjustment_mm");
                if force_n.is_none() && adjustment_mm.is_none() {
                    bail!("specify 'force_n' [N] or 'adjustment_mm' [mm]");
                }
                if force_n.is_some_and(|v| !v.is_finite()) || adjustment_mm.is_some_and(|v| !v.is_finite()) {
                    bail!("force_n and adjustment_mm must be finite");
                }
                let ax = if opt_str(a, "axis").is_some() { Some(axis(a)?) } else { None };
                let cut_mm = opt_num(a, "cut_mm");
                Ok(load_out(s.add_load(Load::BoltPretension { body, force_n, adjustment_mm, axis: ax, cut_mm })?))
            }
            "add_spring" => {
                let fs = faces(a)?;
                let to_faces = a.get("to_faces").and_then(|v| v.as_array()).map(|arr| {
                    arr.iter().filter_map(|x| x.as_str().map(String::from)).collect::<Vec<_>>()
                }).filter(|v| !v.is_empty());
                if let Some(tf) = &to_faces {
                    let m = s.ensure_mesh()?;
                    m.resolve_faces(tf)?;
                }
                let k = num(a, "stiffness_n_per_mm")?;
                if !k.is_finite() || k <= 0.0 {
                    bail!("stiffness_n_per_mm must be finite and > 0");
                }
                let anchor = if a.get("anchor").is_some_and(|v| !v.is_null()) { Some(v3(a, "anchor")?) } else { None };
                let preload_n = opt_num(a, "preload_n").unwrap_or(0.0);
                if !preload_n.is_finite() {
                    bail!("preload_n must be finite");
                }
                Ok(load_out(s.add_load(Load::Spring { faces: fs, to_faces, stiffness_n_per_mm: k, anchor, preload_n })?))
            }
            "add_remote_force" => {
                let fs = faces(a)?;
                let m = s.ensure_mesh()?;
                let rfs = m.resolve_faces(&fs)?;
                let spec_c = crate::fem::surface_spec(&m, &fs)?;
                let point = if a.get("point").is_some_and(|v| !v.is_null()) {
                    v3(a, "point")?
                } else {
                    let _ = rfs;
                    spec_c.centroid_m.map(|v| v * 1e3)
                };
                let force = v3_or(a, "force", [0.0; 3])?;
                let moment = v3_or(a, "moment", [0.0; 3])?;
                Ok(load_out(s.add_load(Load::RemoteForce { faces: fs, point, force, moment })?))
            }
            "add_remote_displacement" => {
                let fs = faces(a)?;
                let m = s.ensure_mesh()?;
                let spec_c = crate::fem::surface_spec(&m, &fs)?;
                let point = if a.get("point").is_some_and(|v| !v.is_null()) { v3(a, "point")? } else { spec_c.centroid_m.map(|v| v * 1e3) };
                let rigid = a.get("rigid").and_then(|v| v.as_bool()).unwrap_or(false);
                Ok(load_out(s.add_load(Load::RemoteDisplacement {
                    faces: fs,
                    point,
                    x: opt_num(a, "x"),
                    y: opt_num(a, "y"),
                    z: opt_num(a, "z"),
                    rx: opt_num(a, "rx"),
                    ry: opt_num(a, "ry"),
                    rz: opt_num(a, "rz"),
                    rigid,
                })?))
            }
            "add_point_mass" => {
                let fs = faces(a)?;
                let mass_kg = num(a, "mass_kg")?;
                if !mass_kg.is_finite() || mass_kg <= 0.0 {
                    bail!("mass_kg must be finite and > 0");
                }
                let point = if a.get("point").is_some_and(|v| !v.is_null()) { Some(v3(a, "point")?) } else { None };
                Ok(load_out(s.add_load(Load::PointMass { faces: fs, mass_kg, point })?))
            }
            "add_enclosure" => {
                let (lo, hi) = mesh::additive_bounds(&s.model.bodies);
                if lo == hi && !a.get("size").is_some() {
                    bail!("add the solid bodies first, or give min/size for the enclosure");
                }
                let shape = if a.get("size").is_some_and(|v| !v.is_null()) {
                    Shape::Box { min: v3_or(a, "min", [0.0; 3])?, size: v3(a, "size")? }
                } else {
                    // padding as a fraction of the part size per side (default 50%), or explicit per-axis padding in mm
                    let d = sub(hi, lo);
                    let pad: [f64; 6] = match a.get("padding_mm").and_then(|v| v.as_array()) {
                        Some(arr) if arr.len() == 6 => {
                            let mut p = [0.0; 6];
                            for i in 0..6 {
                                p[i] = arr[i].as_f64().unwrap_or(0.0);
                            }
                            p
                        }
                        _ => {
                            let f = opt_num(a, "padding").unwrap_or(0.5);
                            let m = d[0].max(d[1]).max(d[2]) * f;
                            [m; 6]
                        }
                    };
                    let min = [lo[0] - pad[0], lo[1] - pad[2], lo[2] - pad[4]];
                    let size = [d[0] + pad[0] + pad[1], d[1] + pad[2] + pad[3], d[2] + pad[4] + pad[5]];
                    Shape::Box { min, size }
                };
                s.model.bodies.retain(|b| b.role != Role::Enclosure);
                let mat = opt_str(a, "material").unwrap_or("Air");
                let mat = s.resolve_material(mat)?.name;
                let n = s.add_body_role(Some(opt_str(a, "name").unwrap_or("Enclosure")), "Enclosure", shape, Op::Add, Some(&mat), Role::Enclosure)?;
                s.view_request = Some("fit".into());
                Ok(Output::text(format!(
                    "Added enclosure '{n}' ({mat}). Its outer faces are {n}.xmin … {n}.zmax (use them for inlets/outlets). It is only meshed for electrostatic, magnetostatic and fluid analyses."
                )))
            }
            "get_help" => {
                use crate::help;
                if let Some(q) = opt_str(a, "query") {
                    let hits: Vec<Value> = help::search(q, 6).into_iter().map(|(i, score, snip)| json!({"section": help::sections()[i].title, "score": crate::results::float(score), "snippet": snip})).collect();
                    if hits.is_empty() {
                        return Ok(Output::text(format!("Nothing in the guide matches '{q}'. Try fewer or different words, or get_help without arguments for the contents.")));
                    }
                    return Ok(Output::json(json!({"query": q, "results": hits, "next": "get_help {topic: <section>} for the full text"})));
                }
                if let Some(t) = opt_str(a, "topic") {
                    let i = help::find(t).ok_or_else(|| anyhow!("no help topic '{t}'. Use get_help without arguments for the contents, or get_help {{query}} to search"))?;
                    return Ok(Output::text(help::section_text(i)));
                }
                let toc: Vec<Value> = help::sections().iter().filter(|x| x.level >= 2).map(|x| json!({"section": x.title, "level": x.level})).collect();
                Ok(Output::json(json!({"guide": "SimCraft User Guide", "contents": toc, "next": "get_help {topic: '7'} or {topic: 'meshing'} for a section, {query: 'heat sink'} to search"})))
            }
            "unlink_cad" => {
                s.model.cad.take().ok_or_else(|| anyhow!("no CAD part is linked"))?;
                s.log("CAD link removed".to_string());
                Ok(Output::text("The part keeps its shape; studies can no longer vary its dimensions."))
            }
            "undo" | "redo" => {
                let undo = tool == "undo";
                let prev = if undo { s.undo.pop().zip(s.undo_revs.pop()) } else { s.redo.pop().zip(s.redo_revs.pop()) };
                let Some((prev, prev_rev)) = prev else { bail!("nothing to {tool}") };
                let cur = std::mem::replace(&mut s.model, prev);
                let cur_rev = std::mem::replace(&mut s.model_rev, prev_rev);
                if undo {
                    s.redo.push(cur);
                    s.redo_revs.push(cur_rev);
                } else {
                    s.undo.push(cur);
                    s.undo_revs.push(cur_rev);
                }
                s.invalidate_geometry();
                let msg = format!("{} — {} more undo, {} redo available", if undo { "Undid the last change" } else { "Redid the change" }, s.undo.len(), s.redo.len());
                s.log(msg.clone());
                Ok(Output::text(msg))
            }
            "edit_body" => {
                let name = opt_str(a, "name").ok_or_else(|| anyhow!("missing 'name'"))?.to_string();
                let bi = s.model.bodies.iter().position(|b| b.name.eq_ignore_ascii_case(&name)).ok_or_else(|| anyhow!("no body named '{name}'"))?;
                let old = s.model.bodies[bi].clone();
                let mut b = old.clone();
                // shape fields
                let mut sj = serde_json::to_value(&b.shape)?;
                if b.shape.is_sheet() && sj.get("thickness").is_none() {
                    sj["thickness"] = Value::Null;
                }
                let mut changed_shape = false;
                for key in ["min", "size", "base", "axis", "radius", "height", "center", "scale", "offset", "origin", "u", "v", "thickness", "length", "start_deg", "span_deg"] {
                    if let Some(v) = a.get(key) {
                        if sj.get(key).is_none() {
                            bail!("a {} body has no '{key}' (it has: {})", sj["type"].as_str().unwrap_or("?"), sj.as_object().map(|o| o.keys().filter(|k| *k != "type" && *k != "path").cloned().collect::<Vec<_>>().join(", ")).unwrap_or_default());
                        }
                        sj[key] = v.clone();
                        changed_shape = true;
                    }
                }
                if changed_shape {
                    let mut shape: Shape = serde_json::from_value(sj).map_err(|e| anyhow!("bad shape values: {e}"))?;
                    match (&mut shape, &old.shape) {
                        (Shape::Stl { path, scale, offset, data }, _) => *data = Some(Arc::new(load_stl(path, *scale, *offset)?)),
                        (
                            Shape::Step { path, part_index, scale, offset, data, .. },
                            Shape::Step { scale: os, offset: oo, data: od, .. },
                        ) => {
                            *data = if (*scale - *os).abs() == 0.0 {
                                match od {
                                    Some(prev) => Some(Arc::new(prev.translated([offset[0] - oo[0], offset[1] - oo[1], offset[2] - oo[2]]))),
                                    None => Some(Arc::new(crate::step::load_step_part(path, *part_index, *scale, *offset)?)),
                                }
                            } else {
                                Some(Arc::new(crate::step::load_step_part(path, *part_index, *scale, *offset)?))
                            };
                        }
                        (Shape::Pcb { data, .. }, Shape::Pcb { data: od, .. }) => *data = od.clone(),
                        _ => {}
                    }
                    shape.validate()?;
                    b.shape = shape;
                }
                if let Some(m) = opt_str(a, "material") {
                    b.material = s.resolve_material(m)?.name;
                }
                if let Some(o) = opt_str(a, "operation") {
                    b.op = match o {
                        "add" => Op::Add,
                        "subtract" => Op::Subtract,
                        _ => bail!("operation must be add or subtract"),
                    };
                }
                if let Some(r) = role(a)? {
                    if b.role == Role::Enclosure {
                        bail!("'{}' is the enclosure; it cannot take another role", b.name);
                    }
                    b.role = r;
                    if r != Role::KeepOut {
                        b.clearance_mm = 0.0;
                    }
                }
                if let Some(c) = opt_num(a, "clearance_mm") {
                    b.clearance_mm = c;
                }
                if let Some(d) = build_direction(a)? {
                    b.build_direction = d;
                }
                check_role(&b.shape, b.op, b.role, b.clearance_mm)?;
                if b.role.is_marker() && !old.role.is_marker() {
                    let prefix = format!("{}.", b.name.to_lowercase());
                    let used = |f: &str| f.eq_ignore_ascii_case(&b.name) || f.to_lowercase().starts_with(&prefix);
                    if let Some(l) = s.model.loads.iter().find(|l| l.load.faces().iter().any(|f| used(f)) || l.load.body().is_some_and(used)) {
                        bail!("load #{} is on '{}': a '{}' body is empty space, so remove that load first", l.id, b.name, b.role.label());
                    }
                }
                if b.op == Op::Subtract && b.shape.is_sheet() {
                    bail!("a sheet body (shell elements) cannot subtract material");
                }
                let new_name = opt_str(a, "new_name").map(|n| n.trim().to_string()).filter(|n| !n.is_empty() && *n != old.name);
                if let Some(n) = &new_name {
                    if !n.chars().all(|c| c.is_alphanumeric() || c == '_' || c == '-') {
                        bail!("names may contain letters, digits, _ and - only");
                    }
                    if s.model.bodies.iter().any(|x| x.name.eq_ignore_ascii_case(n)) {
                        bail!("a body named '{n}' already exists");
                    }
                    b.name = n.clone();
                }
                s.model.bodies[bi] = b.clone();
                if let Some(n) = &new_name {
                    // keep loads and contacts pointing at the renamed body
                    let (op, np) = (format!("{}.", old.name), format!("{n}."));
                    let rename_vec = |arr: &mut Vec<Value>| {
                        for f in arr.iter_mut() {
                            if let Some(t) = f.as_str() {
                                if t == old.name {
                                    *f = json!(n);
                                } else if let Some(rest) = t.strip_prefix(&op) {
                                    *f = json!(format!("{np}{rest}"));
                                }
                            }
                        }
                    };
                    for it in s.model.loads.iter_mut() {
                        let mut v = serde_json::to_value(&it.load)?;
                        for key in ["faces", "to_faces"] {
                            if let Some(fs) = v.get_mut(key).and_then(|f| f.as_array_mut()) {
                                rename_vec(fs);
                            }
                        }
                        if v.get("body").and_then(|x| x.as_str()) == Some(old.name.as_str()) {
                            v["body"] = json!(n);
                        }
                        it.load = serde_json::from_value(v)?;
                    }
                    for cp in s.model.contacts.iter_mut() {
                        if cp.body_a.eq_ignore_ascii_case(&old.name) {
                            cp.body_a = n.clone();
                        }
                        if cp.body_b.eq_ignore_ascii_case(&old.name) {
                            cp.body_b = n.clone();
                        }
                        for arr in [&mut cp.faces_a, &mut cp.faces_b] {
                            for f in arr.iter_mut() {
                                if f == &old.name {
                                    *f = n.clone();
                                } else if let Some(rest) = f.strip_prefix(&op) {
                                    *f = format!("{np}{rest}");
                                }
                            }
                        }
                    }
                }
                s.touch_geometry();
                s.log(format!("Edited body '{}'", b.name));
                Ok(Output::json(json!({"edited": b.name, "shape": b.shape, "material": b.material, "operation": b.op, "role": b.role.label(), "clearance_mm": b.clearance_mm, "build_direction": b.build_direction})))
            }
            "edit_load" => {
                let id = num(a, "id")? as u32;
                let li = s.model.loads.iter().position(|l| l.id == id).ok_or_else(|| anyhow!("no load with id {id}"))?;
                let mut v = serde_json::to_value(&s.model.loads[li].load)?;
                let mut n = 0;
                for (k, val) in a.as_object().into_iter().flatten() {
                    if k == "id" || k == "kind" {
                        continue;
                    }
                    if k == "case" {
                        n += 1;
                        continue;
                    }
                    if v.get(k).is_none()
                        && !matches!(
                            k.as_str(),
                            "body" | "temperature" | "power" | "profile" | "to_faces" | "anchor" | "point"
                                | "cut_mm" | "axis" | "x" | "y" | "z" | "rx" | "ry" | "rz"
                                | "force_n" | "adjustment_mm" | "rigid" | "preload_n"
                        )
                    {
                        bail!("a {} load has no '{k}' (it has: {})", s.model.loads[li].load.label(), v.as_object().map(|o| o.keys().filter(|x| *x != "kind").cloned().collect::<Vec<_>>().join(", ")).unwrap_or_default());
                    }
                    v[k] = val.clone();
                    n += 1;
                }
                if n == 0 {
                    bail!("give the fields to change, e.g. {{\"id\": {id}, \"value\": 5}}");
                }
                let load: Load = serde_json::from_value(v).map_err(|e| anyhow!("bad load values: {e}"))?;
                let case = case_arg(a)?;
                if matches!(case, Some(Some(_))) && !load.can_have_case() {
                    bail!("a {} acts in every load case", load.label());
                }
                if !load.faces().is_empty() {
                    let m = s.ensure_mesh()?;
                    m.resolve_faces(load.faces())?;
                }
                if let Some(b) = load.body()
                    && !s.model.bodies.iter().any(|x| x.name.eq_ignore_ascii_case(b)) {
                        bail!("no body named '{b}'");
                    }
                let was_bolt = matches!(s.model.loads[li].load, Load::BoltPretension { .. });
                let is_bolt = matches!(load, Load::BoltPretension { .. });
                s.model.loads[li].load = load.clone();
                if let Some(c) = case {
                    s.model.loads[li].case = c;
                }
                if was_bolt || is_bolt {
                    s.touch_geometry();
                } else {
                    s.touch_setup();
                }
                s.log(format!("Edited load #{id}"));
                Ok(Output::json(json!({"edited": id, "load": load, "summary": load.summary()})))
            }
            "transform_body" => {
                let name = opt_str(a, "name").ok_or_else(|| anyhow!("missing 'name'"))?.to_string();
                let src = s.model.bodies.iter().find(|b| b.name.eq_ignore_ascii_case(&name)).cloned().ok_or_else(|| anyhow!("no body named '{name}'"))?;
                let mode = opt_str(a, "mode").unwrap_or("move");
                let mut made: Vec<String> = Vec::new();
                match mode {
                    "move" | "copy" => {
                        let d = v3(a, "translate")?;
                        let shape = shift_shape(&src.shape, d)?;
                        if mode == "move" {
                            let b = s.model.bodies.iter_mut().find(|b| b.name == src.name).unwrap();
                            b.shape = shape;
                            made.push(src.name.clone());
                        } else {
                            let n = s.unique_name(&format!("{}_copy", src.name));
                            s.model.bodies.push(Body { name: n.clone(), shape, ..src.clone() });
                            made.push(n);
                        }
                    }
                    "pattern" => {
                        let d = v3(a, "translate")?;
                        let count = opt_num(a, "count").unwrap_or(2.0) as usize;
                        if !(2..=200).contains(&count) {
                            bail!("count must be 2..200 (total instances including the original)");
                        }
                        for i in 1..count {
                            let shape = shift_shape(&src.shape, [d[0] * i as f64, d[1] * i as f64, d[2] * i as f64])?;
                            let n = s.unique_name(&format!("{}_{}", src.name, i + 1));
                            s.model.bodies.push(Body { name: n.clone(), shape, ..src.clone() });
                            made.push(n);
                        }
                    }
                    "mirror" => {
                        let ax = axis(a)?.idx();
                        let at = opt_num(a, "at").unwrap_or(0.0);
                        let shape = mirror_shape(&src.shape, ax, at)?;
                        let mut src = src.clone();
                        if let Some(d) = &mut src.build_direction {
                            d[ax] = -d[ax];
                        }
                        if a.get("copy").and_then(|v| v.as_bool()).unwrap_or(true) {
                            let n = s.unique_name(&format!("{}_mirror", src.name));
                            s.model.bodies.push(Body { name: n.clone(), shape, ..src.clone() });
                            made.push(n);
                        } else {
                            let b = s.model.bodies.iter_mut().find(|b| b.name == src.name).unwrap();
                            b.shape = shape;
                            b.build_direction = src.build_direction;
                            made.push(src.name.clone());
                        }
                    }
                    m => bail!("mode must be move, copy, pattern or mirror (got '{m}')"),
                }
                s.touch_geometry();
                s.view_request = Some("fit".into());
                s.log(format!("{mode}: {}", made.join(", ")));
                Ok(Output::json(json!({"mode": mode, "bodies": made, "note": "copies have no loads of their own: add supports/loads to their faces if needed"})))
            }
            "remove_load" => {
                let id = num(a, "id")? as u32;
                let idx = s.model.loads.iter().position(|l| l.id == id).ok_or_else(|| anyhow!("no load with id {id}"))?;
                let was_bolt = matches!(s.model.loads[idx].load, Load::BoltPretension { .. });
                s.model.loads.remove(idx);
                if was_bolt {
                    s.touch_geometry();
                } else {
                    s.touch_setup();
                }
                s.log(format!("Removed load #{id}"));
                Ok(Output::text(format!("Removed load #{id}.")))
            }
            "clear_loads" => {
                if !s.model.loads.is_empty() {
                    let had_bolt = s.model.loads.iter().any(|l| matches!(l.load, Load::BoltPretension { .. }));
                    s.model.loads.clear();
                    if had_bolt {
                        s.touch_geometry();
                    } else {
                        s.touch_setup();
                    }
                }
                Ok(Output::text("All supports and loads removed."))
            }
            "set_mesh" => {
                let refine_keys = ["local_refinement", "feature_refinement", "max_levels", "refinements", "adaptive_passes", "adaptive_error_pct"];
                // changing only the refinement settings keeps the current base size
                let es = if a.get("element_size_mm").is_none() && refine_keys.iter().any(|k| a.get(*k).is_some()) { s.model.element_size } else { opt_num(a, "element_size_mm") };
                if let Some(e) = es
                    && e <= 0.0 {
                        bail!("element_size_mm must be positive");
                    }
                let mut ms = s.model.mesh.clone();
                if let Some(v) = a.get("local_refinement").and_then(|v| v.as_bool()) {
                    ms.local_refinement = v;
                }
                if let Some(v) = a.get("feature_refinement").and_then(|v| v.as_bool()) {
                    ms.feature_refinement = v;
                }
                if let Some(v) = opt_num(a, "max_levels") {
                    if !(1.0..=5.0).contains(&v) {
                        bail!("max_levels must be 1..5");
                    }
                    ms.max_levels = v as u8;
                }
                if let Some(v) = opt_num(a, "adaptive_passes") {
                    if !(0.0..=8.0).contains(&v) {
                        bail!("adaptive_passes must be 0..8");
                    }
                    ms.adaptive_passes = v as u8;
                }
                if let Some(v) = opt_num(a, "adaptive_error_pct") {
                    if !(v > 0.0 && v < 100.0) {
                        bail!("adaptive_error_pct must be in (0, 100)");
                    }
                    ms.adaptive_error_pct = v;
                }
                if let Some(r) = a.get("refinements") {
                    let rs: Vec<crate::model::MeshRefinement> = serde_json::from_value(r.clone())
                        .map_err(|e| anyhow!("refinements: {e} (expected a list like [{{\"faces\": [\"Body.face\"], \"size_mm\": 0.5}}] or [{{\"body\": \"Name\", \"size_mm\": 1}}])"))?;
                    for r in &rs {
                        if !(r.size_mm.is_finite() && r.size_mm > 0.0) {
                            bail!("refinement size_mm must be positive");
                        }
                        if r.body.is_none() && r.faces.is_empty() {
                            bail!("each refinement needs a body or faces");
                        }
                    }
                    ms.refinements = rs;
                }
                if s.model.element_size != es || s.model.mesh != ms {
                    s.model.element_size = es;
                    s.model.mesh = ms;
                    s.touch_geometry();
                }
                let m = s.ensure_mesh()?;
                let oct = if m.octree { format!(", octree refined to {:.3} mm, {} hanging nodes", m.min_h_mm(), m.hanging.len()) } else { String::new() };
                s.log(format!("Mesh: {} elements, {} nodes, size {} mm{oct}", m.elems.len(), m.nodes.len(), m.h));
                let mut out = json!({"element_size_mm": m.h, "elements": m.elems.len(), "shell_elements": m.shell.quads.len(), "nodes": m.nodes.len(), "dofs": m.nodes.len() * 3 + m.shell.n_nodes(m.nodes.len()) * 3, "warnings": m.warnings});
                if m.octree {
                    let levels: Vec<usize> = (0..=m.max_level).map(|l| m.elem_level.iter().filter(|&&x| x == l).count()).collect();
                    out["octree"] = json!({"min_element_size_mm": m.min_h_mm(), "hanging_nodes": m.hanging.len(), "elements_per_level": levels});
                }
                Ok(Output::json(out))
            }
            "get_results" if s.is_motor() => {
                let mut v = s.motor.as_ref().ok_or_else(|| anyhow!("no results yet; run solve"))?.summary();
                if s.motor_stale() {
                    v["stale"] = json!("the motor changed after this solve; run solve again");
                }
                Ok(Output::json(v))
            }
            "get_results" => {
                let r = s.results.clone().ok_or_else(|| anyhow!("no results yet; run solve"))?;
                let m = s.mesh.clone().unwrap();
                let mut v = r.summary_with(&m, s.display.cylindrical);
                if s.results_stale {
                    v["stale"] = json!("setup changed after this solve; run solve again");
                }
                Ok(Output::json(v))
            }
            "probe" => {
                let r = s.results.clone().ok_or_else(|| anyhow!("no results yet; run solve"))?;
                let m = s.mesh.clone().unwrap();
                let p = v3(a, "point")?;
                let mut cyl = s.display.cylindrical;
                apply_cylindrical(&mut cyl, a)?;
                let n = m.nearest_node(p);
                let mut vals = serde_json::Map::new();
                let mode = opt_num(a, "mode").map(|x| (x as usize).saturating_sub(1)).unwrap_or(s.display.mode);
                for f in r.available_fields() {
                    if let Some(v) = r.scalar_at(&m, f, mode, cyl) {
                        vals.insert(f.key(), json!(crate::results::float(v[n])));
                    }
                }
                Ok(Output::json(json!({"requested_point_mm": p, "nearest_node_mm": m.nodes[n], "values": vals})))
            }
            "design_gears" => {
                let g: crate::gears::GearArgs = serde_json::from_value(a.clone()).map_err(|e| anyhow!("design_gears: {e}"))?;
                let (mut out, files) = crate::gears::design(&g, &|n| s.resolve_material(n))?;
                if let Some(f) = &g.stl_folder {
                    let dir = resolve_io_path(f, ws_ref, true, &[])?;
                    std::fs::create_dir_all(&dir)?;
                    for (name, text) in &files {
                        std::fs::write(dir.join(name), text)?;
                    }
                    out["files"] = json!(files.iter().map(|(n, _)| dir.join(n).display().to_string()).collect::<Vec<_>>());
                }
                Ok(Output::json(out))
            }
            "bearing_life" => {
                let b: crate::gears::BearingArgs = serde_json::from_value(a.clone()).map_err(|e| anyhow!("bearing_life: {e}"))?;
                Ok(Output::json(crate::gears::bearing(&b)?))
            }
            "compare_build_directions" => {
                if s.results_stale {
                    bail!("the setup changed since the last solve: solve again first");
                }
                let (Some(r), Some(m)) = (s.results.clone(), s.mesh.clone()) else { bail!("no results yet; run solve") };
                let away: Vec<String> = a.get("stress_away_from").map(|v| serde_json::from_value(v.clone())).transpose().map_err(|_| anyhow!("stress_away_from must be a list of faces"))?.unwrap_or_default();
                Ok(Output::json(crate::strength::compare(&s.model, &m, &r, opt_str(a, "body"), &away, number(a, "stress_away_mm", "compare_build_directions")?)?))
            }
            "plot_path" => {
                let r = s.results.clone().ok_or_else(|| anyhow!("no results yet; run solve"))?;
                let m = s.mesh.clone().unwrap();
                let from = v3(a, "from")?;
                let to = v3(a, "to")?;
                let samples = opt_num(a, "samples").unwrap_or(50.0).clamp(2.0, 500.0) as usize;
                let mode = opt_num(a, "mode").map(|x| (x as usize).saturating_sub(1)).unwrap_or(s.display.mode);
                let mut cyl = s.display.cylindrical;
                apply_cylindrical(&mut cyl, a)?;
                let field = field_arg(a)?.unwrap_or_else(|| if r.has(s.display.field) { s.display.field } else { r.available_fields()[0] });
                let pp = r.path_plot(&m, field, mode, cyl, from, to, samples)?;
                let csv = pp.to_csv();
                let saved = if let Some(p) = opt_str(a, "csv_path") {
                    let resolved = resolve_io_path(p, ws_ref, true, &["csv"])?;
                    std::fs::write(&resolved, &csv).with_context(|| format!("writing path CSV {}", resolved.display()))?;
                    Some(resolved.to_string_lossy().to_string())
                } else {
                    None
                };
                let mut out = serde_json::to_value(&pp)?;
                out["csv"] = json!(csv);
                if let Some(p) = saved {
                    out["csv_path"] = json!(p);
                }
                Ok(Output::json(out))
            }
            "set_display" => {
                if let Some(f) = field_arg(a)? {
                    s.display.field = f;
                    s.display.show_results = true;
                }
                if let Some(b) = a.get("show_results").and_then(|v| v.as_bool()) {
                    s.display.show_results = b;
                }
                if let Some(m) = opt_num(a, "mode") {
                    s.display.mode = (m as usize).saturating_sub(1);
                }
                match a.get("deformation_scale") {
                    Some(Value::String(x)) if x == "auto" => s.display.deformation_scale = None,
                    Some(v) if v.is_number() => s.display.deformation_scale = v.as_f64(),
                    _ => {}
                }
                if let Some(b) = a.get("show_mesh").and_then(|v| v.as_bool()) {
                    s.display.show_mesh = b;
                }
                if let Some(b) = a.get("dark_mode").and_then(|v| v.as_bool()) {
                    s.display.dark = b;
                }
                if let Some(b) = a.get("perspective").and_then(|v| v.as_bool()) {
                    s.display.perspective = b;
                }
                if let Some(b) = a.get("translucent_enclosure").and_then(|v| v.as_bool()) {
                    s.display.translucent_enclosure = b;
                }
                if a.get("show_all_bodies").and_then(|v| v.as_bool()) == Some(true) {
                    s.display.hidden_bodies.clear();
                    s.display.ghost_bodies.clear();
                }
                if let Some(arr) = a.get("hidden_bodies").and_then(|v| v.as_array()) {
                    s.display.hidden_bodies = arr.iter().filter_map(|v| v.as_str().map(String::from)).collect();
                    for n in &s.display.hidden_bodies {
                        s.display.ghost_bodies.remove(n);
                    }
                }
                if let Some(arr) = a.get("ghost_bodies").and_then(|v| v.as_array()) {
                    s.display.ghost_bodies = arr.iter().filter_map(|v| v.as_str().map(String::from)).collect();
                    for n in &s.display.ghost_bodies {
                        s.display.hidden_bodies.remove(n);
                    }
                }
                apply_section(&mut s.display, a)?;
                apply_cylindrical(&mut s.display.cylindrical, a)?;
                if let Some(v) = opt_str(a, "view") {
                    if !render::VIEWS.contains(&v) && v != "fit" {
                        bail!("view must be one of {:?} or fit", render::VIEWS);
                    }
                    s.view_request = Some(v.to_string());
                }
                s.revision += 1;
                Ok(Output::json(json!({"display": s.display})))
            }
            "render_image" if s.is_motor() => {
                if let Some(f) = field_arg(a)?.filter(|f| *f != Field::MagneticFluxDensity) {
                    bail!("a motor section shows magnetic_flux_density only, not {}", f.key());
                }
                let spec = s.model.motor.clone().ok_or_else(|| anyhow!("no motor yet; describe it with set_motor"))?;
                let w = opt_num(a, "width").unwrap_or(900.0).clamp(200.0, 2000.0) as usize;
                let h = opt_num(a, "height").unwrap_or(620.0).clamp(150.0, 2000.0) as usize;
                let want = a.get("show_results").and_then(|v| v.as_bool()).unwrap_or(true);
                let dark = s.display.dark;
                let (picture, text) = match s.motor.as_ref().filter(|_| want) {
                    Some(r) => {
                        let n = r.fields.len();
                        let k = opt_num(a, "position").map_or(1, |p| p as usize);
                        if !(1..=n).contains(&k) {
                            bail!("position must be from 1 to {n}");
                        }
                        let p = crate::motor::picture::draw(&r.spec, &r.mesh, Some((r, k - 1)), true, w, h, dark);
                        let mut t = format!("Magnetic flux density [T] with flux lines; rotor position {k} of {n} ({:.1} electrical degrees); legend 0 to {:.1} T", 180.0 * (k - 1) as f64 / n as f64, p.top.unwrap_or(0.0));
                        if s.motor_stale() {
                            t += " (results are stale)";
                        }
                        (p, t)
                    }
                    None => (crate::motor::picture::draw(&spec, &crate::motor::mesh::build(&spec)?, None, false, w, h, dark), "Motor section: grey steel, red and blue magnets, coils coloured by phase".to_string()),
                };
                Ok(Output { text, image_png: Some(picture.png(dark)?) })
            }
            "render_image" => {
                let mesh = s.ensure_mesh()?;
                let mut d = s.display.clone();
                if let Some(f) = field_arg(a)? {
                    d.field = f;
                    d.show_results = true;
                }
                if let Some(b) = a.get("show_results").and_then(|v| v.as_bool()) {
                    d.show_results = b;
                }
                if let Some(m) = opt_num(a, "mode") {
                    d.mode = (m as usize).saturating_sub(1);
                }
                if let Some(x) = opt_num(a, "deformation_scale") {
                    d.deformation_scale = Some(x);
                }
                if let Some(b) = a.get("perspective").and_then(|v| v.as_bool()) {
                    d.perspective = b;
                }
                if let Some(b) = a.get("translucent_enclosure").and_then(|v| v.as_bool()) {
                    d.translucent_enclosure = b;
                }
                apply_section(&mut d, a)?;
                apply_cylindrical(&mut d.cylindrical, a)?;
                let w = opt_num(a, "width").unwrap_or(900.0).clamp(200.0, 2000.0) as usize;
                let h = opt_num(a, "height").unwrap_or(620.0).clamp(150.0, 2000.0) as usize;
                let view = opt_str(a, "view").unwrap_or("iso");
                let res = s.results.clone();
                let hl: HashSet<u32> = HashSet::new();
                let scene = render::build_scene(&mesh, &s.model, res.as_deref(), &d, &hl, 1.0);
                let mut cam = Camera { perspective: d.perspective, ..Camera::default() };
                if !cam.set_view(view) {
                    bail!("unknown view '{view}', use {:?}", render::VIEWS);
                }
                cam.fit(scene.lo, scene.hi, w as f64, h as f64);
                let (title, unit) = match (&res, d.show_results) {
                    (Some(r), true) => {
                        let f = if r.has(d.field) { d.field } else { r.available_fields()[0] };
                        let mut t = format!("{} [{}]", f.label(), f.unit());
                        if r.n_steps() > 1 {
                            t = format!("{t} — {}", r.step_label(d.mode));
                        }
                        (t, f.unit().to_string())
                    }
                    _ => ("Model (blue = supports, red = forces, magenta = pressure, pink = temperature, cyan = convection, yellow = heat flux, purple = voltage/current, blue/violet = inlet/outlet; enclosure drawn as the far walls)".to_string(), String::new()),
                };
                let png = render::render_png(&scene, &cam, w, h, d.show_mesh, &unit, d.dark)?;
                let mut text = format!("{title}; view {view}");
                if let Some((mn, mx)) = scene.range {
                    text += &format!("; legend min {} max {}", render::fmt_val(mn), render::fmt_val(mx));
                }
                if scene.scale_used > 0.0 {
                    text += &format!("; deformation scale {}x", render::fmt_val(scene.scale_used));
                }
                if s.results_stale {
                    text += " (results are stale)";
                }
                Ok(Output { text, image_png: Some(png) })
            }
            "export_vtk" => {
                let raw = opt_str(a, "path").ok_or_else(|| anyhow!("missing 'path'"))?;
                let resolved = resolve_io_path(raw, ws_ref, true, &["vtk"])?;
                let path = resolved.to_string_lossy().to_string();
                let m = s.ensure_mesh()?;
                crate::vtk::export(&path, &m, s.results.as_deref())?;
                s.log(format!("Exported VTK {path}"));
                Ok(Output::text(format!("Wrote {path} (open with ParaView).")))
            }
            "save_project" => {
                let raw = opt_str(a, "path").map(String::from).or(s.project_path.clone()).ok_or_else(|| anyhow!("missing 'path'"))?;
                let resolved = resolve_io_path(&raw, ws_ref, true, &["simcraft", "json"])?;
                let path = resolved.to_string_lossy().to_string();
                s.save(&path)?;
                s.project_path = Some(path.clone());
                s.mark_saved();
                push_recent(&path);
                let _ = std::fs::remove_file(autosave_path());
                s.log(format!("Saved {path}"));
                Ok(Output::text(format!("Saved project to {path}.")))
            }
            "open_project" => {
                let raw = opt_str(a, "path").ok_or_else(|| anyhow!("missing 'path'"))?;
                let is_autosave = std::path::Path::new(raw) == autosave_path();
                let is_handoff = a.get("handoff").and_then(|v| v.as_bool()).unwrap_or(false)
                    || std::env::var_os("SIMCRAFT_HANDOFF_FILE").is_some_and(|h| std::path::Path::new(raw) == std::path::Path::new(&h));
                // Autosave/handoff paths live outside SIMCRAFT_WORKSPACE, while embedded assets still obey ws_ref.
                let proj_ws = if is_autosave || is_handoff { None } else { ws_ref };
                let resolved = resolve_io_path(raw, proj_ws, false, &["simcraft", "json"])?;
                let path = resolved.to_string_lossy().to_string();
                s.open_in_workspace(&path, ws_ref)?;
                s.mark_saved();
                if !is_autosave && !is_handoff {
                    push_recent(&path);
                    s.project_path = Some(path);
                } else {
                    // a recovered autosave or MCP handoff has no user project file yet
                    s.project_path = None;
                    s.saved_rev = None;
                    if is_handoff {
                        let _ = std::fs::remove_file(&resolved);
                    }
                }
                Ok(Output::json(s.model_json()))
            }
            "get_selection" => Ok(Output::json(json!({"selected_faces": s.selection}))),
            "list_parameter_targets" => {
                let targets: Vec<Value> = crate::study::list_targets(&s.model).into_iter().map(|(t, v)| json!({"target": t, "current": crate::results::float(v)})).collect();
                Ok(Output::json(json!({"parameters": targets, "responses": crate::study::suggested_responses(&s.model),
                    "note": "responses: mass, volume, max:<field>, min:<field>, frequency:N, load_multiplier:N, reaction:<load id>[:x|y|z], quantity:<name>"})))
            }
            "make_report" => {
                let motor = s.is_motor();
                let mesh = if motor { None } else { Some(s.ensure_mesh()?) };
                let checks: Vec<crate::study::Constraint> = serde_json::from_value(a.get("checks").cloned().unwrap_or(json!([]))).map_err(|e| anyhow!("bad 'checks': {e}"))?;
                let title = opt_str(a, "title").map(String::from).unwrap_or_else(|| {
                    let name = s.project_path.as_deref().and_then(|p| std::path::Path::new(p).file_stem()).map(|x| x.to_string_lossy().to_string()).unwrap_or_else(|| "SimCraft".into());
                    format!("{name} — {} report", s.model.analysis.kind.label())
                });
                let mut shapes = vec![];
                if let Some((t, st)) = s.study.as_ref().and_then(|st| Some((st.terms.as_ref()?, st))) {
                    // enough to choose from; the others stay in the table
                    for o in st.outcomes.iter().filter(|o| o.best).take(8) {
                        let png = crate::explore::shape(&s.model, s.element_size(), std::path::Path::new(&t.folder), o).and_then(|(m, mesh, _)| {
                            // only what is kept
                            let rho = crate::explore::read_density(std::path::Path::new(&t.folder), o)?;
                            let mut part = crate::limits::finished_mesh(&mesh, &rho.iter().map(|r| *r >= 0.5).collect::<Vec<_>>());
                            part.add_cut_faces();
                            let d = Display { show_results: false, section: None, dark: false, ..s.display.clone() };
                            let scene = render::build_scene(&part, &m, None, &d, &HashSet::new(), 1.0);
                            let mut cam = Camera::default();
                            cam.fit(scene.lo, scene.hi, 640.0, 440.0);
                            render::render_png(&scene, &cam, 640, 440, false, "", false)
                        });
                        shapes.push((o.name.clone(), png.map_err(|e| format!("{e:#}"))));
                    }
                }
                let html = crate::report::build_html(&crate::report::ReportInput {
                    title,
                    model: &s.model,
                    mesh: mesh.as_deref(),
                    motor: s.motor.as_deref(),
                    results: s.results.as_deref(),
                    display: &s.display,
                    study: s.study.as_ref(),
                    shapes,
                    plan: s.plan.as_ref(),
                    checks,
                    project: s.project_path.clone(),
                    stale: if motor { s.motor_stale() } else { s.results_stale },
                })?;
                let path = match opt_str(a, "path") {
                    Some(p) => resolve_io_path(p, ws_ref, true, &["html", "htm"])?.to_string_lossy().to_string(),
                    None => {
                        let dir = if let Some(ws_dir) = ws_ref {
                            std::fs::canonicalize(ws_dir).unwrap_or_else(|_| ws_dir.to_path_buf())
                        } else {
                            match &s.project_path {
                                Some(p) => std::path::Path::new(p).parent().map(|d| d.to_path_buf()).unwrap_or_else(std::env::temp_dir),
                                None => crate::home().unwrap_or_else(|| ".".into()).join("SimCraft"),
                            }
                        };
                        std::fs::create_dir_all(&dir)?;
                        let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                        dir.join(format!("report-{stamp}.html")).to_string_lossy().to_string()
                    }
                };
                std::fs::write(&path, &html)?;
                s.log(format!("Report written to {path}"));
                Ok(Output::text(format!("Report written to {path} ({} KB). Open it in a browser; print to PDF from there.", html.len() / 1024)))
            }
            "fatigue_life" => {
                let mesh = s.ensure_mesh()?;
                let res = s.results.clone().ok_or_else(|| anyhow!("no results yet; solve first"))?;
                if s.results_stale {
                    bail!("results are out of date; solve again before the fatigue evaluation");
                }
                let d = crate::fatigue::FatigueOptions::default();
                let o = crate::fatigue::FatigueOptions {
                    loading: opt_str(a, "loading").unwrap_or(&d.loading).to_string(),
                    ratio: opt_num(a, "ratio").unwrap_or(d.ratio),
                    correction: opt_str(a, "correction").unwrap_or(&d.correction).to_string(),
                    scale: opt_num(a, "scale").unwrap_or(d.scale),
                    design_life: opt_num(a, "design_life").unwrap_or(d.design_life),
                    exposure_s: opt_num(a, "exposure_time_s").unwrap_or(d.exposure_s),
                };
                let o = crate::fatigue::FatigueOptions { loading: if a.get("ratio").is_some() && a.get("loading").is_none() { "ratio".into() } else { o.loading.clone() }, ..o };
                let out = crate::fatigue::apply(&res, &mesh, &o)?;
                let qs: Vec<Value> = out.quantities.iter().filter(|q| q.name.starts_with("Fatigue")).map(|q| json!({"name": q.name, "value": crate::results::float(q.value), "unit": q.unit})).collect();
                let warns: Vec<String> = out.warnings.iter().filter(|w| w.starts_with("Fatigue")).cloned().collect();
                s.results = Some(Arc::new(out));
                s.display.field = Field::FatigueSafety;
                s.display.show_results = true;
                s.revision += 1;
                s.log("Fatigue evaluated".to_string());
                Ok(Output::json(json!({"quantities": qs, "warnings": warns, "fields": ["fatigue_life", "fatigue_damage", "fatigue_safety"]})))
            }
            "fit_surrogate" | "predict_surrogate" => {
                let st = s.study.clone().ok_or_else(|| anyhow!("no study yet: run run_parameter_study, optimize_design or surrogate_optimize first"))?;
                let key = (st.runs.len(), st.parameters.clone(), st.responses.clone());
                let fresh = s.surrogate.as_ref().is_some_and(|(k, _)| *k == key);
                if !fresh {
                    let set = crate::study::fit_surrogates(&st)?;
                    s.surrogate = Some((key, Arc::new(set)));
                }
                let set = s.surrogate.as_ref().unwrap().1.clone();
                if tool == "fit_surrogate" {
                    let rows: Vec<Value> = set.responses.iter().zip(&set.gps).map(|(r, g)| match g {
                        Some(g) => json!({
                            "response": r,
                            "designs": g.x.len(),
                            "loo_rmse": crate::results::float(g.loo_rmse),
                            "q2": crate::results::float(g.q2),
                            "quality": if g.q2 > 0.9 { "good" } else if g.q2 > 0.6 { "fair — add designs" } else { "poor — add designs or narrow the ranges" },
                            "relevance": set.parameters.iter().zip(g.relevance()).map(|(p, w)| json!({"parameter": p.target, "weight": crate::results::float(w)})).collect::<Vec<_>>(),
                        }),
                        None => json!({"response": r, "note": "fewer than 3 solved designs"}),
                    }).collect();
                    return Ok(Output::json(json!({"surrogates": rows, "from_designs": set.n_runs, "note": "Gaussian-process response surfaces of the current study. Q² is the leave-one-out prediction quality (1 = perfect); relevance shows which parameters drive each response."})));
                }
                // prediction at the given values (missing parameters: middle of their range)
                let vals = a.get("values").ok_or_else(|| anyhow!("missing 'values' {{parameter target: value}}"))?;
                let mut x = Vec::new();
                let mut outside = Vec::new();
                for p in &set.parameters {
                    let v = match vals {
                        Value::Object(m) => m.get(&p.target).and_then(|v| v.as_f64()),
                        Value::Array(arr) => arr.get(x.len()).and_then(|v| v.as_f64()),
                        _ => None,
                    }
                    .unwrap_or((p.min + p.max) / 2.0);
                    if v < p.min - 1e-9 || v > p.max + 1e-9 {
                        outside.push(p.target.clone());
                    }
                    x.push(v);
                }
                let pred = set.predict(&x);
                let rows: Vec<Value> = set.responses.iter().zip(pred).zip(&set.gps).map(|((r, p), g)| match p {
                    Some((m, sd)) => json!({"response": r, "estimate": crate::results::float(m), "plus_minus_2sigma": crate::results::float(2.0 * sd), "loo_rmse": crate::results::float(g.as_ref().unwrap().loo_rmse)}),
                    None => json!({"response": r, "estimate": null}),
                }).collect();
                let mut out = json!({
                    "label": "surrogate estimate, not verified — use apply_design with these values and solve to confirm",
                    "values": set.parameters.iter().zip(&x).map(|(p, v)| (p.target.clone(), json!(crate::results::float(*v)))).collect::<serde_json::Map<String, Value>>(),
                    "predictions": rows,
                });
                if !outside.is_empty() {
                    out["warning"] = json!(format!("{} outside the studied range: extrapolation is unreliable", outside.join(", ")));
                }
                Ok(Output::json(out))
            }
            "get_study" => match &s.study {
                Some(st) => Ok(Output::json(study_json(st))),
                None => Ok(Output::text("No study yet. Use run_parameter_study, optimize_design or topology_optimize.")),
            },
            "open_outcome" => {
                let name = opt_str(a, "name").ok_or_else(|| anyhow!("missing 'name' (of an outcome)"))?;
                let (folder, rows) = match opt_str(a, "folder") {
                    Some(f) => {
                        let f = resolve_io_path(f, ws_ref, false, &[])?;
                        let rows = crate::explore::read_folder(&f)?.1;
                        (f, rows)
                    }
                    None => match s.study.as_ref().and_then(|st| Some((st.terms.as_ref()?, st))) {
                        Some((t, st)) => (std::path::PathBuf::from(&t.folder), st.outcomes.clone()),
                        None => bail!("no outcomes yet: run explore_outcomes, or give the folder of an earlier run"),
                    },
                };
                let o = rows.iter().find(|o| o.name.eq_ignore_ascii_case(name)).ok_or_else(|| anyhow!("no outcome '{name}' (there are: {})", rows.iter().map(|o| o.name.as_str()).collect::<Vec<_>>().join(", ")))?;
                if o.density.is_none() {
                    bail!("outcome '{}' has no shape: {}", o.name, o.reasons.join("; "));
                }
                let (m, mesh, r) = crate::explore::shape(&s.model, s.element_size(), &folder, o)?;
                if m.bodies.iter().zip(&s.model.bodies).any(|(a, b)| a.material != b.material) {
                    s.model = m;
                    s.touch_geometry();
                }
                s.mesh_mode = (s.model.mesh_with_enclosure(), false);
                s.mesh = Some(Arc::new(mesh));
                s.mesh_rev = s.geom_rev;
                s.results = Some(Arc::new(r));
                s.results_stale = false;
                s.display.field = Field::Density;
                s.display.show_results = true;
                s.display.deformation_scale = Some(0.0);
                s.revision += 1;
                s.log(format!("Opened outcome '{}' ({})", o.name, o.material));
                Ok(Output::json(json!({"opened": o.name, "material": o.material, "outcome": o})))
            }
            "apply_design" => {
                let st = s.study.clone().ok_or_else(|| anyhow!("no study yet"))?;
                if st.kind == "outcomes" {
                    bail!("use open_outcome with the name of an outcome");
                }
                if st.kind == "topology" {
                    bail!("for topology results use the exported STL (import_stl {:?})", st.stl_path);
                }
                if st.kind == "convergence" {
                    let h = a
                        .get("values")
                        .and_then(|v| v.get("element_size_mm").or_else(|| v.get("element_size")))
                        .and_then(|v| v.as_f64())
                        .or(st.recommended_size_mm)
                        .ok_or_else(|| anyhow!("convergence study has no recommended element size"))?;
                    if !h.is_finite() || h <= 0.0 {
                        bail!("element_size_mm must be positive");
                    }
                    s.model.element_size = Some(h);
                    s.touch_geometry();
                    s.log(format!("Applied recommended mesh size {h} mm"));
                    return Ok(Output::text(format!("Set element_size_mm = {h}. Solve to compute on the refined mesh.")));
                }
                if let Some(Value::Object(vals)) = a.get("values") {
                    let mut v = Vec::new();
                    for p in &st.parameters {
                        v.push(match vals.get(&p.target).and_then(|x| x.as_f64()) {
                            Some(x) => x,
                            None => crate::study::get_value(&s.model, &p.target)?,
                        });
                    }
                    let m = crate::study::apply(&s.model, &st.parameters, &v)?;
                    s.model = m;
                    s.touch_geometry();
                    let desc: Vec<String> = st.parameters.iter().zip(&v).map(|(p, x)| format!("{} = {}", p.target, crate::results::float(*x))).collect();
                    s.log(format!("Applied design: {}", desc.join(", ")));
                    return Ok(Output::text(format!("Applied {}. Solve to verify the surrogate estimate.", desc.join(", "))));
                }
                let idx = match opt_num(a, "run") {
                    Some(r) => (r as usize).checked_sub(1).ok_or_else(|| anyhow!("run numbers start at 1"))?,
                    None => st.best.ok_or_else(|| anyhow!("this study has no best design; give 'run'"))?,
                };
                let run = st.runs.get(idx).ok_or_else(|| anyhow!("run must be 1..={}", st.runs.len()))?;
                let m = crate::study::apply(&s.model, &st.parameters, &run.values)?;
                s.model = m;
                s.touch_geometry();
                let desc: Vec<String> = st.parameters.iter().zip(&run.values).map(|(p, v)| format!("{} = {}", p.target, crate::results::float(*v))).collect();
                s.log(format!("Applied design #{}: {}", idx + 1, desc.join(", ")));
                Ok(Output::text(format!("Applied design #{} to the model: {}. Solve to see its full results.", idx + 1, desc.join(", "))))
            }
            "get_plan" => match &s.plan {
                Some(p) => Ok(Output { text: format!("{}\n\n---\n{}", crate::assistant::to_markdown(p), serde_json::to_string(p)?), image_png: None }),
                None => Ok(Output::text("No plan yet. Use plan_simulation with a goal, or the Planner in the app.")),
            },
            "set_plan_step" => {
                let i = num(a, "index")? as usize;
                let done = a.get("done").and_then(|v| v.as_bool()).unwrap_or(true);
                let p = s.plan.as_mut().ok_or_else(|| anyhow!("no plan yet"))?;
                let n = p.steps.len();
                let st = p.steps.get_mut(i.wrapping_sub(1)).ok_or_else(|| anyhow!("step index must be 1..={n}"))?;
                st.done = done;
                s.revision += 1;
                Ok(Output::text(format!("Step {i} marked {}.", if done { "done" } else { "not done" })))
            }
            _ => bail!("unknown tool '{tool}'"),
        }
    }

    /// Long-running optimization jobs: run on a copy of the model without holding the lock.
    fn study_job(&self, tool: &str, a: &Value) -> Result<Output> {
        self.run_job(tool, || self.study_inner(tool, a))
    }

    fn study_inner(&self, tool: &str, a: &Value) -> Result<Output> {
        *self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Progress { running: true, fraction: 0.0, message: "starting study".into() };
        self.changed();
        let cb = |f: f64, msg: &str| {
            let mut p = self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            p.fraction = f;
            p.message = msg.to_string();
            drop(p);
            self.changed();
        };
        let prog = fem::Progress::new(&self.cancel, &cb);
        if tool == "topology_optimize" && self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).is_motor() {
            bail!("topology_optimize works on 3D models; the analysis is a 2D motor section. Choose a structural analysis with set_analysis first");
        }
        let mut plain_rev = 0;
        let (model, mesh, project) = if tool == "topology_optimize" {
            let (m, mesh, rev) = self.prepare_mesh(true, &cb)?;
            plain_rev = rev;
            let proj = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).project_path.clone();
            (m, Some(mesh), proj)
        } else {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            (s.model.clone(), None, s.project_path.clone())
        };
        let parse_params = || -> Result<Vec<crate::study::Parameter>> {
            serde_json::from_value(a.get("parameters").cloned().ok_or_else(|| anyhow!("missing 'parameters' [{{target, min, max}}]"))?).map_err(|e| anyhow!("bad 'parameters': {e}"))
        };
        let t0 = std::time::Instant::now();
        let seed = match a.get("seed") {
            None | Some(Value::Null) => 0,
            Some(v) => v.as_u64().ok_or_else(|| anyhow!("'seed' must be a whole number ≥ 0"))?,
        };
        if a["parameters"].as_array().into_iter().flatten().any(|p| p["target"].as_str().is_some_and(|t| t.trim().starts_with(crate::cad::PREFIX))) {
            self.check_link(&model)?;
        }
        let study = match tool {
            "run_parameter_study" => {
                let responses: Vec<String> = serde_json::from_value(a.get("responses").cloned().unwrap_or(json!([]))).map_err(|e| anyhow!("bad 'responses': {e}"))?;
                let samples = opt_num(a, "samples").map(|v| v as usize);
                crate::study::parameter_study(&model, parse_params()?, responses, samples, seed, prog)?
            }
            "surrogate_optimize" => {
                let objective: crate::study::Objective = serde_json::from_value(a.get("objective").cloned().ok_or_else(|| anyhow!("missing 'objective' {{response, goal}}"))?).map_err(|e| anyhow!("bad 'objective': {e}"))?;
                let constraints: Vec<crate::study::Constraint> = serde_json::from_value(a.get("constraints").cloned().unwrap_or(json!([]))).map_err(|e| anyhow!("bad 'constraints': {e}"))?;
                let budget = opt_num(a, "max_solves").unwrap_or(12.0) as usize;
                let params = parse_params()?;
                // reuse the previous study's verified designs when it covered the same question
                let mut want = vec![objective.response.clone()];
                want.extend(constraints.iter().map(|c| c.response.clone()));
                let prior: Vec<crate::study::Run> = {
                    let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                    match &s.study {
                        Some(st) if st.parameters.iter().map(|p| (&p.target, p.min, p.max)).eq(params.iter().map(|p| (&p.target, p.min, p.max))) && a.get("reuse").and_then(|v| v.as_bool()).unwrap_or(true) => {
                            let idx: Option<Vec<usize>> = want.iter().map(|w| st.responses.iter().position(|r| r == w)).collect();
                            match idx {
                                Some(idx) => st.runs.iter().map(|r| crate::study::Run { values: r.values.clone(), responses: idx.iter().map(|&i| r.responses.get(i).copied().flatten()).collect(), feasible: false, error: r.error.clone(), phase: "prior".into() }).collect(),
                                None => vec![],
                            }
                        }
                        _ => vec![],
                    }
                };
                crate::study::surrogate_optimize(&model, params, objective, constraints, budget, prior, seed, prog)?
            }
            "optimize_design" => {
                let objective: crate::study::Objective = serde_json::from_value(a.get("objective").cloned().ok_or_else(|| anyhow!("missing 'objective' {{response, goal}}"))?).map_err(|e| anyhow!("bad 'objective': {e}"))?;
                let constraints: Vec<crate::study::Constraint> = serde_json::from_value(a.get("constraints").cloned().unwrap_or(json!([]))).map_err(|e| anyhow!("bad 'constraints': {e}"))?;
                let budget = opt_num(a, "max_evaluations").unwrap_or(30.0) as usize;
                crate::study::optimize(&model, parse_params()?, objective, constraints, budget, seed, prog)?
            }
            "mesh_convergence" => {
                let responses: Vec<String> = serde_json::from_value(a.get("responses").cloned().unwrap_or(json!([]))).map_err(|e| anyhow!("bad 'responses': {e}"))?;
                let base_h = opt_num(a, "base_element_size_mm");
                let target = opt_num(a, "target_error_pct").unwrap_or(1.0);
                crate::study::mesh_convergence(&model, responses, base_h, target, prog)?
            }
            _ => {
                let mesh = mesh.unwrap();
                let ws = self.workspace_dir();
                let ws_ref = ws.as_deref();
                let path = match opt_str(a, "export_path") {
                    Some(p) => resolve_io_path(p, ws_ref, true, &["stl"])?.to_string_lossy().to_string(),
                    None => {
                        let dir = if let Some(ws_dir) = ws_ref {
                            std::fs::canonicalize(ws_dir).unwrap_or_else(|_| ws_dir.to_path_buf())
                        } else {
                            match &project {
                                Some(p) => std::path::Path::new(p).parent().map(|d| d.to_path_buf()).unwrap_or_else(std::env::temp_dir),
                                None => {
                                    let d = crate::home().unwrap_or_else(|| ".".into()).join("SimCraft");
                                    std::fs::create_dir_all(&d)?;
                                    d
                                }
                            }
                        };
                        let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                        dir.join(format!("optimized-{stamp}.stl")).to_string_lossy().to_string()
                    }
                };
                let step_path = a.get("step").and_then(|v| v.as_bool()).unwrap_or(false).then(|| std::path::Path::new(&path).with_extension("step").to_string_lossy().to_string());
                let outputs: Vec<_> = [Some(&path), step_path.as_ref()].into_iter().flatten().map(std::path::PathBuf::from).collect();
                crate::topo::spare_sources(&model, &outputs)?;
                let settings = topology_settings(a)?;
                let latticed = settings.lattice.is_some();
                let build_direction = match &settings.rules.making.process {
                    _ if latticed => None,
                    Some(crate::manufacture::Process::Fdm { direction: d, .. }) => {
                        let own = model.bodies.iter().find(|b| b.role.is_solid() && b.op == Op::Add).and_then(|b| b.build_direction);
                        Some(own.unwrap_or(std::array::from_fn(|i| if i != d.axis { 0.0 } else if d.positive { 1.0 } else { -1.0 })))
                    }
                    _ => None,
                };
                let crate::topo::Made { tr, triangles: ntri, step_path, mass_kg: mass, section_path } = crate::topo::make(&model, &mesh, &settings, &path, step_path.as_deref(), prog)?;
                let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                if s.geom_rev != plain_rev {
                    bail!("geometry changed during the optimization; run it again (the shape found for the old geometry is in {path})");
                }
                // the window may have put its own mesh in place meanwhile: the result lives on this one
                s.mesh_mode = (s.model.mesh_with_enclosure(), false);
                s.mesh = Some(mesh.clone());
                s.mesh_rev = plain_rev;
                s.results = Some(Arc::new(tr.results));
                s.results_stale = false;
                s.display.field = Field::Density;
                s.display.show_results = true;
                s.display.deformation_scale = Some(0.0);
                s.revision += 1;
                s.log(if latticed { format!("Lattice: part saved to {path}") } else { format!("Topology optimization: kept {} of {} elements, shape saved to {path}", tr.kept_elements, mesh.elems.len()) });
                drop(s);
                let (label, unit) = tr.history_label.trim_end_matches(']').split_once(" [").unwrap_or(("Compliance", "J"));
                crate::study::Study {
                    kind: "topology".into(),
                    message: format!(
                        "{}{}Mass {mass:.4} kg. Shape exported ({ntri} triangles) to {path}{}{}",
                        if latticed { "Solid skin with a lattice inside. ".to_string() } else { format!("Kept {} of {} elements ({:.0}%). ", tr.kept_elements, mesh.elems.len(), tr.kept_elements as f64 / mesh.elems.len() as f64 * 100.0) },
                        // with limits the history is the mass of the half-dense layout, not of the finished shape
                        if tr.limits.is_empty() { format!("{label} {:.4e} → {:.4e} {unit}. ", tr.history.first().map_or(0.0, |h| h.1), tr.history.last().map_or(0.0, |h| h.1)) } else { format!("{} of {} limits met. ", tr.limits.iter().filter(|l| l.met).count(), tr.limits.len()) },
                        step_path.as_ref().map_or(String::new(), |p| format!(" and as a CAD solid to {p}")),
                        tr.warnings.iter().map(|w| format!("\nWarning: {w}")).collect::<String>()
                    ),
                    stl_path: Some(path),
                    step_path,
                    section_path,
                    build_direction,
                    regions: tr.regions,
                    history_label: tr.history_label.clone(),
                    limits: tr.limits,
                    warnings: tr.warnings,
                    history: tr.history,
                    seconds: t0.elapsed().as_secs_f64(),
                    ..Default::default()
                }
            }
        };
        let mut out = study_json(&study);
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if study.kind == "topology"
            && let Some(r) = &s.results
        {
            out["quantities"] = json!(r.quantities);
        }
        s.log(study.message.clone());
        s.study = Some(study);
        s.revision += 1;
        Ok(Output::json(out))
    }

    /// Every mix of material and process in turn; the model stays as it is.
    fn explore(&self, a: &Value) -> Result<Output> {
        self.say(0.0, "starting");
        let (model, h, project) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if s.is_motor() {
                bail!("explore_outcomes works on 3D models; the analysis is a 2D motor section. Choose a structural or thermal analysis with set_analysis first");
            }
            (s.model.clone(), s.element_size(), s.project_path.clone())
        };
        let ws = self.workspace_dir();
        let folder = match opt_str(a, "folder") {
            Some(d) => resolve_io_path(d, ws.as_deref(), true, &[])?,
            None => match project.as_deref().map(std::path::Path::new) {
                Some(p) if ws.is_none() => p.with_file_name(format!("{}-outcomes", p.file_stem().map_or("model".into(), |n| n.to_string_lossy()))),
                _ => {
                    let base = ws.unwrap_or_else(|| crate::home().unwrap_or_else(|| ".".into()).join("SimCraft"));
                    let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
                    (0..).map(|i| base.join(if i == 0 { format!("outcomes-{stamp}") } else { format!("outcomes-{stamp}-{i}") })).find(|p| !p.exists()).unwrap_or_default()
                }
            },
        };
        let folder = std::path::absolute(folder)?;
        let plan = crate::explore::plan(&model, a, &folder)?;
        let cb = |f: f64, msg: &str| self.say(f, msg);
        let show = |st: crate::study::Study| {
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            s.study = Some(st);
            s.revision += 1;
            drop(s);
            self.changed();
        };
        let st = crate::explore::run(&model, h, &plan, fem::Progress::new(&self.cancel, &cb), &show)?;
        self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).log(st.message.clone());
        Ok(Output::json(study_json(&st)))
    }

    fn plan_simulation(&self, a: &Value) -> Result<Output> {
        let goal = opt_str(a, "goal").ok_or_else(|| anyhow!("missing 'goal' (what you want to simulate)"))?.to_string();
        let model = match opt_str(a, "model") {
            Some(m) => m.to_string(),
            None => {
                let models = crate::assistant::list_models()?;
                crate::assistant::default_model(&models).ok_or_else(|| anyhow!("no local models installed; run `ollama pull qwen2.5:7b`"))?
            }
        };
        *self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Progress { running: true, fraction: 0.0, message: format!("Planning with {model}…") };
        self.changed();
        let live_ctx = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let m = if s.mesh_valid() { s.mesh.as_deref() } else { None };
            crate::assistant::model_context_json(&s.model, m, &s.selection, s.element_size(), s.last_error.as_deref())
        };
        let r = crate::assistant::plan_with_context(&goal, &model, Some(&live_ctx));
        self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner).running = false;
        let p = r?;
        let md = crate::assistant::to_markdown(&p);
        {
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            s.plan = Some(p);
            s.revision += 1;
            s.log(format!("Planner: drafted a to-do list with {model}"));
        }
        Ok(Output::text(md))
    }

    fn screenshot_gui(&self) -> Result<Output> {
        use eframe::egui;
        // the bridge comes up slightly before the window finishes opening: wait for it
        let mut ctx = None;
        for _ in 0..50 {
            ctx = self.gui_ctx.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone();
            if ctx.is_some() || self.notify.lock().unwrap_or_else(std::sync::PoisonError::into_inner).is_none() && !crate::bridge::gui_running() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(200));
        }
        let ctx = ctx.ok_or_else(|| anyhow!("the SimCraft window is not open (use launch_gui first); render_image works headless"))?;
        let (tx, rx) = std::sync::mpsc::channel();
        let mut img = None;
        for _attempt in 0..6 {
            let tx = tx.clone();
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::ScreenshotCallback::new(move |img| {
                let _ = tx.send(img);
            })));
            ctx.send_viewport_cmd(egui::ViewportCommand::RequestPaintWhileHidden);
            ctx.request_repaint();
            if let Ok(i) = rx.recv_timeout(std::time::Duration::from_millis(1500)) {
                img = Some(i);
                break;
            }
        }
        let img = img.ok_or_else(|| anyhow!("timed out waiting for the SimCraft window to repaint (is it minimised?)"))?;
        let [w, h] = img.size;
        let rgba: Vec<u8> = img.pixels.iter().flat_map(|c| c.to_srgba_unmultiplied()).collect();
        let mut out = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut out, w as u32, h as u32);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            enc.write_header()?.write_image_data(&rgba)?;
        }
        Ok(Output { text: format!("SimCraft window screenshot ({w}x{h})"), image_png: Some(out) })
    }

    fn solve(&self) -> Result<Output> {
        self.run_job("solve", || self.solve_inner())
    }

    /// Run a long job: one at a time, cancellable, and a panic inside a solver becomes an error
    /// instead of leaving the app stuck "busy".
    fn run_job(&self, what: &str, f: impl FnOnce() -> Result<Output>) -> Result<Output> {
        if self.busy.swap(true, Ordering::SeqCst) {
            bail!("a solve or study is already running (stop it with the Stop button / cancel)");
        }
        self.cancel.store(false, Ordering::SeqCst);
        let _guard = JobGuard(self);
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
            Ok(Err(e)) if e.is::<fem::Cancelled>() => {
                self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).log(format!("{what} cancelled"));
                bail!("{what} cancelled")
            }
            Ok(r) => r,
            Err(payload) => {
                let msg = payload.downcast_ref::<String>().cloned().or_else(|| payload.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_else(|| "unknown error".into());
                bail!("internal error during {what}: {msg}. The model is unchanged; please report this (with the project file) if it repeats")
            }
        }
    }

    /// Build or fetch the session mesh outside the session lock so meshing stays responsive and cancellable.
    fn prepare_mesh(&self, plain: bool, cb: &(dyn Fn(f64, &str) + Sync)) -> Result<(Model, Arc<Mesh>, u64)> {
        let (model, h, limit, mode, rev) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if s.solve_mesh_valid() || plain && s.mesh_valid() {
                let m = s.mesh.clone().unwrap();
                if !plain || m.fitted.is_empty() {
                    return Ok((s.model.clone(), m, s.geom_rev));
                }
            }
            let limit = if plain { mesh::MAX_CELLS } else { mesh::max_cells_for(&s.model) };
            let mode = (s.model.mesh_with_enclosure(), !plain && s.model.mesh_fitted());
            (s.model.clone(), s.element_size(), limit, mode, s.geom_rev)
        };
        fem::check_cancel(&self.cancel)?;
        cb(0.0, "meshing");
        let built = if plain {
            mesh::build_mesh_ex_cancellable(&model.bodies, h, &model.materials(), mode.0, limit, false, &self.cancel)?
        } else {
            mesh::build_for_cancellable(&model, h, limit, &self.cancel)?
        };
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let m = s.install_mesh(built, rev, mode).ok_or_else(|| anyhow!("geometry changed during meshing; solve again"))?;
        Ok((s.model.clone(), m, rev))
    }

    fn say(&self, fraction: f64, message: &str) {
        let stage = self.stage.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone();
        let (fraction, message) = stage.map_or((fraction, message.to_string()), |(from, to, name)| (from + (to - from) * fraction.clamp(0.0, 1.0), format!("{name}: {message}")));
        *self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Progress { running: true, fraction, message };
        self.changed();
    }

    /// Stress and fatigue under loads that change with time.
    fn motion_fatigue(&self, a: &Value) -> Result<Output> {
        let mut motion: crate::motion::Motion = match (a.get("motion").filter(|v| !v.is_null()), opt_str(a, "path")) {
            (Some(m), None) => serde_json::from_value(m.clone()).map_err(|e| anyhow!("motion: {e}"))?,
            (None, Some(p)) => {
                let ws = self.workspace_dir();
                let file = resolve_io_path(p, ws.as_deref(), false, &["json", "csv"])?;
                crate::motion::Motion::read(&std::fs::read_to_string(&file).map_err(|e| anyhow!("cannot read {}: {e}", file.display()))?)?
            }
            _ => bail!("give the loads as 'path' of a .json or .csv file, or as 'motion'"),
        };
        if let Some(p) = a.get("places").filter(|v| !v.is_null()) {
            let p = p.as_object().ok_or_else(|| anyhow!("places must be an object: a name in the motion, and its faces"))?;
            for name in p.keys() {
                let faces = face_list(&a["places"], name, "places")?;
                let mut used = false;
                for l in motion.loads.iter_mut().filter(|l| l.faces.iter().any(|f| f == name)) {
                    used = true;
                    l.faces = l.faces.iter().flat_map(|f| if f == name { faces.clone() } else { vec![f.clone()] }).collect();
                }
                if !used {
                    bail!("the motion has no load at '{name}' (it has: {})", motion.loads.iter().map(|l| l.faces.join("+")).collect::<Vec<_>>().join(", "));
                }
            }
        }
        let o = crate::motion::Options {
            repeats: opt_num(a, "repeats").unwrap_or(1e6),
            correction: opt_str(a, "correction").unwrap_or("goodman").into(),
            away_from: face_list(a, "away_from", "motion_fatigue")?,
            away_mm: opt_num(a, "away_mm"),
            check_speed: a.get("check_speed").and_then(|v| v.as_bool()).unwrap_or(true),
        };
        let cb = |f: f64, m: &str| self.say(f, m);
        let (model, mesh, rev) = self.prepare_mesh(false, &cb)?;
        let res = crate::motion::run(&model, &mesh, &motion, &o, fem::Progress::new(&self.cancel, &cb))?;
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.geom_rev != rev {
            bail!("geometry changed during the solve; try again");
        }
        let summary = res.summary(&mesh);
        s.display.field = Field::FatigueSafety;
        s.display.show_results = true;
        s.results = Some(Arc::new(res));
        s.results_stale = false;
        s.revision += 1;
        s.log("Motion evaluated: showing how much all loads could grow".to_string());
        Ok(Output::json(summary))
    }

    fn board_bending(&self, a: &Value) -> Result<Output> {
        use crate::kicad::bend;
        let start = std::time::Instant::now();
        let get = |k: &str, d: f64| Ok::<_, anyhow::Error>(number(a, k, "board_bending")?.unwrap_or(d));
        let (from, to, side) = (get("from_c", 150.0)?, get("to_c", 20.0)?, get("top_minus_bottom_c", 0.0)?);
        let solution = match opt_str(a, "temperatures").unwrap_or("even") {
            "even" => false,
            "solution" => true,
            t => bail!("temperatures must be 'even' or 'solution', got '{t}'"),
        };
        let cb = |f: f64, m: &str| self.say(f, m);
        let before = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            s.results.clone().filter(|r| !s.results_stale && r.temp.is_some()).zip(s.mesh.clone())
        };
        if solution && before.is_none() {
            bail!("there is no thermal solution of this model: solve a steady thermal analysis first, or give from_c and to_c");
        }
        let (model, mesh, rev) = self.prepare_mesh(false, &cb)?;
        let (body, data, offset, others) = {
            let name = opt_str(a, "body");
            let found = model.bodies.iter().find_map(|b| match &b.shape {
                Shape::Pcb { data: Some(d), offset, .. } if name.is_none_or(|n| n.eq_ignore_ascii_case(&b.name)) => Some((b, d.clone(), *offset)),
                _ => None,
            });
            let Some((b, d, o)) = found else { bail!("no circuit board in the model: bring one in with import_kicad") };
            (b.clone(), d, o, model.bodies.iter().filter(|x| x.role.is_solid() && x.name != b.name).count())
        };
        let (laminate, copper) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            (s.resolve_material(&body.material)?, s.resolve_material("Copper C101")?)
        };
        let cu = bend::Copper { youngs_gpa: copper.youngs_modulus_gpa, poisson: copper.poisson_ratio, expansion: copper.thermal_expansion };
        let temps = |x: f64, y: f64| -> [f64; 2] {
            match &before {
                Some((r, m)) if solution => {
                    // two heights inside the board, carried on to its faces
                    let t = data.thickness;
                    let at = [0.25, 0.75].map(|k| [x + offset[0], y + offset[1], offset[2] + k * t]);
                    let field = r.temp.as_deref().unwrap_or(&[]);
                    let v = m.sample_path(field, &at);
                    let near = |i: usize| v[i].unwrap_or_else(|| field[m.nearest_node(at[i])]);
                    let (p, q) = (near(0), near(1));
                    [p - 0.5 * (q - p) - from, q + 0.5 * (q - p) - from]
                }
                _ => [to - from - side / 2.0, to - from + side / 2.0],
            }
        };
        let b = bend::bend(&data, &laminate, &cu, number(a, "cell_mm", "board_bending")?, &temps, fem::Progress::new(&self.cancel, &cb))?;
        let mut res = crate::results::Results::new(model.analysis.kind);
        res.disp = Some(bend::on_mesh(&b, &data, offset, &mesh.nodes));
        for (name, value, unit) in [("Out of flat", b.flat_mm, "mm"), ("Bow along x", b.bow[0], "%"), ("Bow along y", b.bow[1], "%"), ("Twist", b.twist, "%"), ("Bow and twist", b.bow[0].max(b.bow[1]).max(b.twist), "%")] {
            res.quantities.push(crate::results::Quantity { name: name.into(), value, unit: unit.into() });
        }
        res.info.solver = "layered plate, direct (CPU)".into();
        res.info.dofs = b.unknowns;
        let metal: f64 = data.layers.iter().zip(&data.copper_fraction).map(|(l, f)| l.1 * f).sum();
        res.info.mass_kg = b.area * 1e-9 * (metal * copper.density + (data.thickness - metal) * laminate.density);
        (res.info.elements, res.info.element_size_mm, res.info.seconds) = (b.cells, b.cell_mm(), start.elapsed().as_secs_f64());
        res.note = if solution { format!("with the solved temperatures, flat at {from} °C") } else { format!("at {to} °C, flat at {from} °C") };
        res.warnings.push(format!("The board is taken to be flat and free of stress at {from} °C (from_c), about where the laminate softens. Its expansion decides most: {} has {:.1e} 1/K, so enter your laminate's own value.", laminate.name, laminate.thermal_expansion));
        if others > 0 {
            res.warnings.push("The parts ride along: their stiffness and shrinkage are left out.".into());
        }
        if b.left_out > 0 {
            res.warnings.push(format!("{} cells hang on by less than a cell's edge and are left out: use a smaller cell_mm.", b.left_out));
        }
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.geom_rev != rev {
            bail!("geometry changed during the solve; try again");
        }
        let summary = res.summary(&mesh);
        s.display.field = Field::DeformationZ;
        s.display.show_results = true;
        s.results = Some(Arc::new(res));
        s.results_stale = false;
        s.revision += 1;
        s.log("Board bending computed".to_string());
        Ok(Output::json(summary))
    }

    /// All checks of a board, one after the other. One that cannot run does not stop the others.
    fn board_check(&self, a: &Value) -> Result<Output> {
        use crate::kicad::checkup::{Check, Run};
        let path = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).board_file(a, self.workspace_dir().as_deref())?;
        for (k, v) in a.as_object().into_iter().flatten().filter(|(k, _)| *k != "path") {
            if !Check::ALL.iter().any(|c| c.key() == k) {
                bail!("pcb_check: unknown field `{k}`, expected path, {}", Check::ALL.map(Check::key).join(", "));
            }
            if !v.is_object() && !v.is_null() {
                bail!("pcb_check: '{k}' must be an object with what pcb_{k} takes");
            }
        }
        let mut failed = Vec::new();
        // about the time that each takes
        let share = [0.0, 0.4, 0.45, 0.7, 0.85, 1.0];
        for (i, c) in Check::ALL.into_iter().enumerate() {
            *self.stage.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some((share[i], share[i + 1], c.name().into()));
            self.say(0.0, "starting");
            let mut args = a[c.key()].as_object().cloned().unwrap_or_default();
            args.insert("path".into(), json!(path));
            let args = Value::Object(args);
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| match c {
                Check::Power => self.board_power(&args),
                Check::Supply => self.board_supply(&args),
                Check::Signals => self.board_signals(&args),
                Check::Emissions => self.board_emissions(&args),
                Check::Eyes => self.board_eyes(&args),
            }))
            .unwrap_or_else(|_| Err(anyhow!("internal error in {}", c.tool())));
            match r {
                Err(e) if e.is::<fem::Cancelled>() => return Err(e),
                Err(e) => failed.push((c, format!("{e:#}"))),
                Ok(_) => {}
            }
        }
        if failed.len() == Check::ALL.len() {
            // the same for all: a file that cannot be read
            let (first, why) = &failed[0];
            if failed.iter().all(|f| f.1 == *why) {
                bail!("{why}");
            }
            bail!("no check could run on this board; {}: {why}", first.name());
        }
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        // an older answer of a check that fails now would pass for a new one
        for (c, _) in &failed {
            match c {
                Check::Power => s.power = None,
                Check::Supply => s.supply = None,
                Check::Signals => s.signals = None,
                Check::Emissions => s.emissions = None,
                Check::Eyes => s.eyes = None,
            }
        }
        let out = Output::json(s.found().of(&path).answer(&failed));
        s.checkup = Some(Arc::new(Run { path, failed }));
        s.revision += 1;
        s.log("All checks of the board done".to_string());
        Ok(out)
    }

    fn board_power(&self, a: &Value) -> Result<Output> {
        use crate::kicad::power;
        let mut args = a.clone();
        if let Some(o) = args.as_object_mut() {
            o.remove("path");
            o.retain(|_, v| !v.is_null());
        }
        if args.get("rails").is_none() {
            // the currents of the last check, with whatever is given anew
            let old = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).model.power.clone();
            let mut old = match old {
                Some(Value::Object(old)) => old,
                _ => {
                    self.say(0.0, "reading the parts");
                    let path = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).board_file(a, self.workspace_dir().as_deref())?;
                    let (rails, notes) = power::automatic(&path)?;
                    serde_json::Map::from_iter([("rails".to_string(), rails), ("notes".to_string(), json!(notes))])
                }
            };
            old.extend(args.as_object().cloned().unwrap_or_default());
            args = Value::Object(old);
        }
        let ask: power::Ask = serde_json::from_value(args.clone()).map_err(|e| anyhow!("pcb_power: {e}"))?;
        let ws = self.workspace_dir();
        let (path, laminate) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let path = s.board_file(a, ws.as_deref())?;
            let own = s.model.bodies.iter().find(|b| matches!(&b.shape, Shape::Pcb { path: p, .. } if *p == path)).map(|b| b.material.clone());
            (path, s.resolve_material(own.as_deref().unwrap_or("FR-4 (PCB laminate)"))?)
        };
        let cb = |f: f64, m: &str| self.say(f, m);
        let r = power::check(&path, &ask, laminate.thermal_conductivity, fem::Progress::new(&self.cancel, &cb))?;
        let out = Output::json(r.answer.clone());
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.pcb_path().as_deref() == Some(path.as_str()) && s.model.power.as_ref() != Some(&args) {
            s.model.power = Some(args);
            s.revision += 1;
            s.bump_model_rev();
        }
        s.power = Some(Arc::new(r));
        s.log("Power check of the board done".to_string());
        Ok(out)
    }

    fn board_signals(&self, a: &Value) -> Result<Output> {
        use crate::kicad::signals;
        let mut args = a.as_object().cloned().unwrap_or_default();
        args.remove("path");
        let ws = self.workspace_dir();
        let (path, ours, old) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let path = s.board_file(a, ws.as_deref())?;
            let ours = s.pcb_path().as_deref() == Some(path.as_str());
            (path, ours, s.model.signals.clone())
        };
        // what was given for this board before still holds; null takes it back
        if let (true, Some(Value::Object(mut old))) = (ours, old) {
            old.extend(args);
            args = old;
        }
        args.retain(|_, v| !v.is_null());
        let args = Value::Object(args);
        let ask: signals::Ask = serde_json::from_value(args.clone()).map_err(|e| anyhow!("pcb_signals: {e}"))?;
        let cb = |f: f64, m: &str| self.say(f, m);
        let r = signals::check(&path, &ask, fem::Progress::new(&self.cancel, &cb))?;
        let out = Output::json(r.answer.clone());
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.pcb_path().as_deref() == Some(path.as_str()) && s.model.signals.as_ref().unwrap_or(&json!({})) != &args {
            s.model.signals = Some(args);
            s.revision += 1;
            s.bump_model_rev();
        }
        s.signals = Some(Arc::new(r));
        s.log("Signal check of the board done".to_string());
        Ok(out)
    }

    fn board_supply(&self, a: &Value) -> Result<Output> {
        use crate::kicad::supply;
        let mut args = a.as_object().cloned().unwrap_or_default();
        args.remove("path");
        let ws = self.workspace_dir();
        let (path, ours, old, power) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let path = s.board_file(a, ws.as_deref())?;
            let ours = s.pcb_path().as_deref() == Some(path.as_str());
            (path, ours, s.model.supply.clone(), s.model.power.clone())
        };
        // what was given for this board before still holds; null takes it back
        if let (true, Some(Value::Object(mut old))) = (ours, old) {
            old.extend(args);
            args = old;
        }
        args.retain(|_, v| !v.is_null());
        let args = Value::Object(args);
        let mut full = args.clone();
        // a current that was typed for the power check is as good here
        for r in power.iter().filter(|_| ours).flat_map(|p| p["rails"].as_array()).flatten() {
            for l in r["loads"].as_array().into_iter().flatten().filter(|l| l["estimate"].is_null()) {
                if let (Some(net), Some(part), Some(amps)) = (r["net"].as_str(), l["part"].as_str().filter(|p| supply::draws(p)), l["amps"].as_f64())
                    && full["amps"][net][part].is_null()
                {
                    full["amps"][net][part] = json!(amps);
                }
            }
        }
        let ask: supply::Ask = serde_json::from_value(full).map_err(|e| anyhow!("pcb_supply: {e}"))?;
        let cb = |f: f64, m: &str| self.say(f, m);
        let r = supply::check(&path, &ask, fem::Progress::new(&self.cancel, &cb))?;
        let out = Output::json(r.answer.clone());
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.pcb_path().as_deref() == Some(path.as_str()) && s.model.supply.as_ref().unwrap_or(&json!({})) != &args {
            s.model.supply = Some(args);
            s.revision += 1;
            s.bump_model_rev();
        }
        s.supply = Some(Arc::new(r));
        s.log("Supply noise check of the board done".to_string());
        Ok(out)
    }

    fn board_emissions(&self, a: &Value) -> Result<Output> {
        use crate::kicad::emissions;
        let mut args = a.as_object().cloned().unwrap_or_default();
        args.remove("path");
        let ws = self.workspace_dir();
        let (path, ours, old, signals) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let path = s.board_file(a, ws.as_deref())?;
            let ours = s.pcb_path().as_deref() == Some(path.as_str());
            (path, ours, s.model.emissions.clone(), s.model.signals.clone())
        };
        // what was given for this board before still holds; null takes it back
        if let (true, Some(Value::Object(mut old))) = (ours, old) {
            old.extend(args);
            args = old;
        }
        args.retain(|_, v| !v.is_null());
        let args = Value::Object(args);
        let mut full = args.clone();
        // edges, swings and the insulation that were typed for the signal check are as good here
        for q in signals.iter().filter(|_| ours) {
            for k in ["rise_ns", "outer_gap_mm"] {
                if full[k].is_null() && !q[k].is_null() {
                    full[k] = q[k].clone();
                }
            }
            for (net, v) in q["nets"].as_object().into_iter().flatten() {
                for k in ["rise_ns", "volts"] {
                    if !v[k].is_null() && full["nets"][net][k].is_null() {
                        full["nets"][net][k] = v[k].clone();
                    }
                }
            }
        }
        let ask: emissions::Ask = serde_json::from_value(full).map_err(|e| anyhow!("pcb_emissions: {e}"))?;
        let cb = |f: f64, m: &str| self.say(f, m);
        let r = emissions::check(&path, &ask, fem::Progress::new(&self.cancel, &cb))?;
        let out = Output::json(r.answer.clone());
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.pcb_path().as_deref() == Some(path.as_str()) && s.model.emissions.as_ref().unwrap_or(&json!({})) != &args {
            s.model.emissions = Some(args);
            s.revision += 1;
            s.bump_model_rev();
        }
        s.emissions = Some(Arc::new(r));
        s.log("Emissions check of the board done".to_string());
        Ok(out)
    }

    fn board_eyes(&self, a: &Value) -> Result<Output> {
        use crate::kicad::eyes;
        let mut args = a.as_object().cloned().unwrap_or_default();
        args.remove("path");
        let ws = self.workspace_dir();
        let (path, ours, old, signals) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let path = s.board_file(a, ws.as_deref())?;
            let ours = s.pcb_path().as_deref() == Some(path.as_str());
            (path, ours, s.model.eyes.clone(), s.model.signals.clone())
        };
        // what was given for this board before still holds; null takes it back
        if let (true, Some(Value::Object(mut old))) = (ours, old) {
            old.extend(args);
            args = old;
        }
        args.retain(|_, v| !v.is_null());
        let args = Value::Object(args);
        let mut full = args.clone();
        // edges, swings and the insulation that were typed for the signal check are as good here
        for q in signals.iter().filter(|_| ours) {
            for k in ["rise_ns", "outer_gap_mm"] {
                if full[k].is_null() && !q[k].is_null() {
                    full[k] = q[k].clone();
                }
            }
            for (net, v) in q["nets"].as_object().into_iter().flatten() {
                for k in ["rise_ns", "volts"] {
                    if !v[k].is_null() && full["nets"][net][k].is_null() {
                        full["nets"][net][k] = v[k].clone();
                    }
                }
            }
        }
        let ask: eyes::Ask = serde_json::from_value(full).map_err(|e| anyhow!("pcb_eyes: {e}"))?;
        let cb = |f: f64, m: &str| self.say(f, m);
        let r = eyes::check(&path, &ask, fem::Progress::new(&self.cancel, &cb))?;
        let out = Output::json(r.answer.clone());
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.pcb_path().as_deref() == Some(path.as_str()) && s.model.eyes.as_ref().unwrap_or(&json!({})) != &args {
            s.model.eyes = Some(args);
            s.revision += 1;
            s.bump_model_rev();
        }
        s.eyes = Some(Arc::new(r));
        s.log("Eye diagrams of the board done".to_string());
        Ok(out)
    }

    fn print_warp(&self, a: &Value) -> Result<Output> {
        let d = crate::warp::Options::default();
        let held = match opt_str(a, "bed").unwrap_or("held") {
            "held" => true,
            "free" => false,
            b => bail!("bed must be 'held' or 'free', got '{b}'"),
        };
        let o = crate::warp::Options {
            solid_c: number(a, "solid_c", "print_warp")?,
            bed_c: number(a, "bed_c", "print_warp")?,
            chamber_c: number(a, "chamber_c", "print_warp")?.unwrap_or(d.chamber_c),
            room_c: number(a, "room_c", "print_warp")?.unwrap_or(d.room_c),
            held,
            scale: number(a, "scale", "print_warp")?.unwrap_or(d.scale),
            measured_lift_mm: number(a, "measured_lift_mm", "print_warp")?,
            layer_mm: number(a, "layer_mm", "print_warp")?.unwrap_or(d.layer_mm),
            steps: number(a, "max_layers", "print_warp")?.map_or(d.steps, |n| n.max(1.0) as usize),
        };
        let ws = self.workspace_dir();
        let file = opt_str(a, "export_path").map(|p| resolve_io_path(p, ws.as_deref(), true, &["stl"])).transpose()?;
        let cb = |f: f64, m: &str| self.say(f, m);
        let (model, mesh, rev) = self.prepare_mesh(false, &cb)?;
        let mut res = crate::warp::run(&model, &mesh, &o, fem::Progress::new(&self.cancel, &cb))?;
        if let Some(f) = &file {
            let path = f.to_string_lossy().to_string();
            crate::warp::write_stl(&crate::warp::bent_back(&model, &mesh, res.disp.as_deref().unwrap_or(&[])), &path)?;
            if let Some(w) = res.data.get_mut("warp") {
                w["stl"] = json!(path);
            }
            res.warnings.push("The underside of the bent-back shape is not flat: print it on a raft or on supports.".into());
        }
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.geom_rev != rev {
            bail!("geometry changed during the solve; try again");
        }
        let summary = res.summary(&mesh);
        s.display.field = Field::TotalDeformation;
        s.display.show_results = true;
        s.results = Some(Arc::new(res));
        s.results_stale = false;
        s.revision += 1;
        s.log("Print warping computed: showing the part off the bed".to_string());
        Ok(Output::json(summary))
    }

    /// Measurements of real parts: the kit, the list of tests, the fit and what to test next.
    fn real_tests(&self, tool: &str, a: &Value) -> Result<Output> {
        let ws = self.workspace_dir();
        let ws = ws.as_deref();
        if tool == "make_test_kit" {
            let folder = opt_str(a, "folder").ok_or_else(|| anyhow!("missing 'folder' for the files"))?;
            let made = crate::tested::make_kit(&resolve_io_path(folder, ws, true, &[])?)?;
            return Ok(Output::json(json!({"files": made.iter().map(|p| p.display().to_string()).collect::<Vec<_>>(), "next": "Print the bars as they lie in the files, follow GUIDE.md, and enter each result with record_test."})));
        }
        let path = opt_str(a, "path").ok_or_else(|| anyhow!("missing 'path', the file with the tests (.json)"))?;
        let file = resolve_io_path(path, ws, tool == "record_test", &["json"])?;
        let (open, base) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let name = match opt_str(a, "material") {
                Some(m) => m.to_string(),
                None if tool == "record_test" && a.get("bar").is_none() => s.model.bodies.iter().find(|b| b.role.is_solid() && b.op == Op::Add).map(|b| b.material.clone()).ok_or_else(|| anyhow!("missing 'material'"))?,
                None => crate::tested::only_material(&file).ok_or_else(|| anyhow!("missing 'material', the one that was tested"))?,
            };
            let m = s.resolve_material(&name)?;
            // tests of a corrected material count for the one it came from
            let m = match &m.tested {
                Some(t) => s.resolve_material(&t.base)?,
                None => m,
            };
            let mut open = s.model.clone();
            for b in open.bodies.iter_mut().filter(|b| b.material.eq_ignore_ascii_case(&name)) {
                b.material = m.name.clone();
            }
            (open, m)
        };
        if tool == "record_test" {
            return Ok(Output::json(crate::tested::record(&file, a, &open, base)?));
        }
        let all = if tool == "suggest_test" && !file.exists() { vec![] } else { crate::tested::of_material(crate::tested::read(&file)?, &base.name) };
        let cb = |f: f64, m: &str| self.say(f, m);
        let prog = fem::Progress::new(&self.cancel, &cb);
        let shapes = |m: &mut Model| load_shapes(m, ws);
        if tool == "suggest_test" {
            return Ok(Output::json(crate::tested::suggest(&all, &base, Some(&open).filter(|m| !m.bodies.is_empty()), &shapes, prog)?));
        }
        let name = opt_str(a, "name").map(str::trim).filter(|n| !n.is_empty()).map_or_else(|| format!("{} (tested)", base.name), String::from);
        if material::library().iter().any(|m| m.name.eq_ignore_ascii_case(&name)) || name.eq_ignore_ascii_case(&base.name) {
            bail!("'{name}' is the name of a material that stays as it is: choose another name");
        }
        let (report, new) = crate::tested::fit_material(&all, &base, &name, &shapes, prog)?;
        if let Some(m) = new {
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            s.log(format!("Material '{}' made from {} tests", m.name, all.len()));
            s.install_material(m);
        }
        Ok(Output::json(report))
    }

    fn link_cad(&self, a: &Value) -> Result<Output> {
        let ws = self.workspace_dir();
        let ws = ws.as_deref();
        let read = |k: &str| opt_str(a, k).map(|p| resolve_io_path(p, ws, false, &[])).transpose();
        let source = read("path")?.ok_or_else(|| anyhow!("missing 'path' (the build script or FreeCAD document)"))?;
        let source = std::fs::canonicalize(&source).with_context(|| format!("cannot find {}", source.display()))?;
        let command: Vec<String> = match a.get("command") {
            None | Some(Value::Null) => vec![],
            Some(v) => serde_json::from_value(v.clone()).map_err(|_| anyhow!("'command' must be a list of words, e.g. [\"python3\", \"{{source}}\"]"))?,
        };
        self.check_script(&source.to_string_lossy(), &command)?;
        let step = opt_str(a, "step").map(|p| resolve_io_path(p, ws, true, &["step", "stp"])).transpose()?;
        let req = crate::cad::LinkRequest { source, params: read("params")?, folder: read("folder")?, command, object: opt_str(a, "object").map(String::from), timeout_s: opt_num(a, "timeout_s").unwrap_or(crate::cad::DEFAULT_TIMEOUT_S), step };
        self.say(0.2, "Building the CAD part once…");
        let (model, rev) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            (s.model.clone(), s.geom_rev)
        };
        let (link, new_step) = crate::cad::link(&model, req, &self.cancel)?;
        let parts = match &new_step {
            Some(p) => crate::step::load_step_bodies(&p.to_string_lossy(), 1.0, [0.0; 3], Some(&self.cancel))?,
            None => vec![],
        };
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.geom_rev != rev {
            bail!("the geometry changed meanwhile; link the part again");
        }
        let mut added = vec![];
        let many = parts.len() > 1;
        for part in parts {
            let data = Arc::new(part);
            let name = match opt_str(a, "name") {
                Some(n) if many => format!("{n}_{}", data.part_name),
                Some(n) => n.to_string(),
                None => data.part_name.clone(),
            };
            let shape = Shape::Step { path: link.outputs[0].step.clone(), part_index: data.part_index, part_name: data.part_name.clone(), scale: 1.0, offset: [0.0; 3], thickness: None, data: Some(data) };
            added.push(s.add_body_args(a, Some(&name), "Part", shape)?);
        }
        if !added.is_empty() {
            s.view_request = Some("fit".into());
        }
        let params: serde_json::Map<String, Value> = link.values.iter().map(|(k, v)| (format!("{}{k}", crate::cad::PREFIX), json!(crate::results::float(*v)))).collect();
        s.log(format!("Linked {} ({} parameters)", link.source, params.len()));
        let out = json!({"source": link.source, "copied_for_each_design": link.folder, "step_files": link.outputs.iter().map(|o| &o.step).collect::<Vec<_>>(), "added_bodies": added, "parameters": params,
            "note": "use these names as 'target' in run_parameter_study, optimize_design or surrogate_optimize; apply_design then writes the chosen part to a new folder"});
        s.model.cad = Some(link);
        Ok(Output::json(out))
    }

    /// Adopt a design of a linked part: build it, write it to a folder and put it in the model.
    fn apply_cad_design(&self, a: &Value) -> Result<Output> {
        let (model, st, rev, project) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            (s.model.clone(), s.study.clone().ok_or_else(|| anyhow!("no study yet"))?, s.geom_rev, s.project_path.clone())
        };
        self.check_link(&model)?;
        let (values, what): (Vec<f64>, String) = if let Some(Value::Object(v)) = a.get("values") {
            if let Some(k) = v.keys().find(|k| !st.parameters.iter().any(|p| p.target == **k)) {
                bail!("'{k}' is not a parameter of this study");
            }
            (st.parameters.iter().map(|p| v.get(&p.target).and_then(|x| x.as_f64()).map_or_else(|| crate::study::get_value(&model, &p.target), Ok)).collect::<Result<_>>()?, "the given values".into())
        } else {
            let i = match opt_num(a, "run") {
                Some(r) => (r as usize).checked_sub(1).ok_or_else(|| anyhow!("run numbers start at 1"))?,
                None => st.best.ok_or_else(|| anyhow!("this study has no best design; give 'run'"))?,
            };
            (st.runs.get(i).ok_or_else(|| anyhow!("run must be 1..={}", st.runs.len()))?.values.clone(), format!("design #{}", i + 1))
        };
        let ws = self.workspace_dir();
        let dir = match opt_str(a, "export_dir") {
            Some(d) => resolve_io_path(d, ws.as_deref(), true, &[])?,
            None => {
                let base = ws.or_else(|| project.as_deref().and_then(|p| std::path::Path::new(p).parent()).map(|p| p.to_path_buf())).unwrap_or_else(|| crate::home().unwrap_or_else(|| ".".into()).join("SimCraft"));
                let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
                (0..).map(|i| base.join(if i == 0 { format!("design-{stamp}") } else { format!("design-{stamp}-{i}") })).find(|p| !p.exists()).unwrap_or_default()
            }
        };
        std::fs::create_dir_all(&dir).with_context(|| format!("cannot create {}", dir.display()))?;
        let dir = std::fs::canonicalize(&dir)?;
        self.say(0.3, "Building the chosen part…");
        let mut m = crate::study::set_values(&model, &st.parameters, &values)?;
        let files = crate::study::build_cad(&mut m, Some(&dir), &self.cancel)?;
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.geom_rev != rev {
            bail!("the geometry changed meanwhile; apply the design again (its files are in {})", dir.display());
        }
        s.model = m;
        s.touch_geometry();
        let desc = st.parameters.iter().zip(&values).map(|(p, x)| format!("{} = {}", p.target, crate::results::float(*x))).collect::<Vec<_>>().join(", ");
        s.log(format!("Applied {what}: {desc}. Part written to {}", dir.display()));
        let names: Vec<String> = files.iter().map(|f| f.to_string_lossy().to_string()).collect();
        Ok(Output::json(json!({"applied": what, "values": st.parameters.iter().zip(&values).map(|(p, x)| (p.target.clone(), json!(crate::results::float(*x)))).collect::<serde_json::Map<String, Value>>(), "files": names,
            "note": "Solve to see its full results. The original source was not changed: put these values into it to keep them."})))
    }

    fn import_step_job(&self, a: &Value) -> Result<Output> {
        let raw = opt_str(a, "path").ok_or_else(|| anyhow!("missing 'path'"))?;
        let ws = self.workspace_dir();
        let resolved = resolve_io_path(raw, ws.as_deref(), false, &["step", "stp"])?;
        let path = resolved.to_string_lossy().to_string();
        let sc = opt_num(a, "scale").unwrap_or(1.0);
        let off = v3_or(a, "offset", [0.0; 3])?;
        op(a)?;
        role(a)?;
        let mat_arg = opt_str(a, "material").map(String::from);
        let name_arg = opt_str(a, "name").map(str::trim).filter(|s| !s.is_empty()).map(String::from);
        let sheet_t = opt_num(a, "thickness").unwrap_or(crate::shell::DEFAULT_THICKNESS_MM);
        if !sheet_t.is_finite() || sheet_t <= 0.0 {
            bail!("'thickness' must be a positive number of mm");
        }

        self.run_job("STEP import", || -> Result<Output> {
            {
                let mut p = self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                *p = Progress { running: true, fraction: 0.2, message: "Reading STEP CAD…".into() };
            }
            self.changed();

            let parts = crate::step::load_step_bodies(&path, sc, off, Some(&self.cancel))?;
            {
                let mut p = self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                *p = Progress { running: true, fraction: 0.9, message: "Adding CAD bodies…".into() };
            }

            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if let Some(m) = &mat_arg {
                s.resolve_material(m)?;
            }
            let multi = parts.len() > 1;
            let unit_name = parts[0].unit_name.clone();
            let unit_scale_mm = parts[0].unit_scale_mm;
            let mut summary = Vec::with_capacity(parts.len());
            let mut total_vol = 0.0;
            for part in parts {
                let data = Arc::new(part);
                let want_name = match &name_arg {
                    Some(req) if !multi => req.clone(),
                    Some(prefix) => format!("{prefix}_{}", data.part_name),
                    None => data.part_name.clone(),
                };
                let (lo, hi) = data.bounds();
                let shape = Shape::Step {
                    path: path.clone(),
                    part_index: data.part_index,
                    part_name: data.part_name.clone(),
                    scale: sc,
                    offset: off,
                    thickness: data.sheet.then_some(sheet_t),
                    data: Some(data.clone()),
                };
                let bname = s.add_body_args(a, Some(&want_name), "Part", shape)?;
                total_vol += data.volume_mm3;
                summary.push(json!({
                    "name": bname,
                    "part_name": data.part_name,
                    "faces": data.faces.len(),
                    "face_names": data.patch_names().into_iter().map(|f| format!("{bname}.{f}")).collect::<Vec<_>>(),
                    "triangles": data.mesh.tris.len(),
                    "volume_mm3": crate::results::float(data.volume_mm3),
                    "bounds_mm": {"min": lo.map(crate::results::float), "max": hi.map(crate::results::float)},
                }));
            }
            s.view_request = Some("fit".into());
            s.log(format!("Imported STEP '{path}' ({} bodies, unit {unit_name})", summary.len()));
            Ok(Output::json(json!({
                "path": path,
                "detected_unit": unit_name,
                "unit_scale_mm": unit_scale_mm,
                "user_scale": sc,
                "body_count": summary.len(),
                "total_volume_mm3": crate::results::float(total_vol),
                "bodies": summary,
                "note": "Use list_faces to inspect fitted CAD faces after setting element_size_mm or solving.",
            })))
        })
    }

    /// Adaptive h-refinement: solve, estimate the Zienkiewicz–Zhu error, refine the octree where
    /// it is largest (Dörfler marking), re-mesh and re-solve until the target or the pass limit.
    fn solve_adaptive(&self, model: &Model, mesh: &mut Arc<Mesh>, rev: u64, cb: &(dyn Fn(f64, &str) + Sync)) -> Result<Results> {
        let passes = model.mesh.adaptive_passes as usize;
        let target = model.mesh.adaptive_error_pct;
        let (h, limit, mode) = {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            (s.element_size(), mesh::max_cells_for(&s.model), (s.model.mesh_with_enclosure(), s.model.mesh_fitted()))
        };
        let mut hint = crate::octree::AdaptiveHint::default();
        let mut history: Vec<(usize, usize, f64)> = Vec::new();
        let mut reached = false;
        let mut pass = 0;
        let mut res = loop {
            let span = 1.0 / (passes + 1) as f64;
            let (a, b) = (pass as f64 * span, (pass + 1) as f64 * span);
            let sub = |f: f64, msg: &str| cb(a + (b - a) * f, &format!("adaptive pass {}: {msg}", pass + 1));
            let res = fem::solve(model, mesh, fem::Progress::new(&self.cancel, &sub))?;
            let Some(est) = crate::octree::zz_estimate(mesh, &res) else { break res };
            history.push((mesh.elems.len(), res.info.dofs, est.error_pct));
            if est.error_pct <= target {
                reached = true;
                break res;
            }
            if pass >= passes {
                break res;
            }
            if crate::octree::mark_for_refinement(mesh, &est, 0.5, model.mesh.max_levels, &mut hint) == 0 {
                break res;
            }
            sub(1.0, "refining");
            let built = mesh::build_for_octree_adaptive_cancellable(model, h, limit, Some(&hint), &self.cancel)?;
            if built.elems.len() <= mesh.elems.len() {
                break res;
            }
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            *mesh = s.install_mesh(built, rev, mode).ok_or_else(|| anyhow!("geometry changed during meshing; solve again"))?;
            pass += 1;
        };
        for (i, (ne, dofs, err)) in history.iter().enumerate() {
            res.quantity(&format!("Adaptive pass {}: ZZ error ({ne} elements, {dofs} DOF)", i + 1), *err, "%");
        }
        if let Some(&(_, _, err)) = history.last() {
            res.quantity("Estimated discretisation error (ZZ energy norm)", err, "%");
            if !reached {
                res.warnings.push(format!("adaptive refinement stopped at {err:.2} % estimated error (target {target} %): raise adaptive_passes or max_levels, or use a smaller element size"));
            }
        }
        Ok(res)
    }

    fn solve_inner(&self) -> Result<Output> {
        {
            let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let lbl = s.model.analysis.kind.label();
            s.log(format!("Solving {lbl}…"));
        }
        *self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Progress { running: true, fraction: 0.0, message: "starting".into() };
        self.changed();
        let cb = |f: f64, msg: &str| {
            let mut p = self.progress.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            p.fraction = f;
            p.message = msg.to_string();
            drop(p);
            self.changed();
        };
        {
            let s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if s.is_motor() {
                let (spec, materials) = (s.model.motor.clone().ok_or_else(|| anyhow!("no motor yet; describe it with set_motor"))?, s.model.materials());
                drop(s);
                let r = crate::motor::run::run(&spec, &materials, fem::Progress::new(&self.cancel, &cb))?;
                let summary = r.summary();
                let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                s.log(format!("Solved in {:.2} s — {} elements, {} rotor positions", r.seconds, r.mesh.tris.len(), r.mesh.steps));
                s.motor = Some(Arc::new(r));
                s.revision += 1;
                return Ok(Output::json(summary));
            }
        }
        let (model, mut mesh, rev) = self.prepare_mesh(false, &cb)?;
        // the ZZ estimator is linear (small strain): not for large-deflection results
        let linear = !(model.analysis.kind == AnalysisType::StaticStructural && model.analysis.large_deflection);
        let adaptive = linear && model.mesh.adaptive_passes > 0 && mesh.octree && matches!(model.analysis.kind, AnalysisType::StaticStructural | AnalysisType::SteadyThermal);
        let res = if adaptive {
            self.solve_adaptive(&model, &mut mesh, rev, &cb)?
        } else {
            let mut r = fem::solve(&model, &mesh, fem::Progress::new(&self.cancel, &cb))?;
            if linear
                && matches!(model.analysis.kind, AnalysisType::StaticStructural | AnalysisType::SteadyThermal)
                && let Some(est) = crate::octree::zz_estimate(&mesh, &r)
            {
                r.quantity("Estimated discretisation error (ZZ energy norm)", est.error_pct, "%");
            }
            r
        };
        let mut s = self.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if s.geom_rev != rev {
            bail!("geometry changed during the solve; solve again");
        }
        let summary = res.summary(&mesh);
        use AnalysisType::*;
        s.display.field = match res.analysis {
            SteadyThermal | TransientThermal | ThermalElectric => Field::Temperature,
            Modal | LinearBuckling | TransientStructural => Field::TotalDeformation,
            NonlinearStructural | DropTest => Field::VonMises,
            Electrostatic | FullWaveEm => Field::ElectricField,
            MicrowaveHeating => Field::Temperature,
            CurrentFlow => Field::CurrentDensity,
            Magnetostatic => Field::MagneticFluxDensity,
            EddyCurrent => Field::JouleHeat,
            InductionHeating => Field::Temperature,
            Fluid => Field::Velocity,
            _ => if !res.has(s.display.field) || !s.display.field.is_deformation() && s.display.field != Field::VonMises { Field::VonMises } else { s.display.field },
        };
        if res.analysis.uses_enclosure() && res.analysis != AnalysisType::MicrowaveHeating && mesh.with_enclosure && s.display.section.is_none() {
            s.display.section = Some(render::Section { axis: 1, position: 0.5 });
            s.view_request = Some("front".into());
        }
        if !res.has(s.display.field) {
            s.display.field = res.available_fields()[0];
        }
        s.display.show_results = true;
        s.display.mode = if res.frames.is_empty() { 0 } else { res.frames.len() - 1 };
        let info = res.info.clone();
        s.results = Some(Arc::new(res));
        s.results_stale = false;
        s.revision += 1;
        let how = if info.iterations > 0 { format!("{}, {} iterations", info.solver, info.iterations) } else { info.solver.clone() };
        s.log(format!("Solved in {:.2} s — {} elements, {} DOF ({how})", info.seconds, info.elements, info.dofs));
        Ok(Output::json(summary))
    }
}

fn load_out(id: u32) -> Output {
    Output::text(format!("Added load #{id}."))
}

// ---------- tool catalogue (MCP schemas) ----------

/// Arguments of set_motor, with their defaults in the text.
fn motor_props() -> Value {
    let about = [
        ("flux", "radial: a round motor; axial: a flat motor of discs, with the disc sizes below instead of length, bore_diameter, tooth_width, stator_yoke_diameter and rotor_yoke_diameter"),
        ("rotor", "inner or outer; round motors"), ("slots", "number of slots"), ("poles", "number of magnet poles (even)"), ("length", "length of the iron stack"), ("stacking_factor", "share of the stator stack that is steel"),
        ("bore_diameter", "stator surface at the air gap"), ("air_gap", "clearance between stator and magnets"), ("magnet_thickness", "radial thickness"), ("magnet_arc", "share of a pole covered by its magnet, up to 1"),
        ("magnetization", "parallel or radial; surface magnets"),
        ("magnet_layout", "surface; or buried in the iron of an inner rotor: flat (one piece per pole) or v (two pieces)"), ("magnet_width", "buried: width of one piece"), ("magnet_depth", "buried: iron above the magnet at the pole's middle"),
        ("magnet_v_angle", "v: angle between the two pieces, degrees"), ("magnet_bridge", "buried: iron between a pocket's end and the rotor's surface"), ("magnet_spacing", "buried: iron between the pockets of neighbouring poles"), ("magnet_rib", "v: iron between the two pieces, 0 = none"),
        ("disc_layout", "axial: single, double_rotor (stator between two rotors) or double_stator (rotor between two stators)"), ("outer_diameter", "axial: of iron and magnets"), ("inner_diameter", "axial"),
        ("stator_thickness", "axial: one whole stator along the shaft, yoke and teeth"), ("rotor_thickness", "axial: rotor iron without magnets; 0 with double_stator = the magnets go right through a rotor without iron"), ("slot_width", "axial: slots with parallel sides"), ("slices", "axial: rings solved, 1 to 25"), ("remanence", "at 20 °C, T"), ("recoil_permeability", "relative"), ("magnet_temperature", "°C; unused with housing_resistance"), ("remanence_temp_coeff", "%/K"),
        ("coercivity", "intrinsic coercivity Hcj at 20 °C, kA/m; N42 955, N42M 1114, N42H 1353, N42SH 1592"), ("coercivity_temp_coeff", "%/K"),
        ("stator_yoke_diameter", "stator iron's edge away from the gap (outer diameter for an inner rotor)"), ("rotor_yoke_diameter", "rotor iron's edge away from the gap (shaft diameter for an inner rotor)"),
        ("yoke_thickness", "stator iron behind the slots; axial with double_rotor: 0 = loose teeth without a yoke"), ("tooth_width", "width of a tooth"), ("slot_opening", "gap between tooth tips"), ("tip_height", "height of the tooth tip at the opening"), ("tip_angle", "slope of the tip's back, degrees"),
        ("steel", "material with a bh_curve"), ("turns_per_coil", "turns"), ("coil_span", "slots a coil spans; 1 = around one tooth"), ("layers", "coil sides per slot, 1 or 2"), ("parallel_paths", "parallel wire paths per phase"),
        ("slot_fill", "share of the coil space that is copper"), ("winding_temperature", "°C; unused with housing_resistance"), ("winding_limit", "highest temperature of the wire's insulation, °C"),
        ("housing_resistance", "stator's far edge to the surroundings, K/W; above 0 the temperatures follow from the losses"), ("housing_mass", "what the stator's far edge is fixed to and warms up with it, kg"), ("housing_heat_capacity", "of that mass, J/(kg·K); aluminium 900, PETG 1200, steel 460"), ("ambient_temperature", "surroundings, °C"), ("current", "peak current per phase, A"), ("best_angle", "true = use the current angle that gives the most torque instead of advance_angle"), ("advance_angle", "current ahead of the back-EMF, electrical degrees"), ("speed_rpm", "speed"),
        ("steps", "rotor positions per half electrical turn"), ("mesh_quality", "coarse, normal or fine"),
    ];
    let d = serde_json::to_value(crate::motor::MotorSpec::default()).unwrap_or_default();
    let mut out = serde_json::Map::new();
    for (k, text) in about {
        let kind = if d[k].is_string() { "string" } else if d[k].is_boolean() { "boolean" } else if crate::motor::spec::COUNTS.contains(&k) { "integer" } else { "number" };
        out.insert(k.into(), json!({"type": kind, "description": format!("{text} (default {})", d[k].as_str().map_or(d[k].to_string(), String::from))}));
    }
    out.insert("cycle".into(), json!({"type": "array", "description": "Work cycle that repeats for ever, for the temperatures (needs housing_resistance): the hottest spot is then the cycle's peak. Set 'current' to its highest. [] = current and speed for ever.", "items": {"type": "object", "properties": {
        "seconds": {"type": "number"}, "current": {"type": "number", "description": "peak current per phase, A"}, "torque": {"type": "number", "description": "N·m, instead of current"}, "speed_rpm": {"type": "number", "description": "default: speed_rpm of the motor"}}, "required": ["seconds"]}}));
    Value::Object(out)
}

pub fn tool_defs() -> Vec<Value> {
    let v3s = |d: &str| json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": d});
    let faces = json!({"type": "array", "items": {"type": "string"}, "description": "Face names from list_faces (e.g. \"Plate.zmin\", \"Hole.side\"), a body name for all its faces, bbox.xmin..bbox.zmax for the extreme planar faces, or \"all\"."});
    let op = json!({"type": "string", "enum": ["add", "subtract"], "description": "add = union material, subtract = cut a hole/pocket. Bodies are applied in order."});
    let build = json!({"description": "Printed bodies: the way up on the print bed, \"+x\" to \"-z\", a vector, or \"none\". With a material that knows its strength along the layers, safety factors then judge each direction on its own"});
    let role = json!({"type": "string", "enum": ["design", "keep", "keep_out", "start"], "description": "What topology_optimize may do here. design (default): material it may remove. keep: material that always stays. keep_out: space that stays empty (another part, a cable, a tool path). start: where the first material is placed. keep_out and start bodies are not meshed and do not affect ordinary solves."});
    let clear = json!({"type": "number", "description": "keep_out only: extra empty space on every side, mm (default 0)"});
    let mat = json!({"type": "string", "description": "Material name (see list_materials). Default: previous body's material or Structural Steel."});
    let name = json!({"type": "string", "description": "Body name (used as prefix of its face names)."});
    let t = |n: &str, d: &str, mut props: Value, req: &[&str]| {
        if CASE_TOOLS.contains(&n) {
            props["case"] = json!({"type": "string", "description": "Load case for topology_optimize: loads with the same case act together, loads without one act in every case. An ordinary solve applies all loads."});
        }
        json!({"name": n, "description": d, "inputSchema": {"type": "object", "properties": props, "required": req}})
    };
    vec![
        t("get_model", "Get the whole model: bodies, materials, analysis type, supports/loads, mesh status, display state and faces the user has selected in the GUI.", json!({}), &[]),
        t("cancel", "Stop the running solve or study (it stops at its next progress step; results of a cancelled solve are discarded).", json!({}), &[]),
        t("get_status", "Solver progress, last error and recent log lines.", json!({}), &[]),
        t("preflight", "Pre-solve readiness check against physics solver requirements (supports, loads, enclosures, mesh wavelength).", json!({}), &[]),
        t("new_model", "Discard everything and start an empty model.", json!({}), &[]),
        t("add_box", "Add a rectangular block (mm). Faces: <name>.xmin/xmax/ymin/ymax/zmin/zmax.", json!({"name": name, "min": v3s("Min corner [x,y,z] mm (default origin)"), "size": v3s("Size [dx,dy,dz] mm"), "operation": op, "role": role, "clearance_mm": clear, "build_direction": build, "material": mat}), &["size"]),
        t("add_cylinder", "Add a cylinder (mm) or, with operation=subtract, drill a hole. Faces: <name>.side/bottom/top.", json!({"name": name, "base": v3s("Centre of the bottom cap [x,y,z] mm"), "axis": {"type": "string", "enum": ["x", "y", "z"]}, "radius": {"type": "number"}, "height": {"type": "number", "description": "Length along the axis from base"}, "operation": op, "role": role, "clearance_mm": clear, "build_direction": build, "material": mat}), &["radius", "height"]),
        t("add_plate", "Add a flat sheet body meshed with shell elements (MITC4): the parallelogram corner 'origin' + s·u + t·v, with 'thickness' mm. For thin walls, panels and sheet metal (thickness ≪ width). Selectors: <name>.face (surface, normal u × v; pressure pushes against the normal), <name>.edge0 (t = 0, along u), edge1 (s = 1), edge2 (t = 1), edge3 (s = 0), <name>.corner0..3 at (0,0), (1,0), (1,1), (0,1). On edges: fixed support = clamped, displacement 0 = simply supported (rotation free), symmetry = edge in a symmetry plane. Overlap or touch a solid to bond the sheet to it. Static structural and modal only.", json!({"name": name, "origin": v3s("Corner [x,y,z] mm"), "u": v3s("First edge vector mm, e.g. [100,0,0]"), "v": v3s("Second edge vector mm, e.g. [0,50,0]"), "thickness": {"type": "number", "description": "Shell thickness mm"}, "material": mat}), &["u", "v", "thickness"]),
        t("add_cylinder_shell", "Add a cylindrical sheet (shell elements, MITC4): mid-surface radius 'radius' around 'axis' from 'base', 'length' long, spanning span_deg degrees from start_deg (360 = closed tube; the angle is measured from the next axis: z→x, x→y, y→z). For pipes, tanks, curved panels. Selectors: <name>.face; edge0 (base arc), edge1 (end line), edge2 (far arc), edge3 (start line), corner0..3 (open panels only; a closed tube has edge0 and edge2). Static structural and modal only.", json!({"name": name, "base": v3s("Centre of the base circle [x,y,z] mm"), "axis": {"type": "string", "enum": ["x", "y", "z"]}, "radius": {"type": "number", "description": "Mid-surface radius mm"}, "length": {"type": "number"}, "start_deg": {"type": "number"}, "span_deg": {"type": "number", "description": "Angular extent (default 360)"}, "thickness": {"type": "number", "description": "Shell thickness mm"}, "material": mat}), &["radius", "length", "thickness"]),
        t("add_sphere", "Add a sphere (mm). Face: <name>.surface.", json!({"name": name, "center": v3s("Centre mm"), "radius": {"type": "number"}, "operation": op, "role": role, "clearance_mm": clear, "build_direction": build, "material": mat}), &["radius"]),
        t("import_kicad", "Import a KiCad PCB (.kicad_pcb, KiCad 5–10): board outline and stack-up become a 'Board' body whose copper (tracks, pads, filled zones, vias) is homogenised per cell into orthotropic thermal conductivity; in broadband_em the tracks, zones, pads and vias are conductors at the heights given in copper_layers (height_mm: use them as z for add_lumped_port); footprints larger than min_component_area_mm2 become component boxes named by reference (U1, Q2…). 'power' {reference: watts} adds heat sources. Then add convection/temperature boundaries (thermal) or an air enclosure + inlet (conjugate_heat_transfer). Board lies in XY, z from 0 to the thickness; top parts above, bottom parts below. Save the board in KiCad with zones filled.", json!({"path": {"type": "string"}, "name": {"type": "string", "description": "board body name (default Board)"}, "power": {"type": "object", "additionalProperties": {"type": "number"}, "description": "e.g. {\"U1\": 1.5, \"Q1\": 0.8} watts"}, "heights": {"type": "object", "additionalProperties": {"type": "number"}, "description": "component heights in mm by reference"}, "components": {"type": "boolean", "description": "create component boxes (default true)"}, "component_height_mm": {"type": "number", "description": "default component height (1 mm)"}, "min_component_area_mm2": {"type": "number", "description": "skip footprints smaller than this unless listed in power/heights (default 4)"}, "offset": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}, "material": {"type": "string", "description": "laminate (default FR-4)"}}), &["path"]),
        t("pcb_nets", "List the nets of a KiCad board with their pads (REFERENCE.PAD), to choose 'from' / 'to' for pcb_dc. Uses the imported board unless 'path' is given.", json!({"path": {"type": "string"}}), &[]),
        t("pcb_dc", "DC current in one net of a KiCad board: resistance and voltage drop between two pads, Joule power, peak current density and where it occurs, current and IPC-2221 temperature rise of the tracks that carry it, and via currents. Pads are REFERENCE.PAD (e.g. U1.3 → J2.1). Uses the imported board's file unless 'path' is given.", json!({"path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"}, "net": {"type": "string", "description": "net name (default: the net of 'from')"}, "from": {"type": "string", "description": "source pad, e.g. U1.3"}, "to": {"type": "string", "description": "sink pad, e.g. J2.1"}, "current": {"type": "number", "description": "amps (default 1)"}, "temperature_c": {"type": "number", "description": "copper temperature for resistivity (default 20 °C)"}}), &["from", "to"]),
        t("import_stl", "Import a closed STL solid (e.g. exported from SolidCraft / Fusion 360). Smooth regions become faces <name>.face0, face1 …", json!({"path": {"type": "string", "description": "Absolute path to .stl"}, "scale": {"type": "number", "description": "Multiply coordinates (use 1000 if the STL is in metres)"}, "offset": v3s("Translation mm"), "name": name, "operation": op, "role": role, "clearance_mm": clear, "build_direction": build, "material": mat}), &["path"]),
        t("import_step", "Import a STEP CAD solid or multi-part assembly (.step / .stp). Open surfaces (surface models, sheet metal mid-surfaces) become sheet bodies meshed with shell elements of the given 'thickness'; their boundary loops are <name>.edge0, edge1, … (longest first). Automatically converts STEP length units (mm, m, in…) to millimetres, preserves assembly placements and part names, and keeps exact B-rep surfaces for boundary fitting.", json!({"path": {"type": "string", "description": "Path to .step or .stp"}, "scale": {"type": "number", "description": "Optional extra scale factor on top of STEP unit conversion (default 1.0)"}, "offset": v3s("Translation mm"), "name": {"type": "string", "description": "Body name (single solid) or name prefix (assembly)"}, "thickness": {"type": "number", "description": "Shell thickness mm for open surfaces (sheet bodies), default 1"}, "operation": op, "role": role, "clearance_mm": clear, "build_direction": build, "material": mat}), &["path"]),
        t("edit_body", "Change an existing body: any shape field (box: min, size; cylinder: base, axis, radius, height; sphere: center, radius; STL/STEP: scale, offset; board: offset; plate: origin, u, v, thickness; cylindrical sheet: base, axis, radius, length, start_deg, span_deg, thickness; STEP sheet: thickness), material, operation (add/subtract), role (design/keep/keep_out/start), clearance_mm, build_direction or new_name (loads on it follow the rename). Undoable.", json!({"name": {"type": "string"}, "new_name": {"type": "string"}, "material": {"type": "string"}, "role": role, "clearance_mm": clear, "build_direction": build, "operation": {"type": "string", "enum": ["add", "subtract"]}, "min": v3s("box corner mm"), "size": v3s("box size mm"), "base": v3s("cylinder base centre mm"), "axis": {"type": "string", "enum": ["x", "y", "z"]}, "radius": {"type": "number"}, "height": {"type": "number"}, "center": v3s("sphere centre mm"), "scale": {"type": "number"}, "offset": v3s("STL / STEP / board offset mm"), "origin": v3s("plate corner mm"), "u": v3s("plate edge u mm"), "v": v3s("plate edge v mm"), "thickness": {"type": "number", "description": "sheet thickness mm"}, "length": {"type": "number", "description": "cylindrical sheet length mm"}, "start_deg": {"type": "number"}, "span_deg": {"type": "number"}}), &["name"]),
        t("edit_load", "Change an existing support or load by id (see get_model): any of its fields, e.g. {id: 3, vector: [0, 0, -500]}, {id: 2, value_mpa: 4}, {id: 5, faces: [\"Plate.xmax\"]}. Undoable.", json!({"id": {"type": "integer"}}), &["id"]),
        t("transform_body", "Move, copy, pattern or mirror a body. move/copy/pattern use 'translate' [dx, dy, dz] mm (pattern: 'count' instances in total, each step 'translate' further); mirror uses 'axis' and the plane coordinate 'at' (copy: true by default). Copies get new names and no loads.", json!({"name": {"type": "string"}, "mode": {"type": "string", "enum": ["move", "copy", "pattern", "mirror"]}, "translate": v3s("offset mm"), "count": {"type": "integer"}, "axis": {"type": "string", "enum": ["x", "y", "z"]}, "at": {"type": "number", "description": "mirror plane coordinate mm"}, "copy": {"type": "boolean"}}), &["name", "mode"]),
        t("get_help", "Read the SimCraft user guide: no arguments = table of contents; 'topic' = one section with its subsections (a number like '7' or a name like 'meshing', 'fatigue', 'KiCad'); 'query' = search the whole guide (ranked sections with snippets). Use it to learn how an analysis, load or result works.", json!({"topic": {"type": "string"}, "query": {"type": "string"}}), &[]),
        t("undo", "Undo the last change to the model (geometry, materials, loads, analysis settings).", json!({}), &[]),
        t("redo", "Redo the last undone change.", json!({}), &[]),
        t("remove_body", "Delete a body by name.", json!({"name": {"type": "string"}}), &["name"]),
        t("list_materials", "List the engineering materials library with properties.", json!({}), &[]),
        t("define_material", "Create or overwrite a custom material. Unspecified properties come from 'based_on' (default Structural Steel).", json!({"name": {"type": "string"}, "price_per_kg": {"type": "number", "description": "raw material price for explore_outcomes, in the currency of the rates"}, "bh_curve": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}, "description": "Magnetisation curve [[H A/m, B T], …], both rising (motor analysis)"}, "iron_loss": {"type": "object", "description": "Loss of the steel sheet in W/kg = k_h·f·B^beta + k_e·(f·B)²: {k_h, beta, k_e}"}, "based_on": {"type": "string"}, "strength_along_layers_mpa": {"type": "number", "description": "Printed materials: strength along the layers. yield_strength_mpa is then the strength between layers. Used on bodies with a build_direction; 0 = not known"}, "layer_shear_strength_mpa": {"type": "number", "description": "Shear strength between layers (0 = yield_strength_mpa / √3)"}, "fatigue_strength_coefficient_mpa": {"type": "number", "description": "Basquin σf' (0 = estimate)"}, "fatigue_exponent": {"type": "number", "description": "Basquin b, negative (e.g. -0.09)"}, "endurance_limit_mpa": {"type": "number"}, "relative_permittivity": {"type": "number", "description": "εr"}, "electrical_conductivity": {"type": "number", "description": "S/m"}, "relative_permeability": {"type": "number", "description": "μr"}, "loss_tangent": {"type": "number", "description": "dielectric tan δ at the RF frequency (full-wave EM)"}, "youngs_modulus_gpa": {"type": "number"}, "poisson_ratio": {"type": "number"}, "density": {"type": "number", "description": "kg/m³"}, "yield_strength_mpa": {"type": "number"}, "ultimate_strength_mpa": {"type": "number"}, "tangent_modulus_gpa": {"type": "number", "description": "Slope of the stress-strain curve after yield, for the yielding and drop test analyses (0 = 1 % of E)"}, "thermal_conductivity": {"type": "number", "description": "W/(m·K)"}, "thermal_expansion": {"type": "number", "description": "1/K"}, "specific_heat": {"type": "number"}, "conductivity_table": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}, "description": "k vs T: [[°C, W/(m·K)], …] (linear between points)"}, "specific_heat_table": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}, "description": "c vs T: [[°C, J/(kg·K)], …]"}, "hyperelastic_model": {"type": "string", "enum": ["neo_hookean", "mooney_rivlin", "yeoh", "none"], "description": "Rubber / silicone strain-energy model for large-deflection analyses (none = remove). Give constants c10_mpa… or test data to fit; poisson_ratio sets the compressibility (0.49 typical for rubber); E is set to the initial modulus for linear analyses"}, "c10_mpa": {"type": "number"}, "c01_mpa": {"type": "number", "description": "Mooney–Rivlin C01"}, "c20_mpa": {"type": "number", "description": "Yeoh C20"}, "c30_mpa": {"type": "number", "description": "Yeoh C30"}, "uniaxial_data": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}, "description": "Uniaxial tension/compression test: [[stretch λ = L/L0, nominal stress MPa], …]; fits hyperelastic_model (default yeoh) by least squares"}, "biaxial_data": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}, "description": "Equibiaxial test: [[stretch, nominal stress MPa], …] (fitted together with uniaxial_data)"}}), &["name"]),
        t("set_material", "Assign a material to bodies (all bodies if 'bodies' omitted).", json!({"material": {"type": "string"}, "bodies": {"type": "array", "items": {"type": "string"}}}), &["material"]),
        t("set_analysis", "Choose the analysis system and its settings. Structural: static_structural, modal, linear_buckling, transient_structural, nonlinear_structural (plasticity), drop_test (a part falls on a hard flat floor: peak stress, permanent bending, force on the floor; give drop_height_mm or impact_speed and drop_direction; needs no supports or loads, point masses count), harmonic_response (forces/pressures are amplitudes), response_spectrum and random_vibration (base excitation; supports only, give 'table' and 'direction'). Follow with fatigue_life for S-N fatigue. Thermal: steady_thermal, transient_thermal, thermal_stress. Electromagnetic: electrostatic, current_flow, thermal_electric, magnetostatic (needs enclosure), eddy_current (AC coil at ac_frequency_hz: induced currents, skin effect and time-averaged losses in solid conductors, coil inductance and AC resistance per turn²; coil windings are stranded; needs enclosure) and induction_heating (eddy_current + transient heating of the conductors over end_time; add convection / radiation for cooling). Full-wave EM: full_wave_em (FDTD at one frequency: E field, absorbed power, SAR; needs an enclosure = the cavity or air box, and an RF port via add_port), broadband_em (one pulse over freq_min_ghz..freq_max_ghz: S-parameters, input impedance, VSWR and resonances at lumped ports via add_lumped_port; with em_boundary open also the radiated-emissions spectrum at 3 m / 10 m vs FCC / CISPR limits, optionally over a ground plane) and microwave_heating (full_wave_em + transient heating of the solids over end_time). Fluids: fluid (needs enclosure) and conjugate_heat_transfer (flow + temperature in fluid and solids: electronics cooling, heat sinks; add_heat_generation in the parts, add_inlet with temperature, add_gravity for natural convection/buoyancy).", json!({"type": {"type": "string", "enum": AnalysisType::all().iter().map(|a| a.key()).collect::<Vec<_>>()}, "modes": {"type": "integer", "description": "Number of modes for modal / buckling (default 6)"}, "reference_temperature": {"type": "number", "description": "Stress-free temperature °C (default 22)"}, "drop_height_mm": {"type": "number", "description": "drop_test: height above the floor (default 1000)"}, "impact_speed": {"type": "number", "description": "drop_test: speed at the floor [m/s] instead of a height (0 = from the height)"}, "drop_direction": {"type": "array", "items": {"type": "number"}, "description": "drop_test: the way the part falls, in the model's axes; default [0,0,-1]; [1,1,-1] lands on a corner"}, "floor_friction": {"type": "number", "description": "drop_test: default 0.3"}, "drop_time_ms": {"type": "number", "description": "drop_test: time followed after the first touch (0 = until the part has left the floor)"}, "end_time": {"type": "number", "description": "Transient end time [s] (default 1)"}, "time_steps": {"type": "integer", "description": "Transient time steps (default 50)"}, "initial_temperature": {"type": "number", "description": "Transient thermal start temperature °C"}, "damping_ratio": {"type": "number", "description": "Transient structural damping ratio (default 0.02)"}, "load_steps": {"type": "integer", "description": "Nonlinear / large-deflection load steps (default 10; increments are cut back automatically when Newton does not converge)"}, "large_deflection": {"type": "boolean", "description": "static_structural: large deflection (geometric nonlinearity): large rotations and strains, rubber / silicone hyperelastic materials, follower pressure that turns with the surface (pneumatic soft actuators, seals, snap fits, thin flexures). Solved by Newton iterations over load_steps; the load slider shows each load level at true scale. Default false"}, "max_iterations": {"type": "integer", "description": "CFD pseudo-time iterations (default 3000)"}, "boundary_fit": {"type": "boolean", "description": "Structural, thermal, modal and vibration analyses: move surface nodes onto the true curved/off-grid surfaces for accurate peak stresses, heat flows and frequencies (default true; buckling, plasticity, EM, CFD and PCB models use plain voxels)"}, "turbulence": {"type": "string", "enum": ["laminar", "lvel", "sst"], "description": "CFD turbulence model: laminar (default), lvel (algebraic wall-distance model, good for electronics enclosures) or sst (k-ω SST two-equation model with wall functions: separated and external flows)"}, "flow_time": {"type": "string", "enum": ["steady", "transient"], "description": "CFD: steady (default) or transient — implicit time stepping over end_time in time_steps steps: instantaneous frames (scrub with the time slider), time-averaged velocity / pressure / temperature, force history and shedding frequency"}, "inner_iterations": {"type": "integer", "description": "Transient CFD: max SIMPLE iterations per time step (default 25)"}, "average_from": {"type": "number", "description": "Transient CFD: time averaging starts at this fraction of end_time (default 0.5)"}, "cfd_scheme": {"type": "string", "enum": ["auto", "simple", "projection"], "description": "CFD solution scheme: auto (default: implicit SIMPLE, switching to the time-averaging projection method for flows that do not settle), simple (SIMPLE only), projection (explicit pseudo-time projection)"}, "freq_min": {"type": "number", "description": "Harmonic sweep start [Hz] (default 0.5·f1)"}, "freq_max": {"type": "number", "description": "Harmonic sweep end [Hz] (default 1.5·highest mode used)"}, "freq_steps": {"type": "integer", "description": "Harmonic frequency points (default 300; resonances are refined automatically)"}, "table": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}, "description": "[[Hz, value], ...] — response spectrum: acceleration in g; random vibration: acceleration PSD in g²/Hz (log-log interpolated)"}, "direction": {"type": "string", "enum": ["x", "y", "z"], "description": "Base-excitation direction for response spectrum / random vibration"}, "combination": {"type": "string", "enum": ["srss", "cqc"], "description": "Response spectrum modal combination (default srss)"}, "frequency_ghz": {"type": "number", "description": "Full-wave EM / microwave heating excitation frequency in GHz (default 2.45)"}, "ac_frequency_hz": {"type": "number", "description": "Eddy current / induction heating coil frequency in Hz (default 10000; frequency_hz is accepted too for these analyses)"}, "em_boundary": {"type": "string", "enum": ["pec", "open"], "description": "Full-wave EM outer boundary: pec = the enclosure is a closed metal cavity (oven), open = absorbing (radiation, EMI)"}, "max_periods": {"type": "integer", "description": "Full-wave EM: max RF periods to reach steady state (default 400); broadband EM: max periods of the band centre for the pulse to ring down"}, "freq_min_ghz": {"type": "number", "description": "Broadband EM band start in GHz (alternative to freq_min in Hz; default 0.5 × frequency_ghz)"}, "freq_max_ghz": {"type": "number", "description": "Broadband EM band end in GHz (default 1.5 × frequency_ghz)"}, "ground_plane": {"type": "boolean", "description": "Broadband EM emissions: metal ground plane under the model with a 1–4 m receive-antenna height scan (test-site estimate); default false = free space"}, "eut_height_m": {"type": "number", "description": "Broadband EM emissions: height of the model's base above the ground plane in m (default 0.8, table-top)"}, "compute": {"type": "string", "enum": ["auto", "cpu", "gpu"], "description": "Where linear solves run: auto = CPU direct for small models, GPU for large iterative solves; cpu; gpu = always GPU (falls back to CPU if unavailable)"}}), &[]),
        t("list_faces", "Mesh the geometry if needed and list selectable faces with area, centroid and outward normal. Call this before adding supports or loads.", json!({}), &[]),
        t("add_fixed_support", "Fix faces in all directions.", json!({"faces": faces}), &["faces"]),
        t("add_displacement", "Prescribe displacement (mm) on faces; omit a component to leave it free (e.g. z=0 for a roller).", json!({"faces": faces, "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}}), &["faces"]),
        t("add_force", "Total force vector in N, spread evenly over the faces.", json!({"faces": faces, "vector": v3s("[Fx,Fy,Fz] N")}), &["faces", "vector"]),
        t("add_pressure", "Normal pressure in MPa (positive pushes into the surface).", json!({"faces": faces, "value_mpa": {"type": "number"}}), &["faces", "value_mpa"]),
        t("add_gravity", "Body acceleration in m/s² (default standard earth gravity -Z).", json!({"acceleration": v3s("[ax,ay,az] m/s²")}), &[]),
        t("add_temperature", "Fixed temperature (°C) on faces. Thermal / thermal-stress analyses.", json!({"faces": faces, "value": {"type": "number"}}), &["faces", "value"]),
        t("add_heat_flux", "Heat flux into the faces, W/m².", json!({"faces": faces, "value": {"type": "number"}}), &["faces", "value"]),
        t("add_radiation", "Thermal radiation from faces (thermal, thermal stress, transient, microwave heating, conjugate heat transfer): emissivity ε (polished Al 0.05, oxidised metal 0.3–0.6, anodised / painted / FR-4 0.8–0.95) to surroundings at 'ambient' °C. enclosure: true makes all enclosure faces exchange radiation with each other (view factors by ray casting; parts block the view), the rest of their view seeing the ambient — for heat sinks, fins facing each other, sealed boxes. Conjugate heat transfer supports radiation to ambient on outer faces only.", json!({"faces": faces, "emissivity": {"type": "number", "description": "0–1 (default 0.9)"}, "ambient": {"type": "number", "description": "surroundings °C (default 22)"}, "enclosure": {"type": "boolean", "description": "surface-to-surface between all enclosure faces (default false: to ambient only)"}}), &["faces"]),
        t("add_convection", "Convection film coefficient W/(m²·K) with ambient temperature °C.", json!({"faces": faces, "coefficient": {"type": "number"}, "ambient": {"type": "number"}}), &["faces", "coefficient"]),
        t("add_heat_generation", "Internal heat generation in one body (a chip, a resistor, the food, a coil) or in all solids when 'body' is omitted. Give either 'power' in W (spread over the body; exact on any mesh — easiest for electronics) or 'value' in W/m³ (power = value × body volume).", json!({"power": {"type": "number", "description": "total heat [W]"}, "value": {"type": "number", "description": "power density [W/m³]"}, "body": {"type": "string", "description": "solid body name; omit for the whole model"}}), &[]),
        t("add_compression_only_support", "Frictionless contact with a rigid surface on these faces: blocks motion into the surface, allows lift-off (static structural).", json!({"faces": faces}), &["faces"]),
        t("add_symmetry", "Symmetry plane: zero normal displacement (structural), free-slip wall (fluid), or a flux-normal plane for eddy currents (B crosses it at right angles, currents run parallel to it: e.g. the mid-plane of a coil, or the walls of a slice of a long solenoid; naming one face selects its whole boundary plane). Other enclosure walls in eddy-current models are flux-parallel (A = 0).", json!({"faces": faces}), &["faces"]),
        t("add_voltage", "Fixed electric potential [V] on faces (electrostatic, current flow, thermal-electric).", json!({"faces": faces, "value": {"type": "number"}}), &["faces", "value"]),
        t("add_current", "Total DC current [A] entering the body through faces (current flow / thermal-electric). Needs a Voltage (ground) elsewhere.", json!({"faces": faces, "value": {"type": "number"}}), &["faces", "value"]),
        t("add_coil", "Coil current density [A/mm²] in a solid body (magnetostatic; eddy_current / induction_heating: peak AC value, stranded winding without eddy currents of its own). mode=circumferential for a winding around the axis, axial for a straight conductor.", json!({"body": {"type": "string"}, "current_density": {"type": "number"}, "axis": {"type": "string", "enum": ["x", "y", "z"]}, "mode": {"type": "string", "enum": ["circumferential", "axial"]}, "center": v3s("Point on the coil axis mm (default body centre)")}), &["body", "current_density"]),
        t("add_magnet", "Permanent magnet: remanent flux density vector [T] in a body (e.g. [0,0,1.3] for N42 magnetised along +Z). Use material 'NdFeB Magnet (N42)'.", json!({"body": {"type": "string"}, "remanence": v3s("[Brx, Bry, Brz] T")}), &["body", "remanence"]),
        t("add_inlet", "Fluid velocity inlet [m/s] flowing into the domain through faces (usually Enclosure.xmin). For conjugate heat transfer, 'temperature' is the inflow temperature (default: reference temperature, 22 °C).", json!({"faces": faces, "velocity": {"type": "number"}, "temperature": {"type": "number", "description": "°C"}}), &["faces", "velocity"]),
        t("add_moving_wall", "No-slip wall sliding tangentially with the given velocity [m/s] (lid-driven cavity, conveyor belt). Fluid and conjugate heat transfer analyses.", json!({"faces": faces, "velocity": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": "m/s"}}), &["faces", "velocity"]),
        t("add_fan", "Fan for fluid / conjugate_heat_transfer with a fan curve [[flow m³/h, static pressure Pa], …] (falling, from the datasheet). On enclosure 'faces' it is an intake fan blowing air in; with 'body' (a thin box inside the fluid, e.g. 2–3 cells thick) it pushes the flow through itself along 'direction' (default: the body's thinnest axis, +). The flow settles where the fan curve meets the system resistance; results report the operating flow and pressure rise. Needs a pressure outlet somewhere (vent).", json!({"faces": faces, "body": {"type": "string"}, "curve": {"type": "array", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}}, "direction": v3s("flow direction for a body fan (optional)"), "temperature": {"type": "number", "description": "intake air °C (faces fan; default reference temperature)"}}), &["curve"]),
        t("add_grille", "Perforated plate / vent grille in a flow: a thin body across the flow whose cells pass air with Δp = ζ·½ρu², ζ from the open-area ratio (Idelchik thin perforated plate). Results report the flow through it and its pressure drop.", json!({"body": {"type": "string"}, "open_area": {"type": "number", "description": "open fraction 0..1 (e.g. 0.5)"}}), &["body", "open_area"]),
        t("add_porous_medium", "Porous body in a flow (filter, foam, fin bank as a lumped resistance): Darcy–Forchheimer loss Δp/L = μu/K + ½ρC₂u². Give permeability_m2 (K) and/or inertial_coeff (C₂, 1/m). Heat generation in the body still applies.", json!({"body": {"type": "string"}, "permeability_m2": {"type": "number"}, "inertial_coeff": {"type": "number"}}), &["body"]),
        t("add_pcb_copper_loss", "Copper (I²R) loss of a DC current in one net of an imported KiCad board as a heat source for steady/transient thermal and conjugate heat transfer: the pcb_dc solution from pad 'from' to pad 'to' (REFERENCE.PAD) at 'current' A is mapped onto the board's copper. Reports the loss and the net resistance.", json!({"body": {"type": "string", "description": "the board body (default name Board)"}, "from": {"type": "string"}, "to": {"type": "string"}, "current": {"type": "number"}, "net": {"type": "string"}}), &["body", "from", "to", "current"]),
        t("add_compact_package", "Two-resistor (JEDEC JESD15-3) compact thermal model of an electronic package body for steady/transient thermal and conjugate heat transfer: 'power' W at a junction connected through theta_jc (K/W) to the top face and theta_jb (K/W) to the board-side face ('board_side', default zmin); the package body itself does not conduct. Reports the junction temperature.", json!({"body": {"type": "string"}, "power": {"type": "number"}, "theta_jc": {"type": "number"}, "theta_jb": {"type": "number"}, "board_side": {"type": "string", "enum": ["xmin", "xmax", "ymin", "ymax", "zmin", "zmax"]}}), &["body", "power", "theta_jc", "theta_jb"]),
        t("add_lumped_port", "Lumped port for broadband_em: a resistive source across the gap between two conductors (antenna feed, trace end, connector). 'from' and 'to' (mm) lie on the two conductors on a line parallel to x, y or z; the line must cross at least one cell of air or dielectric. On an imported board an end that misses the copper by up to one cell is moved onto it, and one that touches none is reported. 'impedance' (default 50 Ω) is the source / termination resistance and the S-parameter reference; 'voltage' (default 1 V peak) drives it, 0 = passive matched termination. Results: S11 (and S21 … to other ports), Zin, VSWR, resonance, bandwidth.", json!({"from": v3s("Point on the first conductor [x,y,z] mm"), "to": v3s("Point on the second conductor [x,y,z] mm (differs from 'from' along one axis)"), "impedance": {"type": "number", "description": "Ω (default 50)"}, "voltage": {"type": "number", "description": "source amplitude V (default 1; 0 = passive termination)"}}), &["from", "to"]),
        t("add_port", "RF / microwave feed for full_wave_em and microwave_heating: a current sheet on the faces (e.g. a waveguide opening on the cavity wall, usually an Enclosure face) delivering 'power' watts with the electric field along 'polarization'. profile te10 (default) = half-sine across the face like a rectangular waveguide's TE10 mode; uniform = constant.", json!({"faces": faces, "power": {"type": "number", "description": "delivered power [W], e.g. 800 for a domestic oven"}, "polarization": {"type": "string", "enum": ["x", "y", "z"], "description": "E-field direction; must lie in the face (for a WR-340 feed: along the short side)"}, "profile": {"type": "string", "enum": ["te10", "uniform"]}}), &["faces", "power", "polarization"]),
        t("add_outlet", "Fluid pressure outlet [Pa] (usually Enclosure.xmax, 0 Pa).", json!({"faces": faces, "pressure": {"type": "number"}}), &["faces"]),
        t("add_contact", "Define pairwise interface contact behaviour between two bodies: bonded (default), no_separation (normal tied, free slip), frictionless (compression + lift-off, zero friction), or frictional (Coulomb friction μ with stick/slip and optional offset_mm > 0 interference / < 0 clearance).", json!({"body_a": {"type": "string"}, "body_b": {"type": "string"}, "faces_a": faces, "faces_b": faces, "kind": {"type": "string", "enum": ["bonded", "no_separation", "frictionless", "frictional"]}, "friction": {"type": "number", "description": "Coulomb coefficient μ ≥ 0 (default 0.2)"}, "offset_mm": {"type": "number", "description": "Normal offset mm (>0 interference/shrink-fit, <0 clearance; default 0)"}}), &["kind"]),
        t("remove_contact", "Remove a contact pair by id.", json!({"id": {"type": "integer"}}), &["id"]),
        t("clear_contacts", "Remove all explicit contact pairs (all touching bodies return to bonded).", json!({}), &[]),
        t("add_bolt_pretension", "Apply bolt pretension across an interior cut plane of 'body' as Step 1 (preload) -> Step 2 (external loads with locked shortening). Give 'force_n' [N] or 'adjustment_mm' [mm]; axis and cut_mm default to the bolt's length axis and midpoint.", json!({"body": {"type": "string"}, "force_n": {"type": "number", "description": "Target preload force [N] in Step 1"}, "adjustment_mm": {"type": "number", "description": "Axial shortening Δ [mm]"}, "axis": {"type": "string", "enum": ["x", "y", "z"]}, "cut_mm": {"type": "number"}}), &["body"]),
        t("add_spring", "Attach an elastic spring of stiffness 'stiffness_n_per_mm' [N/mm] (with optional preload_n [N]) from 'faces' to ground (at 'anchor' mm) or face-to-face ('to_faces').", json!({"faces": faces, "to_faces": faces, "stiffness_n_per_mm": {"type": "number"}, "anchor": v3s("Ground anchor [x,y,z] mm when to_faces omitted"), "preload_n": {"type": "number"}}), &["faces", "stiffness_n_per_mm"]),
        t("add_remote_force", "Apply a statically equivalent remote force [N] and/or moment [N·m] at 'point' mm distributed over 'faces' (RBE3, no artificial stiffening).", json!({"faces": faces, "point": v3s("Remote point [x,y,z] mm (default face centroid)"), "force": v3s("Force vector [Fx,Fy,Fz] N"), "moment": v3s("Moment vector [Mx,My,Mz] N·m")}), &["faces"]),
        t("add_remote_displacement", "Couple a remote point at 'point' mm to 'faces' (rigid RBE2 or distributing RBE3) constraining any combination of translations x,y,z [mm] and rotations rx,ry,rz [rad].", json!({"faces": faces, "point": v3s("Remote point [x,y,z] mm (default face centroid)"), "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}, "rx": {"type": "number"}, "ry": {"type": "number"}, "rz": {"type": "number"}, "rigid": {"type": "boolean", "description": "true = rigid spider (RBE2), false = distributing (RBE3, default)"}}), &["faces"]),
        t("add_point_mass", "Attach a concentrated mass [kg] to 'faces' (optionally offset at 'point' mm). Participates in Gravity, Modal, Vibration and Transient Structural analyses.", json!({"faces": faces, "mass_kg": {"type": "number"}, "point": v3s("Mass center [x,y,z] mm (default face centroid)")}), &["faces", "mass_kg"]),
        t("add_enclosure", "Add the surrounding air/fluid box used by electrostatic, magnetostatic and CFD analyses. By default it pads the parts by 50% of their size on every side; give padding (fraction), padding_mm [xmin,xmax,ymin,ymax,zmin,zmax] or explicit min/size. Its faces are Enclosure.xmin … Enclosure.zmax.", json!({"material": {"type": "string", "description": "Air (default), Water or Engine Oil"}, "padding": {"type": "number"}, "padding_mm": {"type": "array", "items": {"type": "number"}, "minItems": 6, "maxItems": 6}, "min": v3s("Explicit min corner mm"), "size": v3s("Explicit size mm"), "name": {"type": "string"}}), &[]),
        t("remove_load", "Remove a support/load by id (ids are shown in get_model).", json!({"id": {"type": "integer"}}), &["id"]),
        t("clear_loads", "Remove all supports and loads.", json!({}), &[]),
        t(
            "set_mesh",
            "Set the element size in mm (omit for automatic) and generate the mesh. Local refinement (FE analyses; CFD/full-wave stay uniform): refinements=[{faces:['Body.face'], size_mm}] or [{body:'Name', size_mm}] build a 2:1-balanced octree finer where asked; feature_refinement=true refines small holes/curved/thin features automatically; adaptive_passes=1..8 re-solves, refining where the Zienkiewicz-Zhu error is high until it falls below adaptive_error_pct (default 2 %). max_levels (1..5, default 3) caps the octree depth. Contact pairs and bolt pretension use the uniform mesh.",
            json!({
                "element_size_mm": {"type": "number"},
                "local_refinement": {"type": "boolean"},
                "feature_refinement": {"type": "boolean"},
                "max_levels": {"type": "integer"},
                "refinements": {"type": "array", "items": {"type": "object", "properties": {"body": {"type": "string"}, "faces": {"type": "array", "items": {"type": "string"}}, "size_mm": {"type": "number"}}, "required": ["size_mm"]}},
                "adaptive_passes": {"type": "integer"},
                "adaptive_error_pct": {"type": "number"}
            }),
            &[],
        ),
        t("solve", "Mesh (if needed) and solve the current analysis. Returns min/max of every result, reactions and modal frequencies.", json!({}), &[]),
        t("set_motor", "Describe a three-phase motor with permanent magnets and switch to the motor analysis: torque, cogging, ripple, back-EMF, inductance, copper and iron loss with saturating steel, a warning when magnets would lose magnetisation, and with housing_resistance the temperatures of winding and magnets, how they rise over time, the time until the winding's limit, the current and torque it stands for good, and the peaks of a repeated work cycle (round motors only). Round motors are solved as a 2D section, with magnets on the surface or buried (flat, V); best_angle finds the current angle of most torque. Flat motors (flux: axial) are solved as rings side by side: the field lost at the inner and outer edges is left out, so voltage and torque come out up to about 10 % high. The first call starts from a 12-slot, 10-pole example; give only what differs. Lengths in mm. In studies every number is a parameter 'motor.<field>', with responses such as 'quantity:Average torque', 'quantity:Cogging torque', 'quantity:Hottest winding spot', 'quantity:Continuous torque', 'quantity:Demagnetisation reserve', mass. For motors you design; for bought ones use the datasheet.", motor_props(), &[]),
        t("design_gears", "Straight-toothed gears by numbers, without a 3D model: ratio, size, mass, efficiency, root stress (ISO 6336 method), contact pressure and safeties. type spur (teeth = [pinion, gear]), planetary (teeth = [sun, planet], ring fixed, carrier out) or bought (harmonic, cycloidal and others by datasheet numbers). Torque and speed are those of the slow output. In simcraft run, use it under 'post' and check its quantities by name.", json!({
            "type": {"type": "string", "enum": ["spur", "planetary", "bought"]}, "torque": {"type": "number", "description": "output torque, N·m"}, "speed_rpm": {"type": "number", "description": "output speed"},
            "cycle": {"type": "array", "description": "instead of torque and speed: stages that repeat", "items": {"type": "object", "properties": {"seconds": {"type": "number"}, "torque": {"type": "number"}, "speed_rpm": {"type": "number"}}, "required": ["seconds", "torque", "speed_rpm"]}},
            "module": {"type": "number", "description": "mm; pitch diameter = module × teeth"}, "teeth": {"type": "array", "items": {"type": "integer"}, "description": "[pinion, gear] or [sun, planet]"}, "shift": {"type": "array", "items": {"type": "number"}, "description": "profile shift of both gears in modules (spur)"},
            "width": {"type": "number", "description": "face width, mm"}, "planets": {"type": "integer", "description": "default 3"}, "materials": {"type": "array", "items": {"type": "string"}, "description": "one, or one for each gear (planetary: sun, planet, ring)"},
            "bending_limit_mpa": {"type": "array", "items": {"type": "number"}, "description": "what the tooth roots stand for good; estimated from the material when missing"}, "contact_limit_mpa": {"type": "array", "items": {"type": "number"}, "description": "what the flanks stand for good; estimated for steel only"},
            "load_factor": {"type": "number", "description": "shocks, dynamics and uneven contact (default 1.5)"}, "friction": {"type": "number", "description": "in the teeth (default 0.07, plastics 0.2)"}, "bore": {"type": "array", "items": {"type": "number"}, "description": "bore diameters, mm"},
            "ratio": {"type": "number", "description": "bought: ratio"}, "rated_torque": {"type": "number", "description": "bought: output torque it stands for its rated life, N·m"}, "peak_torque": {"type": "number", "description": "bought: for a moment"}, "efficiency_pct": {"type": "number"}, "mass_kg": {"type": "number"}, "max_input_rpm": {"type": "number"},
            "rated_life_h": {"type": "number"}, "rated_speed_rpm": {"type": "number", "description": "bought: input speed of the rated life"}, "life_exponent": {"type": "number", "description": "bought: 3 harmonic (default), 10/3 cycloidal"}, "stl_folder": {"type": "string", "description": "also write each gear as STL into this folder"}
        }), &[]),
        t("design_joint", "Find motor, gears and size for the work of a robot joint. Searches thousands of motors (or your bought ones), wound for the voltage, behind spur or planetary gears, keeps the best trade-offs of mass, winding temperature and efficiency, and solves each offered motor again finely with the whole cycle. Takes a few minutes. The quantities are those of the lightest offer; joint_housing builds a housing.", json!({
            "torque": {"type": "number", "description": "at the output, N·m, for ever; or give a cycle"}, "speed_rpm": {"type": "number"},
            "cycle": {"type": "array", "description": "stages that repeat for ever", "items": {"type": "object", "properties": {"seconds": {"type": "number"}, "torque": {"type": "number"}, "speed_rpm": {"type": "number"}}, "required": ["seconds", "torque", "speed_rpm"]}},
            "voltage": {"type": "number", "description": "supply, V DC"}, "max_diameter": {"type": "number", "description": "outside of the housing, mm"}, "max_length": {"type": "number", "description": "mm"}, "max_mass_kg": {"type": "number"},
            "gears": {"type": "array", "items": {"type": "string", "enum": ["none", "spur", "planetary"]}, "description": "allowed types (default all)"}, "gear_material": {"type": "string"}, "gear_safety": {"type": "number", "description": "teeth in bending (default 1.5)"},
            "design_motor": {"type": "boolean", "description": "let SimCraft design motors (default: when no bought ones are given)"},
            "motors": {"type": "array", "description": "bought motors by datasheet", "items": {"type": "object", "properties": {"name": {"type": "string"}, "type": {"type": "string", "enum": ["brushless", "stepper"]}, "mass_kg": {"type": "number"}, "diameter": {"type": "number", "description": "or side, mm"}, "length": {"type": "number"}, "rated_current": {"type": "number", "description": "A; stepper: RMS per phase at its holding torque"}, "resistance": {"type": "number", "description": "Ω between two wires; stepper: one phase"}, "torque_constant": {"type": "number", "description": "brushless, N·m/A"}, "max_rpm": {"type": "number"}, "holding_torque": {"type": "number", "description": "stepper, N·m"}, "inductance_mh": {"type": "number", "description": "stepper, one phase"}, "steps_per_turn": {"type": "number", "description": "stepper (default 200)"}, "run_current": {"type": "number", "description": "stepper: what the driver is set to, A RMS"}, "thermal_resistance": {"type": "number", "description": "winding to air, K/W"}, "max_temperature_c": {"type": "number"}}, "required": ["name", "type", "mass_kg", "diameter", "length", "rated_current", "resistance"]}},
            "max_winding_c": {"type": "number", "description": "default 120"}, "ambient_c": {"type": "number", "description": "default 25"}, "housing_resistance": {"type": "number", "description": "K/W from the housing to the air, when measured"}, "housing_material": {"type": "string"},
            "offers": {"type": "integer", "description": "1 to 8 (default 3)"}, "quality": {"type": "string", "enum": ["fine", "normal", "coarse"], "description": "of the last solve (default fine)"},
            "radial_n": {"type": "number", "description": "load on the output bearing"}, "axial_n": {"type": "number"}, "life_h": {"type": "number", "description": "bearing life (default 10000)"}
        }), &["voltage", "max_diameter", "max_length"]),
        t("joint_housing", "Build the housing of an offer of design_joint as a new model: a solid with rooms for motor, gears and bearing, held at its back (free to expand), loaded by the output torque and bearing load and heated by the motor. Then run topology_optimize with the arguments it returns.", json!({
            "offer": {"type": "integer", "description": "number in the list (default 1)"}, "wall_mm": {"type": "number", "description": "room for the optimiser around motor and gears (default 6)"}, "element_size_mm": {"type": "number", "description": "default a third of the wall"}, "material": {"type": "string"}, "safety_factor": {"type": "number", "description": "default 2"}, "max_temperature_c": {"type": "number", "description": "default: 15 °C above what the surface is expected to reach"}
        }), &[]),
        t("bearing_life", "Life of a rolling bearing from the ratings of its catalogue (ISO 281) and its static safety, for one load or a repeated cycle, also for joints that swing.", json!({
            "type": {"type": "string", "enum": ["ball", "roller"], "description": "ball = deep groove"}, "dynamic_rating_kn": {"type": "number", "description": "C"}, "static_rating_kn": {"type": "number", "description": "C0"}, "f0": {"type": "number", "description": "from the catalogue (default 13)"},
            "radial_n": {"type": "number"}, "axial_n": {"type": "number"}, "speed_rpm": {"type": "number", "description": "with swing_deg: swings to and fro per minute"}, "swing_deg": {"type": "number", "description": "whole angle of a joint that swings"},
            "cycle": {"type": "array", "items": {"type": "object", "properties": {"seconds": {"type": "number"}, "radial_n": {"type": "number"}, "axial_n": {"type": "number"}, "speed_rpm": {"type": "number"}}}},
            "x": {"type": "number", "description": "with y and e: factors of other bearing types"}, "y": {"type": "number"}, "e": {"type": "number"}, "reliability_pct": {"type": "number", "description": "90 (default) to 99"}
        }), &["dynamic_rating_kn", "static_rating_kn"]),
        t("get_results", "Summary of the last solution: min/max with locations, reaction forces / heat flows, natural frequencies.", json!({}), &[]),
        t("probe", "Result values at the node nearest to a point (mm), including radial/hoop/axial stresses around the cylindrical axis.", json!({"point": v3s("[x,y,z] mm"), "mode": {"type": "integer", "description": "1-based mode number for modal"}, "cylindrical_origin": v3s("Origin on cylindrical axis mm (optional)"), "cylindrical_axis": {"description": "'x', 'y', 'z' or [dx,dy,dz] (optional)"}}), &["point"]),
        t("compare_build_directions", "Which way up to print: the lowest safety factor of a printed body for layers across x, y and z, from the stresses of the last structural solve (no new solve: stiffness does not depend on the direction here). Needs a material with strength_along_layers_mpa, such as 'PETG (printed)'. Set the winner with edit_body build_direction.", json!({"body": {"type": "string", "description": "Body to judge (default: every body of such a material)"}, "stress_away_from": {"type": "array", "items": {"type": "string"}, "description": "Faces near which stress is not judged, e.g. a fixed support whose edge concentrates stress"}, "stress_away_mm": {"type": "number", "description": "That distance (default 2 elements)"}}), &[]),
        t("plot_path", "Sample any result field along a straight line segment from 'from' to 'to' [x,y,z] mm, returning sample points, min/max/mean and CSV (optionally written to csv_path).", json!({"from": v3s("Start [x,y,z] mm"), "to": v3s("End [x,y,z] mm"), "field": {"type": "string", "enum": Field::all().iter().map(|f| f.key()).collect::<Vec<_>>()}, "samples": {"type": "integer", "description": "2..=500 points (default 50)"}, "mode": {"type": "integer"}, "cylindrical_origin": v3s("Cylindrical origin mm (optional)"), "cylindrical_axis": {"description": "'x', 'y', 'z' or [dx,dy,dz] (optional)"}, "csv_path": {"type": "string", "description": "optional .csv output file path"}}), &["from", "to"]),
        t("set_display", "Change what the GUI viewport shows (including cylindrical coordinate origin/axis, perspective projection, translucent enclosure walls, and per-body hidden/ghost visibility).", json!({"field": {"type": "string", "enum": Field::all().iter().map(|f| f.key()).collect::<Vec<_>>()}, "show_results": {"type": "boolean"}, "mode": {"type": "integer"}, "deformation_scale": {"description": "number, or \"auto\"; 0 = undeformed, 1 = true scale"}, "show_mesh": {"type": "boolean"}, "dark_mode": {"type": "boolean", "description": "Dark UI and viewport theme"}, "perspective": {"type": "boolean", "description": "Use 3D perspective camera (false = orthographic)"}, "translucent_enclosure": {"type": "boolean", "description": "Render enclosure walls as translucent glass"}, "hidden_bodies": {"type": "array", "items": {"type": "string"}, "description": "Body names to hide in the viewport"}, "ghost_bodies": {"type": "array", "items": {"type": "string"}, "description": "Body names to render as translucent click-through ghost"}, "show_all_bodies": {"type": "boolean", "description": "Clear all hidden and ghost body overrides"}, "section": {"type": "string", "enum": ["off", "x", "y", "z"], "description": "Cut-plane view through the domain (great for fields in air and fluid flow)"}, "section_position": {"type": "number", "description": "0..1 across the domain (default 0.5)"}, "cylindrical_origin": v3s("Origin [x,y,z] mm for radial/hoop/axial stresses (default [0,0,0])"), "cylindrical_axis": {"description": "'x', 'y', 'z' or direction [dx,dy,dz] for cylindrical stresses (default 'z')"}, "view": {"type": "string", "enum": ["iso", "front", "back", "left", "right", "top", "bottom", "iso_back", "fit"]}}), &[]),
        t("render_image", "Render a PNG picture of the model or of a result contour so you can see it.", json!({"field": {"type": "string", "enum": Field::all().iter().map(|f| f.key()).collect::<Vec<_>>()}, "show_results": {"type": "boolean", "description": "false = show geometry with supports/loads"}, "position": {"type": "integer", "description": "Motor section: rotor position, 1 to the number of solved positions"}, "mode": {"type": "integer"}, "view": {"type": "string", "enum": render::VIEWS}, "deformation_scale": {"type": "number"}, "perspective": {"type": "boolean"}, "translucent_enclosure": {"type": "boolean"}, "section": {"type": "string", "enum": ["off", "x", "y", "z"]}, "section_position": {"type": "number"}, "cylindrical_origin": v3s("Cylindrical origin mm (optional)"), "cylindrical_axis": {"description": "'x', 'y', 'z' or [dx,dy,dz] (optional)"}, "width": {"type": "integer"}, "height": {"type": "integer"}}), &[]),
        t("export_vtk", "Write mesh + results to a legacy .vtk file for ParaView.", json!({"path": {"type": "string"}}), &["path"]),
        t("save_project", "Save the project (.simcraft JSON).", json!({"path": {"type": "string"}}), &[]),
        t("open_project", "Open a .simcraft project.", json!({"path": {"type": "string"}}), &["path"]),
        t("screenshot_gui", "Screenshot of the whole SimCraft window (ribbon, browser, viewport) when the GUI is open.", json!({}), &[]),
        t("link_cad", "Tie the imported STEP part to what builds it, so that studies can vary its own dimensions: a build script with its parameter file (run by FreeCAD, or by 'command'), or a FreeCAD document (.FCStd: spreadsheet aliases, VarSets, named sketch constraints, feature lengths). Every number becomes a study parameter 'cad.<name>'. Each design is built in a copy; the source is never changed, and loads stay on their faces. Checks first that the source still builds the imported file. A document needs no STEP import before: its part is added to the model. Scripts need SimCraft to be started with --allow-scripts.", json!({"path": {"type": "string", "description": "build script (e.g. cad/src/build.py) or FreeCAD document"}, "params": {"type": "string", "description": "script only: JSON or YAML file with its numbers"}, "folder": {"type": "string", "description": "folder copied for each design (default: the smallest one holding script, parameters and STEP file)"}, "command": {"type": "array", "items": {"type": "string"}, "description": "program to run instead of FreeCAD, e.g. [\"python3\", \"{source}\"]; {source}, {params} and {folder} are filled in"}, "object": {"type": "string", "description": "document only: the object to use, when it has several solids"}, "step": {"type": "string", "description": "document only: STEP file to write when no STEP part was imported (default: next to the document)"}, "name": {"type": "string", "description": "document only: name of the added body"}, "material": mat, "timeout_s": {"type": "number", "description": "longest time for one build, default 120"}}), &["path"]),
        t("unlink_cad", "Remove the link made by link_cad; the part keeps its shape.", json!({}), &[]),
        t("list_parameter_targets", "Numbers in the current model that studies can vary (e.g. Bracket.size.z, Hole.radius, load2.vector.z, element_size) with current values, plus suggested responses.", json!({}), &[]),
        t("run_parameter_study", "Sweep parameters (full grid, or Latin hypercube with 'samples') and tabulate responses such as mass, max:von_mises, min:safety_factor, frequency:1.", json!({"parameters": {"type": "array", "items": {"type": "object", "properties": {"target": {"type": "string"}, "min": {"type": "number"}, "max": {"type": "number"}, "round_to": {"type": "number", "description": "only use multiples of this, e.g. 0.5 (mm) or 1 for a count"}, "steps": {"type": "integer"}}, "required": ["target", "min", "max"]}}, "responses": {"type": "array", "items": {"type": "string"}}, "samples": {"type": "integer", "description": "Latin-hypercube sample count instead of a grid"}, "seed": {"type": "integer", "description": "random seed of the sampled designs (default 0)"}}), &["parameters", "responses"]),
        t("make_test_kit", "Write a kit for testing your own prints: three STL bars that lie as they must be printed (flat, on edge, upright), a guide for breaking them with a hanging scale, and a warm-up log for a motor. Then record_test and fit_to_tests.", json!({"folder": {"type": "string"}}), &["folder"]),
        t("record_test", "Add a measurement of a real part to a file of tests, with the model that was tested. Give 'bar' for a bar of the test kit; without it the open model is the tested one (its loads as in the test). A break force on the open model is compared with its total force times the lowest safety factor, so keep supports and loads away from the critical spot.", json!({"path": {"type": "string", "description": "file with the tests (.json); made when missing"}, "value": {"type": "number", "description": "measured number, more than 0"}, "quantity": {"type": "string", "description": "break_force (default), deflection, temperature, or a study response such as frequency:1"}, "unit": {"type": "string", "enum": ["N", "kN", "kg", "g", "mm", "°C", "Hz"]}, "uncertainty": {"type": "number", "description": "one standard deviation of the reading, same unit"}, "material": {"type": "string", "description": "material in SimCraft it was printed in, e.g. 'PETG (printed)'"}, "bar": {"type": "object", "properties": {"direction": {"type": "string", "enum": crate::tested::DIRECTIONS}, "width": {"type": "number"}, "thickness": {"type": "number"}, "span": {"type": "number"}}, "required": ["direction"], "description": "bar of the kit on two supports; width 10, thickness 4 and span 64 mm unless given"}, "force_n": {"type": "number", "description": "deflection of a bar: the force it was measured at; break force of the open model: its total force when the loads do not tell"}, "id": {"type": "string"}, "date": {"type": "string"}, "printer": {"type": "string"}, "filament": {"type": "string"}, "note": {"type": "string"}}), &["path", "value"]),
        t("fit_to_tests", "Correct a material by real tests: factors on stiffness, strength along and between layers, and cooling; from 8 tests up also an effect of the shape. Every test is predicted by a fit that has not seen it, and only a correction that does better there than SimCraft without it is accepted. Makes a new material '<base> (tested)'; later solves with it show the range to expect 90 % of the time. Tests far off all others are named and left out. Cooling is only reported.", json!({"path": {"type": "string"}, "material": {"type": "string", "description": "the base material (default: the one of the tests)"}, "name": {"type": "string", "description": "name of the new material"}}), &["path"]),
        t("suggest_test", "Which test to do next: of the kit's bars and the open model, the one that narrows the uncertain strengths and stiffness most.", json!({"path": {"type": "string", "description": "file with the tests so far (may be missing)"}, "material": {"type": "string"}}), &["path"]),
        t("mesh_convergence", "Mesh-convergence assistant: solve at h, h/1.4 and h/2, Richardson-extrapolate chosen responses, report discretisation error and element size needed for target accuracy.", json!({"responses": {"type": "array", "items": {"type": "string"}, "description": "responses to check (default suggested physics responses)"}, "base_element_size_mm": {"type": "number", "description": "coarsest element size h mm (default current mesh size)"}, "target_error_pct": {"type": "number", "description": "target discretisation error % (default 1.0)"}}), &[]),
        t("surrogate_optimize", "Bayesian optimisation with surrogates: Gaussian-process response surfaces of the objective and constraints choose each next design (expected improvement × probability of meeting the constraints), and every proposal is verified with a real solve — usually finds the optimum in far fewer solves than optimize_design. Reuses the current study's designs when the parameters match.", json!({"parameters": {"type": "array", "items": {"type": "object", "properties": {"target": {"type": "string"}, "min": {"type": "number"}, "max": {"type": "number"}, "round_to": {"type": "number", "description": "only use multiples of this, e.g. 0.5 (mm) or 1 for a count"}}, "required": ["target", "min", "max"]}}, "objective": {"type": "object", "properties": {"response": {"type": "string"}, "goal": {"type": "string", "enum": ["minimize", "maximize"]}}, "required": ["response"]}, "constraints": {"type": "array", "items": {"type": "object", "properties": {"response": {"type": "string"}, "op": {"type": "string", "enum": ["<=", ">="]}, "value": {"type": "number"}}, "required": ["response", "op", "value"]}}, "max_solves": {"type": "integer", "description": "real solves allowed (default 12)"}, "reuse": {"type": "boolean", "description": "reuse matching designs of the current study (default true)"}, "seed": {"type": "integer", "description": "random seed of the sampled designs (default 0)"}}), &["parameters", "objective"]),
        t("fit_surrogate", "Fit Gaussian-process response surfaces to the current study's designs and report their quality (leave-one-out RMSE and Q²) and which parameters drive each response.", json!({}), &[]),
        t("predict_surrogate", "Instant what-if: estimate every study response at new parameter values from the surrogate (with ±2σ uncertainty), without solving. Labelled 'not verified'; confirm with apply_design {values} + solve.", json!({"values": {"type": "object", "additionalProperties": {"type": "number"}, "description": "{parameter target: value}; missing parameters use the middle of their range"}}), &["values"]),
        t("optimize_design", "Find parameter values that minimise or maximise a response subject to constraints, e.g. minimise mass with min:safety_factor >= 2. Latin-hypercube exploration + bounded Nelder-Mead. Use apply_design to adopt the result.", json!({"parameters": {"type": "array", "items": {"type": "object", "properties": {"target": {"type": "string"}, "min": {"type": "number"}, "max": {"type": "number"}, "round_to": {"type": "number", "description": "only use multiples of this, e.g. 0.5 (mm) or 1 for a count"}}, "required": ["target", "min", "max"]}}, "objective": {"type": "object", "properties": {"response": {"type": "string"}, "goal": {"type": "string", "enum": ["minimize", "maximize"]}}, "required": ["response"]}, "constraints": {"type": "array", "items": {"type": "object", "properties": {"response": {"type": "string"}, "op": {"type": "string", "enum": ["<=", ">="]}, "value": {"type": "number"}}, "required": ["response", "op", "value"]}}, "max_evaluations": {"type": "integer", "description": "default 30"}, "seed": {"type": "integer", "description": "random seed of the sampled designs (default 0)"}}), &["parameters", "objective"]),
        t("topology_optimize", "SIMP topology optimization of the current Static Structural, Thermal Stress or Steady Thermal setup. Without limits: the stiffest material layout (Steady Thermal: the best heat path) at the given volume fraction. With limits: the lightest shape that meets them. Elements under loads/supports and bodies that make heat stay solid. Loads can be split into cases (the loads' 'case'): the shape must work in each. The finished shape is solved again on its own mesh and every limit is judged on that ('limits' in the answer, with 'met'). The design space comes from the bodies' roles: design (may be removed), keep (always solid), keep_out (always empty, with clearance_mm), start (where the first material goes). Reports mass, connected pieces and whether each region was respected. Shows the density field and exports the shape as an STL, and with 'step' as a STEP solid.", json!({"volume_fraction": {"type": "number", "description": "fraction to keep of the material that may be removed; keep regions come on top (default 0.4). Not together with limits"}, "iterations": {"type": "integer", "description": "default 40, with limits or manufacturing 80 (with limits plus up to 60 to correct the shape after checking it)"}, "load_cases": {"type": "array", "items": {"type": "object", "properties": {"name": {"type": "string"}, "weight": {"type": "number", "description": "importance when looking for the stiffest shape (default 1)"}, "temperature_c": {"type": "number", "description": "uniform part temperature in this case (Static Structural)"}}, "required": ["name"]}, "description": "Weights and temperatures of load cases; only needed to change a default"}, "limits": {"type": "object", "properties": {"stress_mpa": {"type": "number", "description": "highest von Mises stress"}, "safety_factor": {"type": "number", "description": "instead of stress_mpa: yield strength / stress, per material"}, "stress_away_from": {"type": "array", "items": {"type": "string"}, "description": "faces near which stress is not judged (corners of a fixed support, where stress grows without end as elements shrink)"}, "stress_away_mm": {"type": "number", "description": "how near (default 2 elements)"}, "displacement": {"type": "array", "items": {"type": "object", "properties": {"faces": {"type": "array", "items": {"type": "string"}}, "max_mm": {"type": "number"}, "direction": {"description": "x, y, z or a vector: only movement along it (default: total movement)"}}, "required": ["faces", "max_mm"]}, "description": "largest movement of faces; the elements at these faces stay"}, "frequency_hz": {"type": "number", "description": "lowest allowed first natural frequency"}, "buckling_factor": {"type": "number", "description": "how many times each case's loads the part must take before it buckles, e.g. 3 (Static Structural, Thermal Stress). Matters for thin parts under compression; adds about as much time as a second solve per step"}, "temperature_c": {"type": "number", "description": "highest temperature (Steady Thermal, Thermal Stress)"}}, "description": "Every limit holds in every load case. Finds the lightest shape that meets them"}, "filter_radius_mm": {"type": "number", "description": "default 1.6 × element size (with a lattice at least half a cell)"}, "lattice": {"type": "object", "properties": {"cell_mm": {"type": "number", "description": "size of one gyroid cell (default 8)"}, "skin_mm": {"type": "number", "description": "thickness of the solid skin (default 1.2)"}, "min_wall_mm": {"type": "number", "description": "thinnest lattice wall the printer makes; sets the lowest density (default 0.8)"}, "max_density": {"type": "number", "description": "densest lattice, up to 0.8 (default 0.6)"}, "graded": {"type": "boolean", "description": "denser where the load is high (default true); false: the same everywhere"}, "openings": {"type": "object", "properties": {"faces": {"type": "array", "items": {"type": "string"}}, "diameter_mm": {"type": "number", "description": "default 5"}}, "required": ["faces"], "description": "one hole is drilled into each of these faces to let powder out"}}, "description": "Instead of removing material from the outside: the outer shape stays, with a solid skin and a gyroid lattice inside, for printing (process fdm, sls or none; no step). Give {} for the defaults. volume_fraction is then the share of the whole solid part's weight (default: the middle of what is possible). The part must be thick, at least two cells between the skins. Stress is judged at its peak in the walls. Writes one closed STL and beside it a .section.png picture of a cut"}, "export_path": {"type": "string"}, "step": {"type": "boolean", "description": "also write the shape as a CAD solid for FreeCAD and others: a .step file next to the STL. Original flat faces and whole holes stay exact, extruded and sheet shapes get outlines of lines and arcs. The file is read back and solved again ('STEP: …' in the answer)"}, "manufacturing": {"type": "object", "properties": {"process": {"type": "string", "enum": ["fdm", "sls", "milling", "extrusion", "sheet"], "description": "fdm: printed layer by layer, nothing overhangs too far. sls: powder bed, no enclosed cavities. milling: a tool reaches all empty space. extrusion: one profile along an axis. sheet: one flat cut sheet (no bends)"}, "min_member_mm": {"type": "number", "description": "thinnest wall or strut (needs elements of half this size)"}, "max_member_mm": {"type": "number", "description": "thickest wall or strut, not counting keep regions"}, "direction": {"type": "string", "description": "fdm: from the bed upwards, \"+z\" (default), \"-z\", \"+x\", …"}, "max_overhang_deg": {"type": "number", "description": "fdm: largest overhang from the vertical (default 45; held to 27, 35, 45, 55 or 63)"}, "directions": {"type": "array", "items": {"type": "string"}, "description": "milling: the sides the tool comes from, e.g. [\"+z\", \"-z\"]"}, "tool_diameter_mm": {"type": "number", "description": "milling: smallest tool, so no pocket or inner corner is tighter (default: one element)"}, "axis": {"type": "string", "enum": ["x", "y", "z"], "description": "extrusion: along the profile; sheet: across its thickness"}, "thickness_mm": {"type": "number", "description": "sheet: a whole number of elements"}, "at_mm": {"type": "number", "description": "sheet: position of its lower face (default: where the loads are)"}}, "description": "How the part will be made. The optimiser only looks for shapes that can be made this way, and the finished shape is measured against each rule (in 'limits', with 'met')"}, "keep_faces": {"type": "array", "items": {"type": "string"}, "description": "Faces with a solid layer behind them (bearing seats, mating faces)"}, "keep_depth_mm": {"type": "number", "description": "Thickness of that layer (default 2 elements)"}, "mirror": {"type": "array", "items": {"type": "object", "properties": {"axis": {"type": "string", "enum": ["x", "y", "z"]}, "at": {"type": "number"}}, "required": ["axis", "at"]}, "description": "Mirror planes, at most one per axis, e.g. [{\"axis\": \"y\", \"at\": 30}]"}, "repeat": {"type": "object", "properties": {"axis": {"type": "string", "enum": ["x", "y", "z"]}, "center": v3s("A point on the axis, mm"), "count": {"type": "integer"}}, "required": ["axis", "center", "count"], "description": "Equal copies around an axis (not together with mirror). Exact for 2 and 4 when the elements line up, otherwise to within an element."}}), &[]),
        t("pcb_check", "Every check of a whole KiCad board in one go, without any input: power, supply noise, signals (impedance and crosstalk), radiated emissions and eye diagrams. Gives all problems in one list, worst first, each with its place, how many times it is past its limit, whether it rests on a guess, and the check it comes from. Start here when asked whether a board is all right; then use the tool named with a problem for the details, and its map. All inputs are estimated and marked; correct them in 'power', 'supply', 'signals', 'emissions' and 'eyes', from datasheets or by asking the user. A check that cannot run says why and does not stop the others.", json!({
            "path": {"type": "string", "description": ".kicad_pcb file (default: the board in the model)"},
            "power": {"type": "object", "description": "what pcb_power takes"}, "supply": {"type": "object", "description": "what pcb_supply takes"},
            "signals": {"type": "object", "description": "what pcb_signals takes; its edges and swings hold for emissions and eyes too"},
            "emissions": {"type": "object", "description": "what pcb_emissions takes"}, "eyes": {"type": "object", "description": "what pcb_eyes takes"}
        }), &[]),
        t("pcb_check_map", "Picture of the last pcb_check: the board with all problems numbered as in its answer, those to fix in red.", json!({
            "layer": {"type": "string", "description": "copper to show under them, e.g. F.Cu (default: the top)"}, "width": {"type": "number"}, "height": {"type": "number"}
        }), &[]),
        t("pcb_rails", "The supply rails of a KiCad board, to fill pcb_power from: each with its voltage by name, a likely source (and the regulator behind an inductor), the parts that may draw current, and the ground net. Each part has an estimated current ('amps') with where it is 'from': circuit (resistors and LEDs), datasheet (a part SimCraft knows), guess (by kind or size), unknown (needs the user: connectors, motor drivers, transistors). Improve the guesses by looking the part up in its datasheet, and ask the user about the unknown ones. Uses the imported board unless 'path' is given.", json!({"path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"}}), &[]),
        t("pcb_power", "Power check of a whole KiCad board: all rails with all their loads at once, the shared ground they return through, and the board's temperature from copper loss and parts. Gives the voltage that reaches each part, the drop in the rail and in the ground, the weak spots (thin tracks, crowded vias, parts below the limit) with what to change, and temperatures. Direct current only. See pcb_rails for rails and parts, and pcb_power_map for pictures.", json!({
            "path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"},
            "rails": {"type": "array", "description": "left out: those of the last check, which the project keeps, or else all rails that can be told from the board, with estimated currents", "items": {"type": "object", "properties": {
                "net": {"type": "string"}, "volts": {"type": "number", "description": "default: from the net's name, e.g. +3V3"},
                "source": {"type": "string", "description": "part that feeds the rail (J1), or one pad of it (J1.1)"},
                "regulator": {"type": "string", "description": "the part the ground current returns to, when the source has no ground pad: the chip behind an inductor, the connector behind a fuse"},
                "efficiency": {"type": "number", "description": "of a switching regulator, 0 to 1; left out: linear, draws the current it gives"},
                "loads": {"type": "array", "items": {"type": "object", "properties": {"part": {"type": "string"}, "amps": {"type": "number", "description": "leave out for a regulator that feeds another of the rails (worked out from there) or to have it estimated"}, "estimate": {"type": "string", "description": "says that amps is an estimate, and where it comes from"}}, "required": ["part"]}}
            }, "required": ["net", "source", "loads"]}},
            "ground": {"type": "string", "description": "net of the return current (default: found by its name)"},
            "ambient_c": {"type": "number", "description": "surroundings (default 25)"}, "copper_c": {"type": "number", "description": "copper temperature for its resistance (default: the surroundings)"},
            "film": {"type": "number", "description": "heat taken off each side, W/m²K (default 10: still air with radiation; 25 to 50 with a fan)"},
            "max_drop_percent": {"type": "number", "description": "drop, there and back, that is still fine (default 5)"},
            "heat_w": {"type": "object", "additionalProperties": {"type": "number"}, "description": "heat of parts in W by reference, in place of voltage times current (for parts that pass power on, such as motor drivers)"}
        }), &[]),
        t("pcb_power_map", "Picture of the last pcb_power: the board seen from above with the copper of one layer coloured by voltage lost, current density or temperature, and the weak spots numbered.", json!({
            "show": {"type": "string", "enum": ["voltage", "current", "heat"], "description": "default voltage"}, "layer": {"type": "string", "description": "e.g. F.Cu (default: the one with most current)"},
            "width": {"type": "number"}, "height": {"type": "number"}
        }), &[]),
        t("pcb_signals", "Signal check of a whole KiCad board, without ports or any input: the impedance of every signal track (of differential pairs between their tracks) and the crosstalk between neighbours, from cross-sections of the board's own copper and stack-up. What each net is (USB, HDMI, Ethernet, memory, ordinary logic …), the impedance it wants, its edge time and swing are estimated from names and chip supplies and marked ('estimated'); correct them in 'nets', from datasheets or by asking the user. Gives weak spots with what to change (track width, distance). Lists the 40 most telling nets, and always those named in 'nets'. No vias, connectors, losses or drivers. See pcb_signals_map for pictures.", json!({
            "path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"},
            "nets": {"type": "object", "additionalProperties": {"type": "object", "properties": {"target_ohm": {"type": "number", "description": "wanted impedance; of a pair between its tracks"}, "rise_ns": {"type": "number", "description": "time of its edges"}, "volts": {"type": "number", "description": "swing of one track"}}}, "description": "what is known better than the estimates, by net name (one net of a pair is enough); {} just lists the net. Replaces the 'nets' given before"},
            "rise_ns": {"type": "number", "description": "edge time of ordinary logic (default 1)"},
            "max_noise_percent": {"type": "number", "description": "crosstalk that is still fine, of the swing (default 10)"},
            "tolerance_percent": {"type": "number", "description": "how far an impedance may be off its target (default 10)"},
            "outer_gap_mm": {"type": "number", "description": "insulation under the outer copper layers, in place of the file's: to try a maker's stack-up; null: the file's again"}
        }), &[]),
        t("pcb_signals_map", "Picture of the last pcb_signals: the tracks of one layer coloured by impedance or crosstalk, with the weak spots numbered.", json!({
            "show": {"type": "string", "enum": ["impedance", "crosstalk"], "description": "default impedance"}, "layer": {"type": "string", "description": "e.g. F.Cu (default: the one with most signal tracks)"},
            "width": {"type": "number"}, "height": {"type": "number"}
        }), &[]),
        t("pcb_supply", "Supply noise check of a whole KiCad board, without any input: how steady the capacitors keep the voltage at every chip when its current jumps. For each chip and supply the impedance over frequency at its pins, from the capacitors (value, resistance, inductance, loss under voltage), the board's own copper over its ground, and what feeds the supply. Capacitor parasitics, each chip's current and the regulators are estimated and marked; correct them in 'caps', 'amps' and 'rails', from datasheets or by asking the user. Currents typed for pcb_power are used too. Gives weak spots with the capacitor that would mend them. See pcb_supply_map for pictures.", json!({
            "path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"},
            "amps": {"type": "object", "additionalProperties": {"type": "object", "additionalProperties": {"type": "number"}}, "description": "known currents, {\"+3V3\": {\"U1\": 0.2}}; 0 leaves a chip out. Replaces the 'amps' given before"},
            "caps": {"type": "object", "additionalProperties": {"type": "object", "properties": {"uf": {"type": "number", "description": "µF that are left under its voltage"}, "mohm": {"type": "number", "description": "series resistance"}, "nh": {"type": "number", "description": "series inductance of the part itself"}}}, "description": "what is known better about capacitors, by reference. Replaces the 'caps' given before"},
            "rails": {"type": "object", "additionalProperties": {"type": "object", "properties": {"volts": {"type": "number"}, "feed_mohm": {"type": "number"}, "feed_nh": {"type": "number", "description": "resistance and inductance of the regulator, cable or filter that feeds the supply"}}}, "description": "by net name. Replaces the 'rails' given before"},
            "ripple_percent": {"type": "number", "description": "noise that is still fine, of the supply (default 5)"},
            "step_percent": {"type": "number", "description": "share of a chip's current that jumps at once (default 50)"},
            "top_mhz": {"type": "number", "description": "up to where the board must hold the supply; above, the chips do it themselves (default 50)"},
            "outer_gap_mm": {"type": "number", "description": "insulation under the outer copper layers, in place of the file's; null: the file's again"}
        }), &[]),
        t("pcb_supply_map", "Picture of the last pcb_supply: the board with the chips coloured by their supply noise and the weak spots numbered; or, with 'part', the impedance over frequency that this chip sees.", json!({
            "part": {"type": "string", "description": "a chip, for its curve"}, "net": {"type": "string", "description": "one supply only"}, "layer": {"type": "string", "description": "e.g. F.Cu (default: the one with most supply copper)"},
            "width": {"type": "number"}, "height": {"type": "number"}
        }), &[]),
        t("pcb_emissions", "Radiated emissions check (EMI) of a whole KiCad board, without any input: what its signals radiate by themselves and through the cables on it, from 30 MHz to 1 GHz at 3 m, against the stricter of FCC part 15 and CISPR 32. For each signal its spectrum, from how often it switches, its edges and its swing, how much of its track sees the outside, and by which way it gets out: its track, the board, a cable that the board drives, or because it or a neighbour leaves on a cable without a shield. Rates, edges, swings and cables are estimated and marked; correct them in 'nets' and 'cables', from datasheets or by asking the user. Edges and swings typed for pcb_signals are used too. An estimate for finding weak spots, not a test. See pcb_emissions_map for pictures.", json!({
            "path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"},
            "nets": {"type": "object", "additionalProperties": {"type": "object", "properties": {"mhz": {"type": "number", "description": "frequency of a clock in MHz, or Mbit/s of data; 0: it does not switch"}, "clock": {"type": "boolean", "description": "regular like a clock, or data"}, "rise_ns": {"type": "number", "description": "time of an edge"}, "volts": {"type": "number", "description": "swing of one track"}}}, "description": "what is known better, by net; one half of a pair stands for both. Replaces the 'nets' given before"},
            "cables": {"type": "object", "additionalProperties": {"type": "object", "properties": {"attached": {"type": "boolean"}, "length_m": {"type": "number"}, "shielded": {"type": "boolean", "description": "all its wires lie in a shield joined to the board's ground"}, "ferrite_ohm": {"type": "number", "description": "impedance of a ferrite core around it"}}}, "description": "by connector, {\"J1\": {\"attached\": true, \"length_m\": 1}}. Replaces the 'cables' given before"},
            "rise_ns": {"type": "number", "description": "edge of ordinary logic (default 1)"},
            "class": {"type": "string", "enum": ["A", "B"], "description": "limits: B for homes (default), A for industry"},
            "outer_gap_mm": {"type": "number", "description": "insulation under the outer copper layers, in place of the file's; null: the file's again"}
        }), &[]),
        t("pcb_emissions_map", "Picture of the last pcb_emissions: a layer with the tracks coloured by how near their signals are to the limit, connectors with a cable outlined and the weak spots numbered; or, with 'net' or show 'spectrum', the field over frequency with the limit.", json!({
            "show": {"type": "string", "enum": ["board", "spectrum"], "description": "default board"}, "net": {"type": "string", "description": "a signal, for its spectrum"}, "layer": {"type": "string", "description": "e.g. F.Cu (default: the one with most signal tracks)"},
            "width": {"type": "number"}, "height": {"type": "number"}
        }), &[]),
        t("pcb_eyes", "Eye diagrams of the fast signals of a whole KiCad board (USB, HDMI, PCI Express, MIPI, memory, fast logic), without any input: does each one arrive open at the far end of its tracks? Every fast net or pair is followed from the chip that drives it to the chip or connector at its other end, through capacitors, small resistors and chokes in series, with track impedance and losses, vias with their open ends, pads, protection parts, branches, unequal lengths, crosstalk and jitter. For each: height and width of the eye of the worst pattern, what the receiver needs, and what closes the eye most. Rates, edges, swings, drivers, receivers and needs are estimated and marked; correct them in 'nets', from datasheets or by asking the user. Edges and swings typed for pcb_signals are used too. No cables, chip packages or equalisers. See pcb_eyes_map for pictures.", json!({
            "path": {"type": "string", "description": ".kicad_pcb (default: the imported board)"},
            "nets": {"type": "object", "additionalProperties": {"type": "object", "properties": {"mbps": {"type": "number", "description": "bits per second in Mbit/s (a clock: twice its MHz); 0: leave it out. Also makes a slower net be looked at"}, "rise_ns": {"type": "number", "description": "edge, 10 to 90 %"}, "volts": {"type": "number", "description": "swing of one track"}, "driver_ohm": {"type": "number", "description": "source resistance of each track"}, "receiver_ohm": {"type": "number", "description": "termination of each track (half of that between a pair); 0: none"}, "receiver_pf": {"type": "number"}, "need_mv": {"type": "number", "description": "eye height that the receiver needs, top to bottom"}, "need_ui": {"type": "number", "description": "eye width that it needs, as a share of the bit"}, "jitter_ui": {"type": "number", "description": "of the driver, peak to peak, as a share of the bit (default 0.1)"}, "from": {"type": "string", "description": "part that drives"}, "to": {"type": "string", "description": "part that receives"}}}, "description": "what is known better, by net; one half of a pair stands for both. Replaces the 'nets' given before"},
            "rise_ns": {"type": "number", "description": "edge of ordinary logic (default 1)"},
            "loss_tangent": {"type": "number", "description": "of the insulation, in place of the file's; null: the file's again"},
            "outer_gap_mm": {"type": "number", "description": "insulation under the outer copper layers, in place of the file's; null: the file's again"}
        }), &[]),
        t("pcb_eyes_map", "Picture of the last pcb_eyes: with 'net' the eye diagram of one signal, else one layer with its tracks coloured by how open their eyes are.", json!({
            "net": {"type": "string", "description": "a signal, for its eye"}, "layer": {"type": "string", "description": "e.g. F.Cu (default: the one with most fast tracks)"},
            "width": {"type": "number"}, "height": {"type": "number"}
        }), &[]),
        t("board_bending", "How a circuit board bends from uneven copper when its temperature changes. A layered plate on the imported board's outline: every cell has the real copper coverage of each layer at its real height. Gives bow and twist in % (IPC-TM-650 2.4.22; 0.75 % is the usual limit for boards with surface-mount parts) and how far the board is out of flat. The board lies free; parts ride along.", json!({
            "from_c": {"type": "number", "description": "°C where the board is flat and free of stress (default 150, about the laminate's glass transition)"}, "to_c": {"type": "number", "description": "°C of the board now, e.g. 20 (default), 85 in use or 245 in reflow"},
            "top_minus_bottom_c": {"type": "number", "description": "how much warmer the top is than the bottom (default 0)"},
            "temperatures": {"type": "string", "enum": ["even", "solution"], "description": "even (default): to_c everywhere; solution: from the thermal solution on show"},
            "cell_mm": {"type": "number", "description": "cell size of the plate (default: about 5000 cells)"}, "body": {"type": "string", "description": "the board, if there are several"}
        }), &[]),
        t("print_warp", "How a printed plastic part warps. Builds the mesh up layer by layer along the body's build_direction (default +z): each layer turns solid hot and shrinks onto the colder part below while the bed holds it; then the part cools and is let go. Gives the corner lift, the shrinkage and the pull of the bed, and can write the shape bent the other way as STL. Elastic and approximate until a measured lift is given. Loads and supports of the model are not used.", json!({
            "solid_c": {"type": "number", "description": "°C where the plastic turns solid (default by the material's name: PLA 60, PETG 80, ASA 100, ABS 105, PC 145, nylon 150)"},
            "bed_c": {"type": "number", "description": "bed °C (default by the material's name)"}, "chamber_c": {"type": "number", "description": "air around the part while printing, °C (default 25)"}, "room_c": {"type": "number", "description": "°C after cooling (default 20)"},
            "bed": {"type": "string", "enum": ["held", "free"], "description": "held (default): the part sticks to the bed until it is cold; free: nothing holds it"},
            "scale": {"type": "number", "description": "factor on the shrinkage from a measured part (default 1)"}, "measured_lift_mm": {"type": "number", "description": "measured corner lift of this part: answers with the factor to use as scale"},
            "layer_mm": {"type": "number", "description": "thickness of the printed layers (default 0.2); computed layers are thicker and the answer is extended to this"},
            "export_path": {"type": "string", "description": ".stl for the shape bent the other way"}, "max_layers": {"type": "number", "description": "most layers to compute (default 60)"}
        }), &[]),
        t("motion_fatigue", "Strength and fatigue of a part whose loads change with time, from forces and moments at its faces (for example from a robot simulation). Solves once for each load component and adds the stresses up for every moment: finds the worst moments, counts the stress cycles at each point (rainflow), judges printed layers along and between, and warns when the motion is fast enough to shake the part. Needs a static structural model with its supports. Other loads of the model act all the time. Shows the worst moment; the fatigue fields are for the whole motion.", json!({
            "path": {"type": "string", "description": ".json as in 'motion', or .csv with columns time, \"<face> Fx\" … \"<face> Mz\", gx, gy, gz"},
            "motion": {"type": "object", "description": "{time: [s], loads: [{faces, point (mm, default face centre), force: [[Fx,Fy,Fz] N per time], moment: [[Mx,My,Mz] N·m per time]}], gravity: [[x,y,z] m/s² per time, gravity less the part's own acceleration]}; what acts on the part, in the model's axes"},
            "places": {"type": "object", "description": "faces for names used in the motion instead of face names, such as {\"hand\": [\"Arm.top\"]}"},
            "repeats": {"type": "number", "description": "how often the motion must repeat (default 1e6)"},
            "correction": {"type": "string", "enum": ["goodman", "gerber", "none"], "description": "for the mean stress (default goodman)"},
            "away_from": {"type": "array", "items": {"type": "string"}, "description": "faces around which the stress is not judged, such as the clamped one"}, "away_mm": {"type": "number", "description": "how far (default two elements)"},
            "check_speed": {"type": "boolean", "description": "compare with the part's natural frequency (default true)"}
        }), &[]),
        t("fatigue_life", "Stress-life (S-N) fatigue of the current stress result: adds Fatigue Life [cycles], Fatigue Damage and Fatigue Safety Factor fields. Static results: the solved load is cycled (fully_reversed, zero_based or stress ratio R) with a mean-stress correction. Harmonic / response spectrum results are amplitudes (fully reversed). Random vibration uses Steinberg's 3-band method over exposure_time_s. S-N data comes from the material (σf', b, endurance limit) or is estimated from the ultimate strength.", json!({"loading": {"type": "string", "enum": ["fully_reversed", "zero_based", "ratio"]}, "ratio": {"type": "number", "description": "stress ratio σmin/σmax for loading=ratio (e.g. 0.1)"}, "correction": {"type": "string", "enum": ["goodman", "gerber", "soderberg", "none"], "description": "mean-stress correction (default goodman)"}, "scale": {"type": "number", "description": "multiplier on the solved stresses (default 1)"}, "design_life": {"type": "number", "description": "required cycles for the safety factor (default 1e6)"}, "exposure_time_s": {"type": "number", "description": "random vibration exposure time in seconds (default 3600)"}}), &[]),
        t("make_report", "Write a self-contained HTML report (model, materials, loads, mesh, rendered views, results, pass/fail checks, study tables and charts). Default check: yield safety factor >= 1.", json!({"path": {"type": "string", "description": "default: next to the project, or ~/SimCraft/report-<time>.html"}, "title": {"type": "string"}, "checks": {"type": "array", "items": {"type": "object", "properties": {"response": {"type": "string"}, "op": {"type": "string", "enum": ["<=", ">="]}, "value": {"type": "number"}}, "required": ["response", "op", "value"]}, "description": "e.g. [{response: 'max:von_mises', op: '<=', value: 150}]"}}), &[]),
        t("explore_outcomes", "Run topology_optimize for every mix of material and process and compare the finished shapes: mass, largest movement, rough cost and machine time, and whether every limit is met. Marks the best trade-offs (Pareto set: no other valid outcome is as good on every goal and better on one). Mixes that fail stay listed with the reason. The mix's material goes to the design bodies and to keep bodies of the same material; other bodies keep theirs. Takes one full optimisation (seconds to minutes) per mix and strictness. The model stays as it is; open_outcome shows one. All other arguments of topology_optimize (limits, load_cases, keep_faces, mirror, repeat, iterations, step, …) hold for every mix. Cost and time compare mixes, they are not quotes: the default rates are guesses in rupees.", json!({"mixes": {"type": "array", "items": {"type": "object", "properties": {"name": {"type": "string"}, "material": {"type": "string"}, "manufacturing": {"type": "object", "description": "as in topology_optimize; its process also decides cost and time"}, "limits": {"type": "object", "description": "laid over the common limits, e.g. {\"safety_factor\": 3} for plastics"}}, "required": ["material"]}}, "limits": {"type": "object", "description": "as in topology_optimize, for every mix"}, "strictness": {"type": "array", "items": {"type": "number"}, "description": "solve each mix once per number: 1.5 asks for 1.5 times the safety factor and frequency and 1/1.5 of the stress and movement (default [1])"}, "volume_fraction": {"description": "without limits: a number or a list"}, "goals": {"type": "array", "items": {"type": "string", "enum": ["mass", "cost", "time", "displacement", "temperature"]}, "description": "default mass, cost, displacement (Steady Thermal: temperature instead)"}, "quantity": {"type": "integer", "description": "parts that share setup and fees (default 1)"}, "rates": {"type": "object", "description": "changes to the default rates per process: fdm {per_hour, setup_hours, fixed_fee, deposit_mm3_s, layer_mm, layer_extra_s, material_factor}, sls {per_hour, setup_hours, fixed_fee, height_mm_per_hour, bed_mm2, material_factor}, milling {per_hour, setup_hours (per side), fixed_fee, removal_cm3_min, finish_cm2_min, stock_margin_mm}, extrusion {per_hour, setup_hours, fixed_fee, cut_s, material_factor}, sheet {per_hour, setup_hours, fixed_fee, cut_mm2_min, stock_margin_mm}. Material prices: define_material price_per_kg"}, "currency": {"type": "string", "description": "label only (default INR)"}, "folder": {"type": "string", "description": "for the STL, STEP and density files (default <project>-outcomes)"}, "resume": {"type": "boolean", "description": "take over outcomes in the folder that were made from exactly the same input (default true)"}, "step": {"type": "boolean", "description": "also write STEP solids"}, "iterations": {"type": "integer"}, "load_cases": {"type": "array", "items": {"type": "object"}}, "keep_faces": {"type": "array", "items": {"type": "string"}}, "keep_depth_mm": {"type": "number"}, "filter_radius_mm": {"type": "number"}, "mirror": {"type": "array", "items": {"type": "object"}}, "repeat": {"type": "object"}, "manufacturing": {"type": "object", "description": "for mixes without their own"}}), &["mixes"]),
        t("open_outcome", "Show one outcome of explore_outcomes: puts its material on the model and shows its shape. One undo step.", json!({"name": {"type": "string"}, "folder": {"type": "string", "description": "of an earlier run (default: the last one)"}}), &["name"]),
        t("get_study", "Results of the last parameter study / optimization / topology run.", json!({}), &[]),
        t("apply_design", "Apply a study design to the model (default: the optimizer's best; 'run' = 1-based row; or 'values' {parameter target: value} for any design, e.g. one you explored with predict_surrogate). For a linked CAD part it builds that part and writes it (STEP, plus the parameter file or FreeCAD document with the new values) to a new folder.", json!({"run": {"type": "integer"}, "export_dir": {"type": "string", "description": "linked CAD part only: folder for the files"}, "values": {"type": "object", "additionalProperties": {"type": "number"}}}), &[]),
        t("plan_simulation", "Draft a step-by-step to-do list for simulating something in SimCraft (e.g. 'EMI on my PCB', 'food heating in a microwave') using a LOCAL model via Ollama. Marks each step ready / workaround / missing-in-SimCraft and lists inputs and missing capabilities. Takes 10-120 s.", json!({"goal": {"type": "string"}, "model": {"type": "string", "description": "Ollama model name (default: best installed)"}}), &["goal"]),
        t("get_plan", "The current simulation to-do list (markdown + JSON), including which steps are done.", json!({}), &[]),
        t("set_plan_step", "Tick (or untick) a to-do step by its 1-based index.", json!({"index": {"type": "integer"}, "done": {"type": "boolean"}}), &["index"]),
        t("list_local_models", "List the local LLMs available to the planner (Ollama).", json!({}), &[]),
        t("get_selection", "Faces the user has currently picked in the GUI viewport.", json!({}), &[]),
    ]
}

fn apply_section(d: &mut Display, a: &Value) -> Result<()> {
    if let Some(sec) = opt_str(a, "section") {
        d.section = match sec {
            "off" | "none" => None,
            "x" => Some(render::Section { axis: 0, position: 0.5 }),
            "y" => Some(render::Section { axis: 1, position: 0.5 }),
            "z" => Some(render::Section { axis: 2, position: 0.5 }),
            o => bail!("section must be off, x, y or z (got '{o}')"),
        };
    }
    if let (Some(p), Some(sec)) = (opt_num(a, "section_position"), d.section.as_mut()) {
        sec.position = p.clamp(0.0, 1.0);
    }
    Ok(())
}

fn apply_cylindrical(cyl: &mut crate::results::CylindricalAxis, a: &Value) -> Result<()> {
    if a.get("cylindrical_origin").is_some() {
        cyl.origin = v3(a, "cylindrical_origin")?;
    }
    if let Some(v) = a.get("cylindrical_axis") {
        cyl.direction = if let Some(s) = v.as_str() {
            match s.to_lowercase().as_str() {
                "x" => [1.0, 0.0, 0.0],
                "y" => [0.0, 1.0, 0.0],
                "z" => [0.0, 0.0, 1.0],
                o => bail!("cylindrical_axis must be x, y, z or [dx,dy,dz] (got '{o}')"),
            }
        } else {
            let dir = v3(a, "cylindrical_axis")?;
            if !(norm(dir) > 1e-12) {
                bail!("cylindrical_axis direction must be non-zero");
            }
            dir
        };
    }
    Ok(())
}

/// JSON name of the second number of a topology history.
fn history_key(label: &str) -> &'static str {
    match label {
        "Mass [kg]" => "mass_kg",
        "" | "Compliance [J]" => "compliance_j",
        _ => "power_times_rise_wk",
    }
}

pub fn study_json(st: &crate::study::Study) -> Value {
    let rows: Vec<Value> = st
        .runs
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let mut o = serde_json::Map::new();
            o.insert("run".into(), json!(i + 1));
            for (p, v) in st.parameters.iter().zip(&r.values) {
                o.insert(p.target.clone(), json!(crate::results::float(*v)));
            }
            for (k, v) in st.responses.iter().zip(&r.responses) {
                o.insert(k.clone(), json!(v.map(crate::results::float)));
            }
            if st.kind == "optimization" || st.kind == "surrogate_optimization" {
                o.insert("feasible".into(), json!(r.feasible));
            }
            if let Some(e) = &r.error {
                o.insert("error".into(), json!(e));
            }
            Value::Object(o)
        })
        .collect();
    let mut v = json!({"kind": st.kind, "message": st.message, "seconds": crate::results::float(st.seconds)});
    if !rows.is_empty() {
        v["runs"] = json!(rows);
    }
    if let Some(b) = st.best {
        v["best_run"] = json!(b + 1);
    }
    if let Some(p) = &st.stl_path {
        v["stl_path"] = json!(p);
        if let Some(p) = &st.step_path {
            v["step_path"] = json!(p);
        }
        if let Some(p) = &st.section_path {
            v["section_path"] = json!(p);
        }
        if let Some(d) = &st.build_direction {
            v["build_direction"] = json!(d);
        }
        let stride = (st.history.len() / 12).max(1);
        v["history"] = json!(st.history.iter().step_by(stride).map(|(i, c, f)| json!({"iteration": i, (history_key(&st.history_label)): crate::results::float(*c), "volume_fraction": crate::results::float(*f)})).collect::<Vec<_>>());
    }
    if let Some(t) = &st.terms {
        fn short(v: &mut Value) {
            match v {
                Value::Object(o) => o.values_mut().for_each(short),
                Value::Array(a) => a.iter_mut().for_each(short),
                Value::Number(n) => *v = json!(crate::results::float(n.as_f64().unwrap_or(0.0))),
                _ => {}
            }
        }
        v["outcomes"] = json!(st.outcomes);
        for o in v["outcomes"].as_array_mut().into_iter().flatten().filter_map(|o| o.as_object_mut()) {
            for k in ["mass_kg", "displacement_mm", "temperature_c", "cost", "shape", "seconds"] {
                o.get_mut(k).into_iter().for_each(short);
            }
        }
        v["terms"] = json!(t);
        v["quantities"] = json!(crate::explore::totals(st).into_iter().map(|(name, value, unit)| json!({"name": name, "value": value, "unit": unit})).collect::<Vec<_>>());
    }
    if !st.regions.is_empty() {
        v["regions"] = json!(st.regions);
    }
    if !st.limits.is_empty() {
        v["limits"] = json!(st.limits);
    }
    if !st.warnings.is_empty() {
        v["warnings"] = json!(st.warnings);
    }
    if !st.convergence.is_empty() {
        v["convergence_steps"] = json!(st.convergence_steps);
        v["convergence"] = json!(st.convergence);
        v["target_error_pct"] = json!(st.target_error_pct);
        v["recommended_size_mm"] = json!(st.recommended_size_mm);
    }
    v
}
