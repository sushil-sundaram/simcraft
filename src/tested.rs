//! Real tests that correct a material.
//!
//! * A test is a measured number with the model that was measured, kept in a plain JSON list.
//! * The fit works on logarithms: ln(measured) = ln(solved with the factors) + error. The unknown factors on stiffness, the
//!   strengths and cooling have a prior of 1 with a spread of 30 % and stay within 0.4 to 2.5. Doubtful tests count less, and
//!   one that is far off all others is named and left out.
//! * From 8 tests of a kind up, a Gaussian process may learn what is left over from the shape: how much of the critical
//!   stress pulls the layers apart, and the wall thickness (volume over area).
//! * Every test is also predicted by a fit that has not seen it. A correction counts only when it does better there than
//!   SimCraft without it; the same held-back error gives the expected range.

use anyhow::{Context, Result, anyhow, bail};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicBool;

use crate::geometry::{Body, Op, Role, Shape, V3};
use crate::material::Material;
use crate::mesh::Mesh;
use crate::model::{AnalysisType, Load, LoadItem, Model};
use crate::results::{Results, float};
use crate::strength::Layers;
use crate::surrogate::Gp;

/// Spread of the unknown factors and of repeated tests (logarithms), before anything is measured.
const PRIOR: f64 = 0.3;
const SCATTER: f64 = 0.08;
const LIMITS: (f64, f64) = (0.4, 2.5);
/// Tests of a kind before it is corrected, and before the shape is looked at.
const LEAST: usize = 3;
const LEAST_SHAPE: usize = 8;
/// Different shapes among them, so that scatter between equal parts is not taken for an effect of the shape.
const LEAST_SHAPES: usize = 4;
/// A part is like a tested one within this much of the share of layer stress and of the logarithm of the wall thickness.
const NEAR: [f64; 2] = [0.35, 0.8];
const KNOBS: [&str; 5] = ["stiffness", "strength_along_layers", "strength_between_layers", "layer_shear", "cooling"];
const EXTRA: [&str; 3] = ["strength", "stiffness", "temperature"];

/// A bar of the test kit, bent over two supports.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bar {
    /// How it was printed: "flat", "on_edge" or "upright".
    pub direction: String,
    #[serde(default = "Bar::width")]
    pub width: f64,
    #[serde(default = "Bar::thickness")]
    pub thickness: f64,
    #[serde(default = "Bar::span")]
    pub span: f64,
}
pub const DIRECTIONS: [&str; 3] = ["flat", "on_edge", "upright"];

impl Bar {
    fn width() -> f64 {
        10.0
    }
    fn thickness() -> f64 {
        4.0
    }
    fn span() -> f64 {
        64.0
    }
    fn new(direction: &str) -> Bar {
        Bar { direction: direction.into(), width: Self::width(), thickness: Self::thickness(), span: Self::span() }
    }
    /// A quarter of the bar between its supports. The middle section carries the force as shear and the section over the
    /// support holds it, so that no pressed point disturbs the stress in the middle.
    pub fn model(&self, material: &Material, newton: f64) -> Result<Model> {
        let up: V3 = match self.direction.as_str() {
            "flat" => [0.0, 0.0, 1.0],
            "on_edge" => [0.0, 1.0, 0.0],
            "upright" => [1.0, 0.0, 0.0],
            d => bail!("direction of the bar must be one of {DIRECTIONS:?}, not '{d}'"),
        };
        let (l, w, h) = (self.span / 2.0, self.width / 2.0, self.thickness);
        if !([l, w, h].iter().all(|v| v.is_finite() && *v > 0.0) && l > 2.0 * h && l < 200.0 * h) {
            bail!("the bar needs a width, a thickness and a span of more than 4 times the thickness");
        }
        let mut m = Model { element_size: Some((h / 8.0).min(w / 4.0).max(l / 150.0)), ..Model::default() };
        m.analysis.compute = crate::gpu::ComputeMode::Cpu;
        m.custom_materials.push(material.clone());
        m.bodies.push(Body { name: "Bar".into(), shape: Shape::Box { min: [0.0; 3], size: [l, w, h] }, op: Op::Add, material: material.name.clone(), role: Role::Solid, clearance_mm: 0.0, build_direction: Some(up) });
        let f = |s: &str| vec![format!("Bar.{s}")];
        let loads = [
            Load::Symmetry { faces: vec!["Bar.xmin".into(), "Bar.ymin".into()] },
            Load::Displacement { faces: f("xmax"), x: None, y: None, z: Some(0.0) },
            Load::Force { faces: f("xmin"), vector: [0.0, 0.0, -newton / 4.0] },
        ];
        m.loads = loads.into_iter().zip(1..).map(|(load, id)| LoadItem { id, case: None, load }).collect();
        m.next_id = 4;
        Ok(m)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Test {
    pub id: String,
    /// "break_force", "deflection", "temperature" or a study response such as "frequency:1".
    pub quantity: String,
    pub value: f64,
    pub unit: String,
    /// One standard deviation, in the same unit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub uncertainty: Option<f64>,
    /// Force on the model [N]; the break force is this times its lowest safety factor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub force_n: Option<f64>,
    pub material: String,
    #[serde(default)]
    pub date: String,
    #[serde(default)]
    pub printer: String,
    #[serde(default)]
    pub filament: String,
    #[serde(default)]
    pub note: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bar: Option<Bar>,
    pub model: Value,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Strength,
    Stiffness,
    Temperature,
}
fn kind_of(quantity: &str) -> Result<Kind> {
    Ok(match quantity {
        "break_force" => Kind::Strength,
        "deflection" => Kind::Stiffness,
        "temperature" => Kind::Temperature,
        q if q.starts_with("frequency:") || q.contains("deformation") => Kind::Stiffness,
        q if q.contains("temperature") => Kind::Temperature,
        q => bail!("quantity must be break_force, deflection, temperature, or a response such as frequency:1, not '{q}'"),
    })
}
fn response_of(quantity: &str) -> &str {
    match quantity {
        "deflection" => "max:total_deformation",
        "temperature" => "max:temperature",
        q => q,
    }
}

// ---------- the file ----------

pub fn read(path: &Path) -> Result<Vec<Test>> {
    let text = std::fs::read_to_string(path).with_context(|| format!("cannot read {}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| anyhow!("{} is not a list of tests ({e}); it was left as it is", path.display()))
}

/// Adds a test to the file, which is made when it is not there yet.
pub fn append(path: &Path, test: Test) -> Result<usize> {
    let mut all = if path.exists() { read(path)? } else { vec![] };
    if all.iter().any(|t| t.id == test.id) {
        bail!("a test '{}' is already in {}: give this one its own id", test.id, path.display());
    }
    all.push(test);
    let part = path.with_extension("part");
    std::fs::write(&part, serde_json::to_string_pretty(&all)?).with_context(|| format!("cannot write {}", part.display()))?;
    std::fs::rename(&part, path)?;
    Ok(all.len())
}

fn number(a: &Value, k: &str) -> Result<Option<f64>> {
    match a.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v.as_f64().filter(|x| x.is_finite()).map(Some).ok_or_else(|| anyhow!("{k} must be a number")),
    }
}

/// `record_test`: `open` is the model of the session, used unless the arguments name a bar.
pub fn record(path: &Path, a: &Value, open: &Model, material: Material) -> Result<Value> {
    let text = |k: &str| a.get(k).and_then(|v| v.as_str()).unwrap_or("").trim().to_string();
    let quantity = Some(text("quantity")).filter(|q| !q.is_empty()).unwrap_or("break_force".into());
    let kind = kind_of(&quantity)?;
    let given = number(a, "value")?.ok_or_else(|| anyhow!("missing 'value', the measured number"))?;
    let unit = text("unit");
    let (scale, unit) = match (kind, unit.as_str()) {
        (Kind::Strength, "" | "N") => (1.0, "N"),
        (Kind::Strength, "kN") => (1000.0, "N"),
        (Kind::Strength, "kg" | "kgf") => (9.80665, "N"),
        (Kind::Strength, "g") => (9.80665e-3, "N"),
        (Kind::Temperature, "" | "C" | "°C") => (1.0, "°C"),
        (Kind::Stiffness, "" | "Hz") if quantity.starts_with("frequency") => (1.0, "Hz"),
        (Kind::Stiffness, "" | "mm") if !quantity.starts_with("frequency") => (1.0, "mm"),
        (_, u) => bail!("unit '{u}' does not fit {quantity} (N, kg or g for a force, mm, °C, Hz)"),
    };
    let value = given * scale;
    if !(value > 0.0) {
        bail!("value must be more than 0");
    }
    let uncertainty = number(a, "uncertainty")?.map(|u| u * scale);
    if uncertainty.is_some_and(|u| u < 0.0) {
        bail!("uncertainty must not be negative");
    }
    let bar: Option<Bar> = a.get("bar").filter(|b| !b.is_null()).map(|b| serde_json::from_value(b.clone())).transpose().map_err(|e| anyhow!("bar must be {{direction, width, thickness, span}}: {e}"))?;
    let mut force = number(a, "force_n")?;
    if force.is_some_and(|f| !(f > 0.0)) {
        bail!("force_n must be more than 0");
    }
    let model = match &bar {
        Some(b) => {
            let n = match kind {
                Kind::Strength => value,
                Kind::Stiffness if quantity == "deflection" => force.ok_or_else(|| anyhow!("a deflection needs force_n, the force it was measured at"))?,
                _ => bail!("a bar is broken or bent: use break_force or deflection"),
            };
            force = Some(n);
            b.model(&material, n)?
        }
        None => {
            if open.bodies.is_empty() {
                bail!("no model: open the one that was tested, or give 'bar' for a bar of the test kit");
            }
            if !open.bodies.iter().any(|b| b.role.is_solid() && b.material.eq_ignore_ascii_case(&material.name)) {
                bail!("no body of the open model is made of '{}'", material.name);
            }
            if kind == Kind::Strength {
                if open.analysis.kind != AnalysisType::StaticStructural || open.analysis.large_deflection {
                    bail!("a break force needs a static structural model without large deflection");
                }
                let sum = open.loads.iter().fold([0.0; 3], |s, l| match &l.load {
                    Load::Force { vector, .. } => crate::geometry::add(s, *vector),
                    _ => s,
                });
                force = force.or(Some(crate::geometry::norm(sum)).filter(|f| *f > 0.0));
                if force.is_none() {
                    bail!("give force_n, the total force on the open model in N: its loads do not tell");
                }
            }
            open.clone()
        }
    };
    let id = Some(text("id")).filter(|t| !t.is_empty()).unwrap_or_else(|| {
        let known = read(path).unwrap_or_default();
        (known.len() + 1..).map(|n| format!("test {n}")).find(|n| known.iter().all(|t| &t.id != n)).unwrap_or_default()
    });
    let date = Some(text("date")).filter(|t| !t.is_empty()).unwrap_or_else(|| crate::report::now_utc()[..10].to_string());
    let test = Test { id: id.clone(), quantity, value, unit: unit.into(), uncertainty, force_n: force, material: material.name, date, printer: text("printer"), filament: text("filament"), note: text("note"), bar, model: serde_json::to_value(&model)? };
    let n = append(path, test)?;
    Ok(json!({"recorded": id, "value": float(value), "unit": unit, "path": path.display().to_string(), "tests": n}))
}

// ---------- what SimCraft says about a test ----------

/// The critical stresses of the tested material in one solve, enough to judge it again with other strengths.
#[derive(Clone, Debug, Default)]
struct Critical {
    /// Highest von Mises stress where the layers are known, and where they are not [MPa].
    layered: f64,
    plain: f64,
    /// Pull across and shear along the layers [MPa]: the pairs that no other point exceeds in both.
    front: Vec<(f64, f64)>,
    /// Lowest safety factor of the other materials.
    other: f64,
}

impl Critical {
    fn of(model: &Model, mesh: &Mesh, r: &Results, material: &str) -> Result<Critical> {
        let stress = r.stress.as_ref().filter(|s| s.len() >= mesh.nodes.len()).ok_or_else(|| anyhow!("no stresses"))?;
        let mut c = Critical { other: f64::INFINITY, ..Default::default() };
        let mut seen = vec![[false; 2]; mesh.nodes.len()];
        let mut pairs: Vec<(f64, f64)> = vec![];
        for (e, en) in mesh.elems.iter().enumerate() {
            let m = &mesh.materials[mesh.elem_mat[e] as usize];
            let ours = m.name.eq_ignore_ascii_case(material);
            let l = Layers::of(m, model.bodies.get(mesh.elem_body[e] as usize).and_then(|b| b.build_direction));
            for &n in en {
                if std::mem::replace(&mut seen[n as usize][ours as usize], true) {
                    continue;
                }
                let s = &stress[n as usize];
                let vm = crate::strength::von_mises2(s).sqrt();
                match l {
                    _ if !ours => c.other = c.other.min(l.map_or_else(|| crate::results::safety_factor(vm, m.yield_strength_mpa), |l| l.safety(s))),
                    Some(l) => {
                        let (pull, slide) = l.traction(s);
                        c.layered = c.layered.max(vm);
                        pairs.push((pull.max(0.0), crate::geometry::norm(slide)));
                    }
                    None => c.plain = c.plain.max(vm),
                }
            }
        }
        pairs.sort_by(|a, b| b.0.total_cmp(&a.0).then(b.1.total_cmp(&a.1)));
        let mut top = -1.0;
        c.front = pairs.into_iter().filter(|p| p.1 > top && { top = p.1; true }).collect();
        Ok(c)
    }
    /// 1 / safety factor, and the shares the layers have in it.
    fn worst(&self, m: &Material, k: &[f64; 5]) -> (f64, f64) {
        let (across, along) = (m.yield_strength_mpa * k[2], m.strength_along_layers_mpa.unwrap_or(m.yield_strength_mpa) * k[1]);
        let shear = m.layer_shear_strength_mpa.map_or(across / 3f64.sqrt(), |s| s * k[3]);
        let layer = self.front.iter().map(|(p, t)| (p / across).hypot(t / shear)).fold(0.0, f64::max);
        let solid = (self.layered / along).max(self.plain / across);
        (layer.max(solid).max(1.0 / self.other), if layer > 0.0 { layer / (layer + solid) } else { 0.0 })
    }
}

/// Volume over area [mm] of what is made of the material, cut faces of symmetric models left out.
fn wall(model: &Model, mesh: &Mesh, material: &str) -> f64 {
    let ours = |e: usize| mesh.materials[mesh.elem_mat[e] as usize].name.eq_ignore_ascii_case(material);
    let volume: f64 = (0..mesh.elems.len()).filter(|&e| ours(e)).map(|e| mesh.elem_volume(e)).sum();
    let cut: std::collections::HashSet<u32> = model
        .loads
        .iter()
        .filter_map(|l| if let Load::Symmetry { faces } = &l.load { mesh.resolve_faces(faces).ok() } else { None })
        .flatten()
        .collect();
    let area: f64 = (0..mesh.faces.len())
        .filter(|f| !cut.contains(&(*f as u32)) && ours(mesh.faces[*f].elem as usize))
        .map(|f| crate::fem::face_shares(mesh, f).1.iter().sum::<f64>() * 1e6)
        .sum();
    if area > 0.0 { volume / area } else { f64::NAN }
}

/// A test with what a solve says: the critical stresses, or ln(response) and its slopes by ln(stiffness) and ln(cooling).
struct Case {
    id: String,
    kind: Kind,
    measured: f64,
    sigma: f64,
    says: Says,
    /// Share of the layers in the critical stress, ln(wall thickness).
    shape: [f64; 2],
}
enum Says {
    Break { force: f64, critical: Box<Critical> },
    Value { at: [f64; 2], ln: f64, slope: [f64; 2] },
}

/// The model with the material and the cooling changed by the factors.
fn with_factors(model: &Model, base: &Material, k: &[f64; 5]) -> Model {
    let mut m = model.clone();
    m.custom_materials.retain(|x| !x.name.eq_ignore_ascii_case(&base.name));
    m.custom_materials.push(changed(base, &base.name, k));
    for l in &mut m.loads {
        if let Load::Convection { coefficient, .. } = &mut l.load {
            *coefficient *= k[4];
        }
    }
    if let Some(motor) = &mut m.motor {
        motor.housing_resistance /= k[4];
    }
    m
}
fn changed(base: &Material, name: &str, k: &[f64; 5]) -> Material {
    let mut m = base.clone();
    m.name = name.into();
    m.youngs_modulus_gpa *= k[0];
    m.tangent_modulus_gpa *= k[0];
    let old = m.yield_strength_mpa;
    m.yield_strength_mpa *= k[2];
    m.ultimate_strength_mpa *= m.strength_along_layers_mpa.map_or(k[2], |_| k[2].min(k[1]));
    m.strength_along_layers_mpa = m.strength_along_layers_mpa.map(|s| (s * k[1]).max(m.yield_strength_mpa));
    m.layer_shear_strength_mpa = m.layer_shear_strength_mpa.map(|s| s * k[3]);
    if m.fatigue_strength_coefficient_mpa > 0.0 && old > 0.0 {
        m.fatigue_strength_coefficient_mpa *= k[2];
    }
    m
}

fn respond(model: &Model, quantity: &str, cancel: &AtomicBool) -> Result<f64> {
    let v = crate::study::evaluate_detail_with(model, &[response_of(quantity).to_string()], cancel)?.2;
    v[0].filter(|v| v.is_finite() && *v > 0.0).ok_or_else(|| anyhow!("the model does not give '{quantity}'"))
}

fn solve(model: &Model, cancel: &AtomicBool) -> Result<(Mesh, Results)> {
    let h = model.element_size.unwrap_or_else(|| crate::mesh::auto_size(&model.bodies, model.mesh_with_enclosure()));
    let mesh = crate::mesh::build_for_cancellable(model, h, crate::mesh::max_cells_for(model), cancel)?;
    let r = crate::fem::solve(model, &mesh, crate::fem::Progress::cancel_only(cancel))?;
    Ok((mesh, r))
}

impl Case {
    fn new(t: &Test, model: &Model, base: &Material, cancel: &AtomicBool) -> Result<Case> {
        let kind = kind_of(&t.quantity)?;
        let plain = with_factors(model, base, &[1.0; 5]);
        let sigma = SCATTER.hypot(t.uncertainty.unwrap_or(0.0) / t.value);
        let done = |says, shape| Case { id: t.id.clone(), kind, measured: t.value.ln(), sigma, says, shape };
        if kind == Kind::Strength {
            let (mesh, r) = solve(&plain, cancel)?;
            let critical = Critical::of(&plain, &mesh, &r, &base.name)?;
            let shape = [critical.worst(base, &[1.0; 5]).1, wall(&plain, &mesh, &base.name).ln()];
            let force = t.force_n.ok_or_else(|| anyhow!("no force_n"))?;
            return Ok(done(Says::Break { force, critical: Box::new(critical) }, shape));
        }
        let wall = if plain.motor.is_some() {
            f64::NAN
        } else {
            let h = plain.element_size.unwrap_or_else(|| crate::mesh::auto_size(&plain.bodies, plain.mesh_with_enclosure()));
            wall(&plain, &crate::mesh::build_for_cancellable(&plain, h, crate::mesh::max_cells_for(&plain), cancel)?, &base.name)
        };
        let mut c = done(Says::Value { at: [0.0; 2], ln: 0.0, slope: [0.0; 2] }, [0.0, if wall.is_finite() { wall.ln() } else { 0.0 }]);
        c.linearise(t, model, base, [0.0; 2], cancel)?;
        Ok(c)
    }
    /// Solves again at the given ln(stiffness) and ln(cooling), with the slopes there.
    fn linearise(&mut self, t: &Test, model: &Model, base: &Material, at: [f64; 2], cancel: &AtomicBool) -> Result<()> {
        let Says::Value { .. } = self.says else { return Ok(()) };
        let which = (self.kind == Kind::Temperature) as usize;
        let go = |x: [f64; 2]| respond(&with_factors(model, base, &[x[0].exp(), 1.0, 1.0, 1.0, x[1].exp()]), &t.quantity, cancel).map(f64::ln);
        let ln = go(at)?;
        let mut near = at;
        near[which] += 0.1;
        let mut slope = [0.0; 2];
        slope[which] = (go(near)? - ln) / 0.1;
        self.says = Says::Value { at, ln, slope };
        Ok(())
    }
    fn predict(&self, base: &Material, x: &[f64; 5]) -> f64 {
        match &self.says {
            Says::Break { force, critical } => (force / critical.worst(base, &x.map(f64::exp)).0).ln(),
            Says::Value { at, ln, slope } => ln + slope[0] * (x[0] - at[0]) + slope[1] * (x[4] - at[1]),
        }
    }
    fn slopes(&self, base: &Material, x: &[f64; 5]) -> [f64; 5] {
        std::array::from_fn(|i| {
            let step = |d: f64| {
                let mut y = *x;
                y[i] += d;
                self.predict(base, &y)
            };
            (step(0.01) - step(-0.01)) / 0.02
        })
    }
}

// ---------- the fit ----------

fn solve5(a: &mut [[f64; 5]; 5], b: &mut [f64; 5]) {
    for i in 0..5 {
        // symmetric and positive definite: the prior stands on the diagonal
        for r in i + 1..5 {
            let f = a[r][i] / a[i][i];
            let row = a[i];
            (i..5).for_each(|c| a[r][c] -= f * row[c]);
            b[r] -= f * b[i];
        }
    }
    for i in (0..5).rev() {
        b[i] = (b[i] - (i + 1..5).map(|c| a[i][c] * b[c]).sum::<f64>()) / a[i][i];
    }
}
fn normal(cases: &[&Case], base: &Material, x: &[f64; 5], weight: &[f64]) -> [[f64; 5]; 5] {
    let mut a = [[0.0; 5]; 5];
    (0..5).for_each(|i| a[i][i] = PRIOR.powi(-2));
    for (c, w) in cases.iter().zip(weight) {
        let j = c.slopes(base, x);
        (0..5).for_each(|p| (0..5).for_each(|q| a[p][q] += w * j[p] * j[q]));
    }
    a
}

/// ln of the factors that explain the tests best.
fn fit(cases: &[&Case], base: &Material) -> [f64; 5] {
    let mut x = [0.0; 5];
    for round in 0..40 {
        let res: Vec<f64> = cases.iter().map(|c| c.measured - c.predict(base, &x)).collect();
        // Huber weights: beyond 1.5 standard deviations the pull no longer grows
        let w: Vec<f64> = cases.iter().zip(&res).map(|(c, r)| (1.5 * c.sigma / r.abs().max(1e-12)).min(1.0) / c.sigma.powi(2)).collect();
        let mut a = normal(cases, base, &x, &w);
        let mut b: [f64; 5] = std::array::from_fn(|i| -x[i] / PRIOR.powi(2));
        for ((c, r), w) in cases.iter().zip(&res).zip(&w) {
            let j = c.slopes(base, &x);
            (0..5).for_each(|i| b[i] += w * j[i] * r);
        }
        solve5(&mut a, &mut b);
        let damp = if round < 4 { 1.0 } else { 0.6 };
        let mut most = 0.0f64;
        for i in 0..5 {
            let next = (x[i] + damp * b[i].clamp(-0.4, 0.4)).clamp(LIMITS.0.ln(), LIMITS.1.ln());
            most = most.max((next - x[i]).abs());
            x[i] = next;
        }
        if most < 1e-5 {
            break;
        }
    }
    x
}

fn rms(v: &[f64]) -> f64 {
    (v.iter().map(|x| x * x).sum::<f64>() / v.len().max(1) as f64).sqrt()
}
/// 95 % point of Student's t with `n` degrees of freedom, within 1 %.
fn student(n: usize) -> f64 {
    const T: [f64; 10] = [6.31, 2.92, 2.35, 2.13, 2.02, 1.94, 1.89, 1.86, 1.83, 1.81];
    if n <= 10 { T[n.max(1) - 1] } else { 1.645 + 1.55 / n as f64 + 1.0 / (n * n) as f64 }
}
fn pct(ln: f64) -> f64 {
    float((ln.exp() - 1.0) * 100.0)
}

/// What a material learned from tests of one kind.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Learned {
    pub tests: usize,
    /// Held-back error (logarithm, rms) without and with the correction.
    pub before: f64,
    pub after: f64,
    /// Shapes tested: share of the layers in the critical stress, ln(wall thickness).
    pub shapes: Vec<[f64; 2]>,
    /// What the factors leave over at each shape, when it depends on the shape.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub left_over: Vec<f64>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Tested {
    pub base: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strength: Option<Learned>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stiffness: Option<Learned>,
}

fn unit(shapes: &[[f64; 2]], s: [f64; 2]) -> Vec<f64> {
    (0..2)
        .map(|k| {
            let (lo, hi) = shapes.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, s| (a.0.min(s[k]), a.1.max(s[k])));
            if hi - lo < 0.02 { 0.5 } else { (s[k] - lo) / (hi - lo) }
        })
        .collect()
}
fn process(shapes: &[[f64; 2]], left: &[f64]) -> Result<Gp> {
    Gp::fit(shapes.iter().map(|s| unit(shapes, *s)).collect(), left)
}

impl Learned {
    /// Expected ln(real / solved) and half the width of the 90 % range; None for a shape unlike every tested one.
    pub fn expect(&self, shape: [f64; 2]) -> Option<(f64, f64)> {
        self.shapes.iter().any(|s| (0..2).all(|k| (s[k] - shape[k]).abs() <= NEAR[k])).then_some(())?;
        let t = student(self.tests - 1);
        if self.left_over.is_empty() {
            return Some((0.0, t * self.after));
        }
        let (mean, sd) = process(&self.shapes, &self.left_over).ok()?.predict(&unit(&self.shapes, shape));
        Some((mean, t * self.after.hypot(sd)))
    }
}

/// Outcome for one kind of test. None: too few.
struct Verdict {
    learned: Learned,
    accepted: bool,
}

fn judge(cases: &[&Case], kind: Kind, base: &Material, x: &[f64; 5]) -> Option<Verdict> {
    let ours: Vec<usize> = (0..cases.len()).filter(|&i| cases[i].kind == kind).collect();
    if ours.len() < LEAST {
        return None;
    }
    let left = |c: &Case, x: &[f64; 5]| c.measured - c.predict(base, x);
    let plain: Vec<f64> = ours.iter().map(|&i| left(cases[i], &[0.0; 5])).collect();
    let held: Vec<f64> = ours
        .iter()
        .map(|&i| {
            let others: Vec<&Case> = (0..cases.len()).filter(|&j| j != i).map(|j| cases[j]).collect();
            left(cases[i], &fit(&others, base))
        })
        .collect();
    let mut l = Learned { tests: ours.len(), before: rms(&plain), after: rms(&held), shapes: ours.iter().map(|&i| cases[i].shape).collect(), left_over: vec![] };
    // shapes that differ by more than a twentieth of what still counts as alike
    let mut kinds: Vec<[f64; 2]> = vec![];
    for s in &l.shapes {
        if kinds.iter().all(|k| (0..2).any(|i| (k[i] - s[i]).abs() > 0.05 * NEAR[i])) {
            kinds.push(*s);
        }
    }
    if ours.len() >= LEAST_SHAPE && kinds.len() >= LEAST_SHAPES {
        let rest: Vec<f64> = ours.iter().map(|&i| left(cases[i], x)).collect();
        if let Ok(g) = process(&l.shapes, &rest)
            && g.loo_rmse < 0.7 * l.after
        {
            (l.after, l.left_over) = (g.loo_rmse, rest);
        }
    }
    // better by 5 %, and by more than the luck of the draw
    let n = plain.len() as f64;
    let gain: Vec<f64> = plain.iter().zip(&held).map(|(p, h)| p * p - h * h).collect();
    let mean = gain.iter().sum::<f64>() / n;
    let spread = (gain.iter().map(|g| (g - mean).powi(2)).sum::<f64>() / (n - 1.0) / n).sqrt();
    let accepted = l.after < 0.95 * l.before && (mean > spread || !l.left_over.is_empty() && l.after < 0.7 * l.before);
    // no test is better than the spread between prints and scales
    l.after = l.after.max(0.02);
    Some(Verdict { learned: l, accepted })
}

/// Loads the shapes a project file only names.
pub type Shapes<'a> = &'a dyn Fn(&mut Model) -> Result<()>;

fn cases(tests: &[Test], base: &Material, shapes: Shapes, prog: crate::fem::Prog) -> Result<Vec<(Model, Case)>> {
    let mut out = vec![];
    for (i, t) in tests.iter().enumerate() {
        prog.report(i as f64 / tests.len() as f64, &format!("solving test '{}'", t.id))?;
        let one = || -> Result<(Model, Case)> {
            let mut m: Model = serde_json::from_value(t.model.clone())?;
            shapes(&mut m)?;
            let c = Case::new(t, &m, base, prog.cancel)?;
            Ok((m, c))
        };
        out.push(one().with_context(|| format!("test '{}'", t.id))?);
    }
    Ok(out)
}

pub fn of_material(all: Vec<Test>, material: &str) -> Vec<Test> {
    all.into_iter().filter(|t| t.material.eq_ignore_ascii_case(material)).collect()
}

/// The report of a fit and, when something was accepted, the corrected material.
pub fn fit_material(tests: &[Test], base: &Material, name: &str, shapes: Shapes, prog: crate::fem::Prog) -> Result<(Value, Option<Material>)> {
    if tests.is_empty() {
        bail!("no tests of '{}' in this file", base.name);
    }
    let mut made = cases(tests, base, shapes, prog)?;
    let mut left_out: Vec<Value> = vec![];
    let mut x = [0.0; 5];
    let mut kept: Vec<usize> = (0..made.len()).collect();
    for _ in 0..4 {
        let now: Vec<&Case> = made.iter().map(|m| &m.1).collect();
        kept = (0..now.len()).collect();
        left_out.clear();
        // tests far off all others of their kind, the worst first
        loop {
            let group: Vec<&Case> = kept.iter().map(|&i| now[i]).collect();
            x = fit(&group, base);
            let rest: Vec<f64> = group.iter().map(|c| c.measured - c.predict(base, &x)).collect();
            let far = (0..group.len())
                .filter(|&i| {
                    let mut peers: Vec<f64> = (0..group.len()).filter(|&j| j != i && group[j].kind == group[i].kind).map(|j| rest[j].abs()).collect();
                    peers.sort_by(f64::total_cmp);
                    peers.len() >= 2 && rest[i].abs() > (4.0 * 1.48 * peers[peers.len() / 2]).max(0.5)
                })
                .max_by(|&a, &b| rest[a].abs().total_cmp(&rest[b].abs()));
            let Some(i) = far.filter(|_| 3 * (left_out.len() + 1) <= now.len()) else { break };
            let t = kept.remove(i);
            left_out.push(json!({"id": now[t].id, "measured": float(tests[t].value), "expected": float((now[t].predict(base, &x)).exp()), "unit": tests[t].unit}));
        }
        // solve again where the slopes no longer hold
        let at = [x[0], x[4]];
        let moved: Vec<usize> = (0..made.len()).filter(|&i| matches!(&made[i].1.says, Says::Value { at: a, .. } if (a[0] - at[0]).abs().max((a[1] - at[1]).abs()) > 0.03)).collect();
        if moved.is_empty() {
            break;
        }
        for i in moved {
            let (m, c) = &mut made[i];
            c.linearise(&tests[i], m, base, at, prog.cancel)?;
        }
    }
    let group: Vec<&Case> = kept.iter().map(|&i| &made[i].1).collect();
    // a refused kind must not move the factors of the others: it holds none of theirs
    let knobs = |k: Kind| -> &[usize] {
        match k {
            Kind::Strength => &[1, 2, 3],
            Kind::Stiffness => &[0],
            Kind::Temperature => &[4],
        }
    };
    let felt: [bool; 5] = std::array::from_fn(|i| group.iter().any(|c| c.slopes(base, &x)[i].abs() > 0.05));
    let mut k = [1.0; 5];
    let mut out = json!({"base": base.name, "tests": tests.len(), "left_out": left_out});
    let mut learned: BTreeMap<Kind, Learned> = BTreeMap::new();
    let mut said: Vec<String> = vec![];
    for (kind, label) in [Kind::Strength, Kind::Stiffness, Kind::Temperature].into_iter().zip(EXTRA) {
        let n = group.iter().filter(|c| c.kind == kind).count();
        match judge(&group, kind, base, &x) {
            None if n == 0 => {}
            None => {
                out[label] = json!({"accepted": false, "tests": n, "why": format!("needs at least {LEAST} tests, has {n}")});
                said.push(format!("{label}: needs at least {LEAST} tests, has {n}"));
            }
            Some(v) => {
                let l = v.learned;
                out[label] = json!({"accepted": v.accepted, "tests": n, "error_before_pct": pct(l.before), "error_after_pct": pct(l.after), "shape_effect": !l.left_over.is_empty(), "range_pct": pct(student(n - 1) * l.after)});
                said.push(if v.accepted {
                    format!("{label}: error on tests held back {} % instead of {} %", pct(l.after).round(), pct(l.before).round())
                } else {
                    out[label]["why"] = json!("does not predict tests it has not seen better than SimCraft without it");
                    format!("{label}: not corrected, SimCraft is as good without it ({} %)", pct(l.before).round())
                });
                if v.accepted {
                    knobs(kind).iter().filter(|&&i| felt[i]).for_each(|&i| k[i] = x[i].exp());
                    learned.insert(kind, l);
                }
            }
        }
    }
    // without a shear strength of its own the layer shear follows the strength between layers
    let shown = |i: usize| i != 3 || base.layer_shear_strength_mpa.is_some();
    let layered = base.strength_along_layers_mpa.is_some();
    out["factors"] = (0..5)
        .filter(|&i| shown(i) && (layered || i != 1))
        .map(|i| {
            let cov = covariance(&group, base, &x, i);
            (KNOBS[i].to_string(), json!({"factor": float(k[i]), "tested": felt[i], "uncertainty_pct": pct(cov.sqrt())}))
        })
        .collect::<serde_json::Map<_, _>>()
        .into();
    let tested = Tested { base: base.name.clone(), strength: learned.remove(&Kind::Strength), stiffness: learned.remove(&Kind::Stiffness) };
    let new = (tested.strength.is_some() || tested.stiffness.is_some()).then(|| Material { tested: Some(tested), ..changed(base, name, &k) });
    out["material"] = json!(new.as_ref().map(|m| &m.name));
    if learned.contains_key(&Kind::Temperature) {
        said.push(format!("cooling is {} times what the models say: multiply their convection coefficients by it (a motor's housing_resistance: divide)", float(k[4])));
    }
    out["summary"] = json!(said.join("; "));
    Ok((out, new))
}

/// Variance of ln(factor i) after the tests.
fn covariance(cases: &[&Case], base: &Material, x: &[f64; 5], i: usize) -> f64 {
    let w: Vec<f64> = cases.iter().map(|c| c.sigma.powi(-2)).collect();
    let mut e = [0.0; 5];
    e[i] = 1.0;
    solve5(&mut normal(cases, base, x, &w), &mut e);
    e[i]
}

/// The test, of the bars and the open model, that narrows the factors most.
pub fn suggest(tests: &[Test], base: &Material, open: Option<&Model>, shapes: Shapes, prog: crate::fem::Prog) -> Result<Value> {
    let made = cases(tests, base, shapes, prog)?;
    let known: Vec<&Case> = made.iter().map(|m| &m.1).collect();
    let x = fit(&known, base);
    let w: Vec<f64> = known.iter().map(|c| c.sigma.powi(-2)).collect();
    let a = normal(&known, base, &x, &w);
    let mut rows: Vec<(f64, Value)> = vec![];
    let mut add = |quantity: &str, m: Model, force: f64, about: Value| -> Result<()> {
        let t = Test { id: String::new(), quantity: quantity.into(), value: 1.0, unit: String::new(), uncertainty: None, force_n: Some(force), material: base.name.clone(), date: String::new(), printer: String::new(), filament: String::new(), note: String::new(), bar: None, model: Value::Null };
        let c = Case::new(&t, &m, base, prog.cancel)?;
        let j = c.slopes(base, &x);
        let mut v = j;
        solve5(&mut a.clone(), &mut v);
        let gain = 0.5 * (1.0 + j.iter().zip(&v).map(|(p, q)| p * q).sum::<f64>() / SCATTER.powi(2)).ln();
        let mut about = about;
        about["quantity"] = json!(quantity);
        about["expected"] = json!(float(c.predict(base, &x).exp()));
        about["teaches"] = json!(float(gain));
        rows.push((gain, about));
        Ok(())
    };
    let layered = base.strength_along_layers_mpa.is_some();
    for d in DIRECTIONS.iter().take(if layered { 3 } else { 1 }) {
        add("break_force", Bar::new(d).model(base, 50.0)?, 50.0, json!({"what": "bar", "direction": d}))?;
    }
    add("deflection", Bar::new("flat").model(base, 20.0)?, 20.0, json!({"what": "bar", "direction": "flat", "force_n": 20}))?;
    if let Some(m) = open.filter(|m| m.analysis.kind == AnalysisType::StaticStructural && !m.analysis.large_deflection && m.bodies.iter().any(|b| b.role.is_solid() && b.material.eq_ignore_ascii_case(&base.name))) {
        let sum = m.loads.iter().fold([0.0; 3], |s, l| if let Load::Force { vector, .. } = &l.load { crate::geometry::add(s, *vector) } else { s });
        let f = crate::geometry::norm(sum);
        if f > 0.0 {
            // the open model may not be ready to solve
            let _ = add("break_force", m.clone(), f, json!({"what": "the open model"}));
        }
    }
    rows.sort_by(|a, b| b.0.total_cmp(&a.0));
    let best = &rows[0].1;
    let n = known.iter().filter(|c| c.kind == Kind::Strength).count();
    Ok(json!({
        "summary": format!("Next, {} {}: SimCraft expects {} {}.", if best["quantity"] == "break_force" { "break" } else { "bend" },
            best["direction"].as_str().map_or("the open model".to_string(), |d| format!("a bar printed {}", d.replace('_', " "))), best["expected"], if best["quantity"] == "break_force" { "N" } else { "mm at 20 N" }),
        "best": best, "all": rows.iter().map(|r| &r.1).collect::<Vec<_>>(), "tests": known.len(), "strength_tests": n
    }))
}

// ---------- results ----------

/// The expected range of the safety factor and the deformation, for materials corrected by tests.
pub fn annotate(model: &Model, mesh: &Mesh, res: &mut Results) {
    if res.analysis != AnalysisType::StaticStructural || model.analysis.large_deflection || mesh.elems.is_empty() {
        return;
    }
    let solid: std::collections::BTreeSet<u16> = (0..mesh.elems.len()).filter(|&e| mesh.elem_region[e] == crate::mesh::REGION_SOLID).map(|e| mesh.elem_mat[e]).collect();
    let used: Vec<&Material> = solid.iter().map(|&m| &mesh.materials[m as usize]).collect();
    let tested: Vec<(&Material, &Tested)> = used.iter().filter_map(|m| Some((*m, m.tested.as_ref()?))).collect();
    // one tested material only: with several, no one range is the right one
    let [(m, t)] = tested[..] else { return };
    let thick = wall(model, mesh, &m.name).ln();
    let mut rows: Vec<(&str, &str, f64, Option<(f64, f64)>)> = vec![];
    if let Some(l) = &t.strength
        && let Ok(c) = Critical::of(model, mesh, res, &m.name)
    {
        let (worst, share) = c.worst(m, &[1.0; 5]);
        if worst > 0.0 && c.other >= 1.0 / worst {
            rows.push(("lowest safety factor", "", 1.0 / worst, l.expect([share, thick])));
        }
    }
    if let Some(l) = &t.stiffness
        && used.len() == 1
        && let Some(d) = res.scalar(crate::results::Field::TotalDeformation, 0)
    {
        rows.push(("largest deformation", "mm", d.iter().copied().fold(0.0, f64::max), l.expect([0.0, thick])));
    }
    let name = m.name.clone();
    for (what, unit, value, seen) in rows {
        match seen {
            Some((mean, half)) => {
                res.quantity(&format!("Expected {what}, low end"), value * (mean - half).exp(), unit);
                res.quantity(&format!("Expected {what}, high end"), value * (mean + half).exp(), unit);
            }
            None => res.warnings.push(format!("this part is unlike anything tested in '{name}' (its wall thickness, or how the stress meets the layers): no expected range for the {what}")),
        }
    }
}

// ---------- the kit ----------

fn box_stl(name: &str, s: V3) -> String {
    let p = |i: usize| [(i & 1) as f64 * s[0], (i >> 1 & 1) as f64 * s[1], (i >> 2 & 1) as f64 * s[2]];
    // corners of each side, counter-clockwise from outside
    let sides: [([usize; 4], V3); 6] = [
        ([0, 2, 3, 1], [0.0, 0.0, -1.0]), ([4, 5, 7, 6], [0.0, 0.0, 1.0]), ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
        ([2, 6, 7, 3], [0.0, 1.0, 0.0]), ([0, 4, 6, 2], [-1.0, 0.0, 0.0]), ([1, 3, 7, 5], [1.0, 0.0, 0.0]),
    ];
    let mut out = format!("solid {name}\n");
    for (c, n) in sides {
        for t in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            out += &format!("facet normal {} {} {}\nouter loop\n", n[0], n[1], n[2]);
            t.iter().map(|&i| p(i)).for_each(|v| out += &format!("vertex {} {} {}\n", v[0], v[1], v[2]));
            out += "endloop\nendfacet\n";
        }
    }
    out + &format!("endsolid {name}\n")
}

const GUIDE: &str = include_str!("tested_guide.md");

pub fn make_kit(folder: &Path) -> Result<Vec<PathBuf>> {
    std::fs::create_dir_all(folder).with_context(|| format!("cannot make {}", folder.display()))?;
    let files = [
        ("bar-flat.stl", box_stl("bar-flat", [80.0, 10.0, 4.0])),
        ("bar-on-edge.stl", box_stl("bar-on-edge", [80.0, 4.0, 10.0])),
        ("bar-upright.stl", box_stl("bar-upright", [10.0, 4.0, 80.0])),
        ("GUIDE.md", GUIDE.to_string()),
        ("motor-warm-up.csv", "minutes,winding_C,housing_C,room_C,current_A,voltage_V,speed_rpm\n0,,,,,,\n1,,,,,,\n2,,,,,,\n5,,,,,,\n10,,,,,,\n20,,,,,,\n30,,,,,,\n45,,,,,,\n60,,,,,,\n".to_string()),
    ];
    files
        .iter()
        .map(|(name, text)| {
            let p = folder.join(name);
            if p.exists() && std::fs::read_to_string(&p).ok().as_deref() != Some(text) {
                bail!("{} is already there and differs: choose another folder", p.display());
            }
            std::fs::write(&p, text)?;
            Ok(p)
        })
        .collect()
}

/// The material of the tests in a file, when all are of the same one.
pub fn only_material(path: &Path) -> Option<String> {
    let all = read(path).ok()?;
    let first = all.first()?.material.clone();
    all.iter().all(|t| t.material == first).then_some(first)
}
