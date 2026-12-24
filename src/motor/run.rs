//! Solving a motor: magnets alone, with current, inductance; and what follows from them.

use super::heat::Warming;
use super::mesh::{MotorMesh, Region, build};
use super::solve::{Field, FieldProblem, Material2d};
use super::spec::{Magnetization, MotorSpec};
use super::steel::Steel;
use super::winding::{Winding, gcd, lcm};
use crate::fem::Progress;
use crate::fields::MU0;
use crate::material::Material;
use anyhow::{Result, bail};
use rayon::prelude::*;
use serde_json::{Value, json};
use std::f64::consts::PI;
use std::sync::atomic::{AtomicUsize, Ordering};

/// Copper at 20 °C: resistivity [Ω·m], its change per kelvin, density [kg/m³].
const COPPER: (f64, f64, f64) = (1.724e-8, 0.00393, 8960.0);
/// Density of sintered NdFeB [kg/m³].
const MAGNET_DENSITY: f64 = 7500.0;

/// Give the magnets their direction: poles point away from the shaft and towards it in turn.
pub fn magnetise(m: &MotorMesh, s: &MotorSpec, mat: &mut [Material2d]) {
    let br = s.remanence_hot();
    for (t, r) in m.region.iter().enumerate() {
        if let Region::Magnet { pole } = r {
            let sign = if pole % 2 == 0 { br } else { -br };
            let p = m.corners(t);
            let dir = match s.magnetization {
                Magnetization::Parallel => (*pole as f64 + 0.5) * 2.0 * PI / s.poles as f64,
                Magnetization::Radial => (p[0][1] + p[1][1] + p[2][1]).atan2(p[0][0] + p[1][0] + p[2][0]),
            };
            mat[t].nu = 1.0 / (MU0 * s.recoil_permeability);
            mat[t].remanence = [sign * dir.cos(), sign * dir.sin()];
        }
    }
}

/// A motor ready to be solved at any rotor position and current.
pub struct Machine<'a> {
    pub spec: &'a MotorSpec,
    pub mesh: &'a MotorMesh,
    pub problem: FieldProblem<'a>,
    winding: Winding,
    /// Area of each half slot [m²].
    coil_area: Vec<[f64; 2]>,
    /// Stack length [m].
    length: f64,
}

impl<'a> Machine<'a> {
    pub fn new(spec: &'a MotorSpec, mesh: &'a MotorMesh, steel: &Material) -> Result<Self> {
        let steels = vec![Steel::new(steel, spec.stacking_factor)?, Steel::new(steel, 1.0)?];
        let mut mat: Vec<Material2d> = mesh.region.iter().map(|r| {
            let steel = match r {
                Region::StatorSteel => Some(0),
                Region::RotorSteel => Some(1),
                _ => None,
            };
            Material2d { steel, nu: 1.0 / MU0, remanence: [0.0; 2] }
        }).collect();
        magnetise(mesh, spec, &mut mat);
        let mut coil_area = vec![[0.0; 2]; mesh.slots];
        for (t, r) in mesh.region.iter().enumerate() {
            if let Region::Coil { slot, h } = r {
                coil_area[*slot as usize][*h as usize] += mesh.area(t);
            }
        }
        Ok(Machine { spec, mesh, problem: FieldProblem::new(mesh, steels, mat), winding: spec.winding()?, coil_area, length: spec.length * 1e-3 })
    }
    /// Conductors in each half slot.
    fn turns(&self) -> f64 {
        // with one layer both halves belong to the same coil
        self.spec.turns_per_coil as f64 / if self.spec.layers == 1 { 2.0 } else { 1.0 }
    }
    /// Current density [A/m²] of every triangle for the three phase currents [A].
    fn density(&self, i: [f64; 3]) -> Vec<f64> {
        self.mesh.region.iter().map(|r| match r {
            Region::Coil { slot, h } => {
                let (s, h) = (*slot as usize, *h as usize);
                let c = self.winding.sides[s][h];
                c.sign as f64 * self.turns() * i[c.phase as usize] / self.spec.parallel_paths as f64 / self.coil_area[s][h]
            }
            _ => 0.0,
        }).collect()
    }
    pub fn solve(&self, shift: usize, currents: [f64; 3], start: Option<&Field>, prog: Progress) -> Result<Field> {
        self.problem.solve(shift, &self.density(currents), true, None, start, prog)
    }
    /// Torque on the rotor, positive towards increasing angle [N·m].
    pub fn torque(&self, f: &Field) -> f64 {
        self.problem.torque(f) * self.length
    }
    /// Flux linkage of the three phases [Wb].
    pub fn linkage(&self, f: &Field) -> [f64; 3] {
        let mut out = [0.0; 3];
        for (s, a) in self.problem.coil_integrals(f).iter().enumerate() {
            for h in 0..2 {
                let c = self.winding.sides[s][h];
                out[c.phase as usize] += c.sign as f64 * self.turns() * a[h] / self.coil_area[s][h] * self.length;
            }
        }
        out.map(|x| x * self.mesh.repeats as f64 / self.spec.parallel_paths as f64)
    }
    /// Self inductance of a phase and mutual inductance between two [H], with the steel as the magnets leave it.
    pub fn inductance(&self, no_load: &Field, prog: Progress) -> Result<(f64, f64)> {
        let nu = self.problem.reluctivity(no_load);
        let f = self.problem.solve(no_load.shift, &self.density([1.0, 0.0, 0.0]), false, Some(&nu), None, prog)?;
        let l = self.linkage(&f);
        Ok((l[0], 0.5 * (l[1] + l[2])))
    }
    /// Ring divisions from one rotor position to the next.
    pub fn stride(&self) -> usize {
        self.mesh.divisions / (self.spec.poles as usize * self.mesh.steps)
    }
}

/// Harmonics of a quantity that changes sign after half a turn, from its values over that half turn.
pub struct Harmonics {
    /// (order, cosine part, sine part)
    pub c: Vec<(usize, f64, f64)>,
}

impl Harmonics {
    pub fn new(v: &[f64]) -> Self {
        let n = v.len();
        let c = (1..n).step_by(2).map(|h| {
            let (mut a, mut b) = (0.0, 0.0);
            for (k, x) in v.iter().enumerate() {
                let (s, c) = ((h * k % (2 * n)) as f64 * PI / n as f64).sin_cos();
                a += x * c;
                b += x * s;
            }
            (h, 2.0 * a / n as f64, 2.0 * b / n as f64)
        }).collect();
        Harmonics { c }
    }
    pub fn derivative(&self) -> Self {
        Harmonics { c: self.c.iter().map(|&(h, a, b)| (h, h as f64 * b, -(h as f64) * a)).collect() }
    }
    pub fn at(&self, t: f64) -> f64 {
        self.c.iter().map(|&(h, a, b)| a * (h as f64 * t).cos() + b * (h as f64 * t).sin()).sum()
    }
    pub fn amplitude(&self, i: usize) -> f64 {
        self.c.get(i).map_or(0.0, |c| c.1.hypot(c.2))
    }
}

/// Samples at k/n of a half turn, sorted into one period of a quantity that repeats `m` times in it.
fn fold(v: &[f64], m: usize) -> Vec<f64> {
    let n = v.len();
    let mut out = vec![0.0; n];
    for (k, x) in v.iter().enumerate() {
        out[k * m % n] = *x;
    }
    out
}

#[derive(Clone, Debug)]
pub struct Quantity {
    pub name: &'static str,
    pub value: f64,
    pub unit: &'static str,
}

pub struct Curve {
    pub name: &'static str,
    pub unit: &'static str,
    /// (electrical degrees, value)
    pub points: Vec<[f64; 2]>,
}

pub struct MotorResult {
    pub spec: MotorSpec,
    /// The steel it was solved with.
    pub steel: Material,
    pub mesh: MotorMesh,
    /// The solved positions over half an electrical turn, with current if there is any.
    pub fields: Vec<Field>,
    pub quantities: Vec<Quantity>,
    pub curves: Vec<Curve>,
    /// Amplitude of the back-EMF's harmonics 1, 3, 5 … [V].
    pub emf_harmonics: Vec<f64>,
    pub warnings: Vec<String>,
    pub seconds: f64,
}

impl MotorResult {
    /// Whether the motor or its steel changed after this solve.
    pub fn stale(&self, spec: Option<&MotorSpec>, materials: &[Material]) -> bool {
        spec != Some(&self.spec) || !materials.iter().any(|m| m.name == self.steel.name && serde_json::to_value(m).ok() == serde_json::to_value(&self.steel).ok())
    }
    pub fn get(&self, name: &str) -> Option<f64> {
        self.quantities.iter().find(|q| q.name == name).map(|q| q.value)
    }
    pub fn summary(&self) -> Value {
        let series: serde_json::Map<String, Value> = self.curves.iter().map(|c| (format!("{} [{}]", c.name, c.unit), json!(c.points))).collect();
        json!({
            "analysis": "Motor",
            "note": format!("{} slots, {} poles, 2D section", self.spec.slots, self.spec.poles),
            "quantities": self.quantities.iter().map(|q| json!({"name": q.name, "value": q.value, "unit": q.unit})).collect::<Vec<_>>(),
            "curves": {"x": "Rotor angle [electrical °]", "series": series},
            "emf_harmonics_v": self.emf_harmonics.iter().take(8).enumerate().map(|(i, v)| json!({"order": 2 * i + 1, "amplitude": v})).collect::<Vec<_>>(),
            "info": {"nodes": self.mesh.nodes.len(), "elements": self.mesh.tris.len(), "rotor_positions": self.mesh.steps, "section_repeats": self.mesh.repeats, "seconds": self.seconds},
            "warnings": self.warnings,
        })
    }
}

/// The value that only `share` of the area exceeds. Leaves out the peaks at sharp corners, which grow with
/// every mesh refinement.
fn exceeded_by(mut v: Vec<(f64, f64)>, share: f64) -> f64 {
    v.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut left = share * v.iter().map(|x| x.1).sum::<f64>();
    for (b, a) in &v {
        left -= a;
        if left <= 0.0 {
            return *b;
        }
    }
    0.0
}

/// Rounds in which the magnets' temperature and the losses are fitted to each other.
const HEAT_ROUNDS: usize = 5;

pub fn run(spec: &MotorSpec, materials: &[Material], prog: Progress) -> Result<MotorResult> {
    let t0 = std::time::Instant::now();
    spec.check()?;
    prog.report(0.0, "Meshing the motor section")?;
    let mut mesh = build(spec)?;
    let mut now = spec.clone();
    if spec.housing_resistance > 0.0 {
        now.magnet_temperature = spec.ambient_temperature;
    }
    for round in 1.. {
        let (mut r, magnet) = once(&now, mesh, materials, round == 1, prog)?;
        let off = magnet.map_or(0.0, |m| m - r.spec.magnet_temperature);
        if off.abs() < 1.0 || round == HEAT_ROUNDS {
            if off.abs() >= 1.0 {
                r.warnings.push(format!("the magnets' temperature still changed by {off:.1} K in the last round"));
            }
            r.spec = spec.clone();
            r.seconds = t0.elapsed().as_secs_f64();
            return Ok(r);
        }
        now.magnet_temperature = r.spec.magnet_temperature + off;
        mesh = r.mesh;
    }
    unreachable!()
}

/// Solve with the magnets at the given temperature; with cooling given, also the temperature they then reach.
/// `guess`: begin at the temperature the copper loss alone leads to.
fn once(spec: &MotorSpec, mesh: MotorMesh, materials: &[Material], guess: bool, prog: Progress) -> Result<(MotorResult, Option<f64>)> {
    let mut own = spec.clone();
    let Some(steel) = materials.iter().find(|m| m.name == spec.steel) else {
        let known: Vec<&str> = materials.iter().filter(|m| !m.bh_curve.is_empty()).map(|m| m.name.as_str()).collect();
        bail!("steel: no material '{}'; materials with a magnetisation curve: {}", spec.steel, known.join(", "));
    };
    let mut warnings = vec![];
    if steel.bh_curve.is_empty() {
        warnings.push(format!("'{}' has no magnetisation curve (bh_curve), so saturation is ignored and torque may be too high", steel.name));
    }
    // copper
    let coil = spec.coil_space()? * 1e-6 / if spec.layers == 1 { 1.0 } else { 2.0 };
    let wire = coil * spec.slot_fill / spec.turns_per_coil as f64;
    let q_shape = spec.slot()?;
    let (r3, r4) = (q_shape.p[2][0].hypot(q_shape.p[2][1]) * 1e-3, q_shape.r_yoke * 1e-3);
    let span = PI * (r3 + r4) * spec.coil_span as f64 / spec.slots as f64;
    let end = PI / 2.0 * (span - if spec.layers == 1 { 0.0 } else { coil / (r4 - r3).abs() });
    let paths = spec.parallel_paths as f64;
    let turn = 2.0 * (spec.length * 1e-3 + end);
    let coils_per_phase = spec.winding()?.coils_per_phase as f64;
    let resistance_at = |t: f64| COPPER.0 * (1.0 + COPPER.1 * (t - 20.0)) * turn * spec.turns_per_coil as f64 / wire * coils_per_phase / (paths * paths);
    let copper_at = |t: f64| 1.5 * spec.current * spec.current * resistance_at(t);
    if spec.housing_resistance > 0.0 && !(steel.thermal_conductivity > 0.0) {
        bail!("'{}' has no thermal_conductivity, which the temperatures need: give it one with define_material, or set housing_resistance to 0", steel.name);
    }
    let warming = if spec.housing_resistance > 0.0 { Some(Warming::new(&mesh, spec, steel.thermal_conductivity)?) } else { None };
    let settle = |iron: f64, weight: &[f64]| warming.as_ref().map(|w| w.settle(&mesh, spec, steel.thermal_conductivity, copper_at(20.0), COPPER.1, iron, weight)).transpose();
    if guess && let Some(t) = settle(0.0, &[])? {
        own.magnet_temperature = t.magnet;
    }
    let spec = &own;
    let m = Machine::new(spec, &mesh, steel)?;
    let (n, stride) = (mesh.steps, m.stride());
    let loaded = spec.current > 0.0;
    let total = n * if loaded { 2 } else { 1 } + 1;
    let done = AtomicUsize::new(0);
    let sweep = |currents: &(dyn Fn(usize) -> [f64; 3] + Sync), start: Option<&[Field]>, what: &str| -> Result<Vec<Field>> {
        (0..n).into_par_iter().map(|k| {
            prog.check()?;
            let f = m.solve(k * stride, currents(k), start.map(|s| &s[k]), prog)?;
            let d = done.fetch_add(1, Ordering::Relaxed) + 1;
            prog.report(d as f64 / total as f64, what)?;
            Ok(f)
        }).collect()
    };
    let electrical = |k: usize| k as f64 * PI / n as f64;
    let no_load = sweep(&|_| [0.0; 3], None, "Turning the rotor without current")?;
    let link0: Vec<[f64; 3]> = no_load.iter().map(|f| m.linkage(f)).collect();
    let har: [Harmonics; 3] = std::array::from_fn(|p| Harmonics::new(&link0.iter().map(|l| l[p]).collect::<Vec<_>>()));
    // linkage of phase p ≈ Λ cos(θ − φ_p); torque per amp is highest with the current along its derivative
    let phase = har.each_ref().map(|h| h.c[0].2.atan2(h.c[0].1));
    let gamma = spec.advance_angle.to_radians();
    let current = |k: usize| phase.map(|p| -spec.current * (electrical(k) - p + gamma).sin());
    let load = if loaded { Some(sweep(&current, Some(&no_load), "Turning the rotor with current")?) } else { None };
    let (self_l, mutual) = m.inductance(&no_load[0], prog)?;
    prog.report(1.0, "Motor solved")?;

    let mut q = vec![];
    let mut put = |name, value: f64, unit| q.push(Quantity { name, value, unit });
    let pp = spec.poles as f64 / 2.0;
    let rps = spec.speed_rpm * 2.0 * PI / 60.0;
    let range = |v: &[f64]| v.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, x| (a.0.min(*x), a.1.max(*x)));
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;

    // cogging
    let per_half = (lcm(spec.slots, spec.poles) / spec.poles) as usize;
    let cog: Vec<f64> = no_load.iter().map(|f| m.torque(f)).collect();
    let cog_mean = mean(&cog);
    let (lo, hi) = range(&cog);
    let folds = gcd(n as u32, 3 * per_half as u32) == 1;
    let unfold = |v: &[f64], times: usize| -> Vec<[f64; 2]> {
        let times = if folds { times } else { 1 };
        let one = fold(v, times);
        let all = n * times;
        (0..=all).map(|i| [180.0 * i as f64 / all as f64, one[i % n]]).collect()
    };
    let mut curves = vec![];
    let k_lambda = har[0].amplitude(0);
    let emf = har[0].derivative();
    let volts = pp * rps;
    let emf_harmonics: Vec<f64> = (0..emf.c.len()).map(|i| emf.amplitude(i) * volts).collect();

    let fields = load.unwrap_or(no_load);
    let flux: Vec<Vec<[f64; 2]>> = fields.par_iter().map(|f| (0..mesh.tris.len()).map(|t| {
        let b = m.problem.flux(f, t);
        [(b[0][0] + b[1][0] + b[2][0]) / 3.0, (b[0][1] + b[1][1] + b[2][1]) / 3.0]
    }).collect()).collect();
    let peak = |t: usize| flux.iter().map(|b| b[t][0].hypot(b[t][1])).fold(0.0, f64::max);
    // iron loss from the course of the flux density in every stator triangle over half a turn
    let sheet = &m.problem.steels[0];
    let hz = pp * spec.speed_rpm / 60.0;
    let (mut iron, mut area) = (0.0, [0.0; 4]);
    let mut iron_in = vec![0.0; mesh.stator_tris];
    let (mut teeth, mut yoke, mut weakest) = (vec![], vec![], vec![]);
    for (t, r) in mesh.region.iter().enumerate() {
        let a = mesh.area(t);
        match r {
            Region::StatorSteel => {
                area[0] += a;
                let bp = sheet.in_sheet(peak(t));
                let p = mesh.corners(t);
                let rad = (p[0][0] + p[1][0] + p[2][0]).hypot(p[0][1] + p[1][1] + p[2][1]) / 3.0;
                if (rad - r4) * spec.outward() > 0.0 {
                    yoke.push((bp, a));
                } else if (rad - r3) * spec.outward() > 0.0 {
                    teeth.push((bp, a));
                }
                if let Some(l) = &steel.iron_loss {
                    // mean of (dB/dt)², with B back at its negative after half a turn
                    let mut sq = 0.0;
                    for k in 0..n {
                        let (x, y, s) = if k + 1 < n { (flux[k][t], flux[k + 1][t], 1.0) } else { (flux[k][t], flux[0][t], -1.0) };
                        sq += (s * y[0] - x[0]).powi(2) + (s * y[1] - x[1]).powi(2);
                    }
                    let rate = sq * n as f64 * (2.0 * hz / spec.stacking_factor).powi(2);
                    iron_in[t] = l.k_h * hz * bp.powf(l.beta) + l.k_e * rate / (2.0 * PI * PI);
                    iron += a * iron_in[t];
                }
            }
            Region::RotorSteel => area[1] += a,
            Region::Magnet { .. } => {
                area[2] += a;
                let d = m.problem.mat[t].remanence;
                let br = d[0].hypot(d[1]);
                let low = flux.iter().map(|b| (b[t][0] * d[0] + b[t][1] * d[1]) / br).fold(f64::INFINITY, f64::min);
                weakest.push((-low, a));
            }
            _ => {}
        }
    }
    let scale = mesh.repeats as f64 * m.length;
    let stator_mass = area[0] * scale * spec.stacking_factor * steel.density;
    let iron = iron * scale * spec.stacking_factor * steel.density;
    let warm = settle(iron, &iron_in)?;
    let winding_temperature = warm.map_or(spec.winding_temperature, |t| t.winding);
    let (resistance, copper_loss) = (resistance_at(winding_temperature), copper_at(winding_temperature));
    let copper_mass = 3.0 * coils_per_phase * spec.turns_per_coil as f64 * wire * turn * COPPER.2;
    let mass = stator_mass + area[1] * scale * steel.density + area[2] * scale * MAGNET_DENSITY + copper_mass;

    if loaded {
        let torque: Vec<f64> = fields.iter().map(|f| m.torque(f)).collect();
        let link: Vec<[f64; 3]> = fields.iter().map(|f| m.linkage(f)).collect();
        let (avg, (lo, hi)) = (mean(&torque), range(&torque));
        // the same torque from the electrical side: Σ i·dλ/dθ
        let slope: [Harmonics; 3] = std::array::from_fn(|p| Harmonics::new(&link.iter().map(|l| l[p]).collect::<Vec<_>>()).derivative());
        let from_emf = pp * mean(&(0..n).map(|k| (0..3).map(|p| current(k)[p] * slope[p].at(electrical(k))).sum::<f64>()).collect::<Vec<_>>());
        put("Average torque", avg, "N·m");
        put("Torque from EMF and current", from_emf, "N·m");
        if avg.abs() > 1e-9 {
            put("Torque ripple", 100.0 * (hi - lo) / avg.abs(), "%");
        }
        put("Torque constant", avg / spec.current, "N·m/A");
        let full = k_lambda * 1.5 * pp * spec.current;
        if (avg - from_emf).abs() > 0.02 * full {
            warnings.push(format!("two ways to calculate the torque differ: {avg:.4} N·m from the air gap, {from_emf:.4} N·m from EMF and current; try mesh_quality fine or more steps"));
        }
        curves.push(Curve { name: "Torque", unit: "N·m", points: unfold(&torque, 3) });
    }
    put("Cogging torque", hi - lo, "N·m");
    put("Average cogging torque", cog_mean, "N·m");
    if cog_mean.abs() > 0.05 * (hi - lo) && cog_mean.abs() > 1e-3 * k_lambda * pp * spec.current.max(1.0) {
        warnings.push(format!("the cogging torque should average zero but averages {cog_mean:.2e} N·m; try more steps or mesh_quality fine"));
    }
    curves.push(Curve { name: "Cogging torque", unit: "N·m", points: unfold(&cog, per_half) });
    curves.push(Curve { name: "Flux linkage", unit: "Wb", points: (0..=n).map(|k| [180.0 * k as f64 / n as f64, if k < n { link0[k][0] } else { -link0[0][0] }]).collect() });
    curves.push(Curve { name: "Back-EMF", unit: "V", points: (0..=2 * n).map(|k| [90.0 * k as f64 / n as f64, emf.at(k as f64 * PI / (2 * n) as f64) * volts]).collect() });
    put("Back-EMF, first harmonic", k_lambda * volts, "V");
    put("Speed constant", 60.0 / (2.0 * PI) / (3f64.sqrt() * pp * k_lambda), "rpm/V");
    put("Magnet flux linkage", k_lambda, "Wb");
    put("Self inductance", self_l, "H");
    put("Mutual inductance", mutual, "H");
    put("Phase resistance", resistance, "Ω");
    put("Current density", spec.current / 2f64.sqrt() / paths / (wire * 1e6), "A/mm² RMS");
    put("Copper loss", copper_loss, "W");
    if steel.iron_loss.is_some() {
        put("Stator iron loss", iron, "W");
        if loaded && spec.speed_rpm > 0.0 {
            let out = mean(&fields.iter().map(|f| m.torque(f)).collect::<Vec<_>>()) * rps;
            if out > 0.0 {
                put("Efficiency", 100.0 * out / (out + copper_loss + iron), "%");
            }
        }
    } else {
        warnings.push(format!("'{}' has no iron-loss numbers, so iron loss and efficiency are left out", steel.name));
    }
    put("Highest tooth flux density", exceeded_by(teeth, 0.02), "T");
    put("Highest yoke flux density", exceeded_by(yoke, 0.02), "T");
    let lowest = -exceeded_by(weakest, 0.02);
    put("Lowest magnet flux density", lowest, "T");
    let opposing = (spec.remanence_hot() - lowest) / (MU0 * spec.recoil_permeability);
    let reserve = (spec.knee_field() / opposing.max(1.0)).min(100.0);
    put("Demagnetisation reserve", reserve, "×");
    if reserve < 1.1 {
        warnings.push(format!(
            "{}: at {:.0} °C they stand an opposing field of about {:.0} kA/m and get {:.0}. Use a grade with more coercivity (M, H, SH …), thicker or cooler magnets, or less current",
            if reserve < 1.0 { "part of the magnets loses its magnetisation for good" } else { "the magnets have hardly any reserve before they lose magnetisation" },
            spec.magnet_temperature,
            spec.knee_field() / 1e3,
            opposing / 1e3
        ));
    }
    let hottest = warm.map_or(spec.winding_temperature, |t| t.hottest);
    if let Some(t) = warm {
        put("Winding temperature", t.winding, "°C");
        put("Hottest winding spot", t.hottest, "°C");
        put("Magnet temperature", t.magnet, "°C");
        put("Stator surface temperature", t.surface, "°C");
    }
    if hottest > spec.winding_limit {
        warnings.push(format!("the winding reaches {hottest:.0} °C, more than its insulation stands ({:.0} °C, winding_limit)", spec.winding_limit));
    }
    put("Active mass", mass, "kg");
    if let Some(b) = q.iter().find(|x| !x.value.is_finite()) {
        bail!("{} could not be calculated for this motor", b.name);
    }
    drop(m);
    let result = MotorResult { spec: spec.clone(), steel: steel.clone(), mesh, fields, quantities: q, curves, emf_harmonics, warnings, seconds: 0.0 };
    Ok((result, warm.map(|t| t.magnet)))
}
