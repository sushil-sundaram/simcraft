//! Solving a motor: magnets alone, with current, inductance; and what follows from them.

use super::heat::{Load, Losses, RUNAWAY, Temperatures, Warming};
use super::mesh::{MotorMesh, Region, build, build_part};
use super::solve::{Field, FieldProblem, Material2d};
use super::spec::{DiscLayout, Flux, MagnetLayout, Magnetization, MotorSpec};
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
/// Relative permeability of iron that stands for a plane of symmetry.
const IDEAL: f64 = 1e5;
/// Density of sintered NdFeB [kg/m³].
const MAGNET_DENSITY: f64 = 7500.0;

/// Give the magnets their direction: poles point away from the shaft and towards it in turn.
pub fn magnetise(m: &MotorMesh, s: &MotorSpec, mat: &mut [Material2d]) {
    let br = s.remanence_hot();
    for (t, r) in m.region.iter().enumerate() {
        if let Region::Magnet { pole } = r {
            let sign = if pole % 2 == 0 { br } else { -br };
            let p = m.corners(t);
            let axis = (*pole as f64 + 0.5) * 2.0 * PI / s.poles as f64;
            let at = (p[0][1] + p[1][1] + p[2][1]).atan2(p[0][0] + p[1][0] + p[2][0]);
            let dir = match s.magnetization {
                // square to its own faces; the two pieces of a V lean towards each other
                _ if s.buried() => {
                    let lean = if s.magnet_layout == MagnetLayout::V { (180.0 - s.magnet_v_angle).to_radians() / 2.0 } else { 0.0 };
                    axis - lean * (at - axis).sin().signum()
                }
                Magnetization::Parallel => axis,
                Magnetization::Radial => at,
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
                // a rotor around buried magnets is made of sheets like the stator
                Region::RotorSteel => Some(!spec.buried() as u8),
                _ => None,
            };
            Material2d { steel, nu: 1.0 / MU0, remanence: [0.0; 2] }
        }).collect();
        if let Some(s) = spec.slice {
            let bottom = spec.slot()?.r_yoke * 1e-3;
            for (t, m) in mat.iter_mut().enumerate() {
                let p = mesh.corners(t);
                let beyond = (0..3).all(|k| p[k][0].hypot(p[k][1]) > bottom * (1.0 - 1e-7));
                if s.ideal_yoke && mesh.region[t] == Region::StatorSteel && beyond || s.ideal_rotor && mesh.region[t] == Region::RotorSteel {
                    *m = Material2d { steel: None, nu: 1.0 / (MU0 * IDEAL), remanence: [0.0; 2] };
                }
            }
        }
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

/// How one solved section counts in the motor: a round motor is one section, a flat one a ring at each of several radii.
struct Share {
    torque: f64,
    linkage: f64,
    /// Share of a wire's current that this half of a tooth's coil sees.
    current: f64,
    volume: f64,
    pull: f64,
}
/// The sections a motor is calculated from.
fn sections(spec: &MotorSpec) -> Result<Vec<(MotorSpec, MotorMesh, Share)>> {
    if spec.flux == Flux::Radial {
        return Ok(vec![(spec.clone(), build(spec)?, Share { torque: 1.0, linkage: 1.0, current: 1.0, volume: 1.0, pull: 1.0 })]);
    }
    let sides = if spec.disc_layout == DiscLayout::Single { 1.0 } else { 2.0 };
    let (turns, current) = if spec.yokeless() { (1.0, 0.5) } else { (sides, 1.0) };
    (0..spec.slices).into_par_iter().map(|i| {
        let (_, s) = spec.ring(i);
        let k = s.slice.map_or(1, |s| s.copies) as f64;
        Ok((s.clone(), build_part(&s, false)?, Share { torque: sides / (k * k), linkage: turns / k, current, volume: sides / k, pull: 1.0 / k }))
    }).collect()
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
    /// What it runs over; most over the rotor's angle.
    pub over: &'static str,
    pub points: Vec<[f64; 2]>,
}

pub const ANGLE: &str = "electrical °";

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
        let series: serde_json::Map<String, Value> = self.curves.iter().map(|c| (if c.over == ANGLE { format!("{} [{}]", c.name, c.unit) } else { format!("{} [{}] over {}", c.name, c.unit, c.over) }, json!(c.points))).collect();
        json!({
            "analysis": "Motor",
            "note": match self.spec.flux {
                Flux::Radial => format!("{} slots, {} poles, 2D section", self.spec.slots, self.spec.poles),
                Flux::Axial => format!("{} slots, {} poles, flat motor as {} rings; fields and pictures are those of the middle ring", self.spec.slots, self.spec.poles, self.spec.slices),
            },
            "quantities": self.quantities.iter().map(|q| json!({"name": q.name, "value": q.value, "unit": q.unit})).collect::<Vec<_>>(),
            "curves": {"x": "Rotor angle [electrical °], unless a name says otherwise", "series": series},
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
    let mut parts = sections(spec)?;
    let mut now = spec.clone();
    if spec.housing_resistance > 0.0 {
        now.magnet_temperature = spec.ambient_temperature;
    }
    for round in 1.. {
        let (mut r, magnet) = once(&now, parts, materials, round == 1, prog)?;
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
        parts = sections(&now)?;
    }
    unreachable!()
}

/// The winding of a motor: phase resistance at 20 °C [Ω], mass [kg], and copper area of one turn [m²].
pub struct Copper {
    pub cold: f64,
    pub mass: f64,
    wire: f64,
}
/// Change of copper's resistance per kelvin.
pub const COPPER_GROWTH: f64 = COPPER.1;
pub fn copper(spec: &MotorSpec) -> Result<Copper> {
    if spec.flux == Flux::Axial {
        return disc_copper(spec);
    }
    let coil = spec.coil_space()? * 1e-6 / if spec.layers == 1 { 1.0 } else { 2.0 };
    let wire = coil * spec.slot_fill / spec.turns_per_coil as f64;
    let q = spec.slot()?;
    let (r3, r4) = (q.p[2][0].hypot(q.p[2][1]) * 1e-3, q.r_yoke * 1e-3);
    let span = PI * (r3 + r4) * spec.coil_span as f64 / spec.slots as f64;
    let end = PI / 2.0 * (span - if spec.layers == 1 { 0.0 } else { coil / (r4 - r3).abs() });
    let paths = spec.parallel_paths as f64;
    let turn = 2.0 * (spec.length * 1e-3 + end);
    let coils = spec.winding()?.coils_per_phase as f64;
    let turns = spec.turns_per_coil as f64;
    Ok(Copper { cold: COPPER.0 * turn * turns / wire * coils / (paths * paths), mass: 3.0 * coils * turns * wire * turn * COPPER.2, wire })
}

/// What the angle between current and voltage does.
struct Angles {
    /// Of most torque, ahead of the back-EMF [rad], and that torque [N·m].
    angle: f64,
    torque: f64,
    /// Torque at each angle [°].
    curve: Vec<[f64; 2]>,
    /// Along the magnets and across them, at about the best angle [H].
    inductance: [f64; 2],
}

/// Torque at current angles from 0 to 90°, from the flux linkage at a few rotor positions: the parts of it that turn with
/// the rotor's field and across it.
fn best_angle(all: &[(Machine, &Share)], no_load: &[Vec<Field>], phase: &[f64; 3], magnets: f64, prog: Progress) -> Result<Angles> {
    const STEPS: usize = 9;
    const POSITIONS: usize = 4;
    let (n, i, poles) = (all[0].0.mesh.steps, all[0].0.spec.current, all[0].0.spec.poles / all[0].0.spec.slice.map_or(1, |s| s.copies));
    // spread over the 60° in which everything repeats
    let at: Vec<usize> = (0..POSITIONS).map(|k| ((k as f64 + 0.5) * n as f64 / (3 * POSITIONS) as f64).round() as usize % n).collect();
    let count = at.len() * all.len();
    let jobs: Vec<(usize, usize, usize)> = (0..=STEPS).flat_map(|a| at.iter().flat_map(move |&k| (0..all.len()).map(move |j| (a, k, j)))).collect();
    let angle = |a: usize| a as f64 * PI / 2.0 / STEPS as f64;
    let parts: Vec<[f64; 2]> = jobs.par_iter().map(|&(a, k, j)| {
        let (m, s) = &all[j];
        prog.check()?;
        let turn = phase.map(|p| k as f64 * PI / n as f64 - p);
        let link = m.linkage(&m.solve(k * m.stride(), turn.map(|t| -i * s.current * (t + angle(a)).sin()), Some(&no_load[j][k]), prog)?);
        let along = |f: fn(f64) -> f64| (0..3).map(|p| link[p] * f(turn[p])).sum::<f64>() / 1.5 * s.linkage;
        Ok([along(f64::cos), -along(f64::sin)])
    }).collect::<Result<_>>()?;
    let mean: Vec<[f64; 2]> = parts.chunks(count).map(|c| [0, 1].map(|x| c.iter().map(|v| v[x]).sum::<f64>() / at.len() as f64)).collect();
    let torque: Vec<f64> = mean.iter().enumerate().map(|(a, l)| 0.75 * poles as f64 * i * (l[0] * angle(a).cos() + l[1] * angle(a).sin())).collect();
    let top = (0..=STEPS).max_by(|a, b| torque[*a].total_cmp(&torque[*b])).unwrap_or(0);
    // a parabola through the highest and its neighbours
    let (mut best, mut most) = (angle(top), torque[top]);
    if top > 0 && top < STEPS {
        let (a, b, c) = (torque[top - 1], torque[top], torque[top + 1]);
        let x = 0.5 * (a - c) / (a - 2.0 * b + c);
        best += x * angle(1);
        most = b - 0.25 * (a - c) * x;
    }
    // with current in both directions
    let near = top.clamp(1, STEPS - 1);
    Ok(Angles {
        angle: best,
        torque: most,
        curve: torque.iter().enumerate().map(|(a, t)| [angle(a).to_degrees(), *t]).collect(),
        inductance: [(magnets - mean[near][0]) / (i * angle(near).sin()), mean[near][1] / (i * angle(near).cos())],
    })
}

/// Coils of a flat motor: along the teeth, and around their inner and outer ends in half circles.
fn disc_copper(spec: &MotorSpec) -> Result<Copper> {
    let half = if spec.layers == 1 { 1.0 } else { 2.0 };
    let turns = spec.turns_per_coil as f64;
    let wire = spec.coil_space()? * 1e-6 / half * spec.slot_fill / turns;
    let (ro, ri) = (spec.outer_diameter * 0.5e-3, spec.inner_diameter * 0.5e-3);
    let side = spec.slot_width * 1e-3 / half;
    let end = |r: f64| PI / 2.0 * (2.0 * PI * r * spec.coil_span as f64 / spec.slots as f64 - if spec.layers == 1 { 0.0 } else { side }).max(side / 2.0);
    let turn = 2.0 * (ro - ri) + end(ro) + end(ri);
    // two stators, or a yoke with coils on both faces
    let sets = if spec.disc_layout == DiscLayout::Single || spec.yokeless() { 1.0 } else { 2.0 };
    let coils = spec.winding()?.coils_per_phase as f64 * sets;
    let paths = spec.parallel_paths as f64;
    Ok(Copper { cold: COPPER.0 * turn * turns / wire * coils / (paths * paths), mass: 3.0 * coils * turns * wire * turn * COPPER.2, wire })
}

/// Solve with the magnets at the given temperature; with cooling given, also the temperature they then reach.
/// `guess`: begin at the temperature the copper loss alone leads to.
fn once(spec: &MotorSpec, sections: Vec<(MotorSpec, MotorMesh, Share)>, materials: &[Material], guess: bool, prog: Progress) -> Result<(MotorResult, Option<f64>)> {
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
    let Copper { cold, mass: copper_mass, wire } = copper(spec)?;
    // the one whose field is shown; the only one of a round motor
    let shown = sections.len() / 2;
    let mesh = &sections[shown].1;
    let paths = spec.parallel_paths as f64;
    let resistance_at = |t: f64| cold * (1.0 + COPPER.1 * (t - 20.0));
    let copper_at = |t: f64| 1.5 * spec.current * spec.current * resistance_at(t);
    if spec.housing_resistance > 0.0 && !(steel.thermal_conductivity > 0.0) {
        bail!("'{}' has no thermal_conductivity, which the temperatures need: give it one with define_material, or set housing_resistance to 0", steel.name);
    }
    let warming = |iron: [f64; 2], spread: [&[f64]; 2]| -> Result<Option<Warming>> {
        if !(spec.housing_resistance > 0.0) {
            return Ok(None);
        }
        if !(steel.specific_heat > 0.0) {
            bail!("'{}' has no specific_heat, which warming up needs: give it one with define_material, or set housing_resistance to 0", steel.name);
        }
        let losses = Losses { cold: 1.5 * resistance_at(20.0), growth: COPPER.1, iron };
        Warming::new(mesh, spec, (steel.thermal_conductivity, steel.density * steel.specific_heat), copper_mass, losses, spread).map(Some)
    };
    let hertz = |rpm: f64| spec.poles as f64 * rpm / 120.0;
    if guess && spec.housing_resistance > 0.0 {
        let none = vec![0.0; mesh.stator_tris];
        let long: f64 = spec.cycle.iter().map(|c| c.seconds).sum();
        // the current that heats as much as the whole cycle; stages that give a torque are not known yet
        let mean = if spec.cycle.is_empty() { spec.current } else { (spec.cycle.iter().map(|c| c.seconds * c.current.unwrap_or(0.0).powi(2)).sum::<f64>() / long).sqrt() };
        if let Some(t) = warming([0.0; 2], [&none, &none])?.and_then(|w| w.steady(&Load { seconds: 0.0, current: mean, hz: 0.0 })) {
            own.magnet_temperature = t.magnet;
        }
    }
    let spec = &own;
    let specs: Vec<MotorSpec> = sections.iter().map(|s| MotorSpec { magnet_temperature: own.magnet_temperature, ..s.0.clone() }).collect();
    let parts: Vec<(Machine, &Share)> = sections.iter().zip(&specs).map(|((_, mesh, share), s)| Ok((Machine::new(s, mesh, steel)?, share))).collect::<Result<_>>()?;
    let m = &parts[shown].0;
    let n = mesh.steps;
    // what the sections give together at rotor position k
    let torque_of = |f: &[Vec<Field>], k: usize| parts.iter().zip(f).map(|((m, s), f)| s.torque * m.torque(&f[k])).sum::<f64>();
    let linkage_of = |f: &[Vec<Field>], k: usize| parts.iter().zip(f).fold([0.0; 3], |a, ((m, s), f)| {
        let l = m.linkage(&f[k]);
        std::array::from_fn(|p| a[p] + s.linkage * l[p])
    });
    let loaded = spec.current > 0.0;
    let total = parts.len() * n * if loaded { 2 } else { 1 } + 1;
    let done = AtomicUsize::new(0);
    let sweep = |currents: &(dyn Fn(usize) -> [f64; 3] + Sync), start: Option<&[Vec<Field>]>, what: &str| -> Result<Vec<Vec<Field>>> {
        let all: Vec<Field> = (0..parts.len() * n).into_par_iter().map(|j| {
            prog.check()?;
            let (i, k) = (j / n, j % n);
            let (m, s) = &parts[i];
            let f = m.solve(k * m.stride(), currents(k).map(|c| c * s.current), start.map(|s| &s[i][k]), prog)?;
            let d = done.fetch_add(1, Ordering::Relaxed) + 1;
            prog.report(d as f64 / total as f64, what)?;
            Ok(f)
        }).collect::<Result<_>>()?;
        let mut all = all.into_iter();
        Ok(parts.iter().map(|_| all.by_ref().take(n).collect()).collect())
    };
    let electrical = |k: usize| k as f64 * PI / n as f64;
    let no_load = sweep(&|_| [0.0; 3], None, "Turning the rotor without current")?;
    let link0: Vec<[f64; 3]> = (0..n).map(|k| linkage_of(&no_load, k)).collect();
    let har: [Harmonics; 3] = std::array::from_fn(|p| Harmonics::new(&link0.iter().map(|l| l[p]).collect::<Vec<_>>()));
    // linkage of phase p ≈ Λ cos(θ − φ_p); torque per amp is highest with the current along its derivative
    let phase = har.each_ref().map(|h| h.c[0].2.atan2(h.c[0].1));
    let search = if loaded && (spec.buried() || spec.best_angle) { Some(best_angle(&parts, &no_load, &phase, har[0].amplitude(0), prog)?) } else { None };
    let gamma = match &search {
        Some(s) if spec.best_angle => s.angle,
        _ => spec.advance_angle.to_radians(),
    };
    let current = |k: usize| phase.map(|p| -spec.current * (electrical(k) - p + gamma).sin());
    let load = if loaded { Some(sweep(&current, Some(&no_load), "Turning the rotor with current")?) } else { None };
    let (mut self_l, mut mutual) = (0.0, 0.0);
    for ((m, s), f) in parts.iter().zip(&no_load) {
        let l = m.inductance(&f[0], prog)?;
        self_l += s.linkage * s.current * l.0;
        mutual += s.linkage * s.current * l.1;
    }
    prog.report(1.0, "Motor solved")?;

    let mut q = vec![];
    let mut put = |name, value: f64, unit| q.push(Quantity { name, value, unit });
    let pp = spec.poles as f64 / 2.0;
    let rps = spec.speed_rpm * 2.0 * PI / 60.0;
    let range = |v: &[f64]| v.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, x| (a.0.min(*x), a.1.max(*x)));
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;

    // cogging
    let per_half = (lcm(spec.slots, spec.poles) / spec.poles) as usize;
    let cog: Vec<f64> = (0..n).map(|k| torque_of(&no_load, k)).collect();
    let pull = parts.iter().zip(&no_load).map(|((m, s), f)| s.pull * m.spec.length * 1e-3 * mean(&f.iter().map(|f| m.problem.pull(f)).collect::<Vec<_>>())).sum::<f64>();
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
    let torque: Vec<f64> = if loaded { (0..n).map(|k| torque_of(&fields, k)).collect() } else { vec![0.0; n] };
    let link: Vec<[f64; 3]> = (0..n).map(|k| linkage_of(&fields, k)).collect();
    // iron loss from the course of the flux density in every stator triangle over half a turn
    let sheet = &m.problem.steels[0];
    let hz = pp * spec.speed_rpm / 60.0;
    // volumes of stator steel, rotor steel and magnets
    let mut volume = [0.0; 3];
    // loss per volume and Hz from turning the magnetisation, per Hz² from eddy currents, and their sums over the motor
    let mut iron_in = [vec![], vec![]];
    let mut iron_per = [0.0; 2];
    let (mut teeth, mut yoke, mut weakest) = (vec![], vec![], vec![]);
    for ((m, share), fields) in parts.iter().zip(&fields) {
        let mesh = m.mesh;
        iron_in = [vec![0.0; mesh.stator_tris], vec![0.0; mesh.stator_tris]];
        // radii between which the coils lie
        let q = m.spec.slot()?;
        let (r3, r4) = (q.p[2][0].hypot(q.p[2][1]) * 1e-3, q.r_yoke * 1e-3);
        let size = mesh.repeats as f64 * m.length * share.volume;
        let flux: Vec<Vec<[f64; 2]>> = fields.par_iter().map(|f| (0..mesh.tris.len()).map(|t| {
            let b = m.problem.flux(f, t);
            [(b[0][0] + b[1][0] + b[2][0]) / 3.0, (b[0][1] + b[1][1] + b[2][1]) / 3.0]
        }).collect()).collect();
        let peak = |t: usize| flux.iter().map(|b| b[t][0].hypot(b[t][1])).fold(0.0, f64::max);
        for (t, r) in mesh.region.iter().enumerate() {
            let a = mesh.area(t) * size;
            match r {
                // iron that only stands for symmetry
                Region::StatorSteel | Region::RotorSteel if m.problem.mat[t].steel.is_none() => {}
                Region::StatorSteel => {
                    volume[0] += a;
                    let bp = sheet.in_sheet(peak(t));
                    let p = mesh.corners(t);
                    let rad = (p[0][0] + p[1][0] + p[2][0]).hypot(p[0][1] + p[1][1] + p[2][1]) / 3.0;
                    if (rad - r4) * m.spec.outward() > 0.0 {
                        yoke.push((bp, a));
                    } else if (rad - r3) * m.spec.outward() > 0.0 {
                        teeth.push((bp, a));
                    }
                    if let Some(l) = &steel.iron_loss {
                        // mean of (dB/dt)², with B back at its negative after half a turn
                        let mut sq = 0.0;
                        for k in 0..n {
                            let (x, y, s) = if k + 1 < n { (flux[k][t], flux[k + 1][t], 1.0) } else { (flux[k][t], flux[0][t], -1.0) };
                            sq += (s * y[0] - x[0]).powi(2) + (s * y[1] - x[1]).powi(2);
                        }
                        let rate = sq * n as f64 * (2.0 / spec.stacking_factor).powi(2);
                        let at = [l.k_h * bp.powf(l.beta), l.k_e * rate / (2.0 * PI * PI)];
                        for k in 0..2 {
                            iron_in[k][t] = at[k];
                            iron_per[k] += a * at[k];
                        }
                    }
                }
                Region::RotorSteel => volume[1] += a,
                Region::Magnet { .. } => {
                    volume[2] += a;
                    let d = m.problem.mat[t].remanence;
                    let br = d[0].hypot(d[1]);
                    let low = flux.iter().map(|b| (b[t][0] * d[0] + b[t][1] * d[1]) / br).fold(f64::INFINITY, f64::min);
                    weakest.push((-low, a));
                }
                _ => {}
            }
        }
    }
    let stator_mass = volume[0] * spec.stacking_factor * steel.density;
    let iron_per = iron_per.map(|p| p * spec.stacking_factor * steel.density);
    let iron = iron_per[0] * hz + iron_per[1] * hz * hz;
    let warming = warming(iron_per, [&iron_in[0], &iron_in[1]])?;
    let per_ampere = if loaded { mean(&torque) / spec.current } else { 0.0 };
    let course = match &warming {
        Some(w) => {
            let loads: Vec<Load> = if spec.cycle.is_empty() {
                vec![Load { seconds: 1.0, current: spec.current, hz }]
            } else {
                spec.cycle.iter().map(|c| Load { seconds: c.seconds, current: c.current.unwrap_or_else(|| if per_ampere == 0.0 { 0.0 } else { c.torque.unwrap_or(0.0) / per_ampere }).abs(), hz: hertz(c.speed_rpm.unwrap_or(spec.speed_rpm)) }).collect()
            };
            let most = loads.iter().map(|l| l.current).fold(0.0, f64::max);
            if most > 1.05 * spec.current {
                warnings.push(format!("the cycle needs up to {most:.4} A, but the field was solved at {} A: saturation may ask for more. Set current to the cycle's highest", spec.current));
            }
            Some(w.course(&loads, spec.winding_limit, &|| prog.check())?)
        }
        None => None,
    };
    let warm: Option<Temperatures> = course.as_ref().and_then(|c| c.end);
    // one that never settles is judged where its insulation ends
    let winding_temperature = warm.map_or(if course.is_some() { spec.winding_limit } else { spec.winding_temperature }, |t| t.winding);
    let (resistance, copper_loss) = (resistance_at(winding_temperature), copper_at(winding_temperature));
    let mass = stator_mass + volume[1] * steel.density * if spec.buried() { spec.stacking_factor } else { 1.0 } + volume[2] * MAGNET_DENSITY + copper_mass;

    if loaded {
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
        if let Some(s) = search {
            put("Best current angle", s.angle.to_degrees(), "°");
            put("Highest torque at this current", s.torque, "N·m");
            put("Direct inductance", s.inductance[0], "H");
            put("Quadrature inductance", s.inductance[1], "H");
            curves.push(Curve { name: "Torque over current angle", unit: "N·m", over: "degrees of advance", points: s.curve });
        }
        let full = k_lambda * 1.5 * pp * spec.current;
        if (avg - from_emf).abs() > 0.02 * full {
            warnings.push(format!("two ways to calculate the torque differ: {avg:.4} N·m from the air gap, {from_emf:.4} N·m from EMF and current; try mesh_quality fine or more steps"));
        }
        curves.push(Curve { name: "Torque", unit: "N·m", over: ANGLE, points: unfold(&torque, 3) });
    }
    put("Cogging torque", hi - lo, "N·m");
    put("Average cogging torque", cog_mean, "N·m");
    if cog_mean.abs() > 0.05 * (hi - lo) && cog_mean.abs() > 1e-3 * k_lambda * pp * spec.current.max(1.0) {
        warnings.push(format!("the cogging torque should average zero but averages {cog_mean:.2e} N·m; try more steps or mesh_quality fine"));
    }
    curves.push(Curve { name: "Cogging torque", unit: "N·m", over: ANGLE, points: unfold(&cog, per_half) });
    curves.push(Curve { name: "Flux linkage", unit: "Wb", over: ANGLE, points: (0..=n).map(|k| [180.0 * k as f64 / n as f64, if k < n { link0[k][0] } else { -link0[0][0] }]).collect() });
    curves.push(Curve { name: "Back-EMF", unit: "V", over: ANGLE, points: (0..=2 * n).map(|k| [90.0 * k as f64 / n as f64, emf.at(k as f64 * PI / (2 * n) as f64) * volts]).collect() });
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
            let out = mean(&torque) * rps;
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
    let hottest = warm.map_or(if course.is_some() { 0.0 } else { spec.winding_temperature }, |t| t.hottest);
    if let Some(t) = warm {
        put("Winding temperature", t.winding, "°C");
        put("Hottest winding spot", t.hottest, "°C");
        put("Magnet temperature", t.magnet, "°C");
        put("Stator surface temperature", t.surface, "°C");
    }
    if hottest > spec.winding_limit {
        warnings.push(format!("the winding reaches {hottest:.0} °C, more than its insulation stands ({:.0} °C, winding_limit)", spec.winding_limit));
    }
    if let (Some(c), Some(w)) = (&course, &warming) {
        if warm.is_none() {
            warnings.push(format!(
                "the winding never settles{}: with housing_resistance {} K/W this current is too much for long{}. Lower current or housing_resistance, or give the motor more copper",
                if spec.cycle.is_empty() { "" } else { ", even with the pauses of the cycle" },
                spec.housing_resistance,
                c.limit.map_or(format!(", and beyond {RUNAWAY} °C nothing holds"), |t| format!("; it reaches its limit of {:.0} °C after {}", spec.winding_limit, if t < 120.0 { format!("{t:.1} s") } else { format!("{:.1} min", t / 60.0) })),
            ));
        }
        if let Some(t) = c.limit {
            put("Time to winding limit", t / 60.0, "min");
        }
        if let (Some(end), true) = (warm, spec.cycle.is_empty()) {
            let at = spec.ambient_temperature + 0.95 * (end.hottest - spec.ambient_temperature);
            if let Some(p) = c.warming.iter().find(|p| p.1.hottest >= at) && end.hottest > spec.ambient_temperature + 0.01 {
                put("Warm-up time", p.0 / 60.0, "min");
            }
        }
        let lasting = w.continuous(spec.winding_limit, hz);
        put("Continuous current", lasting, "A");
        if loaded {
            // hotter magnets make less torque
            let magnet = w.steady(&Load { seconds: 0.0, current: lasting, hz }).map_or(spec.magnet_temperature, |t| t.magnet);
            let at = |t: f64| MotorSpec { magnet_temperature: t, ..spec.clone() }.remanence_hot();
            put("Continuous torque", lasting * per_ampere * at(magnet) / spec.remanence_hot(), "N·m");
        }
        put("Stored heat per kelvin", w.stored(), "J/K");
        put("Copper mass", copper_mass, "kg");
        let parts: [(&'static str, &'static str, fn(&Temperatures) -> f64); 4] = [("Warm-up, hottest winding", "Cycle, hottest winding", |t| t.hottest), ("Warm-up, winding", "Cycle, winding", |t| t.winding), ("Warm-up, magnets", "Cycle, magnets", |t| t.magnet), ("Warm-up, stator surface", "Cycle, stator surface", |t| t.surface)];
        for (name, _, f) in parts {
            curves.push(Curve { name, unit: "°C", over: "minutes", points: c.warming.iter().map(|p| [p.0 / 60.0, f(&p.1)]).collect() });
        }
        for (_, name, f) in parts.into_iter().filter(|_| !c.cycle.is_empty()) {
            curves.push(Curve { name, unit: "°C", over: "seconds", points: c.cycle.iter().map(|p| [p.0, f(&p.1)]).collect() });
        }
    }
    if spec.flux == Flux::Axial {
        put("Pull between rotor and stator", pull, "N");
    }
    put("Active mass", mass, "kg");
    if let Some(b) = q.iter().find(|x| !x.value.is_finite()) {
        bail!("{} could not be calculated for this motor", b.name);
    }
    // one that never settles: the magnets when the insulation gives in
    let magnet = warm.map(|t| t.magnet).or_else(|| course.as_ref().and_then(|c| c.warming.iter().find(|p| p.1.hottest >= spec.winding_limit)).map(|p| p.1.magnet));
    drop(warming);
    drop(parts);
    let mut sections = sections;
    let mut fields = fields;
    let result = MotorResult { spec: spec.clone(), steel: steel.clone(), mesh: sections.swap_remove(shown).1, fields: fields.swap_remove(shown), quantities: q, curves, emf_harmonics, warnings, seconds: 0.0 };
    Ok((result, magnet))
}
