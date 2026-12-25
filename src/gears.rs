//! Straight-toothed gears, planetary stages, bought gearboxes and rolling bearings: numbers, not finite elements.
//!
//! Teeth are those that a standard rack cuts (20°, height 1 + 1.25 modules, tip rounded by 0.38). Root stress follows the
//! method of ISO 6336-3 with the load at the outer end of single contact, contact pressure that of two cylinders at the
//! pitch point, bearing life ISO 281. Millimetres, newtons, N·m, MPa.

use anyhow::{Result, anyhow, bail};
use serde::Deserialize;
use serde_json::{Value, json};
use std::f64::consts::PI;

use crate::material::Material;
use crate::results::float;

const ALPHA: f64 = 20.0 * PI / 180.0;
/// Height of the rack's tooth below and the gear's above the pitch circle, and the rack's tip radius [modules].
const DEEP: f64 = 1.25;
const HIGH: f64 = 1.0;
const ROUND: f64 = 0.38;

pub fn inv(a: f64) -> f64 {
    a.tan() - a
}
/// The angle with this involute.
fn from_inv(v: f64) -> f64 {
    let mut a = (3.0 * v).cbrt().max(1e-6);
    for _ in 0..50 {
        a = (a - (inv(a) - v) / a.tan().powi(2)).clamp(1e-9, 1.5);
    }
    a
}

/// One external gear.
#[derive(Clone, Copy, Debug)]
pub struct Gear {
    pub z: u32,
    pub module: f64,
    /// Profile shift [modules].
    pub shift: f64,
    /// What the tip is cut back for clearance [modules].
    pub cut: f64,
}

impl Gear {
    /// Radii [mm]: pitch, base, tip, root.
    pub fn pitch(&self) -> f64 {
        0.5 * self.module * self.z as f64
    }
    pub fn base(&self) -> f64 {
        self.pitch() * ALPHA.cos()
    }
    pub fn tip(&self) -> f64 {
        self.pitch() + self.module * (HIGH + self.shift - self.cut)
    }
    pub fn root(&self) -> f64 {
        self.pitch() - self.module * (DEEP - self.shift)
    }
    /// Half the angle of a tooth at radius r, on the involute.
    fn half(&self, r: f64) -> f64 {
        (PI / 2.0 + 2.0 * self.shift * ALPHA.tan()) / self.z as f64 + inv(ALPHA) - inv((self.base() / r).min(1.0).acos())
    }
    /// The rack's tip centre: from the middle of its tooth, and above the gear's pitch circle [mm].
    fn cutter(&self) -> (f64, f64) {
        let m = self.module;
        (m * (PI / 4.0 - DEEP * ALPHA.tan() - (1.0 - ALPHA.sin()) * ROUND / ALPHA.cos()), m * (ROUND - DEEP + self.shift))
    }
    /// Half a tooth from the middle of the gap to the tip: (radius, angle from the tooth's middle).
    pub fn outline(&self, points: usize) -> Vec<[f64; 2]> {
        let (r, rho, (e, g)) = (self.pitch(), ROUND * self.module, self.cutter());
        let gap = PI / self.z as f64;
        // the rounding's path: contact normals pass through the pitch point
        let fillet: Vec<[f64; 2]> = (0..=4 * points)
            .map(|i| {
                let s = -g / ALPHA.tan() * i as f64 / (4 * points) as f64;
                let l = s.hypot(g);
                let q = [s + rho * s / l, r + g + rho * g / l];
                [q[0].hypot(q[1]), gap - (q[0].atan2(q[1]) - (s - e) / r)]
            })
            .collect();
        let (bottom, end) = (fillet[0][0], fillet[fillet.len() - 1][0]);
        let along = |x: f64| {
            let i = fillet.partition_point(|p| p[0] < x).clamp(1, fillet.len() - 1);
            let (a, b) = (fillet[i - 1], fillet[i]);
            a[1] + (b[1] - a[1]) * if b[0] > a[0] { ((x - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0) } else { 1.0 }
        };
        let mut out = vec![[bottom, gap]];
        let (tip, undercut) = (self.tip(), self.undercut());
        for i in 0..=points {
            // closer together near the root
            let x = bottom + (tip - bottom) * (i as f64 / points as f64).powf(1.6);
            // the rack's rounding shapes the tooth up to where its straight side begins, and cuts into the flank above when
            // the gear is undercut
            let a = match (x <= end, undercut && x > self.base()) {
                (true, true) => along(x).min(self.half(x)),
                (true, false) => along(x),
                (false, _) => self.half(x),
            };
            out.push([x, a.clamp(0.0, gap)]);
        }
        out
    }
    /// Thickness at the tip [mm].
    pub fn tip_width(&self) -> f64 {
        2.0 * self.tip() * self.half(self.tip())
    }
    /// Smallest radius with a true flank [mm]: where the rack's straight side ends.
    fn form(&self) -> f64 {
        let (_, g) = self.cutter();
        // foot of the contact normal from the rounding's end
        let l = -g / ALPHA.sin() + ROUND * self.module;
        let (x, y) = (l * ALPHA.cos(), self.pitch() - l * ALPHA.sin());
        x.hypot(y).max(self.base())
    }
    pub fn undercut(&self) -> bool {
        // the end of the straight side reaches past the point where the line of action touches the base circle
        -self.cutter().1 / ALPHA.sin() + ROUND * self.module > self.pitch() * ALPHA.sin() * 1.0001
    }
    /// ISO 6336-3: form and stress factors for a load at radius `at` [mm], and the root's thickness and radius [modules].
    pub fn root_factors(&self, at: f64) -> [f64; 4] {
        let (z, x) = (self.z as f64, self.shift);
        let e = PI / 4.0 - DEEP * ALPHA.tan() - (1.0 - ALPHA.sin()) * ROUND / ALPHA.cos();
        let g = ROUND - DEEP + x;
        let h = 2.0 / z * (PI / 2.0 - e) - PI / 3.0;
        let mut t = PI / 6.0;
        for _ in 0..60 {
            t = 0.5 * t + 0.5 * (2.0 * g / z * t.tan() - h);
        }
        let s = z * (PI / 3.0 - t).sin() + 3f64.sqrt() * (g / t.cos() - ROUND);
        let rho = ROUND + 2.0 * g * g / (t.cos() * (z * t.cos().powi(2) - 2.0 * g));
        let a = (self.base() / at).min(1.0).acos();
        let gamma = (PI / 2.0 + 2.0 * x * ALPHA.tan()) / z + inv(ALPHA) - inv(a);
        let slope = a - gamma;
        let arm = 0.5 * ((gamma.cos() - gamma.sin() * slope.tan()) * 2.0 * at / self.module - z * (PI / 3.0 - t).cos() - (g / t.cos() - ROUND));
        let form = 6.0 * arm * slope.cos() / (s * s * ALPHA.cos());
        let (l, q) = (s / arm, s / (2.0 * rho));
        [form, (1.2 + 0.13 * l) * q.powf(1.0 / (1.21 + 2.3 / l)), s, rho]
    }
    /// Highest pull in the root for a load at radius `at`, times width × module / tangential force. The standard's bending
    /// less what the load's radial part presses together, which the standard leaves out: shifted teeth would come out up to
    /// 12 % too high.
    pub fn root_stress(&self, at: f64) -> f64 {
        let [form, notch, s, _] = self.root_factors(at);
        let slope = (self.base() / at).min(1.0).acos() - self.half(at);
        form * notch - slope.sin() / (s * ALPHA.cos())
    }
    /// Area of the section without a bore [mm²].
    fn area(&self) -> f64 {
        let o = self.outline(60);
        o.windows(2).map(|w| 0.5 * (w[0][1] + w[1][1]) * (w[1][0].powi(2) - w[0][0].powi(2))).sum::<f64>() * self.z as f64 + PI * self.root().powi(2)
    }
    /// The whole section, counter-clockwise [mm].
    pub fn polygon(&self, points: usize) -> Vec<[f64; 2]> {
        let half = self.outline(points);
        (0..self.z)
            .flat_map(|k| {
                let mid = 2.0 * PI * k as f64 / self.z as f64;
                let at = move |p: &[f64; 2], side: f64| [p[0] * (mid + side * p[1]).cos(), p[0] * (mid + side * p[1]).sin()];
                // the middle of the gap belongs to one tooth only
                let up: Vec<_> = half.iter().skip(1).map(|p| at(p, -1.0)).collect();
                let down: Vec<_> = half.iter().rev().map(|p| at(p, 1.0)).collect();
                up.into_iter().chain(down)
            })
            .collect()
    }
}

/// Two external gears in contact.
#[derive(Clone, Copy, Debug)]
pub struct Pair {
    pub a: Gear,
    pub b: Gear,
    /// Distance of the shafts [mm] and the angle at which the gears press on each other.
    pub distance: f64,
    pub angle: f64,
}

impl Pair {
    pub fn new(module: f64, z: [u32; 2], shift: [f64; 2]) -> Pair {
        let sum = (z[0] + z[1]) as f64;
        let angle = from_inv(inv(ALPHA) + 2.0 * (shift[0] + shift[1]) * ALPHA.tan() / sum);
        let plain = 0.5 * module * sum;
        let distance = plain * ALPHA.cos() / angle.cos();
        let cut = (shift[0] + shift[1] - (distance - plain) / module).max(0.0);
        let [a, b] = [0, 1].map(|i| Gear { z: z[i], module, shift: shift[i], cut });
        Pair { a, b, distance, angle }
    }
    fn ends(&self) -> [f64; 2] {
        // from the pitch point along the line of action to the tip circle of b and of a
        [&self.a, &self.b].map(|g| {
            let w = g.base() / self.angle.cos();
            (g.tip().powi(2) - g.base().powi(2)).max(0.0).sqrt() - w * self.angle.sin()
        })
    }
    fn step(&self) -> f64 {
        PI * self.a.module * ALPHA.cos()
    }
    /// How many pairs of teeth touch on average.
    pub fn contact_ratio(&self) -> f64 {
        self.ends().iter().sum::<f64>() / self.step()
    }
    /// Radius at which one tooth alone carries the load farthest from its root [mm].
    pub fn outer_single(&self, first: bool) -> f64 {
        let (g, e) = if first { (&self.a, self.ends()[0]) } else { (&self.b, self.ends()[1]) };
        let l = g.base() * self.angle.tan() + e - (self.contact_ratio() - 1.0).max(0.0) * self.step();
        l.hypot(g.base())
    }
    /// Share of the power lost by sliding at friction 1.
    pub fn slide_loss(&self) -> f64 {
        let u = self.b.z as f64 / self.a.z as f64;
        let [e1, e2] = self.ends().map(|e| e / self.step());
        PI * (u + 1.0) / (self.b.z as f64) * (1.0 - self.contact_ratio() + e1 * e1 + e2 * e2)
    }
    /// Whether a tip reaches below the other gear's true flank.
    pub fn interferes(&self) -> bool {
        let line = self.distance * self.angle.sin();
        [(&self.a, &self.b), (&self.b, &self.a)].iter().any(|(g, other)| {
            let left = line - (other.tip().powi(2) - other.base().powi(2)).max(0.0).sqrt();
            left < 0.0 || left.hypot(g.base()) < g.form() - 1e-3 * g.module
        })
    }
}

/// Pressure between two cylinders [MPa]: tangential force on the pitch circle [N], width, pitch radii and angle; the second
/// radius is negative for a ring that surrounds the first gear.
pub fn pressure(force: f64, width: f64, r: [f64; 2], angle: f64, m: [&Material; 2]) -> f64 {
    let e: f64 = m.iter().map(|m| (1.0 - m.poisson_ratio.powi(2)) / (m.youngs_modulus_gpa * 1e3)).sum();
    let curve = (1.0 / r[0] + 1.0 / r[1]) / angle.sin();
    (force / angle.cos() / width * curve / (PI * e)).max(0.0).sqrt()
}

/// What a material's teeth stand for good.
#[derive(Clone, Copy, Debug)]
struct Limits {
    bending: f64,
    contact: Option<f64>,
    guessed: bool,
}
fn limits(m: &Material, bending: Option<f64>, contact: Option<f64>) -> Limits {
    let steel = m.youngs_modulus_gpa > 180.0 && m.ultimate_strength_mpa > 0.0;
    // through-hardened steel of grade 1 (AGMA), hardness from the strength
    let hard = (m.ultimate_strength_mpa / 3.45).clamp(100.0, 400.0);
    // layers lie flat in a printed gear, so that its teeth bend along them
    let strong = m.strength_along_layers_mpa.unwrap_or(0.0).max(m.ultimate_strength_mpa);
    Limits {
        bending: bending.unwrap_or(if steel { 0.533 * hard + 88.3 } else { 0.35 * strong }),
        contact: contact.or(if steel { Some(2.22 * hard + 200.0) } else { None }),
        guessed: bending.is_none(),
    }
}
fn plastic(m: &Material) -> bool {
    m.youngs_modulus_gpa < 20.0
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stage {
    pub seconds: f64,
    pub torque: f64,
    pub speed_rpm: f64,
}

/// Arguments of `design_gears`. Torque and speed are those of the slow output.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GearArgs {
    #[serde(rename = "type", default = "spur")]
    pub kind: String,
    pub torque: Option<f64>,
    pub speed_rpm: Option<f64>,
    #[serde(default)]
    pub cycle: Vec<Stage>,
    pub module: Option<f64>,
    /// Teeth: pinion and gear, or sun and planet.
    #[serde(default)]
    pub teeth: Vec<u32>,
    #[serde(default)]
    pub shift: Vec<f64>,
    pub width: Option<f64>,
    pub planets: Option<u32>,
    #[serde(default)]
    pub materials: Vec<String>,
    #[serde(default)]
    pub bending_limit_mpa: Vec<f64>,
    #[serde(default)]
    pub contact_limit_mpa: Vec<f64>,
    /// Extra load from shocks, dynamics and uneven contact.
    pub load_factor: Option<f64>,
    pub friction: Option<f64>,
    #[serde(default)]
    pub bore: Vec<f64>,
    // bought gearboxes
    pub ratio: Option<f64>,
    pub rated_torque: Option<f64>,
    pub peak_torque: Option<f64>,
    pub efficiency_pct: Option<f64>,
    pub mass_kg: Option<f64>,
    pub max_input_rpm: Option<f64>,
    pub rated_life_h: Option<f64>,
    pub rated_speed_rpm: Option<f64>,
    pub life_exponent: Option<f64>,
    pub stl_folder: Option<String>,
}
fn spur() -> String {
    "spur".into()
}

struct Out {
    q: Vec<Value>,
    warnings: Vec<String>,
}
impl Out {
    fn put(&mut self, name: &str, value: f64, unit: &str) {
        if value.is_finite() {
            self.q.push(json!({"name": name, "value": float(value), "unit": unit}));
        }
    }
}

fn positive(v: Option<f64>, name: &str) -> Result<f64> {
    let v = v.ok_or_else(|| anyhow!("missing '{name}'"))?;
    if !(v > 0.0 && v < 1e9) {
        bail!("{name} must be above 0");
    }
    Ok(v)
}

/// The load of the output: highest torque [N·m], highest speed, and stages as (seconds, torque, speed).
fn load(a: &GearArgs) -> Result<(f64, f64, Vec<(f64, f64, f64)>)> {
    let list: Vec<(f64, f64, f64)> = if a.cycle.is_empty() {
        vec![(1.0, positive(a.torque, "torque")?, a.speed_rpm.unwrap_or(0.0))]
    } else {
        a.cycle.iter().map(|s| (s.seconds, s.torque.abs(), s.speed_rpm.abs())).collect()
    };
    if list.iter().any(|s| !(s.0 > 0.0 && s.0 < 1e9 && s.1 < 1e9 && s.2 < 1e7 && s.2 >= 0.0)) {
        bail!("each stage of the cycle needs seconds above 0, a torque and a speed_rpm");
    }
    let top = |f: fn(&(f64, f64, f64)) -> f64| list.iter().map(f).fold(0.0, f64::max);
    let (torque, speed) = (top(|s| s.1), top(|s| s.2));
    if !(torque > 0.0) {
        bail!("the cycle has no torque");
    }
    Ok((torque, speed, list))
}

/// Same torque all the time that wears as much: mean by the power p over the turns made.
fn equivalent(list: &[(f64, f64, f64)], p: f64) -> Option<(f64, f64)> {
    let turns: f64 = list.iter().map(|s| s.0 * s.2).sum();
    let time: f64 = list.iter().map(|s| s.0).sum();
    (turns > 0.0).then(|| ((list.iter().map(|s| s.0 * s.2 * s.1.powf(p)).sum::<f64>() / turns).powf(1.0 / p), turns / time))
}

pub fn design(a: &GearArgs, material: &dyn Fn(&str) -> Result<Material>) -> Result<(Value, Vec<(String, String)>)> {
    let mut o = Out { q: vec![], warnings: vec![] };
    let mut files = vec![];
    let mut about = match a.kind.as_str() {
        "spur" | "planetary" => toothed(a, material, &mut o, &mut files)?,
        "bought" => bought(a, &mut o)?,
        k => bail!("type must be spur, planetary or bought, not '{k}'"),
    };
    about["type"] = json!(a.kind);
    about["quantities"] = json!(o.q);
    about["warnings"] = json!(o.warnings);
    Ok((about, files))
}

fn toothed(a: &GearArgs, material: &dyn Fn(&str) -> Result<Material>, o: &mut Out, files: &mut Vec<(String, String)>) -> Result<Value> {
    let epicyclic = a.kind == "planetary";
    let names: &[&str] = if epicyclic { &["sun", "planet", "ring"] } else { &["pinion", "gear"] };
    let (torque, speed, _) = load(a)?;
    let m = positive(a.module, "module")?;
    let width = positive(a.width, "width")?;
    let &[z1, z2] = &a.teeth[..] else { bail!("teeth must be two numbers: {}", if epicyclic { "sun and planet" } else { "pinion and gear" }) };
    if !(5..=1000).contains(&z1) || !(5..=1000).contains(&z2) || !(0.1..=100.0).contains(&m) {
        bail!("teeth must be from 5 to 1000 and module from 0.1 to 100 mm");
    }
    let shift = match a.shift[..] {
        [] => [0.0; 2],
        [x, y] => [x, y],
        _ => bail!("shift must be two numbers, in modules"),
    };
    if shift.iter().any(|x| !(x.abs() <= 0.8)) || epicyclic && shift != [0.0; 2] {
        bail!("shift must be from -0.8 to 0.8 modules, and planetary gears are calculated without shift");
    }
    let given = |v: &[f64], i: usize, what: &str| -> Result<Option<f64>> {
        match v.len() {
            0 => Ok(None),
            1 => Ok(Some(v[0])),
            n if n == names.len() => Ok(Some(v[i])),
            _ => bail!("{what} must be one number or one for each of {names:?}"),
        }
    };
    let mats: Vec<Material> = (0..names.len())
        .map(|i| match a.materials.len() {
            0 => bail!("missing 'materials': one name, or one for each of {names:?}"),
            1 => material(&a.materials[0]),
            n if n == names.len() => material(&a.materials[i]),
            _ => bail!("materials must be one name or one for each of {names:?}"),
        })
        .collect::<Result<_>>()?;
    let limit: Vec<Limits> = (0..names.len()).map(|i| Ok(limits(&mats[i], given(&a.bending_limit_mpa, i, "bending_limit_mpa")?, given(&a.contact_limit_mpa, i, "contact_limit_mpa")?))).collect::<Result<_>>()?;
    let any_plastic = mats.iter().any(plastic);
    let extra = a.load_factor.unwrap_or(1.5);
    let friction = a.friction.unwrap_or(if any_plastic { 0.2 } else { 0.07 });
    if !(extra >= 1.0 && extra <= 20.0) || !(0.0..=1.0).contains(&friction) {
        bail!("load_factor must be from 1 to 20 and friction from 0 to 1");
    }

    let pair = Pair::new(m, [z1, z2], shift);
    let n = if epicyclic { a.planets.unwrap_or(3) } else { 1 };
    let ring = z1 + 2 * z2;
    let ratio = if epicyclic { 1.0 + ring as f64 / z1 as f64 } else { z2 as f64 / z1 as f64 };
    if epicyclic {
        if !(2..=12).contains(&n) {
            bail!("planets must be from 2 to 12");
        }
        if !(z1 + ring).is_multiple_of(n) {
            bail!("{n} planets cannot be put in evenly: sun and ring teeth together ({}) must divide by {n}", z1 + ring);
        }
        if 2.0 * pair.distance * (PI / n as f64).sin() < 2.0 * pair.b.tip() + 0.5 * m {
            bail!("{n} planets of {z2} teeth touch each other: use fewer planets or a larger sun");
        }
    }
    if pair.contact_ratio() < 1.0 {
        bail!("the teeth lose contact between one pair and the next (contact ratio {:.2}): use more teeth or less shift", pair.contact_ratio());
    }
    // friction in the teeth
    let first = 1.0 - friction * pair.slide_loss();
    let eta = if epicyclic {
        let k = ring as f64 / z1 as f64;
        // inside a ring the teeth slide less
        let second = 1.0 - friction * PI * (1.0 / z2 as f64 - 1.0 / ring as f64) * 0.5;
        (1.0 + k * first * second) / (1.0 + k)
    } else {
        first
    };
    if !(eta > 0.0) {
        bail!("with friction {friction} these teeth lose all power");
    }
    // friction makes the input work harder
    let input = torque / ratio / eta;
    // planets never share the load evenly
    let share = if epicyclic { [1.0, 1.0, 1.05, 1.2, 1.3][(n as usize - 1).min(4)] / n as f64 } else { 1.0 };
    // the torque on the first gear when the output holds the load without friction
    let force = torque / ratio * 1e3 / pair.a.pitch() * share;
    o.put("Ratio", ratio, "");
    o.put("Efficiency", 100.0 * eta, "%");
    o.put("Input torque", input, "N·m");
    o.put("Input speed", speed * ratio, "rpm");
    o.put("Contact ratio", pair.contact_ratio(), "");
    o.put(if epicyclic { "Planet circle radius" } else { "Centre distance" }, pair.distance, "mm");
    o.put("Force on the teeth", force, "N");

    let mut parts = vec![];
    let mut worst = [f64::INFINITY; 2];
    // pressure at the pitch point of the external pair, and inside the ring
    let w = [&pair.a, &pair.b].map(|g| g.base() / pair.angle.cos());
    let outside = pressure(force * pair.a.pitch() / w[0] * extra, width, w, pair.angle, [&mats[0], &mats[1]]);
    let inside = if epicyclic { pressure(force * extra, width, [pair.b.pitch(), -0.5 * m * ring as f64], ALPHA, [&mats[1], &mats[2]]) } else { 0.0 };
    let bores = |i: usize| -> f64 { a.bore.get(i).copied().unwrap_or(0.0).max(0.0) };
    let mut mass = 0.0;
    for (i, name) in names.iter().enumerate() {
        let hollow = i == 2;
        let g = if hollow { Gear { z: ring, module: m, shift: 0.0, cut: 0.0 } } else { [pair.a, pair.b][i] };
        // teeth inside a ring are thicker at the root than those of a rack
        let at = if hollow { g.pitch() + 0.3 * m } else { pair.outer_single(i == 0) };
        let factor = if hollow { Gear { z: 400, ..g }.root_stress(0.5 * m * 400.0 + 0.3 * m) } else { g.root_stress(at) };
        let bending = force * extra / (width * m) * factor;
        // a planet's teeth bend to both sides in each turn
        let stands = limit[i].bending * if epicyclic && i == 1 { 0.7 } else { 1.0 };
        let contact = match i {
            0 => outside,
            1 => outside.max(inside),
            _ => inside,
        };
        let label = |s: &str| {
            let mut c = name.chars();
            format!("{} of the {}{}", s, c.next().unwrap_or(' '), c.as_str())
        };
        o.put(&label("Root stress"), bending, "MPa");
        o.put(&label("Contact pressure"), contact, "MPa");
        let sf = stands / bending;
        worst[0] = worst[0].min(sf);
        let sh = limit[i].contact.map(|c| (c / contact).powi(2));
        worst[1] = worst[1].min(sh.unwrap_or(f64::INFINITY));
        let outer = if hollow { g.pitch() + (DEEP + 3.0) * m } else { g.tip() };
        let area = if hollow { PI * (outer.powi(2) - g.pitch().powi(2)) } else { g.area() - PI * (0.5 * bores(i)).powi(2) };
        if !hollow && 0.5 * bores(i) > g.root() - 1.5 * m {
            bail!("the bore of the {name} leaves less than 1.5 modules below its teeth: at most {:.1} mm", 2.0 * (g.root() - 1.5 * m));
        }
        let kg = area * width * 1e-9 * mats[i].density * if i == 1 { n as f64 } else { 1.0 };
        mass += kg;
        parts.push(json!({"part": name, "teeth": g.z, "count": if i == 1 { n } else { 1 }, "material": mats[i].name, "pitch_diameter_mm": float(2.0 * g.pitch()), "outer_diameter_mm": float(2.0 * outer), "root_diameter_mm": float(2.0 * if hollow { g.pitch() + DEEP * m } else { g.root() }), "root_stress_mpa": float(bending), "bending_limit_mpa": float(stands), "bending_safety": float(sf), "contact_pressure_mpa": float(contact), "contact_limit_mpa": limit[i].contact.map(float), "contact_safety": sh.map(float), "mass_kg": float(kg)}));
        if !hollow {
            if g.undercut() {
                o.warnings.push(format!("the {name}'s teeth are undercut at the root ({} teeth): shift it outwards by {:.2} modules or use more teeth", g.z, (HIGH * (17.0 - g.z as f64) / 17.0).max(0.05) + g.shift.min(0.0).abs()));
            }
            if g.tip_width() < 0.2 * m {
                o.warnings.push(format!("the {name}'s teeth are almost pointed: {:.2} mm wide at the tip", g.tip_width().max(0.0)));
            }
        }
        if a.stl_folder.is_some() {
            let hole = if hollow { None } else { Some(0.5 * bores(i)).filter(|r| *r > 0.0) };
            files.push((format!("{name}.stl"), if hollow { ring_stl(name, ring, m, outer, width) } else { disc_stl(name, &g.polygon(14), hole, width) }));
        }
    }
    if pair.interferes() {
        o.warnings.push("the tip of one gear digs into the root of the other: shift the small gear outwards or use more teeth".into());
    }
    if epicyclic && z2 >= 5 && ring - z2 < 8 {
        o.warnings.push("planet and ring have almost the same number of teeth and may touch at the tips".into());
    }
    let size = if epicyclic { m * ring as f64 + 2.0 * (DEEP + 3.0) * m } else { pair.distance + pair.a.tip() + pair.b.tip() };
    o.put("Largest size", size, "mm");
    o.put("Mass of the gears", mass, "kg");
    o.put("Lowest bending safety", worst[0], "");
    if limit.iter().all(|l| l.contact.is_some()) {
        o.put("Lowest contact safety", worst[1], "");
    } else {
        o.warnings.push("what the flanks stand is not known for this material: give contact_limit_mpa to get a contact safety".into());
    }
    let v = 2.0 * PI * speed * ratio / 60.0 * pair.a.pitch() * 1e-3 * if epicyclic { ring as f64 / (z1 + ring) as f64 } else { 1.0 };
    o.put("Speed of the teeth", v, "m/s");
    if v > 10.0 && a.load_factor.is_none() {
        o.warnings.push(format!("the teeth run at {v:.0} m/s: vibration may add more load than the load_factor of {extra} covers"));
    }
    if any_plastic {
        o.warnings.push("plastic gears are approximate until you test one: heat and wear are not calculated, and the limits are for room temperature".into());
    }
    if limit.iter().any(|l| l.guessed) {
        o.warnings.push("bending limits are estimated from the material's strength; give bending_limit_mpa when you know better".into());
    }
    if worst[0] < 1.0 || worst[1] < 1.0 {
        o.warnings.push("the gears do not stand this load for good".into());
    }
    let say = if limit.iter().all(|l| l.contact.is_some()) { format!(", contact {:.2}", worst[1]) } else { String::new() };
    Ok(json!({"parts": parts, "load_factor": extra, "friction": friction, "summary": format!("{} : 1, {:.1} % efficient, {:.0} mm across, {:.3} kg; safety in bending {:.2}{say}", float(ratio), 100.0 * eta, size, mass, worst[0])}))
}

/// A bought gearbox by its datasheet.
fn bought(a: &GearArgs, o: &mut Out) -> Result<Value> {
    let (torque, speed, list) = load(a)?;
    let ratio = positive(a.ratio, "ratio")?;
    let rated = positive(a.rated_torque, "rated_torque")?;
    let peak = a.peak_torque.map_or(Ok(rated), |p| positive(Some(p), "peak_torque"))?;
    let eta = positive(Some(a.efficiency_pct.unwrap_or(80.0)), "efficiency_pct")? / 100.0;
    if eta > 1.0 {
        bail!("efficiency_pct must be at most 100");
    }
    if a.efficiency_pct.is_none() {
        o.warnings.push("no efficiency_pct from the datasheet: 80 % assumed".into());
    }
    let p = a.life_exponent.unwrap_or(3.0);
    if !(1.0..=10.0).contains(&p) {
        bail!("life_exponent must be from 1 to 10");
    }
    o.put("Ratio", ratio, "");
    o.put("Efficiency", 100.0 * eta, "%");
    o.put("Input torque", torque / ratio / eta, "N·m");
    o.put("Input speed", speed * ratio, "rpm");
    if let Some(m) = a.mass_kg {
        o.put("Mass of the gears", m, "kg");
    }
    let (mean, turning) = equivalent(&list, p).unwrap_or((torque, 0.0));
    o.put("Mean torque", mean, "N·m");
    let (r, k) = (rated / mean, peak / torque);
    o.put("Reserve at mean torque", r, "");
    o.put("Reserve at peak torque", k, "");
    if r < 1.0 {
        o.warnings.push(format!("the mean torque of {mean:.3} N·m is above the rated {rated} N·m"));
    }
    if k < 1.0 {
        o.warnings.push(format!("the highest torque of {torque} N·m is above the {peak} N·m the gearbox stands for a moment"));
    }
    if let Some(top) = a.max_input_rpm
        && speed * ratio > top
    {
        o.warnings.push(format!("the input would turn at {:.0} rpm, faster than its {top} rpm", speed * ratio));
    }
    if let (Some(h), Some(n)) = (a.rated_life_h, a.rated_speed_rpm)
        && turning > 0.0
    {
        o.put("Life", h * r.powf(p) * n / (turning * ratio), "h");
    }
    Ok(json!({"summary": format!("{ratio} : 1, bought: {:.2} times the rated and {:.2} times the peak torque needed", r, k)}))
}

// ---------- bearings ----------

/// ISO 281 for deep-groove ball bearings: f₀ Fa / C₀, e, Y; X is 0.56.
const GROOVE: [[f64; 3]; 9] = [
    [0.172, 0.19, 2.30], [0.345, 0.22, 1.99], [0.689, 0.26, 1.71], [1.03, 0.28, 1.55], [1.38, 0.30, 1.45], [2.07, 0.34, 1.31], [3.45, 0.38, 1.15], [5.17, 0.42, 1.04], [6.89, 0.44, 1.00],
];
/// Reliability [%] and what it leaves of the life (ISO 281).
const SURE: [[f64; 2]; 6] = [[90.0, 1.0], [95.0, 0.64], [96.0, 0.55], [97.0, 0.47], [98.0, 0.37], [99.0, 0.25]];

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Turn {
    #[serde(default = "one")]
    pub seconds: f64,
    #[serde(default)]
    pub radial_n: f64,
    #[serde(default)]
    pub axial_n: f64,
    #[serde(default)]
    pub speed_rpm: f64,
}
fn one() -> f64 {
    1.0
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BearingArgs {
    #[serde(rename = "type", default = "ball")]
    pub kind: String,
    /// Load ratings of the catalogue [kN].
    pub dynamic_rating_kn: f64,
    pub static_rating_kn: f64,
    pub f0: Option<f64>,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub e: Option<f64>,
    #[serde(default)]
    pub radial_n: f64,
    #[serde(default)]
    pub axial_n: f64,
    #[serde(default)]
    pub speed_rpm: f64,
    #[serde(default)]
    pub cycle: Vec<Turn>,
    /// A joint that swings: the whole angle from end to end; speed_rpm is then swings to and fro per minute.
    pub swing_deg: Option<f64>,
    pub reliability_pct: Option<f64>,
}
fn ball() -> String {
    "ball".into()
}

/// (P, X, Y) of a deep-groove ball bearing.
fn groove(radial: f64, axial: f64, f0: f64, c0: f64) -> (f64, f64, f64) {
    let s = (f0 * axial / c0).clamp(GROOVE[0][0], GROOVE[8][0]);
    let i = GROOVE.iter().position(|r| r[0] >= s).unwrap_or(8).max(1);
    let (a, b) = (GROOVE[i - 1], GROOVE[i]);
    let t = (s - a[0]) / (b[0] - a[0]);
    let (e, y) = (a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]));
    if axial <= e * radial { (radial, 1.0, 0.0) } else { ((0.56 * radial + y * axial).max(radial), 0.56, y) }
}

pub fn bearing(a: &BearingArgs) -> Result<Value> {
    let mut o = Out { q: vec![], warnings: vec![] };
    let p = match a.kind.as_str() {
        "ball" => 3.0,
        "roller" => 10.0 / 3.0,
        k => bail!("type must be ball or roller, not '{k}'"),
    };
    let c = 1e3 * positive(Some(a.dynamic_rating_kn), "dynamic_rating_kn")?;
    let c0 = 1e3 * positive(Some(a.static_rating_kn), "static_rating_kn")?;
    let f0 = positive(Some(a.f0.unwrap_or(13.0)), "f0")?;
    let list: Vec<Turn> = if a.cycle.is_empty() { vec![Turn { seconds: 1.0, radial_n: a.radial_n, axial_n: a.axial_n, speed_rpm: a.speed_rpm }] } else { a.cycle.clone() };
    if list.iter().any(|s| !(s.seconds > 0.0 && s.seconds < 1e9 && s.speed_rpm.abs() < 1e7 && s.radial_n.abs() < 1e9 && s.axial_n.abs() < 1e9)) {
        bail!("each stage needs seconds above 0 and ordinary numbers for radial_n, axial_n and speed_rpm");
    }
    let own = match (a.x, a.y, a.e) {
        (None, None, None) => None,
        (Some(x), Some(y), Some(e)) => Some((x, y, e)),
        _ => bail!("give x, y and e of the catalogue together"),
    };
    let load = |s: &Turn| -> Result<f64> {
        let (r, f) = (s.radial_n.abs(), s.axial_n.abs());
        Ok(match own {
            Some((x, y, e)) => if f <= e * r { r } else { x * r + y * f },
            None if a.kind == "roller" && f > 0.0 => bail!("a roller bearing with axial load needs x, y and e from its catalogue"),
            None => groove(r, f, f0, c0).0,
        })
    };
    let mut stages = vec![];
    for s in &list {
        stages.push((s.seconds, load(s)?, s.speed_rpm.abs()));
    }
    let hold = list.iter().map(|s| (0.6 * s.radial_n.abs() + 0.5 * s.axial_n.abs()).max(s.radial_n.abs())).fold(0.0, f64::max);
    if !(hold > 0.0) {
        bail!("no load: give radial_n or axial_n");
    }
    // a swing rolls less than a turn does
    let swing = match a.swing_deg {
        Some(d) if !(d > 0.0 && d <= 3600.0) => bail!("swing_deg must be from 0 to 3600"),
        Some(d) => {
            if d < 30.0 {
                o.warnings.push(format!("swings of {d}° hardly move the grease: the surfaces can wear in marks (false brinelling) long before this life ends"));
            }
            2.0 * d / 360.0
        }
        None => 1.0,
    };
    let sure = a.reliability_pct.unwrap_or(90.0);
    if !(90.0..=99.0).contains(&sure) {
        bail!("reliability_pct must be from 90 to 99");
    }
    let i = SURE.iter().position(|r| r[0] >= sure).unwrap_or(5).max(1);
    let a1 = SURE[i - 1][1] + (sure - SURE[i - 1][0]) / (SURE[i][0] - SURE[i - 1][0]) * (SURE[i][1] - SURE[i - 1][1]);
    let mut life = None;
    if let Some((mean, rpm)) = equivalent(&stages, p) {
        let turns = a1 * (c / mean).powf(p) * 1e6;
        o.put("Equivalent load", mean, "N");
        o.put("Life in turns", turns / 1e6, "million");
        let h = turns / (60.0 * rpm * swing);
        o.put("Life", h, "h");
        life = Some(h);
        if mean > 0.5 * c {
            o.warnings.push("the load is above half the dynamic rating, where the life formula no longer holds".into());
        }
        if mean < 0.01 * c {
            o.warnings.push("the load is below 1 % of the dynamic rating: the balls may slide instead of roll, and the life is not fatigue any more".into());
        }
    }
    let still = c0 / hold;
    o.put("Static safety", still, "");
    if still < 1.0 {
        o.warnings.push("the highest load leaves dents in the races (static safety below 1)".into());
    }
    let say = life.map_or("it does not turn, so only the static safety counts".into(), |h| format!("{h:.0} h at {sure} % reliability"));
    Ok(json!({"quantities": o.q, "warnings": o.warnings, "summary": format!("{say}; static safety {still:.2}")}))
}

// ---------- shapes to print ----------

fn facet(out: &mut String, p: [[f64; 3]; 3]) {
    let (u, v): ([f64; 3], [f64; 3]) = (std::array::from_fn(|k| p[1][k] - p[0][k]), std::array::from_fn(|k| p[2][k] - p[0][k]));
    let n = crate::geometry::normalize(crate::geometry::cross(u, v));
    *out += &format!("facet normal {:.6} {:.6} {:.6}\nouter loop\n", n[0], n[1], n[2]);
    p.iter().for_each(|p| *out += &format!("vertex {:.6} {:.6} {:.6}\n", p[0], p[1], p[2]));
    *out += "endloop\nendfacet\n";
}
/// Between two closed lines with as many points, `outer` counter-clockwise around `inner`.
fn tube(name: &str, outer: &[[f64; 2]], inner: Option<&[[f64; 2]]>, h: f64) -> String {
    let mut out = format!("solid {name}\n");
    let n = outer.len();
    let at = |p: [f64; 2], z: f64| [p[0], p[1], z];
    for i in 0..n {
        let j = (i + 1) % n;
        let (a, b) = (outer[i], outer[j]);
        let mut quad = |p: [[f64; 3]; 4]| {
            facet(&mut out, [p[0], p[1], p[2]]);
            facet(&mut out, [p[0], p[2], p[3]]);
        };
        quad([at(a, 0.0), at(b, 0.0), at(b, h), at(a, h)]);
        if let Some(inner) = inner {
            let (c, d) = (inner[i], inner[j]);
            quad([at(d, 0.0), at(c, 0.0), at(c, h), at(d, h)]);
            quad([at(a, h), at(b, h), at(d, h), at(c, h)]);
            quad([at(c, 0.0), at(d, 0.0), at(b, 0.0), at(a, 0.0)]);
        } else {
            facet(&mut out, [at(a, h), at(b, h), [0.0, 0.0, h]]);
            facet(&mut out, [at(b, 0.0), at(a, 0.0), [0.0; 3]]);
        }
    }
    out + &format!("endsolid {name}\n")
}
fn disc_stl(name: &str, outer: &[[f64; 2]], bore: Option<f64>, h: f64) -> String {
    let inner = bore.map(|r| circle(outer, r));
    tube(name, outer, inner.as_deref(), h)
}
/// Points on a circle at the angles of a line.
fn circle(line: &[[f64; 2]], r: f64) -> Vec<[f64; 2]> {
    line.iter().map(|p| [p[0] * r / p[0].hypot(p[1]), p[1] * r / p[0].hypot(p[1])]).collect()
}
fn ring_stl(name: &str, z: u32, m: f64, outer: f64, h: f64) -> String {
    // its gaps are the teeth of a gear with the same number, reaching deeper outwards and less inwards
    let g = Gear { z, module: m, shift: 0.0, cut: 0.0 };
    let (inside, outside) = ((g.pitch() - HIGH * m).max(g.base()), g.pitch() + DEEP * m);
    let pts = 12;
    let half: Vec<[f64; 2]> = (0..=pts).map(|i| inside + (outside - inside) * i as f64 / pts as f64).map(|r| [r, g.half(r).max(0.0)]).collect();
    let line: Vec<[f64; 2]> = (0..z)
        .flat_map(|k| {
            let mid = 2.0 * PI * k as f64 / z as f64;
            let at = move |p: &[f64; 2], s: f64| [p[0] * (mid + s * p[1]).cos(), p[0] * (mid + s * p[1]).sin()];
            let up: Vec<_> = half.iter().map(|p| at(p, -1.0)).collect();
            let down: Vec<_> = half.iter().rev().map(|p| at(p, 1.0)).collect();
            up.into_iter().chain(down)
        })
        .collect();
    tube(name, &circle(&line, outer), Some(&line), h)
}
