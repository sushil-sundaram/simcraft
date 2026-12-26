//! Joint designer: which motor, gears and size for the work a robot joint has to do.
//!
//! A motor's 2D section is solved once with 20 turns and 20 mm length; every other length and number of turns follows by
//! scaling, so thousands of combinations with gears cost little. The best trade-offs of mass, temperature and efficiency
//! are then solved again finely, with their work cycle, and only those that hold are offered.

use anyhow::{Result, anyhow, bail};
use serde::Deserialize;
use serde_json::{Value, json};
use std::f64::consts::PI;

use crate::fem::Prog;
use crate::gears;
use crate::material::Material;
use crate::motor::run::{COPPER_GROWTH, copper};
use crate::motor::{MotorResult, MotorSpec, Quality, Rotor, spec::Stage};
use crate::results::float;

/// Section that is solved: length [mm] and turns.
const SAMPLE: (f64, u32) = (20.0, 20);
/// Current density at which it is solved [A/mm² RMS] and the temperatures assumed for it [°C].
const DENSITY: f64 = 10.0;
/// What the electronics can use of the supply voltage.
const USABLE: f64 = 0.95;
/// Wall of the housing [mm], air around the rotating parts, room for bearings and end plates along the axis.
const WALL: f64 = 2.5;
const CLEAR: f64 = 1.0;
const ENDS: f64 = 14.0;
/// Heat given to still air by a surface near 60 °C, radiation included [W/(m²·K)].
const FILM: f64 = 12.0;
/// Share of its pull-out torque that a stepper without position feedback may be loaded with.
const STEP_MARGIN: f64 = 0.7;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bought {
    pub name: String,
    /// "brushless" or "stepper".
    #[serde(rename = "type")]
    pub kind: String,
    pub mass_kg: f64,
    /// Diameter, or side of a square motor, and length without shaft [mm].
    pub diameter: f64,
    pub length: f64,
    /// Highest current [A] (stepper: RMS per phase, at which it has its holding torque) and the resistance between two
    /// wires [Ω] (stepper: of one phase).
    pub rated_current: f64,
    pub resistance: f64,
    /// Brushless.
    pub torque_constant: Option<f64>,
    pub max_rpm: Option<f64>,
    /// Stepper.
    pub holding_torque: Option<f64>,
    pub inductance_mh: Option<f64>,
    pub steps_per_turn: Option<f64>,
    /// What the driver is set to, if less than rated.
    pub run_current: Option<f64>,
    /// Winding to air [K/W].
    pub thermal_resistance: Option<f64>,
    pub max_temperature_c: Option<f64>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ask {
    pub torque: Option<f64>,
    pub speed_rpm: Option<f64>,
    #[serde(default)]
    pub cycle: Vec<gears::Stage>,
    pub voltage: f64,
    /// Outside of the housing [mm].
    pub max_diameter: f64,
    pub max_length: f64,
    pub max_mass_kg: Option<f64>,
    #[serde(default = "all_gears")]
    pub gears: Vec<String>,
    #[serde(default = "steel")]
    pub gear_material: String,
    /// What the teeth must stand in bending.
    pub gear_safety: Option<f64>,
    /// Let SimCraft design motors (default: only if no bought ones are given).
    pub design_motor: Option<bool>,
    #[serde(default)]
    pub motors: Vec<Bought>,
    pub max_winding_c: Option<f64>,
    pub ambient_c: Option<f64>,
    pub housing_resistance: Option<f64>,
    pub housing_material: Option<String>,
    pub offers: Option<usize>,
    /// "fine" (default), "normal" or "coarse" for the last solve.
    pub quality: Option<Quality>,
    /// Load on the output bearing and the life it should reach.
    #[serde(default)]
    pub radial_n: f64,
    #[serde(default)]
    pub axial_n: f64,
    pub life_h: Option<f64>,
}
fn all_gears() -> Vec<String> {
    ["none", "spur", "planetary"].map(String::from).to_vec()
}
fn steel() -> String {
    "Structural Steel".into()
}

/// Torque, speed and time of one stage.
#[derive(Clone, Copy, Debug)]
struct Work {
    s: f64,
    torque: f64,
    rpm: f64,
}
fn top(w: &[Work], f: fn(&Work) -> f64) -> f64 {
    w.iter().map(f).fold(0.0, f64::max)
}
fn mean(w: &[Work], f: impl Fn(&Work) -> f64) -> f64 {
    w.iter().map(|x| x.s * f(x)).sum::<f64>() / w.iter().map(|x| x.s).sum::<f64>()
}

/// A gear stage, or none.
#[derive(Clone, Debug)]
struct Stagegear {
    args: Value,
    label: String,
    ratio: f64,
    eta: f64,
    mass: f64,
    across: f64,
    width: f64,
    /// Spur gears: from the middle of the gears' room to the pinion's and to the gear's shaft [mm].
    shafts: [f64; 2],
}
impl Stagegear {
    fn none() -> Self {
        Stagegear { args: Value::Null, label: "no gears".into(), ratio: 1.0, eta: 1.0, mass: 0.0, across: 0.0, width: 0.0, shafts: [0.0; 2] }
    }
    /// What the motor has to do.
    fn at_motor(&self, w: &[Work]) -> Vec<Work> {
        w.iter().map(|w| Work { torque: w.torque / self.ratio / self.eta, rpm: w.rpm * self.ratio, ..*w }).collect()
    }
}

fn number(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().into_iter().flatten().find(|q| q["name"] == name).and_then(|q| q["value"].as_f64()).unwrap_or(f64::NAN)
}

/// The lightest gears of every type and ratio that stand the torque and fit.
fn gear_choices(a: &Ask, torque: f64, material: &Material) -> Result<Vec<Stagegear>> {
    let safety = a.gear_safety.unwrap_or(1.5);
    if !(0.5..=20.0).contains(&safety) {
        bail!("gear_safety must be from 0.5 to 20");
    }
    let inside = a.max_diameter - 2.0 * (WALL + CLEAR);
    let mut out = vec![];
    for kind in &a.gears {
        let teeth: Vec<[u32; 2]> = match kind.as_str() {
            "none" => {
                out.push(Stagegear::none());
                continue;
            }
            "spur" => [2, 3, 4, 5, 6, 8].iter().flat_map(|r| [17, 21, 26].map(|z| [z, z * r])).collect(),
            // sun and planet; three planets fit evenly when twice the sum divides by three
            "planetary" => (12..=36).step_by(3).flat_map(|s| (12..=60).step_by(3).map(move |p| [s, p])).collect(),
            k => bail!("gears can be none, spur and planetary, not '{k}'"),
        };
        let mut best: Vec<Stagegear> = vec![];
        for z in teeth {
            for m in [0.4, 0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0] {
                let across = if kind == "spur" { m * (z[0] + z[1] + 2) as f64 } else { m * ((z[0] + 2 * z[1]) as f64 + 8.5) };
                if across > inside {
                    break;
                }
                let args = |w: f64| json!({"type": kind, "module": m, "teeth": z, "width": w, "torque": torque, "speed_rpm": 1.0, "materials": [a.gear_material]});
                let solve = |w: f64| gears::design(&serde_json::from_value(args(w))?, &|_| Ok(material.clone())).map(|r| r.0);
                let Ok(v) = solve(8.0 * m) else { continue };
                // stress goes with 1 / width, the ratio of loads in contact as well
                let contact = number(&v, "Lowest contact safety");
                let need = (safety / number(&v, "Lowest bending safety")).max(if contact.is_finite() { 1.0 / contact } else { 0.0 });
                let width = ((8.0 * m * need).max(4.0 * m).max(3.0) * 2.0).ceil() / 2.0;
                if width > 14.0 * m || width > 0.6 * a.max_length {
                    continue;
                }
                let v = solve(width)?;
                let g = Stagegear {
                    args: args(width),
                    label: format!("{kind} gears {:.3} : 1, module {m}", number(&v, "Ratio")),
                    ratio: number(&v, "Ratio"),
                    eta: number(&v, "Efficiency") / 100.0,
                    mass: number(&v, "Mass of the gears"),
                    across: number(&v, "Largest size"),
                    width,
                    shafts: if kind == "spur" { [m * (z[0] + 2) as f64 / 2.0 - across / 2.0, across / 2.0 - m * (z[1] + 2) as f64 / 2.0] } else { [0.0; 2] },
                };
                // one for each ratio, to half a step
                match best.iter_mut().find(|b| (b.ratio / g.ratio - 1.0).abs() < 0.06) {
                    Some(b) if b.mass <= g.mass => {}
                    Some(b) => *b = g,
                    None => best.push(g),
                }
            }
        }
        out.extend(best);
    }
    Ok(out)
}

/// A solved motor section.
struct Section {
    spec: MotorSpec,
    /// Per ampere-turn and mm.
    torque: f64,
    /// Per turn and mm: flux linkage [Wb], and inductance per turn² and mm [H].
    linkage: f64,
    inductance: f64,
    /// Loss per mm at `hz`.
    iron: f64,
    hz: f64,
    /// Iron and magnets per mm [kg].
    mass: f64,
    /// Outside of the active parts [mm].
    across: f64,
}

/// Proportions that work, scaled to a diameter.
fn template(across: f64, rotor: Rotor, slots: u32, poles: u32) -> MotorSpec {
    let many = slots > 12;
    let base = MotorSpec { slots, poles, length: SAMPLE.0, turns_per_coil: SAMPLE.1, magnet_temperature: 70.0, winding_temperature: 100.0, mesh_quality: Quality::Coarse, steps: 12, housing_resistance: 0.0, ..MotorSpec::default() };
    let k = across / if rotor == Rotor::Inner { 85.0 } else { 73.0 };
    let gap = (0.7 * k).clamp(0.4, 1.0);
    // more poles share the flux: thinner yokes and teeth
    let thin = if many { 0.55 } else { 1.0 };
    if rotor == Rotor::Inner {
        let bore = if many { 56.0 } else { 50.0 } * k;
        let magnet = 3.0 * k * if many { 0.85 } else { 1.0 };
        MotorSpec { rotor, bore_diameter: bore, air_gap: gap, magnet_thickness: magnet, stator_yoke_diameter: across, rotor_yoke_diameter: bore - 2.0 * (gap + magnet) - 13.0 * k * thin, yoke_thickness: 5.0 * k * thin, tooth_width: 6.5 * k * thin, slot_opening: (2.0 * k).max(1.0), tip_height: (1.0 * k).max(0.5), ..base }
    } else {
        let magnet = 3.0 * k * if many { 0.85 } else { 1.0 };
        let back = 3.5 * k * thin;
        let bore = across - 2.0 * (back + magnet + gap);
        MotorSpec { rotor, bore_diameter: bore, air_gap: gap, magnet_thickness: magnet, stator_yoke_diameter: if many { 34.0 } else { 28.0 } * k, rotor_yoke_diameter: across, yoke_thickness: 3.5 * k * thin, tooth_width: 5.5 * k * thin, slot_opening: (2.0 * k).max(1.0), tip_height: (1.0 * k).max(0.5), ..base }
    }
}

fn get(r: &MotorResult, name: &str) -> Result<f64> {
    r.get(name).ok_or_else(|| anyhow!("the motor's solution has no '{name}'"))
}

fn section(mut spec: MotorSpec, materials: &[Material], prog: Prog) -> Result<Section> {
    let area = spec.coil_space()? / 2.0 * spec.slot_fill / spec.turns_per_coil as f64;
    spec.current = DENSITY * 2f64.sqrt() * area;
    spec.speed_rpm = 1000.0;
    let r = crate::motor::run::run(&spec, materials, prog)?;
    let (l, n) = (spec.length, spec.turns_per_coil as f64);
    let across = spec.stator_yoke_diameter.max(spec.rotor_yoke_diameter);
    Ok(Section {
        torque: get(&r, "Average torque")? / spec.current / n / l,
        linkage: get(&r, "Magnet flux linkage")? / n / l,
        inductance: (get(&r, "Self inductance")? - get(&r, "Mutual inductance")?) / (n * n * l),
        iron: r.get("Stator iron loss").unwrap_or(0.0) / l,
        hz: spec.poles as f64 * spec.speed_rpm / 120.0,
        mass: (get(&r, "Active mass")? - copper(&spec)?.mass) / l,
        across,
        spec,
    })
}

/// Peak voltage between two wires that a stage needs.
fn line_volts(linkage: f64, inductance: f64, r: f64, current: f64, rpm: f64, poles: u32) -> f64 {
    let w = poles as f64 / 2.0 * rpm * PI / 30.0;
    3f64.sqrt() * (w * linkage + current * r).hypot(w * inductance * current)
}

/// Still-air resistance of a housing [K/W].
fn to_air(diameter: f64, length: f64) -> f64 {
    1.0 / (FILM * PI * diameter * (length + diameter / 2.0) * 1e-6)
}

#[derive(Clone, Debug)]
enum Motor {
    Own(Box<MotorSpec>),
    Bought(Box<Bought>),
}
#[derive(Clone, Debug)]
struct Choice {
    motor: Motor,
    gear: Stagegear,
    mass: f64,
    temperature: f64,
    efficiency: f64,
    diameter: f64,
    length: f64,
    volts: f64,
    section: usize,
}

/// End turns stand out on both sides [mm].
fn overhang(s: &MotorSpec) -> f64 {
    s.slot().map_or(0.0, |q| 0.8 * PI * (q.p[2][0].hypot(q.p[2][1]) + q.r_yoke) / s.slots as f64)
}

/// Ends of what the housing surrounds, from the middle of the gears' room: the motor sits on the pinion's shaft.
fn span(motor: f64, gear: &Stagegear) -> [f64; 2] {
    let (g, m, x) = (gear.across / 2.0, motor / 2.0, gear.shafts[0]);
    [(x - m).min(-g), (x + m).max(g)]
}

struct Limits<'a> {
    ask: &'a Ask,
    winding: f64,
    ambient: f64,
    housing: Material,
}
impl Limits<'_> {
    fn size(&self, across: f64, active: f64, gear: &Stagegear) -> (f64, f64) {
        let [lo, hi] = span(across, gear);
        (hi - lo + 2.0 * (WALL + CLEAR), active + gear.width + if gear.width > 0.0 { 3.0 } else { 0.0 } + ENDS)
    }
    fn shell(&self, d: f64, l: f64) -> f64 {
        let ring = PI / 4.0 * (d * d - (d - 2.0 * WALL).powi(2)) * l;
        (ring + 2.0 * PI / 4.0 * d * d * WALL * 0.6) * 1e-9 * self.housing.density
    }
    fn out(&self, d: f64, l: f64) -> f64 {
        self.ask.housing_resistance.unwrap_or_else(|| to_air(d, l))
    }
    fn fits(&self, c: &Choice) -> bool {
        c.diameter <= self.ask.max_diameter + 1e-9 && c.length <= self.ask.max_length + 1e-9 && self.ask.max_mass_kg.is_none_or(|m| c.mass <= m)
    }
}

/// Numbers of a section stretched to a length, wound for the voltage; None when no whole number of turns does it.
fn stretch(s: &Section, length: f64, gear: &Stagegear, work: &[Work], lim: &Limits) -> Option<Choice> {
    let w = gear.at_motor(work);
    let mut spec = MotorSpec { length, ..s.spec.clone() };
    let hot = 1.0 + COPPER_GROWTH * (lim.winding - 20.0);
    // everything about the voltage is proportional to the turns
    let one = copper(&MotorSpec { turns_per_coil: 1, ..spec.clone() }).ok()?;
    let volts = |n: f64| w.iter().map(|w| line_volts(s.linkage * length * n, s.inductance * length * n * n, one.cold * n * n * hot, w.torque / (s.torque * length * n), w.rpm, spec.poles)).fold(0.0, f64::max);
    let turns = (USABLE * lim.ask.voltage / volts(1.0)).floor().min(200.0);
    if !(turns >= 1.0) {
        return None;
    }
    spec.turns_per_coil = turns as u32;
    let wound = copper(&spec).ok()?;
    let amps = |w: &Work| w.torque / (s.torque * length * turns);
    let iron = mean(&w, |w| s.iron * length * (w.rpm * spec.poles as f64 / 120.0 / s.hz).powf(1.5));
    let square = mean(&w, |w| amps(w).powi(2));
    let (d, l) = lim.size(s.across, length + 2.0 * overhang(&spec), gear);
    let rth = lim.out(d, l) + 8.0 / length;
    // copper's loss grows with its temperature
    let cold = 1.5 * square * wound.cold;
    let grow = cold * COPPER_GROWTH * rth;
    if grow >= 0.95 {
        return None;
    }
    let temperature = 20.0 + (lim.ambient - 20.0 + (cold + iron) * rth) / (1.0 - grow);
    let loss = cold * (1.0 + COPPER_GROWTH * (temperature - 20.0)) + iron;
    spec.current = top(&w, |w| w.torque) / (s.torque * length * turns);
    spec.speed_rpm = top(&w, |w| w.rpm);
    Some(Choice {
        volts: volts(turns),
        mass: s.mass * length + wound.mass + gear.mass + lim.shell(d, l),
        temperature,
        efficiency: efficiency(work, &w, loss),
        diameter: d,
        length: l,
        motor: Motor::Own(Box::new(spec)),
        gear: gear.clone(),
        section: usize::MAX,
    })
}

/// Work at the output over everything taken in.
fn efficiency(out: &[Work], motor: &[Work], loss: f64) -> f64 {
    let power = |w: &Work| w.torque * w.rpm * PI / 30.0;
    let useful = mean(out, power);
    useful / (mean(motor, power) + loss)
}

/// Torque at which a stepper falls out of step [N·m]: two phases, fed with at most `volts` and `rms` amperes.
pub fn pull_out(b: &Bought, volts: f64, rms: f64, rpm: f64) -> f64 {
    let peak = rms * 2f64.sqrt();
    let k = b.holding_torque.unwrap_or(0.0) / (b.rated_current * 2f64.sqrt());
    let w = rpm * PI / 30.0;
    let x = w * b.steps_per_turn.unwrap_or(200.0) / 4.0 * b.inductance_mh.unwrap_or(0.0) * 1e-3;
    let z = b.resistance.hypot(x);
    // voltage-driven: highest over all load angles; the driver never gives more than its set current
    (k * peak).min(k * (volts / z - k * w * b.resistance / (z * z))).max(0.0)
}

fn check_bought(b: &Bought) -> Result<()> {
    let at = format!("motor '{}'", b.name);
    let mut need = vec![("mass_kg", b.mass_kg), ("diameter", b.diameter), ("length", b.length), ("rated_current", b.rated_current), ("resistance", b.resistance)];
    match b.kind.as_str() {
        "stepper" => {
            need.push(("holding_torque", b.holding_torque.ok_or_else(|| anyhow!("{at} needs holding_torque"))?));
            need.push(("inductance_mh", b.inductance_mh.ok_or_else(|| anyhow!("{at} needs inductance_mh, which decides its torque at speed"))?));
        }
        "brushless" => need.push(("torque_constant", b.torque_constant.ok_or_else(|| anyhow!("{at} needs torque_constant"))?)),
        k => bail!("{at}: type must be brushless or stepper, not '{k}'"),
    }
    for (n, v) in need.into_iter().chain([("run_current", b.run_current.unwrap_or(1.0)), ("steps_per_turn", b.steps_per_turn.unwrap_or(1.0)), ("max_rpm", b.max_rpm.unwrap_or(1.0)), ("thermal_resistance", b.thermal_resistance.unwrap_or(1.0))]) {
        if !(v > 0.0 && v < 1e7) {
            bail!("{at}: {n} must be above 0");
        }
    }
    Ok(())
}

/// A bought motor behind these gears, or why it does not do.
fn buy(b: &Bought, gear: &Stagegear, work: &[Work], lim: &Limits) -> Result<Choice, String> {
    let w = gear.at_motor(work);
    let volts = USABLE * lim.ask.voltage;
    // heat [W] at 20 °C
    let cold = if b.kind == "stepper" {
        let rms = b.run_current.unwrap_or(b.rated_current).min(b.rated_current);
        for w in &w {
            let has = STEP_MARGIN * pull_out(b, volts, rms, w.rpm);
            if w.torque > has {
                return Err(format!("{} would lose steps: {:.3} N·m needed at {:.0} rpm, {has:.3} N·m safe", b.name, w.torque, w.rpm));
            }
        }
        2.0 * rms * rms * b.resistance
    } else {
        let k = b.torque_constant.unwrap_or(1.0);
        for w in &w {
            let i = w.torque / k;
            if i > b.rated_current {
                return Err(format!("{} would need {i:.2} A, more than its {} A", b.name, b.rated_current));
            }
            if b.max_rpm.is_some_and(|m| w.rpm > m) {
                return Err(format!("{} would turn at {:.0} rpm, faster than its {} rpm", b.name, w.rpm, b.max_rpm.unwrap_or(0.0)));
            }
            if k * w.rpm * PI / 30.0 + i * b.resistance > volts {
                return Err(format!("{} cannot reach {:.0} rpm with this torque at {} V", b.name, w.rpm, lim.ask.voltage));
            }
        }
        mean(&w, |w| (w.torque / k).powi(2)) * b.resistance
    };
    let (d, l) = lim.size(b.diameter, b.length, gear);
    let rth = b.thermal_resistance.unwrap_or_else(|| to_air(b.diameter * if b.kind == "stepper" { 4.0 / PI } else { 1.0 }, b.length));
    // a constant current heats more as the copper warms; a fan of numbers without end means that it burns
    let grow = cold * COPPER_GROWTH * rth;
    let limit = b.max_temperature_c.unwrap_or(lim.winding);
    let temperature = if grow < 0.95 { 20.0 + (lim.ambient - 20.0 + cold * rth) / (1.0 - grow) } else { f64::INFINITY };
    if temperature > limit {
        return Err(format!("{} would reach {temperature:.0} °C, above {limit:.0} °C", b.name));
    }
    let loss = cold * (1.0 + COPPER_GROWTH * (temperature - 20.0));
    Ok(Choice { mass: b.mass_kg + gear.mass + lim.shell(d, l), temperature, efficiency: efficiency(work, &w, loss), diameter: d, length: l, volts: lim.ask.voltage, motor: Motor::Bought(Box::new(b.clone())), gear: gear.clone(), section: usize::MAX })
}

/// Whether a is at least as good as b in everything.
fn beats(a: &Choice, b: &Choice) -> bool {
    a.mass <= b.mass * 1.001 && a.temperature <= b.temperature + 0.2 && a.efficiency >= b.efficiency - 0.001 && (a.mass < b.mass * 0.999 || a.temperature < b.temperature - 0.2 || a.efficiency > b.efficiency + 0.001)
}
fn best(all: Vec<Choice>) -> Vec<Choice> {
    let keep: Vec<bool> = all.iter().map(|b| !all.iter().any(|a| beats(a, b))).collect();
    let mut out: Vec<Choice> = all.into_iter().zip(keep).filter(|x| x.1).map(|x| x.0).collect();
    out.sort_by(|a, b| a.mass.total_cmp(&b.mass));
    out
}

/// The next one to look at: first the lightest, then the one that trades most for its mass, far from those seen.
fn next(front: &[Choice], seen: &[usize]) -> Option<usize> {
    let span = |f: fn(&Choice) -> f64| {
        let v = front.iter().map(f);
        let (lo, hi) = (v.clone().fold(f64::INFINITY, f64::min), v.fold(f64::NEG_INFINITY, f64::max));
        (lo, (hi - lo).max(1e-9))
    };
    let (m, t, e) = (span(|c| c.mass.ln()), span(|c| c.temperature), span(|c| c.efficiency));
    let at = |i: usize| [(front[i].mass.ln() - m.0) / m.1, (front[i].temperature - t.0) / t.1, (front[i].efficiency - e.0) / e.1];
    let apart = |i: usize, j: usize| at(i).iter().zip(at(j)).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt();
    let cost = |i: usize| {
        let a = at(i);
        a[0] + 0.5 * a[1] - 0.5 * a[2]
    };
    let score = |i: usize| if seen.is_empty() { -front[i].mass } else { seen.iter().map(|&j| apart(i, j)).fold(f64::INFINITY, f64::min) - 0.6 * cost(i) };
    (0..front.len()).filter(|i| !seen.contains(i)).max_by(|&a, &b| score(a).total_cmp(&score(b)))
}

struct Proven {
    choice: Choice,
    result: Option<MotorResult>,
}

/// Solve a designed motor again with its cycle, and correct length, turns and current until it does what was asked.
fn prove(c: &Choice, s: &Section, work: &[Work], lim: &Limits, materials: &[Material], quality: Quality, prog: Prog) -> Result<Option<Proven>> {
    let w = c.gear.at_motor(work);
    let Motor::Own(first) = &c.motor else { unreachable!() };
    let mut spec = (**first).clone();
    let need = top(&w, |w| w.torque);
    let steps = if quality == Quality::Coarse { 12 } else { 24 };
    // corrections on the quick mesh, the last word on the good one
    let mut rough = 3;
    for round in 0..7 {
        prog.check()?;
        let fine = rough == 0;
        let (d, l) = lim.size(s.across, spec.length + 2.0 * overhang(&spec), &c.gear);
        if l > lim.ask.max_length || d > lim.ask.max_diameter + 1e-9 {
            return Ok(None);
        }
        let shell = lim.shell(d, l);
        let now = MotorSpec {
            housing_resistance: lim.out(d, l),
            housing_mass: shell,
            ambient_temperature: lim.ambient,
            winding_limit: lim.winding,
            housing_heat_capacity: lim.housing.specific_heat,
            speed_rpm: top(&w, |w| w.rpm),
            cycle: if w.len() == 1 { vec![] } else { w.iter().map(|w| Stage { seconds: w.s, current: None, torque: Some(w.torque), speed_rpm: Some(w.rpm) }).collect() },
            mesh_quality: if fine { quality } else { Quality::Coarse },
            steps: if fine { steps } else { 12 },
            ..spec.clone()
        };
        let r = crate::motor::run::run(&now, materials, prog.slice(round as f64 / 7.0, 1.0 / 7.0))?;
        let torque = get(&r, "Average torque")?;
        let missing = need / torque;
        let inductance = get(&r, "Self inductance")? - get(&r, "Mutual inductance")?;
        let volts = w.iter().map(|x| line_volts(r.get("Magnet flux linkage").unwrap_or(0.0), inductance, r.get("Phase resistance").unwrap_or(0.0), x.torque / torque * now.current, x.rpm, now.poles)).fold(0.0, f64::max);
        let temperature = r.get("Hottest winding spot");
        let cool = temperature.is_some_and(|t| t <= lim.winding);
        let safe = r.get("Demagnetisation reserve").unwrap_or(0.0) >= 1.1;
        let strong = missing <= 1.005;
        let driven = volts <= USABLE * lim.ask.voltage * 1.005;
        if cool && safe && strong && driven {
            if !fine {
                rough = 0;
                spec.current *= missing.min(1.0);
                continue;
            }
            let iron = mean(&w, |w| r.get("Stator iron loss").unwrap_or(0.0) * (w.rpm / now.speed_rpm.max(1e-9)).powf(1.5));
            let copper = mean(&w, |w| 1.5 * (w.torque / torque * now.current).powi(2)) * get(&r, "Phase resistance")?;
            let mass = get(&r, "Active mass")? + c.gear.mass + shell;
            if lim.ask.max_mass_kg.is_some_and(|m| mass > m) {
                return Ok(None);
            }
            let choice = Choice { mass, temperature: temperature.unwrap_or(0.0), efficiency: efficiency(work, &w, copper + iron), diameter: d, length: l, volts, motor: Motor::Own(Box::new(now)), ..c.clone() };
            return Ok(Some(Proven { choice, result: Some(r) }));
        }
        if !driven {
            let n = (spec.turns_per_coil as f64 * USABLE * lim.ask.voltage / volts).floor();
            if n < 1.0 {
                return Ok(None);
            }
            // same ampere-turns
            spec.current *= spec.turns_per_coil as f64 / n;
            spec.turns_per_coil = n as u32;
        }
        spec.current *= missing.max(0.98) * if strong { 1.0 } else { 1.002 };
        if !cool || !safe {
            let over = temperature.map_or(1.25, |t| ((t - lim.ambient) / (lim.winding - lim.ambient)).powf(0.6)).clamp(1.03, 1.3);
            let longer = (spec.length * over * 2.0).ceil() / 2.0;
            spec.current *= spec.length / longer;
            spec.length = longer;
        }
        rough = if fine { 0 } else { rough - 1 };
    }
    Ok(None)
}

pub fn design(a: &Ask, materials: &[Material], prog: Prog) -> Result<Value> {
    let find = |n: &str| crate::material::find(materials, n).ok_or_else(|| anyhow!("no material '{n}'"));
    let work: Vec<Work> = if a.cycle.is_empty() {
        let (Some(t), Some(n)) = (a.torque, a.speed_rpm) else { bail!("give torque and speed_rpm of the output, or a cycle") };
        vec![Work { s: 1.0, torque: t.abs(), rpm: n.abs() }]
    } else {
        a.cycle.iter().map(|c| Work { s: c.seconds, torque: c.torque.abs(), rpm: c.speed_rpm.abs() }).collect()
    };
    if work.len() > 300 || work.iter().any(|w| !(w.s > 0.0 && w.s < 1e7 && w.torque < 1e6 && w.rpm < 1e6)) {
        bail!("a cycle has at most 300 stages, each with seconds above 0, torque and speed_rpm");
    }
    let need = top(&work, |w| w.torque);
    if !(need > 0.0) {
        bail!("the joint needs a torque above 0");
    }
    for (n, v) in [("voltage", a.voltage), ("max_diameter", a.max_diameter), ("max_length", a.max_length), ("max_mass_kg", a.max_mass_kg.unwrap_or(1.0)), ("housing_resistance", a.housing_resistance.unwrap_or(1.0)), ("life_h", a.life_h.unwrap_or(1.0))] {
        if !(v > 0.0 && v < 1e6) {
            bail!("{n} must be above 0");
        }
    }
    let ambient = a.ambient_c.unwrap_or(25.0);
    let winding = a.max_winding_c.unwrap_or(120.0);
    if !(winding > ambient + 5.0 && winding <= 250.0) {
        bail!("max_winding_c must be above the surroundings and at most 250");
    }
    a.motors.iter().try_for_each(check_bought)?;
    let lim = Limits { ask: a, winding, ambient, housing: find(a.housing_material.as_deref().unwrap_or("Aluminum 6061-T6"))? };
    prog.report(0.0, "Choosing gears")?;
    let teeth = find(&a.gear_material)?;
    let gear = gear_choices(a, need, &teeth)?;
    if gear.is_empty() {
        bail!("no gears of the types {:?} stand {need} N·m inside {} mm: allow a larger max_diameter, a stronger gear_material or another type", a.gears, a.max_diameter);
    }

    let mut all: Vec<Choice> = vec![];
    let mut refused: Vec<String> = vec![];
    for b in &a.motors {
        for g in &gear {
            match buy(b, g, &work, &lim) {
                Ok(c) if lim.fits(&c) => all.push(c),
                Ok(c) => refused.push(format!("{} with {} is {:.0} × {:.0} mm and {:.2} kg", b.name, g.label, c.diameter, c.length, c.mass)),
                Err(e) => refused.push(format!("{e} ({})", g.label)),
            }
        }
    }
    let mut sections = vec![];
    if a.design_motor.unwrap_or(a.motors.is_empty()) {
        let inside = a.max_diameter - 2.0 * (WALL + CLEAR);
        let mut shapes = vec![];
        for share in [1.0, 0.8, 0.64, 0.5] {
            for rotor in [Rotor::Inner, Rotor::Outer] {
                for (slots, poles) in if rotor == Rotor::Inner { [(12, 10), (24, 20)] } else { [(12, 14), (24, 28)] } {
                    let s = template(inside * share, rotor, slots, poles);
                    // teeth thinner than this are not made
                    if inside * share >= 18.0 && s.tooth_width >= 1.0 && s.check().is_ok() {
                        shapes.push(s);
                    }
                }
            }
        }
        for (i, s) in shapes.iter().enumerate() {
            let p = prog.slice(0.02 + 0.33 * i as f64 / shapes.len() as f64, 0.33 / shapes.len() as f64);
            match section(s.clone(), materials, p) {
                Ok(s) if s.torque > 0.0 => sections.push(s),
                Ok(_) => {}
                Err(e) => {
                    prog.check()?;
                    refused.push(format!("a motor of {:.0} mm: {e:#}", inside));
                }
            }
        }
        let mut hot: Option<f64> = None;
        for (i, s) in sections.iter().enumerate() {
            for g in &gear {
                let mut l: f64 = 5.0;
                while l < a.max_length {
                    if let Some(c) = stretch(s, (l * 2.0).round() / 2.0, g, &work, &lim) && lim.fits(&c) {
                        if c.temperature <= winding - 0.05 * (winding - ambient) {
                            all.push(Choice { section: i, ..c });
                        } else {
                            hot = Some(hot.map_or(c.temperature, |h| h.min(c.temperature)));
                        }
                    }
                    l *= 1.12;
                }
            }
        }
        if let Some(t) = hot && all.is_empty() {
            refused.push(format!("the coolest motor that fits would reach about {t:.0} °C"));
        }
    }
    let tried = all.len();
    if all.is_empty() {
        refused.truncate(6);
        bail!("nothing fits {} × {} mm{} at {} V: {}", a.max_diameter, a.max_length, a.max_mass_kg.map_or(String::new(), |m| format!(" and {m} kg")), a.voltage, if refused.is_empty() { "no motor of this size makes the torque; allow gears, more length or more diameter".into() } else { refused.join("; ") });
    }
    let front = best(all);
    let want = a.offers.unwrap_or(3).clamp(1, 8).min(front.len());
    let quality = a.quality.unwrap_or(Quality::Fine);
    let (mut seen, mut good) = (vec![], Vec::<Proven>::new());
    while good.len() < want && seen.len() < 3 * want {
        let Some(i) = next(&front, &seen) else { break };
        seen.push(i);
        let c = &front[i];
        let share = 0.65 / want as f64;
        prog.report(0.35 + share * good.len() as f64, "Solving the chosen motors again")?;
        let p = match &c.motor {
            Motor::Bought(_) => Some(Proven { choice: c.clone(), result: None }),
            Motor::Own(_) => prove(c, &sections[c.section], &work, &lim, materials, quality, prog.slice(0.35 + share * good.len() as f64, share))?,
        };
        good.extend(p);
    }
    if good.is_empty() {
        bail!("{} combinations looked possible, but none of the {} best held when solved again: give a little more length, diameter or temperature", tried, seen.len());
    }
    // after the solve one may have become worse than another in everything
    let kept: Vec<bool> = good.iter().map(|b| !good.iter().any(|a| beats(&a.choice, &b.choice))).collect();
    let mut good: Vec<Proven> = good.into_iter().zip(kept).filter(|x| x.1).map(|x| x.0).collect();
    good.sort_by(|a, b| a.choice.mass.total_cmp(&b.choice.mass));
    let offers = good.iter().enumerate().map(|(i, p)| offer(i, p, a, &work, &lim, &teeth)).collect::<Result<Vec<_>>>()?;
    let mut warnings: Vec<String> = vec![];
    if a.housing_resistance.is_none() && a.motors.iter().any(|b| b.thermal_resistance.is_none()) | a.motors.is_empty() {
        warnings.push(format!("cooling is estimated from the outer surface in still air ({FILM} W/m²K); give housing_resistance when you have measured it"));
    }
    if work.iter().all(|w| w.rpm == 0.0) {
        warnings.push("the joint only holds, so there is no efficiency".into());
    }
    prog.report(1.0, "Joint designed")?;
    Ok(json!({
        "offers": offers, "quantities": offers[0]["quantities"], "warnings": warnings, "tried": tried,
        "ask": {"torque": need, "ambient_c": ambient, "radial_n": a.radial_n, "axial_n": a.axial_n, "housing_material": lim.housing.name},
        "summary": offers.iter().map(|o| format!("{}: {}", o["offer"], o["title"].as_str().unwrap_or(""))).collect::<Vec<_>>().join("; "),
        "next": "joint_housing builds the housing of an offer; set_motor with an offer's motor.spec shows its field",
    }))
}

fn offer(i: usize, p: &Proven, a: &Ask, work: &[Work], lim: &Limits, teeth: &Material) -> Result<Value> {
    let c = &p.choice;
    let w = c.gear.at_motor(work);
    let mut q: Vec<Value> = vec![];
    let mut put = |name: &str, v: f64, unit: &str| q.push(json!({"name": name, "value": float(v), "unit": unit}));
    put("Joint mass", c.mass, "kg");
    put("Joint diameter", c.diameter, "mm");
    put("Joint length", c.length, "mm");
    put("Hottest winding spot", c.temperature, "°C");
    let moves = work.iter().any(|w| w.rpm > 0.0);
    if moves {
        put("Joint efficiency", 100.0 * c.efficiency, "%");
    }
    put("Gear ratio", c.gear.ratio, "");
    put("Motor torque", top(&w, |w| w.torque), "N·m");
    put("Motor speed", top(&w, |w| w.rpm), "rpm");
    let out = mean(work, |w| w.torque * w.rpm * PI / 30.0);
    let mut warnings: Vec<String> = vec![];
    let (motor, title, across, long, heat);
    match (&c.motor, &p.result) {
        (Motor::Own(s), Some(r)) => {
            put("Motor current, peak", s.current, "A");
            put("Voltage needed", c.volts / USABLE, "V");
            for n in ["Continuous torque", "Torque ripple", "Cogging torque", "Demagnetisation reserve"] {
                if let Some(x) = r.quantities.iter().find(|x| x.name == n) {
                    put(if n == "Continuous torque" { "Motor continuous torque" } else { n }, x.value, x.unit);
                }
            }
            warnings.extend(r.warnings.clone());
            let share = if moves { out / c.efficiency - out } else { 0.0 };
            heat = if moves { share } else { mean(&w, |w| 1.5 * (w.torque / top(&[*w], |w| w.torque).max(1e-12) * s.current).powi(2)) * r.get("Phase resistance").unwrap_or(0.0) };
            (across, long) = (s.stator_yoke_diameter.max(s.rotor_yoke_diameter), s.length + 2.0 * overhang(s));
            title = format!("{:.0} × {:.1} mm motor with {} rotor, {} turns, {}", across, s.length, if s.rotor == Rotor::Inner { "inner" } else { "outer" }, s.turns_per_coil, c.gear.label);
            motor = json!({"designed": true, "spec": s});
        }
        (Motor::Bought(b), _) => {
            if b.kind == "stepper" {
                let rms = b.run_current.unwrap_or(b.rated_current).min(b.rated_current);
                let least = w.iter().map(|x| pull_out(b, USABLE * a.voltage, rms, x.rpm) / x.torque.max(1e-12)).fold(f64::INFINITY, f64::min);
                put("Stepper torque reserve", least, "×");
                put("Stepper torque at top speed", pull_out(b, USABLE * a.voltage, rms, top(&w, |w| w.rpm)), "N·m");
                heat = 2.0 * rms * rms * b.resistance * (1.0 + COPPER_GROWTH * (c.temperature - 20.0));
                warnings.push("the stepper's torque follows from its datasheet numbers; resonance at some speeds is not calculated".into());
            } else {
                let k = b.torque_constant.unwrap_or(1.0);
                put("Motor current, peak", top(&w, |w| w.torque) / k, "A");
                heat = mean(&w, |w| (w.torque / k).powi(2)) * b.resistance * (1.0 + COPPER_GROWTH * (c.temperature - 20.0));
            }
            (across, long) = (b.diameter, b.length);
            title = format!("{}, {}", b.name, c.gear.label);
            motor = json!({"designed": false, "name": b.name});
        }
        _ => unreachable!(),
    }
    put("Heat", heat, "W");
    let surface = lim.ambient + heat * lim.out(c.diameter, c.length);
    put("Housing surface temperature", surface, "°C");
    if surface > 60.0 {
        warnings.push(format!("the housing gets {surface:.0} °C warm, too hot to touch for long"));
    }
    // the bearing the output needs
    let load = json!({"dynamic_rating_kn": 1000.0, "static_rating_kn": 1000.0, "radial_n": a.radial_n, "axial_n": a.axial_n});
    if a.radial_n.abs() + a.axial_n.abs() > 0.0 {
        let turning = mean(work, |w| w.rpm);
        let force = 0.56 * a.radial_n.abs() + 2.3 * a.axial_n.abs();
        let force = force.max(a.radial_n.abs());
        if turning > 0.0 {
            put("Bearing rating needed", force * (60.0 * turning * a.life_h.unwrap_or(10_000.0) / 1e6).cbrt() * 1e-3, "kN");
        }
        debug_assert!(gears::bearing(&serde_json::from_value(load)?).is_ok());
    }
    if c.temperature > lim.winding {
        warnings.push("the winding is hotter than allowed".into());
    }
    if !c.gear.args.is_null() {
        let v = gears::design(&serde_json::from_value(c.gear.args.clone())?, &|_| Ok(teeth.clone()))?.0;
        put("Lowest bending safety", number(&v, "Lowest bending safety"), "");
        warnings.extend(v["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()).map(String::from));
    }
    let ends = span(across, &c.gear);
    let middle = (ends[0] + ends[1]) / 2.0;
    Ok(json!({"offer": i + 1, "title": format!("{title}: {:.3} kg, {:.0} °C{}", c.mass, c.temperature, if moves { format!(", {:.0} % efficient", 100.0 * c.efficiency) } else { String::new() }),
        "motor": motor, "gears": c.gear.args, "quantities": q, "warnings": warnings,
        "room": {"motor_diameter": float(across), "motor_length": float(long), "gear_diameter": float(c.gear.across), "gear_width": c.gear.width, "motor_x": float(c.gear.shafts[0] - middle), "gear_x": float(-middle), "output_x": float(c.gear.shafts[1] - middle), "rotor_outside": matches!(&c.motor, Motor::Own(s) if s.rotor == Rotor::Outer), "diameter": float(c.diameter), "length": float(c.length)}, "heat_w": float(heat)}))
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Housing {
    pub offer: Option<usize>,
    /// Room for the shape optimiser around motor and gears [mm].
    pub wall_mm: Option<f64>,
    pub element_size_mm: Option<f64>,
    pub material: Option<String>,
    pub safety_factor: Option<f64>,
    pub max_temperature_c: Option<f64>,
}

/// The tool calls that build the housing of an offer, and the arguments for the shape optimiser.
pub fn housing(joint: &Value, h: &Housing) -> Result<(Vec<(&'static str, Value)>, Value)> {
    let n = h.offer.unwrap_or(1);
    let o = joint["offers"].as_array().and_then(|l| l.get(n.wrapping_sub(1))).ok_or_else(|| anyhow!("there is no offer {n}"))?;
    let room = |k: &str| o["room"][k].as_f64().unwrap_or(0.0);
    let wall = h.wall_mm.unwrap_or(6.0);
    let cell = h.element_size_mm.unwrap_or(wall / 3.0);
    if !(1.0..=100.0).contains(&wall) || !(cell > 0.0 && cell <= wall) {
        bail!("wall_mm must be from 1 to 100, and element_size_mm above 0 and at most wall_mm");
    }
    let ask = |k: &str| joint["ask"][k].as_f64().unwrap_or(0.0);
    let outside = o["room"]["rotor_outside"] == json!(true);
    let radius = room("diameter") / 2.0 - WALL + wall;
    let plate = ENDS / 2.0;
    let motor = room("motor_diameter") / 2.0 + if outside { CLEAR } else { 0.0 };
    let (long, gears) = (room("motor_length"), room("gear_width"));
    let deep = if gears > 0.0 { gears + 3.0 } else { 0.0 };
    let total = 2.0 * plate + long + deep;
    let material = h.material.clone().unwrap_or_else(|| joint["ask"]["housing_material"].as_str().unwrap_or("Aluminum 6061-T6").into());
    let hole = |name: &str, x: f64, z: f64, r: f64, l: f64| ("add_cylinder", json!({"name": name, "base": [x, 0.0, z], "axis": "z", "radius": r, "height": l, "operation": "subtract"}));
    let mut c = vec![
        ("new_model", json!({})),
        ("add_cylinder", json!({"name": "Housing", "base": [0, 0, 0], "axis": "z", "radius": radius, "height": total, "material": material, "role": "design"})),
        hole("Motor_room", room("motor_x"), plate, motor, long),
    ];
    if gears > 0.0 {
        c.push(hole("Gear_room", room("gear_x"), plate + long, room("gear_diameter") / 2.0 + CLEAR, deep));
    }
    c.push(hole("Bearing_seat", room("output_x"), total - plate, (0.22 * radius).max(3.0), plate));
    let heat = o["heat_w"].as_f64().unwrap_or(0.0);
    // a stator inside an outer rotor is bolted to the back plate and heats that
    let (face, area) = if outside { ("Motor_room.bottom", PI * motor * motor) } else { ("Motor_room.side", 2.0 * PI * motor * long) };
    c.extend([
        ("set_analysis", json!({"type": "thermal_stress"})),
        ("set_mesh", json!({"element_size_mm": cell})),
        // bolted to a part that warms with it: held as a whole, free to expand
        ("add_remote_displacement", json!({"faces": ["Housing.bottom"], "x": 0, "y": 0, "z": 0, "rx": 0, "ry": 0, "rz": 0})),
        ("add_remote_force", json!({"faces": [if gears > 0.0 { "Gear_room.side" } else { "Motor_room.side" }], "force": [0, 0, 0], "moment": [0, 0, ask("torque")]})),
        ("add_convection", json!({"faces": ["Housing.side", "Housing.top", "Housing.bottom"], "coefficient": FILM, "ambient": ask("ambient_c")})),
        ("add_heat_flux", json!({"faces": [face], "value": heat / (area * 1e-6)})),
    ]);
    if ask("radial_n") != 0.0 || ask("axial_n") != 0.0 {
        c.push(("add_remote_force", json!({"faces": ["Bearing_seat.side"], "force": [ask("radial_n"), 0, ask("axial_n")]})));
    }
    // what the outside reaches is decided by heat and surface; the shape only has to lead the heat there
    let surface = ask("ambient_c") + heat * to_air(2.0 * radius, total);
    let optimise = json!({"limits": {"safety_factor": h.safety_factor.unwrap_or(2.0), "temperature_c": h.max_temperature_c.unwrap_or_else(|| (surface + 15.0).max(60.0).ceil()), "stress_away_from": ["Housing.bottom"]}, "keep_faces": ["Bearing_seat.side", "Housing.bottom"], "keep_depth_mm": cell});
    Ok((c, optimise))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Length and turns scaled by hand agree with solving the stretched motor.
    #[test]
    fn a_section_scales_exactly() {
        let lib = crate::material::library();
        let s = section(template(50.0, Rotor::Inner, 12, 10), &lib, Prog::noop()).unwrap();
        let (l, n) = (35.0, 8u32);
        let mut long = MotorSpec { length: l, turns_per_coil: n, ..s.spec.clone() };
        long.current = s.spec.current * SAMPLE.1 as f64 / n as f64;
        let r = crate::motor::run::run(&long, &lib, Prog::noop()).unwrap();
        for (name, got) in [
            ("Average torque", s.torque * long.current * n as f64 * l),
            ("Magnet flux linkage", s.linkage * n as f64 * l),
            ("Stator iron loss", s.iron * l),
            ("Active mass", s.mass * l + copper(&long).unwrap().mass),
        ] {
            let want = r.get(name).unwrap();
            assert!((got / want - 1.0).abs() < 1e-3, "{name}: {got} instead of {want}");
        }
        let ind = r.get("Self inductance").unwrap() - r.get("Mutual inductance").unwrap();
        assert!((s.inductance * (n * n) as f64 * l / ind - 1.0).abs() < 1e-3);
    }

    #[test]
    fn templates_make_motors_at_every_size() {
        for d in [20.0, 35.0, 60.0, 120.0, 200.0] {
            for (r, s, p) in [(Rotor::Inner, 12, 10), (Rotor::Outer, 12, 14), (Rotor::Inner, 24, 20), (Rotor::Outer, 24, 28)] {
                let t = template(d, r, s, p);
                if t.tooth_width >= 1.0 {
                    t.check().unwrap_or_else(|e| panic!("{d} mm {r:?} {s}/{p}: {e:#}"));
                }
            }
        }
    }
}
