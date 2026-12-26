//! The numbers that describe a motor, and the checks that they form one.

use super::winding::{self, Winding};
use anyhow::{Result, bail};
use serde::{Deserialize, Deserializer, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Rotor {
    Inner,
    Outer,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Magnetization {
    Parallel,
    Radial,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Quality {
    Coarse,
    Normal,
    Fine,
}

/// Whole numbers; studies hand them over as 12.0.
fn count<'de, D: Deserializer<'de>>(d: D) -> Result<u32, D::Error> {
    let v = f64::deserialize(d)?;
    if v.fract() != 0.0 || !(0.0..=1e6).contains(&v) {
        return Err(serde::de::Error::custom(format!("{v} must be a whole number")));
    }
    Ok(v as u32)
}

/// A part of a work cycle that repeats for ever.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stage {
    pub seconds: f64,
    /// Peak current per phase [A], or the torque [N·m] it has to make.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque: Option<f64>,
    /// The motor's own speed when missing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_rpm: Option<f64>,
}
/// Stages of one cycle.
const MOST_STAGES: usize = 300;

/// Lengths in mm, temperatures in °C.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MotorSpec {
    pub rotor: Rotor,
    #[serde(deserialize_with = "count")]
    pub slots: u32,
    #[serde(deserialize_with = "count")]
    pub poles: u32,
    /// Length of the iron stack.
    pub length: f64,
    /// Share of the stator stack that is steel (the rest is insulation between the sheets).
    pub stacking_factor: f64,
    /// Diameter of the stator surface at the air gap.
    pub bore_diameter: f64,
    /// Clearance between stator and magnets.
    pub air_gap: f64,
    pub magnet_thickness: f64,
    /// Share of a pole covered by its magnet.
    pub magnet_arc: f64,
    pub magnetization: Magnetization,
    /// Remanent flux density at 20 °C [T].
    pub remanence: f64,
    pub recoil_permeability: f64,
    pub magnet_temperature: f64,
    /// Change of remanence [%/K].
    pub remanence_temp_coeff: f64,
    /// Intrinsic coercivity Hcj at 20 °C [kA/m] and its change [%/K].
    pub coercivity: f64,
    pub coercivity_temp_coeff: f64,
    /// Diameters of the iron's edges away from the gap.
    pub stator_yoke_diameter: f64,
    pub rotor_yoke_diameter: f64,
    pub yoke_thickness: f64,
    pub tooth_width: f64,
    pub slot_opening: f64,
    /// Height of the tooth tip at the slot opening, and the slope of its back [°].
    pub tip_height: f64,
    pub tip_angle: f64,
    pub steel: String,
    #[serde(deserialize_with = "count")]
    pub turns_per_coil: u32,
    #[serde(deserialize_with = "count")]
    pub coil_span: u32,
    #[serde(deserialize_with = "count")]
    pub layers: u32,
    #[serde(deserialize_with = "count")]
    pub parallel_paths: u32,
    /// Share of the coil space that is copper.
    pub slot_fill: f64,
    pub winding_temperature: f64,
    /// Highest temperature of the wire's insulation.
    pub winding_limit: f64,
    /// From the stator's far edge to the surroundings [K/W]; 0: the temperatures are given.
    pub housing_resistance: f64,
    /// What the stator's far edge is fixed to and warms up with it [kg], and its heat capacity [J/(kg·K)].
    pub housing_mass: f64,
    pub housing_heat_capacity: f64,
    /// Work cycle for the temperatures; empty: `current` and `speed_rpm` for ever.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub cycle: Vec<Stage>,
    pub ambient_temperature: f64,
    /// Peak current per phase [A].
    pub current: f64,
    /// Current ahead of the back-EMF [electrical degrees].
    pub advance_angle: f64,
    pub speed_rpm: f64,
    /// Rotor positions solved per half electrical turn (rounded to a suitable number).
    #[serde(deserialize_with = "count")]
    pub steps: u32,
    pub mesh_quality: Quality,
}

impl Default for MotorSpec {
    fn default() -> Self {
        MotorSpec {
            rotor: Rotor::Inner,
            slots: 12,
            poles: 10,
            length: 20.0,
            stacking_factor: 0.95,
            bore_diameter: 50.0,
            air_gap: 0.8,
            magnet_thickness: 3.0,
            magnet_arc: 0.9,
            magnetization: Magnetization::Parallel,
            remanence: 1.25,
            recoil_permeability: 1.05,
            magnet_temperature: 20.0,
            remanence_temp_coeff: -0.11,
            // plain N42
            coercivity: 955.0,
            coercivity_temp_coeff: -0.7,
            stator_yoke_diameter: 85.0,
            rotor_yoke_diameter: 30.0,
            yoke_thickness: 4.0,
            tooth_width: 6.5,
            slot_opening: 2.0,
            tip_height: 1.0,
            tip_angle: 20.0,
            steel: "Electrical Steel (M19)".into(),
            turns_per_coil: 20,
            coil_span: 1,
            layers: 2,
            parallel_paths: 1,
            slot_fill: 0.4,
            winding_temperature: 20.0,
            winding_limit: 155.0,
            housing_resistance: 0.0,
            housing_mass: 0.0,
            // aluminium
            housing_heat_capacity: 900.0,
            cycle: vec![],
            ambient_temperature: 25.0,
            current: 10.0,
            advance_angle: 0.0,
            speed_rpm: 1000.0,
            steps: 24,
            mesh_quality: Quality::Normal,
        }
    }
}

/// Fields a study can vary.
pub const NUMERIC: [&str; 36] = [
    "slots", "poles", "length", "stacking_factor", "bore_diameter", "air_gap", "magnet_thickness", "magnet_arc", "remanence", "recoil_permeability", "magnet_temperature", "remanence_temp_coeff",
    "coercivity", "coercivity_temp_coeff", "winding_limit", "housing_resistance", "housing_mass", "housing_heat_capacity", "ambient_temperature", "stator_yoke_diameter", "rotor_yoke_diameter", "yoke_thickness", "tooth_width", "slot_opening", "tip_height", "tip_angle", "turns_per_coil", "coil_span", "layers", "parallel_paths",
    "slot_fill", "winding_temperature", "current", "advance_angle", "speed_rpm", "steps",
];

/// Of these, the ones that are whole numbers.
pub const COUNTS: [&str; 7] = ["slots", "poles", "turns_per_coil", "coil_span", "layers", "parallel_paths", "steps"];

/// Corner points of half a slot [mm], slot axis along +x: P1 at the bore, P2 end of the opening, P3 where the
/// tip's back meets the tooth, P4 at the yoke.
#[derive(Clone, Copy, Debug)]
pub struct SlotShape {
    pub p: [[f64; 2]; 4],
    /// Radius of the slot's bottom.
    pub r_yoke: f64,
}

impl MotorSpec {
    /// +1 when the stator lies outside the gap.
    pub fn outward(&self) -> f64 {
        if self.rotor == Rotor::Inner { 1.0 } else { -1.0 }
    }
    /// Radii [mm]: stator surface, magnet surface, rotor iron surface, stator far edge, rotor far edge.
    pub fn radii(&self) -> [f64; 5] {
        let (s, rs) = (self.outward(), self.bore_diameter / 2.0);
        let rm = rs - s * self.air_gap;
        [rs, rm, rm - s * self.magnet_thickness, self.stator_yoke_diameter / 2.0, self.rotor_yoke_diameter / 2.0]
    }
    /// Remanence at the magnets' temperature [T].
    pub fn remanence_hot(&self) -> f64 {
        self.remanence * (1.0 + self.remanence_temp_coeff / 100.0 * (self.magnet_temperature - 20.0))
    }

    /// Opposing field that starts to demagnetise the magnets at their temperature [A/m]: the bend of their
    /// curve, taken at 90 % of the intrinsic coercivity.
    pub fn knee_field(&self) -> f64 {
        (0.9e3 * self.coercivity * (1.0 + self.coercivity_temp_coeff / 100.0 * (self.magnet_temperature - 20.0))).max(0.0)
    }

    pub fn slot(&self) -> Result<SlotShape> {
        let s = self.outward();
        let [rs, _, _, rso, _] = self.radii();
        let a = std::f64::consts::PI / self.slots as f64;
        let (w, bo) = (self.tooth_width / 2.0, self.slot_opening / 2.0);
        let ry = rso - s * self.yoke_thickness;
        if !(s * (ry - rs) > self.tip_height) {
            bail!("the yoke and tooth tips leave no slot: make stator_yoke_diameter {}, or yoke_thickness or tip_height smaller", if s > 0.0 { "larger" } else { "smaller" });
        }
        if bo >= rs * a.sin() * 0.95 {
            bail!("slot_opening {} mm leaves no tooth tips at this bore_diameter and number of slots", self.slot_opening);
        }
        let p1 = [(rs * rs - bo * bo).sqrt(), bo];
        let p2 = [p1[0] + s * self.tip_height, bo];
        // distance from the tooth's axis, positive towards the slot
        let dist = |p: [f64; 2]| p[0] * a.sin() - p[1] * a.cos();
        if dist(p2) <= w {
            bail!("the teeth are wider than their tips: make tooth_width or slot_opening smaller");
        }
        let t = self.tip_angle.to_radians();
        let dir = [s * t.sin(), t.cos()];
        let rate = -(dir[0] * a.sin() - dir[1] * a.cos());
        if rate <= 1e-3 {
            bail!("tip_angle {}° is too steep to reach the tooth", self.tip_angle);
        }
        let u = (dist(p2) - w) / rate;
        let p3 = [p2[0] + u * dir[0], p2[1] + u * dir[1]];
        if w >= ry * a.sin() * 0.95 {
            bail!("tooth_width {} mm leaves no room for a slot at the yoke; it must be below {:.2} mm", self.tooth_width, 1.9 * ry * a.sin());
        }
        let th = a - (w / ry).asin();
        let p4 = [ry * th.cos(), ry * th.sin()];
        if s * (p4[0].hypot(p4[1]) - p3[0].hypot(p3[1])) < 0.02 * rs || p3[1] <= bo * 0.999 {
            bail!("the tooth tips reach the yoke and leave no space for coils: make tip_height or tip_angle smaller, or change yoke_thickness");
        }
        Ok(SlotShape { p: [p1, p2, p3, p4], r_yoke: ry })
    }

    /// Cross-section of the coil space of a whole slot [mm²].
    pub fn coil_space(&self) -> Result<f64> {
        let q = self.slot()?;
        let (p3, p4) = (q.p[2], q.p[3]);
        let th = p4[1].atan2(p4[0]);
        // trapezoid between the chords, plus or minus the segment at the bottom
        let seg = q.r_yoke * q.r_yoke * (th - th.sin() * th.cos());
        Ok((p3[1] + p4[1]) * (p4[0] - p3[0]).abs() + self.outward() * seg)
    }

    pub fn winding(&self) -> Result<Winding> {
        let w = winding::layout(self.slots, self.poles, self.coil_span, self.layers)?;
        if self.parallel_paths == 0 || !w.coils_per_phase.is_multiple_of(self.parallel_paths) {
            bail!("parallel_paths must divide the {} coils of a phase", w.coils_per_phase);
        }
        Ok(w)
    }

    /// Everything that makes the motor impossible, with the field to change.
    pub fn check(&self) -> Result<()> {
        let positive = [
            ("length", self.length), ("bore_diameter", self.bore_diameter), ("air_gap", self.air_gap), ("magnet_thickness", self.magnet_thickness), ("stator_yoke_diameter", self.stator_yoke_diameter),
            ("rotor_yoke_diameter", self.rotor_yoke_diameter), ("yoke_thickness", self.yoke_thickness), ("tooth_width", self.tooth_width), ("slot_opening", self.slot_opening), ("tip_height", self.tip_height),
        ];
        for (n, v) in positive {
            if !(v > 0.0 && v < 1e4) {
                bail!("{n} must be positive (mm)");
            }
        }
        let ranges = [
            ("stacking_factor", self.stacking_factor, 0.5, 1.0), ("magnet_arc", self.magnet_arc, 0.2, 1.0), ("remanence", self.remanence, 0.05, 1.6), ("recoil_permeability", self.recoil_permeability, 1.0, 2.0),
            ("magnet_temperature", self.magnet_temperature, -60.0, 300.0), ("remanence_temp_coeff", self.remanence_temp_coeff, -0.5, 0.1), ("coercivity", self.coercivity, 10.0, 5000.0), ("coercivity_temp_coeff", self.coercivity_temp_coeff, -1.5, 0.6),
            ("winding_limit", self.winding_limit, 0.0, 400.0), ("housing_resistance", self.housing_resistance, 0.0, 1e4), ("housing_mass", self.housing_mass, 0.0, 1e4), ("housing_heat_capacity", self.housing_heat_capacity, 0.0, 1e4), ("ambient_temperature", self.ambient_temperature, -60.0, 200.0), ("tip_angle", self.tip_angle, 0.0, 60.0),
            ("slot_fill", self.slot_fill, 0.05, 0.9), ("winding_temperature", self.winding_temperature, -60.0, 300.0), ("current", self.current, 0.0, 1e5), ("advance_angle", self.advance_angle, -180.0, 180.0),
            ("speed_rpm", self.speed_rpm, 0.0, 1e6), ("slots", self.slots as f64, 3.0, 180.0), ("poles", self.poles as f64, 2.0, 120.0), ("steps", self.steps as f64, 8.0, 200.0), ("turns_per_coil", self.turns_per_coil as f64, 1.0, 1e5),
        ];
        for (n, v, lo, hi) in ranges {
            if !(v >= lo && v <= hi) {
                bail!("{n} is {v}; it must be from {lo} to {hi}");
            }
        }
        if self.magnet_arc > 0.99 && self.magnet_arc < 1.0 {
            bail!("magnet_arc {} leaves a gap too thin to calculate; use 1 for magnets that touch", self.magnet_arc);
        }
        let s = self.outward();
        let [_, rm, rr, _, rsh] = self.radii();
        if !(rr > 0.0 && rm > 0.0 && s * (rr - rsh) > 0.02 * rr) {
            bail!("rotor_yoke_diameter leaves no iron behind the magnets; it must be {} {:.2} mm", if s > 0.0 { "below" } else { "above" }, 2.0 * rr);
        }
        if self.cycle.len() > MOST_STAGES {
            bail!("cycle has {} stages; at most {MOST_STAGES}", self.cycle.len());
        }
        for (i, c) in self.cycle.iter().enumerate() {
            let at = format!("stage {} of the cycle", i + 1);
            if !(c.seconds > 0.0 && c.seconds <= 1e7) {
                bail!("{at}: seconds must be above 0");
            }
            if c.current.is_some() == c.torque.is_some() {
                bail!("{at}: give either current or torque");
            }
            if [c.current, c.torque, c.speed_rpm].iter().flatten().any(|v| !(v.abs() <= 1e6)) || c.speed_rpm.is_some_and(|v| v < 0.0) {
                bail!("{at}: current, torque and speed_rpm must be ordinary numbers, and the speed not negative");
            }
        }
        if !self.cycle.is_empty() && !(self.housing_resistance > 0.0) {
            bail!("a cycle needs housing_resistance above 0, the way the heat gets out; or clear it with cycle: []");
        }
        if self.cycle.iter().any(|c| c.torque.is_some_and(|t| t != 0.0)) && !(self.current > 0.0) {
            bail!("a cycle with torque needs a current above 0, for which the torque per ampere is solved");
        }
        self.winding()?;
        self.slot()?;
        Ok(())
    }
}
