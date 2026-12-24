//! Solving a motor: no load, load, inductance; and what follows from them.

use super::mesh::{MotorMesh, Region};
use super::solve::Material2d;
use super::spec::{Magnetization, MotorSpec};
use crate::fields::MU0;

/// Give the magnets their direction: poles point away from the shaft and towards it in turn.
pub fn magnetise(m: &MotorMesh, s: &MotorSpec, mat: &mut [Material2d]) {
    let br = s.remanence_hot();
    for (t, r) in m.region.iter().enumerate() {
        if let Region::Magnet { pole } = r {
            let sign = if pole % 2 == 0 { br } else { -br };
            let p = m.corners(t);
            let dir = match s.magnetization {
                Magnetization::Parallel => (*pole as f64 + 0.5) * 2.0 * std::f64::consts::PI / s.poles as f64,
                Magnetization::Radial => (p[0][1] + p[1][1] + p[2][1]).atan2(p[0][0] + p[1][0] + p[2][0]),
            };
            mat[t].nu = 1.0 / (MU0 * s.recoil_permeability);
            mat[t].remanence = [sign * dir.cos(), sign * dir.sin()];
        }
    }
}
