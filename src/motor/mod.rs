//! Cross-section of a round three-phase motor with surface magnets: torque, cogging, back-EMF and losses
//! from a 2D magnetic field with saturating steel. Knows nothing of the 3D model.

pub mod mesh;
pub mod run;
pub mod solve;
pub mod sparse2d;
pub mod spec;
pub mod steel;
pub mod winding;

pub use spec::{Magnetization, MotorSpec, Quality, Rotor};
