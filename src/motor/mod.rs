//! Cross-section of a round three-phase motor with magnets on or in its rotor: torque, cogging, back-EMF and losses
//! from a 2D magnetic field with saturating steel, and the temperatures they lead to. Knows nothing of the 3D model.

pub mod heat;
pub mod mesh;
pub mod picture;
pub mod run;
pub mod solve;
pub mod sparse2d;
pub mod spec;
pub mod steel;
pub mod winding;

pub use mesh::MotorMesh;
pub use run::MotorResult;
pub use spec::{MagnetLayout, Magnetization, MotorSpec, Quality, Rotor};
