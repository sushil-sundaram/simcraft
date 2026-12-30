//! Project model: geometry, materials, analysis settings, supports and loads.

use crate::geometry::{Axis, Body, V3};
use crate::material::{self, Material};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, Default, Hash)]
#[serde(rename_all = "snake_case")]
pub enum AnalysisType {
    #[default]
    StaticStructural,
    Modal,
    LinearBuckling,
    TransientStructural,
    NonlinearStructural,
    /// A part hits a hard floor (`crate::drop`).
    DropTest,
    HarmonicResponse,
    ResponseSpectrum,
    RandomVibration,
    SteadyThermal,
    TransientThermal,
    ThermalStress,
    Electrostatic,
    CurrentFlow,
    ThermalElectric,
    Magnetostatic,
    EddyCurrent,
    InductionHeating,
    FullWaveEm,
    BroadbandEm,
    MicrowaveHeating,
    Fluid,
    ConjugateHeatTransfer,
    /// 2D section of a brushless motor (`Model::motor`), beside the 3D model.
    Motor,
}

impl AnalysisType {
    pub fn label(self) -> &'static str {
        use AnalysisType::*;
        match self {
            StaticStructural => "Static Structural",
            Modal => "Modal",
            LinearBuckling => "Linear Buckling",
            TransientStructural => "Transient Structural",
            NonlinearStructural => "Nonlinear Structural (Plasticity)",
            DropTest => "Drop Test",
            HarmonicResponse => "Harmonic Response",
            ResponseSpectrum => "Response Spectrum",
            RandomVibration => "Random Vibration (PSD)",
            SteadyThermal => "Steady-State Thermal",
            TransientThermal => "Transient Thermal",
            ThermalStress => "Thermal-Stress",
            Electrostatic => "Electrostatic",
            CurrentFlow => "DC Current Flow",
            ThermalElectric => "Thermal-Electric (Joule Heating)",
            Magnetostatic => "Magnetostatic",
            EddyCurrent => "Eddy Currents (AC magnetic)",
            InductionHeating => "Induction Heating",
            FullWaveEm => "Full-Wave EM (FDTD)",
            BroadbandEm => "Broadband EM (S-parameters, emissions)",
            MicrowaveHeating => "Microwave Heating",
            Fluid => "Fluid Flow (CFD)",
            ConjugateHeatTransfer => "Conjugate Heat Transfer (CFD + thermal)",
            Motor => "Motor (2D section)",
        }
    }
    pub fn group(self) -> &'static str {
        use AnalysisType::*;
        match self {
            StaticStructural | Modal | LinearBuckling | TransientStructural | NonlinearStructural | DropTest | HarmonicResponse | ResponseSpectrum | RandomVibration => "Structural",
            SteadyThermal | TransientThermal | ThermalStress => "Thermal",
            Electrostatic | CurrentFlow | ThermalElectric | Magnetostatic | EddyCurrent | InductionHeating | FullWaveEm | BroadbandEm | MicrowaveHeating | Motor => "Electromagnetic",
            Fluid | ConjugateHeatTransfer => "Fluids",
        }
    }
    pub fn all() -> [AnalysisType; 24] {
        use AnalysisType::*;
        [StaticStructural, Modal, LinearBuckling, TransientStructural, NonlinearStructural, DropTest, HarmonicResponse, ResponseSpectrum, RandomVibration, SteadyThermal, TransientThermal, ThermalStress, Electrostatic, CurrentFlow, ThermalElectric, Magnetostatic, EddyCurrent, InductionHeating, FullWaveEm, BroadbandEm, MicrowaveHeating, Motor, Fluid, ConjugateHeatTransfer]
    }
    pub fn key(self) -> String {
        serde_json::to_value(self).unwrap().as_str().unwrap().to_string()
    }
    /// Uses structural loads (forces, supports).
    pub fn structural(self) -> bool {
        use AnalysisType::*;
        matches!(self, StaticStructural | Modal | LinearBuckling | TransientStructural | NonlinearStructural | DropTest | HarmonicResponse | ResponseSpectrum | RandomVibration | ThermalStress)
    }
    /// Uses thermal loads.
    pub fn thermal(self) -> bool {
        use AnalysisType::*;
        matches!(self, SteadyThermal | TransientThermal | ThermalStress | ThermalElectric | MicrowaveHeating | InductionHeating | ConjugateHeatTransfer)
    }
    pub fn electric(self) -> bool {
        use AnalysisType::*;
        matches!(self, Electrostatic | CurrentFlow | ThermalElectric)
    }
    /// Meshes the enclosure (air / fluid box) when one exists.
    pub fn uses_enclosure(self) -> bool {
        matches!(self, AnalysisType::Electrostatic | AnalysisType::Magnetostatic | AnalysisType::EddyCurrent | AnalysisType::InductionHeating | AnalysisType::Fluid | AnalysisType::ConjugateHeatTransfer | AnalysisType::FullWaveEm | AnalysisType::BroadbandEm | AnalysisType::MicrowaveHeating)
    }
    pub fn requires_enclosure(self) -> bool {
        matches!(self, AnalysisType::Magnetostatic | AnalysisType::EddyCurrent | AnalysisType::InductionHeating | AnalysisType::Fluid | AnalysisType::ConjugateHeatTransfer | AnalysisType::FullWaveEm | AnalysisType::BroadbandEm | AnalysisType::MicrowaveHeating)
    }
    pub fn transient(self) -> bool {
        matches!(self, AnalysisType::TransientStructural | AnalysisType::TransientThermal | AnalysisType::MicrowaveHeating | AnalysisType::InductionHeating)
    }
    /// Finite-element analyses that support 2:1-balanced octree local refinement (CFD and FDTD stay uniform).
    pub fn supports_octree(self) -> bool {
        !matches!(self, AnalysisType::Fluid | AnalysisType::ConjugateHeatTransfer | AnalysisType::FullWaveEm | AnalysisType::BroadbandEm | AnalysisType::MicrowaveHeating | AnalysisType::Motor)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AnalysisSettings {
    /// Drop test: height above the floor [mm], or the speed at the floor [m/s] when it is not 0.
    #[serde(default = "thousand")]
    pub drop_height_mm: f64,
    #[serde(default)]
    pub impact_speed: f64,
    /// The way the part falls, in the model's axes; the floor is square to it.
    #[serde(default = "fall")]
    pub drop_direction: V3,
    #[serde(default = "rub")]
    pub floor_friction: f64,
    /// Time followed after the first touch [ms]; 0 = until the part has left the floor.
    #[serde(default)]
    pub drop_time_ms: f64,
    #[serde(rename = "type", default)]
    pub kind: AnalysisType,
    /// Number of modes (modal) or buckling modes.
    #[serde(default = "six")]
    pub modes: usize,
    /// Stress-free reference temperature [°C].
    #[serde(default = "ref_t")]
    pub reference_temperature: f64,
    /// Transient end time [s].
    #[serde(default = "end_t")]
    pub end_time: f64,
    /// Number of time steps for transient analyses.
    #[serde(default = "steps")]
    pub time_steps: usize,
    /// Initial temperature for transient thermal [°C].
    #[serde(default = "ref_t")]
    pub initial_temperature: f64,
    /// Damping ratio for transient structural (fraction of critical).
    #[serde(default = "damp")]
    pub damping_ratio: f64,
    /// Load steps for nonlinear analysis.
    #[serde(default = "ten")]
    pub load_steps: usize,
    /// Static structural: large deflection (geometric nonlinearity, hyperelastic rubbers,
    /// follower pressure), solved by Newton iterations over `load_steps` load increments.
    #[serde(default)]
    pub large_deflection: bool,
    /// Harmonic response: frequency range [Hz] (None = automatic around the modes) and points.
    #[serde(default)]
    pub freq_min: Option<f64>,
    #[serde(default)]
    pub freq_max: Option<f64>,
    #[serde(default = "freq_steps")]
    pub freq_steps: usize,
    /// Response spectrum [Hz, acceleration in g] or random-vibration PSD [Hz, g²/Hz].
    #[serde(default)]
    pub table: Vec<[f64; 2]>,
    /// Base-excitation direction for spectrum / random analyses.
    #[serde(default)]
    pub direction: Axis,
    /// Modal combination for response spectrum: "srss" or "cqc".
    #[serde(default = "srss")]
    pub combination: String,
    /// Maximum pseudo-time iterations for CFD.
    #[serde(default = "cfd_it")]
    pub max_iterations: usize,
    /// Static structural: move surface nodes onto the true (curved / off-grid) surfaces.
    #[serde(default = "yes")]
    pub boundary_fit: bool,
    /// CFD turbulence model: "laminar" or "lvel" (algebraic wall-distance model for electronics).
    #[serde(default = "laminar")]
    pub turbulence: String,
    /// CFD scheme: "auto" (SIMPLEC, projection for flows that do not settle), "simple", "projection".
    #[serde(default = "auto")]
    pub cfd_scheme: String,
    /// Full-wave EM: excitation frequency [Hz].
    #[serde(default = "mw_freq")]
    pub frequency_hz: f64,
    /// Eddy currents / induction heating: coil current frequency [Hz].
    #[serde(default = "ac_freq")]
    pub ac_frequency_hz: f64,
    /// Full-wave EM outer boundary: "pec" (metal cavity walls) or "open" (absorbing layer).
    #[serde(default = "pec")]
    pub em_boundary: String,
    /// Full-wave EM: maximum number of RF periods to reach steady state.
    #[serde(default = "max_periods")]
    pub max_periods: usize,
    /// CFD: "steady" (default) or "transient" (implicit time stepping over `end_time` in
    /// `time_steps` steps, with instantaneous frames and time-averaged fields).
    #[serde(default = "steady")]
    pub flow_time: String,
    /// Transient CFD: SIMPLE iterations per time step (at most).
    #[serde(default = "inner_its")]
    pub inner_iterations: usize,
    /// Transient CFD: time-averaging starts at this fraction of the end time.
    #[serde(default = "half")]
    pub average_from: f64,
    /// CFD turbulence model also accepts "sst" (k-ω SST).
    /// Broadband EM emissions: a metal ground plane under the model (image theory) with a
    /// 1–4 m receive-antenna height scan, as on an open-area test site.
    #[serde(default)]
    pub ground_plane: bool,
    /// Broadband EM emissions: height of the model's base above the ground plane [m].
    #[serde(default = "eut_h")]
    pub eut_height_m: f64,
    /// Where linear solves run: auto (GPU for large iterative solves), cpu or gpu.
    #[serde(default)]
    pub compute: crate::gpu::ComputeMode,
}
fn thousand() -> f64 {
    1000.0
}
fn fall() -> V3 {
    [0.0, 0.0, -1.0]
}
fn rub() -> f64 {
    0.3
}
fn six() -> usize {
    6
}
fn ten() -> usize {
    10
}
fn ref_t() -> f64 {
    22.0
}
fn end_t() -> f64 {
    1.0
}
fn steps() -> usize {
    50
}
fn damp() -> f64 {
    0.02
}
fn freq_steps() -> usize {
    300
}
fn yes() -> bool {
    true
}
fn auto() -> String {
    "auto".into()
}
fn laminar() -> String {
    "laminar".into()
}
fn mw_freq() -> f64 {
    2.45e9
}
fn ac_freq() -> f64 {
    10e3
}
fn pec() -> String {
    "pec".into()
}
fn zmin() -> String {
    "zmin".into()
}
fn max_periods() -> usize {
    400
}
fn steady() -> String {
    "steady".into()
}
fn inner_its() -> usize {
    25
}
fn half() -> f64 {
    0.5
}
fn eut_h() -> f64 {
    0.8
}
fn fifty() -> f64 {
    50.0
}
fn one_v() -> f64 {
    1.0
}
fn te10() -> String {
    "te10".into()
}
fn srss() -> String {
    "srss".into()
}
fn cfd_it() -> usize {
    3000
}
impl AnalysisSettings {
    /// Broadband EM frequency band [Hz]: `freq_min`..`freq_max`, or ±50 % around `frequency_hz`.
    pub fn band(&self) -> (f64, f64) {
        let lo = self.freq_min.filter(|v| *v >= 0.0).unwrap_or(0.5 * self.frequency_hz);
        let hi = self.freq_max.filter(|v| *v > lo).unwrap_or((1.5 * self.frequency_hz).max(1.5 * lo));
        (lo, hi)
    }
}

impl Default for AnalysisSettings {
    fn default() -> Self {
        Self {
            kind: AnalysisType::default(),
            modes: 6,
            reference_temperature: 22.0,
            end_time: 1.0,
            time_steps: 50,
            initial_temperature: 22.0,
            damping_ratio: 0.02,
            load_steps: 10,
            large_deflection: false,
            max_iterations: 3000,
            compute: Default::default(),
            freq_min: None,
            freq_max: None,
            freq_steps: 300,
            table: vec![],
            direction: Axis::Z,
            combination: "srss".into(),
            turbulence: "laminar".into(),
            cfd_scheme: "auto".into(),
            boundary_fit: true,
            frequency_hz: 2.45e9,
            ac_frequency_hz: 10e3,
            em_boundary: "pec".into(),
            max_periods: 400,
            ground_plane: false,
            flow_time: steady(),
            inner_iterations: inner_its(),
            average_from: half(),
            eut_height_m: 0.8,
            drop_height_mm: thousand(),
            impact_speed: 0.0,
            drop_direction: fall(),
            floor_friction: rub(),
            drop_time_ms: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum CoilMode {
    /// Current flows along the coil axis (straight conductor / bus bar).
    Axial,
    /// Current circulates around the axis (solenoid / winding).
    #[default]
    Circumferential,
}

/// Body-to-body structural interface behaviour (default when omitted: bonded / merged nodes).
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ContactKind {
    #[default]
    Bonded,
    NoSeparation,
    Frictionless,
    Frictional,
}

impl ContactKind {
    pub fn label(self) -> &'static str {
        match self {
            ContactKind::Bonded => "Bonded",
            ContactKind::NoSeparation => "No Separation",
            ContactKind::Frictionless => "Frictionless",
            ContactKind::Frictional => "Frictional",
        }
    }
    pub fn splits_mesh(self) -> bool {
        !matches!(self, ContactKind::Bonded)
    }
}

/// Pairwise contact definition between two bodies (or subsets of their faces).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ContactPair {
    pub id: u32,
    #[serde(default)]
    pub body_a: String,
    #[serde(default)]
    pub body_b: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub faces_a: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub faces_b: Vec<String>,
    #[serde(default)]
    pub kind: ContactKind,
    /// Coulomb friction coefficient μ ≥ 0 (used when `kind == Frictional`).
    #[serde(default = "default_friction")]
    pub friction: f64,
    /// Normal offset [mm] subtracted from geometric gap (>0 = interference / shrink fit; <0 = initial clearance).
    #[serde(default)]
    pub offset_mm: f64,
}
fn default_friction() -> f64 {
    0.2
}

impl ContactPair {
    pub fn summary(&self) -> String {
        let a = if !self.faces_a.is_empty() { self.faces_a.join(", ") } else { self.body_a.clone() };
        let b = if !self.faces_b.is_empty() { self.faces_b.join(", ") } else { self.body_b.clone() };
        let extra = match self.kind {
            ContactKind::Frictional => format!(", μ={}", self.friction),
            _ => String::new(),
        };
        let off = if self.offset_mm != 0.0 { format!(", offset={} mm", self.offset_mm) } else { String::new() };
        format!("{} ↔ {} ({}{}{})", a, b, self.kind.label(), extra, off)
    }
}

/// Units: lengths/displacements mm, forces N, pressure MPa, temperature °C,
/// heat flux W/m², film coefficient W/(m² K), heat generation W/m³, acceleration m/s²,
/// voltage V, current A, current density A/mm², remanence T, velocity m/s, fluid pressure Pa.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Load {
    FixedSupport { faces: Vec<String> },
    Displacement {
        faces: Vec<String>,
        #[serde(default)]
        x: Option<f64>,
        #[serde(default)]
        y: Option<f64>,
        #[serde(default)]
        z: Option<f64>,
    },
    /// Frictionless contact with a rigid surface: blocks motion into it, allows lift-off.
    CompressionOnly { faces: Vec<String> },
    /// Structural: zero normal displacement. CFD: free-slip wall. Thermal: adiabatic.
    Symmetry { faces: Vec<String> },
    Force { faces: Vec<String>, vector: V3 },
    Pressure { faces: Vec<String>, value_mpa: f64 },
    Gravity {
        #[serde(default = "g")]
        acceleration: V3,
    },
    Temperature { faces: Vec<String>, value: f64 },
    HeatFlux { faces: Vec<String>, value: f64 },
    Convection { faces: Vec<String>, coefficient: f64, ambient: f64 },
    /// Thermal radiation from the faces: to the surroundings at `ambient` °C, or — with
    /// `enclosure` — between all enclosure faces (view factors), the rest of their view seeing the
    /// ambient.
    Radiation {
        faces: Vec<String>,
        emissivity: f64,
        ambient: f64,
        #[serde(default)]
        enclosure: bool,
    },
    /// Internal heat [W/m³] in one body, or in the whole model when `body` is omitted. With
    /// `power` [W] the total is spread over the body's cells (exact on any mesh) and `value` is unused.
    HeatGeneration {
        value: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        body: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        power: Option<f64>,
    },
    Voltage { faces: Vec<String>, value: f64 },
    /// Total current [A] entering the body through the faces.
    Current { faces: Vec<String>, value: f64 },
    /// Current density [A/mm²] in a body (a coil or conductor).
    Coil {
        body: String,
        current_density: f64,
        #[serde(default)]
        axis: Axis,
        #[serde(default)]
        mode: CoilMode,
        /// Point on the coil axis [mm]; default = body centre.
        #[serde(default)]
        center: Option<V3>,
    },
    /// Permanent magnet: remanent flux density vector [T].
    Magnet { body: String, remanence: V3 },
    /// Fluid inlet: uniform velocity [m/s] flowing into the domain.
    Inlet {
        faces: Vec<String>,
        velocity: f64,
        /// Inflow temperature [°C] for conjugate heat transfer (default: the reference temperature).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        temperature: Option<f64>,
    },
    /// No-slip wall moving tangentially with `velocity` [m/s] (lid-driven cavities, belts).
    MovingWall { faces: Vec<String>, velocity: V3 },
    /// Fluid outlet at a fixed static pressure [Pa].
    Outlet {
        faces: Vec<String>,
        #[serde(default)]
        pressure: f64,
    },
    /// RF feed (full-wave EM): a current sheet on the faces driving the electric field along
    /// `polarization`, delivering `power` [W]. `profile` "te10" (half-sine across the face, like a
    /// rectangular waveguide feed) or "uniform".
    Port {
        faces: Vec<String>,
        power: f64,
        polarization: Axis,
        #[serde(default = "te10")]
        profile: String,
    },
    /// Porous body in a flow (filter, foam, simplified heat-sink fin bank): its cells become fluid
    /// with a Darcy–Forchheimer momentum loss −(μ/K + ½ρC₂|u|)·u. `permeability_m2` K (None = no
    /// viscous term), `inertial_coeff` C₂ [1/m].
    PorousMedium {
        body: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        permeability_m2: Option<f64>,
        #[serde(default)]
        inertial_coeff: f64,
    },
    /// Perforated plate / grille: a thin body whose cells pass the flow with a pressure loss
    /// Δp = ζ·½ρu² (u = approach velocity), ζ from the open-area ratio `open_area` (0..1, Idelchik).
    Grille {
        body: String,
        open_area: f64,
    },
    /// Fan with a curve `curve` = [[flow m³/h, static pressure Pa], …] (falling). On enclosure
    /// `faces` it blows air in (an inlet whose flow follows the curve against the pressure inside);
    /// as a thin `body` inside the fluid it adds the curve's pressure rise across itself along
    /// `direction` (default: +normal of the body's thinnest axis). Reports the operating point.
    Fan {
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        faces: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        body: Option<String>,
        curve: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        direction: Option<V3>,
        /// Inflow temperature [°C] for a fan on enclosure faces (default: reference temperature).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        temperature: Option<f64>,
    },
    /// Two-resistor compact model (JEDEC JESD15-3) of an electronic package `body`: `power` [W]
    /// dissipated at a junction connected to the top face through θJC and to the board-side face
    /// (`board_side`, default zmin) through θJB [K/W]; no conduction through the package body.
    CompactPackage {
        body: String,
        power: f64,
        theta_jc: f64,
        theta_jb: f64,
        #[serde(default = "zmin")]
        board_side: String,
    },
    /// Copper (Joule) loss of a DC current in one net of an imported KiCad board `body`, from pad
    /// `from` to pad `to` (REFERENCE.PAD) carrying `current` [A], as a heat source in the board's
    /// copper (the `pcb_dc` solution mapped onto the mesh).
    PcbJouleHeat {
        body: String,
        from: String,
        to: String,
        current: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        net: Option<String>,
    },
    /// Lumped port (broadband EM): a resistive voltage source of `impedance` [Ω] driving the line
    /// of grid edges from `from` to `to` [mm] (axis-aligned, across a gap between two conductors).
    /// `voltage` is the source amplitude [V] (0 = a passive matched termination). Reports the port
    /// voltage, current, input impedance and S-parameters (reference impedance = `impedance`).
    LumpedPort {
        from: V3,
        to: V3,
        #[serde(default = "fifty")]
        impedance: f64,
        #[serde(default = "one_v")]
        voltage: f64,
    },
    /// Bolt pretension across an interior cut plane of `body`. Specify either `force_n` [N]
    /// (Step 1 target preload, then locked for Step 2) or `adjustment_mm` [mm] (shortening Δ).
    BoltPretension {
        body: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        force_n: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        adjustment_mm: Option<f64>,
        /// Cut normal axis (None = auto: cylinder axis or longest bounding-box axis of `body`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        axis: Option<Axis>,
        /// Cut coordinate along `axis` [mm] (None = body midpoint).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cut_mm: Option<f64>,
    },
    /// Elastic spring connecting `faces` to ground (when `to_faces` is None) or to `to_faces`.
    Spring {
        faces: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        to_faces: Option<Vec<String>>,
        stiffness_n_per_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        anchor: Option<V3>,
        #[serde(default)]
        preload_n: f64,
    },
    /// Remote force [N] and/or moment [N·m] applied at `point` [mm] via RBE3 weighted distribution on `faces`.
    RemoteForce {
        faces: Vec<String>,
        point: V3,
        #[serde(default)]
        force: V3,
        #[serde(default)]
        moment: V3,
    },
    /// Remote point constraint/displacement at `point` [mm] coupled to `faces` (rigid RBE2 or distributing RBE3).
    /// Translations in mm, rotations in rad.
    RemoteDisplacement {
        faces: Vec<String>,
        point: V3,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        x: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        y: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        z: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rx: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ry: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rz: Option<f64>,
        #[serde(default)]
        rigid: bool,
    },
    /// Concentrated mass [kg] attached to `faces` (at `point` [mm] or face centroid). Participates in Gravity and dynamic/modal analyses.
    PointMass {
        faces: Vec<String>,
        mass_kg: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        point: Option<V3>,
    },
}
fn g() -> V3 {
    [0.0, 0.0, -9.80665]
}

impl Load {
    pub fn label(&self) -> &'static str {
        match self {
            Load::FixedSupport { .. } => "Fixed Support",
            Load::Displacement { .. } => "Displacement",
            Load::CompressionOnly { .. } => "Compression-Only Support",
            Load::Symmetry { .. } => "Symmetry",
            Load::Force { .. } => "Force",
            Load::Pressure { .. } => "Pressure",
            Load::Gravity { .. } => "Standard Earth Gravity",
            Load::Temperature { .. } => "Temperature",
            Load::HeatFlux { .. } => "Heat Flux",
            Load::Convection { .. } => "Convection",
            Load::Radiation { enclosure: true, .. } => "Radiation (enclosure)",
            Load::Radiation { .. } => "Radiation",
            Load::HeatGeneration { .. } => "Internal Heat Generation",
            Load::Voltage { .. } => "Voltage",
            Load::Current { .. } => "Current",
            Load::Coil { .. } => "Coil Current",
            Load::Magnet { .. } => "Permanent Magnet",
            Load::Inlet { .. } => "Velocity Inlet",
            Load::Outlet { .. } => "Pressure Outlet",
            Load::Port { .. } => "RF Port",
            Load::LumpedPort { .. } => "Lumped Port",
            Load::MovingWall { .. } => "Moving Wall",
            Load::BoltPretension { .. } => "Bolt Pretension",
            Load::PorousMedium { .. } => "Porous Medium",
            Load::Grille { .. } => "Grille",
            Load::Fan { .. } => "Fan",
            Load::CompactPackage { .. } => "Compact Package (2R)",
            Load::PcbJouleHeat { .. } => "PCB Copper Loss",
            Load::Spring { .. } => "Elastic Spring",
            Load::RemoteForce { .. } => "Remote Force",
            Load::RemoteDisplacement { .. } => "Remote Displacement",
            Load::PointMass { .. } => "Point Mass",
        }
    }
    pub fn faces(&self) -> &[String] {
        match self {
            Load::FixedSupport { faces }
            | Load::Displacement { faces, .. }
            | Load::CompressionOnly { faces }
            | Load::Symmetry { faces }
            | Load::Force { faces, .. }
            | Load::Pressure { faces, .. }
            | Load::Temperature { faces, .. }
            | Load::HeatFlux { faces, .. }
            | Load::Convection { faces, .. }
            | Load::Radiation { faces, .. }
            | Load::Voltage { faces, .. }
            | Load::Current { faces, .. }
            | Load::Inlet { faces, .. }
            | Load::Outlet { faces, .. }
            | Load::Port { faces, .. }
            | Load::MovingWall { faces, .. }
            | Load::Spring { faces, .. }
            | Load::RemoteForce { faces, .. }
            | Load::RemoteDisplacement { faces, .. }
            | Load::PointMass { faces, .. }
            | Load::Fan { faces, .. } => faces,
            _ => &[],
        }
    }
    pub fn body(&self) -> Option<&str> {
        match self {
            Load::Coil { body, .. }
            | Load::Magnet { body, .. }
            | Load::BoltPretension { body, .. }
            | Load::PorousMedium { body, .. }
            | Load::Grille { body, .. }
            | Load::CompactPackage { body, .. }
            | Load::PcbJouleHeat { body, .. } => Some(body),
            Load::Fan { body: Some(b), .. } => Some(b),
            Load::HeatGeneration { body: Some(b), .. } => Some(b),
            _ => None,
        }
    }
    /// Whether the load can belong to one load case. Supports, springs and masses are part of the
    /// structure and act in every case.
    pub fn can_have_case(&self) -> bool {
        matches!(
            self,
            Load::Force { .. } | Load::Pressure { .. } | Load::Gravity { .. } | Load::RemoteForce { .. } | Load::Temperature { .. } | Load::HeatFlux { .. } | Load::Convection { .. } | Load::HeatGeneration { .. }
        )
    }
    pub fn is_structural(&self) -> bool {
        matches!(
            self,
            Load::FixedSupport { .. }
                | Load::Displacement { .. }
                | Load::CompressionOnly { .. }
                | Load::Symmetry { .. }
                | Load::Force { .. }
                | Load::Pressure { .. }
                | Load::Gravity { .. }
                | Load::BoltPretension { .. }
                | Load::Spring { .. }
                | Load::RemoteForce { .. }
                | Load::RemoteDisplacement { .. }
                | Load::PointMass { .. }
        )
    }
    pub fn is_support(&self) -> bool {
        matches!(
            self,
            Load::FixedSupport { .. }
                | Load::Displacement { .. }
                | Load::CompressionOnly { .. }
                | Load::Symmetry { .. }
                | Load::RemoteDisplacement { .. }
        )
    }
    /// Flow boundary conditions and flow components (fans, grilles, porous media).
    pub fn is_flow_part(&self) -> bool {
        matches!(self, Load::Inlet { .. } | Load::Outlet { .. } | Load::Symmetry { .. } | Load::MovingWall { .. } | Load::PorousMedium { .. } | Load::Grille { .. } | Load::Fan { .. })
    }
    pub fn is_thermal(&self) -> bool {
        matches!(self, Load::Temperature { .. } | Load::HeatFlux { .. } | Load::Convection { .. } | Load::Radiation { .. } | Load::HeatGeneration { .. } | Load::CompactPackage { .. } | Load::PcbJouleHeat { .. })
    }
    /// Whether this load takes part in the given analysis.
    pub fn applies_to(&self, kind: AnalysisType) -> bool {
        use AnalysisType::*;
        match kind {
            Motor => false,
            DropTest => matches!(self, Load::PointMass { .. }),
            StaticStructural | NonlinearStructural | TransientStructural | LinearBuckling => self.is_structural(),
            Modal | ResponseSpectrum | RandomVibration => {
                self.is_support() || matches!(self, Load::Spring { .. } | Load::PointMass { .. } | Load::BoltPretension { .. })
            }
            HarmonicResponse => self.is_structural() && !matches!(self, Load::Gravity { .. }),
            SteadyThermal | TransientThermal => self.is_thermal(),
            ThermalStress => self.is_structural() || self.is_thermal(),
            Electrostatic => matches!(self, Load::Voltage { .. }),
            CurrentFlow => matches!(self, Load::Voltage { .. } | Load::Current { .. }),
            ThermalElectric => matches!(self, Load::Voltage { .. } | Load::Current { .. }) || self.is_thermal(),
            Magnetostatic => matches!(self, Load::Coil { .. } | Load::Magnet { .. }),
            EddyCurrent => matches!(self, Load::Coil { .. } | Load::Symmetry { .. }),
            InductionHeating => matches!(self, Load::Coil { .. } | Load::Symmetry { .. }) || self.is_thermal(),
            FullWaveEm => matches!(self, Load::Port { .. }),
            BroadbandEm => matches!(self, Load::LumpedPort { .. }),
            MicrowaveHeating => matches!(self, Load::Port { .. }) || self.is_thermal(),
            Fluid => self.is_flow_part(),
            ConjugateHeatTransfer => self.is_flow_part() || matches!(self, Load::Gravity { .. }) || self.is_thermal(),
        }
    }
    pub fn summary(&self) -> String {
        let f = |v: &[String]| v.join(", ");
        match self {
            Load::FixedSupport { faces } | Load::CompressionOnly { faces } | Load::Symmetry { faces } => format!("on {}", f(faces)),
            Load::Displacement { faces, x, y, z } => {
                let c = |o: &Option<f64>| o.map(|v| format!("{v}")).unwrap_or("free".into());
                format!("({}, {}, {}) mm on {}", c(x), c(y), c(z), f(faces))
            }
            Load::Force { faces, vector } => format!("({}, {}, {}) N on {}", vector[0], vector[1], vector[2], f(faces)),
            Load::Pressure { faces, value_mpa } => format!("{value_mpa} MPa on {}", f(faces)),
            Load::Gravity { acceleration: a } => format!("({}, {}, {}) m/s²", a[0], a[1], a[2]),
            Load::Temperature { faces, value } => format!("{value} °C on {}", f(faces)),
            Load::HeatFlux { faces, value } => format!("{value} W/m² on {}", f(faces)),
            Load::Convection { faces, coefficient, ambient } => format!("h={coefficient} W/m²K, T∞={ambient} °C on {}", f(faces)),
            Load::Radiation { faces, emissivity, ambient, enclosure } => format!("ε={emissivity}, T∞={ambient} °C{} on {}", if *enclosure { ", surface-to-surface" } else { "" }, f(faces)),
            Load::HeatGeneration { value, body, power } => match (power, body) {
                (Some(p), Some(b)) => format!("{p} W in {b}"),
                (Some(p), None) => format!("{p} W in all solids"),
                (None, Some(b)) => format!("{value} W/m³ in {b}"),
                (None, None) => format!("{value} W/m³"),
            },
            Load::Voltage { faces, value } => format!("{value} V on {}", f(faces)),
            Load::Current { faces, value } => format!("{value} A into {}", f(faces)),
            Load::Coil { body, current_density, axis, mode, .. } => {
                format!("{current_density} A/mm² in {body} ({:?} about {:?})", mode, axis)
            }
            Load::Magnet { body, remanence: r } => format!("Br = ({}, {}, {}) T in {body}", r[0], r[1], r[2]),
            Load::Inlet { faces, velocity, temperature } => match temperature {
                Some(t) => format!("{velocity} m/s at {t} °C into {}", f(faces)),
                None => format!("{velocity} m/s into {}", f(faces)),
            },
            Load::MovingWall { faces, velocity: v } => format!("({}, {}, {}) m/s on {}", v[0], v[1], v[2], f(faces)),
            Load::Outlet { faces, pressure } => format!("{pressure} Pa on {}", f(faces)),
            Load::PorousMedium { body, permeability_m2, inertial_coeff } => match permeability_m2 {
                Some(k) => format!("K = {k:e} m², C₂ = {inertial_coeff} 1/m in {body}"),
                None => format!("C₂ = {inertial_coeff} 1/m in {body}"),
            },
            Load::Grille { body, open_area } => format!("{:.0} % open area, {body}", open_area * 100.0),
            Load::Fan { faces, body, curve, .. } => {
                let free = curve.iter().map(|p| p[0]).fold(0.0, f64::max);
                let shut = curve.iter().map(|p| p[1]).fold(0.0, f64::max);
                let at = body.clone().unwrap_or_else(|| f(faces));
                format!("{free} m³/h free / {shut} Pa shut-off, {at}")
            }
            Load::PcbJouleHeat { body, from, to, current, .. } => format!("{current} A from {from} to {to} in {body}"),
            Load::CompactPackage { body, power, theta_jc, theta_jb, board_side } => format!("{power} W in {body}, θJC {theta_jc} K/W, θJB {theta_jb} K/W (board side {board_side})"),
            Load::Port { faces, power, polarization, profile } => format!("{power} W, E along {:?} ({profile}) on {}", polarization, f(faces)),
            Load::LumpedPort { from, to, impedance, voltage } => {
                let src = if *voltage == 0.0 { "passive".to_string() } else { format!("{voltage} V source") };
                format!("{impedance} Ω, {src}, ({}, {}, {}) → ({}, {}, {}) mm", from[0], from[1], from[2], to[0], to[1], to[2])
            }
            Load::BoltPretension { body, force_n, adjustment_mm, axis, .. } => {
                let ax = axis.map(|a| format!(" ({a:?})")).unwrap_or_default();
                match (force_n, adjustment_mm) {
                    (Some(fn_), _) => format!("{fn_} N preload on {body}{ax}"),
                    (None, Some(dz)) => format!("{dz} mm adjustment on {body}{ax}"),
                    (None, None) => format!("on {body}{ax}"),
                }
            }
            Load::Spring { faces, to_faces, stiffness_n_per_mm, preload_n, .. } => {
                let target = to_faces.as_ref().map(|v| f(v)).unwrap_or_else(|| "ground".into());
                let pre = if *preload_n != 0.0 { format!(", preload {preload_n} N") } else { String::new() };
                format!("k={stiffness_n_per_mm} N/mm{} ({} ↔ {target})", pre, f(faces))
            }
            Load::RemoteForce { faces, point, force, moment } => {
                format!("F=({}, {}, {}) N, M=({}, {}, {}) N·m at ({}, {}, {}) mm on {}", force[0], force[1], force[2], moment[0], moment[1], moment[2], point[0], point[1], point[2], f(faces))
            }
            Load::RemoteDisplacement { faces, point, x, y, z, rx, ry, rz, rigid } => {
                let c = |o: &Option<f64>| o.map(|v| format!("{v}")).unwrap_or("free".into());
                let kind = if *rigid { "rigid" } else { "distributing" };
                format!("({kind}) u=({},{},{}) mm θ=({},{},{}) rad at ({},{},{}) on {}", c(x), c(y), c(z), c(rx), c(ry), c(rz), point[0], point[1], point[2], f(faces))
            }
            Load::PointMass { faces, mass_kg, point } => match point {
                Some(p) => format!("{mass_kg} kg at ({}, {}, {}) mm on {}", p[0], p[1], p[2], f(faces)),
                None => format!("{mass_kg} kg on {}", f(faces)),
            },
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LoadItem {
    pub id: u32,
    /// Load case for topology optimisation (None: acts in every case). Ordinary solves apply all loads.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub case: Option<String>,
    #[serde(flatten)]
    pub load: Load,
}

/// Per-body or per-face local octree mesh size rule.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MeshRefinement {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub faces: Vec<String>,
    /// Target local element size [mm].
    pub size_mm: f64,
}

fn def_max_levels() -> u8 {
    3
}
fn def_adaptive_error_pct() -> f64 {
    2.0
}

/// Octree local mesh refinement and adaptive ZZ error control settings.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MeshSettings {
    /// Enable 2:1-balanced octree refinement for FE analyses.
    #[serde(default)]
    pub local_refinement: bool,
    /// Auto-refine near small holes, thin walls, and high curvature.
    #[serde(default)]
    pub feature_refinement: bool,
    /// Maximum octree subdivision depth below base `element_size` (1..=5).
    #[serde(default = "def_max_levels")]
    pub max_levels: u8,
    /// User sizing rules per body and/or face selector.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub refinements: Vec<MeshRefinement>,
    /// Adaptive ZZ error loop iterations (0 = off, 1..=8).
    #[serde(default)]
    pub adaptive_passes: u8,
    /// Target relative Zienkiewicz–Zhu energy-norm error [%].
    #[serde(default = "def_adaptive_error_pct")]
    pub adaptive_error_pct: f64,
}

impl Default for MeshSettings {
    fn default() -> Self {
        Self {
            local_refinement: false,
            feature_refinement: false,
            max_levels: def_max_levels(),
            refinements: Vec::new(),
            adaptive_passes: 0,
            adaptive_error_pct: def_adaptive_error_pct(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Model {
    #[serde(default)]
    pub bodies: Vec<Body>,
    #[serde(default)]
    pub custom_materials: Vec<Material>,
    #[serde(default)]
    pub analysis: AnalysisSettings,
    #[serde(default)]
    pub loads: Vec<LoadItem>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub contacts: Vec<ContactPair>,
    /// Element size [mm]; None = automatic.
    #[serde(default)]
    pub element_size: Option<f64>,
    #[serde(default)]
    pub mesh: MeshSettings,
    #[serde(default)]
    pub next_id: u32,
    /// What builds the imported STEP parts, so that studies can vary their dimensions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad: Option<crate::cad::CadLink>,
    /// Motor section, solved by the analysis `motor`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motor: Option<crate::motor::MotorSpec>,
    /// Rails and currents of the last power check of the imported board, as `pcb_power` takes them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power: Option<serde_json::Value>,
    /// What the user knows about the signals of the imported board, as `pcb_signals` takes it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub signals: Option<serde_json::Value>,
    /// What the user knows about the supplies of the imported board, as `pcb_supply` takes it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supply: Option<serde_json::Value>,
    /// What the user knows about switching signals and cables of the imported board, as `pcb_emissions` takes it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub emissions: Option<serde_json::Value>,
    /// What the user knows about the fast signals of the imported board, as `pcb_eyes` takes it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eyes: Option<serde_json::Value>,
}

impl Default for Model {
    fn default() -> Self {
        Model {
            bodies: vec![],
            custom_materials: vec![],
            analysis: AnalysisSettings::default(),
            loads: vec![],
            contacts: vec![],
            element_size: None,
            mesh: MeshSettings::default(),
            next_id: 1,
            cad: None,
            motor: None,
            power: None,
            signals: None,
            supply: None,
            emissions: None,
            eyes: None,
        }
    }
}

impl Model {
    /// Whether there is anything to save or show: a body or a motor.
    pub fn has_parts(&self) -> bool {
        !self.bodies.is_empty() || self.motor.is_some()
    }
    pub fn materials(&self) -> Vec<Material> {
        let mut lib = material::library();
        for m in &self.custom_materials {
            if let Some(e) = lib.iter_mut().find(|x| x.name == m.name) {
                *e = m.clone();
            } else {
                lib.push(m.clone());
            }
        }
        lib
    }
    pub fn has_enclosure(&self) -> bool {
        self.bodies.iter().any(|b| b.role == crate::geometry::Role::Enclosure)
    }
    /// Whether the current analysis uses a boundary-fitted mesh: linear structural, drop tests, thermal,
    /// thermal-stress, modal and vibration analyses (not buckling, plasticity, fields, CFD, FDTD).
    /// Models with an imported PCB stay on plain voxels: its homogenised copper conductivity is
    /// already scaled to the voxel layer thickness.
    pub fn mesh_fitted(&self) -> bool {
        use AnalysisType::*;
        self.analysis.boundary_fit
            && !self.mesh_with_enclosure()
            && !self.bodies.iter().any(|b| matches!(b.shape, crate::geometry::Shape::Pcb { .. }))
            && matches!(self.analysis.kind, StaticStructural | ThermalStress | SteadyThermal | TransientThermal | Modal | HarmonicResponse | ResponseSpectrum | RandomVibration | TransientStructural | DropTest)
    }
    /// Whether the mesh for the current analysis includes the enclosure region.
    pub fn mesh_with_enclosure(&self) -> bool {
        self.analysis.kind.uses_enclosure() && self.has_enclosure() && !self.graded_em()
    }
    /// Cell size [mm] of that grid across the board.
    pub fn em_cell(&self) -> f64 {
        self.element_size.unwrap_or_else(|| {
            let (lo, hi) = crate::mesh::domain_bounds(&self.bodies, false);
            ((hi[0] - lo[0]).max(hi[1] - lo[1]) / 15.0).ceil().clamp(2.0, 10.0) / 10.0
        })
    }
    /// Whether the fields are solved on their own grid with thin cells through an imported board; the mesh then only
    /// shows the solids.
    pub fn graded_em(&self) -> bool {
        self.analysis.kind == AnalysisType::BroadbandEm && self.bodies.iter().any(|b| matches!(b.shape, crate::geometry::Shape::Pcb { .. }))
    }
    /// Whether the current model and analysis use a 2:1-balanced octree mesh.
    pub fn uses_octree(&self) -> bool {
        self.analysis.kind.supports_octree()
            && !self.bodies.iter().any(|b| matches!(b.shape, crate::geometry::Shape::Pcb { .. }))
            && self.contacts.is_empty()
            && !self.loads.iter().any(|l| matches!(l.load, Load::BoltPretension { .. }))
            && (self.mesh.local_refinement || self.mesh.feature_refinement || !self.mesh.refinements.is_empty() || self.mesh.adaptive_passes > 0)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PreflightStatus {
    Pass,
    Warn,
    Fail,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct PreflightItem {
    pub code: String,
    pub label: String,
    pub message: String,
    pub status: PreflightStatus,
    /// Suggested UI tab: "geometry" | "material" | "setup" | "mesh" | "solve".
    pub target_tab: String,
}

/// Live pre-solve readiness checklist checked against solver requirements.
pub fn preflight_check(model: &Model, mesh: Option<&crate::mesh::Mesh>, elem_size_mm: f64) -> Vec<PreflightItem> {
    use crate::geometry::{Op, Role};
    use AnalysisType::*;
    let mut out = Vec::new();
    let item = |code: &str, label: &str, message: String, status: PreflightStatus, target_tab: &str| PreflightItem {
        code: code.into(),
        label: label.into(),
        message,
        status,
        target_tab: target_tab.into(),
    };

    if model.analysis.kind == Motor {
        let (label, message, status) = match &model.motor {
            None => ("Needs a Motor", "Describe the motor with set_motor or in the Motor tab.".to_string(), PreflightStatus::Fail),
            Some(m) => match m.check() {
                Err(e) => ("Impossible Motor", format!("{e:#}"), PreflightStatus::Fail),
                Ok(()) => ("Motor", format!("{} slots, {} poles", m.slots, m.poles), PreflightStatus::Pass),
            },
        };
        return vec![item("motor", label, message, status, "setup")];
    }

    let solids: Vec<&crate::geometry::Body> = model.bodies.iter().filter(|b| b.role.is_solid() && b.op == Op::Add).collect();
    if solids.is_empty() {
        out.push(item("geometry", "Needs Geometry", "Add at least one solid body (Box, Cylinder, Sphere, or STL).".into(), PreflightStatus::Fail, "geometry"));
    } else {
        out.push(item("geometry", "Geometry", format!("{} additive solid body(s) defined.", solids.len()), PreflightStatus::Pass, "geometry"));
    }

    let marks: Vec<&str> = model.bodies.iter().filter(|b| b.role.is_marker()).map(|b| b.name.as_str()).collect();
    if !marks.is_empty() {
        out.push(item("design_space", "Design space", format!("{} only shape a topology optimisation: an ordinary solve ignores them.", marks.join(", ")), PreflightStatus::Pass, "geometry"));
    }

    let mut cases: Vec<&str> = model.loads.iter().filter(|l| l.load.applies_to(model.analysis.kind)).filter_map(|l| l.case.as_deref()).collect();
    cases.sort_unstable();
    cases.dedup();
    if cases.len() > 1 {
        out.push(item("load_cases", "Load cases", format!("{} only separate loads for a topology optimisation: an ordinary solve applies all loads together.", cases.join(", ")), PreflightStatus::Warn, "setup"));
    }

    let mats = model.materials();
    let resolved_mats: Vec<&Material> = solids.iter().filter_map(|b| mats.iter().find(|m| m.name == b.material)).collect();
    if solids.is_empty() {
        out.push(item("material", "Material", "Waiting for solid geometry.".into(), PreflightStatus::Warn, "material"));
    } else if resolved_mats.len() < solids.len() {
        out.push(item("material", "Unknown Material", "One or more bodies reference a missing material.".into(), PreflightStatus::Fail, "material"));
    } else {
        out.push(item("material", "Material", solids.iter().map(|b| b.material.as_str()).collect::<std::collections::HashSet<_>>().into_iter().collect::<Vec<_>>().join(", "), PreflightStatus::Pass, "material"));
    }

    let kind = model.analysis.kind;
    let enc = model.bodies.iter().find(|b| b.role == Role::Enclosure);
    if kind.requires_enclosure() {
        match enc {
            None => out.push(item("enclosure", "Needs Enclosure", format!("{} requires an Air/Fluid enclosure around the parts.", kind.label()), PreflightStatus::Fail, "geometry")),
            Some(eb) => {
                if matches!(kind, Fluid | ConjugateHeatTransfer) {
                    let is_fluid = mats.iter().find(|m| m.name == eb.material).is_some_and(|m| m.is_fluid && m.dynamic_viscosity > 0.0);
                    if !is_fluid {
                        out.push(item("enclosure", "Enclosure Fluid", format!("Enclosure '{}' uses '{}', which is not a fluid (use Air, Water, or Engine Oil).", eb.name, eb.material), PreflightStatus::Fail, "material"));
                    } else {
                        out.push(item("enclosure", "Fluid Enclosure", format!("{} ({})", eb.name, eb.material), PreflightStatus::Pass, "geometry"));
                    }
                } else {
                    out.push(item("enclosure", "Enclosure", format!("{} ({})", eb.name, eb.material), PreflightStatus::Pass, "geometry"));
                }
            }
        }
    }

    let has = |pred: &dyn Fn(&Load) -> bool| model.loads.iter().any(|l| pred(&l.load));
    let has_support = has(&|l| {
        matches!(
            l,
            Load::FixedSupport { .. }
                | Load::Displacement { .. }
                | Load::CompressionOnly { .. }
                | Load::Symmetry { .. }
                | Load::Spring { to_faces: None, .. }
        ) || matches!(
            l,
            Load::RemoteDisplacement { x, y, z, rx, ry, rz, .. }
                if [x, y, z, rx, ry, rz].iter().any(|c| c.is_some())
        )
    });
    let has_struct_load = has(&|l| {
        matches!(
            l,
            Load::Force { .. }
                | Load::Pressure { .. }
                | Load::Gravity { .. }
                | Load::BoltPretension { .. }
                | Load::RemoteForce { .. }
        ) || matches!(l, Load::Spring { preload_n, .. } if *preload_n != 0.0)
            || matches!(l, Load::Displacement { x, y, z, .. } if [x, y, z].iter().any(|c| c.is_some_and(|v| v != 0.0)))
            || matches!(
                l,
                Load::RemoteDisplacement { x, y, z, rx, ry, rz, .. }
                    if [x, y, z, rx, ry, rz].iter().any(|c| c.is_some_and(|v| v != 0.0))
            )
    });
    let has_thermal_bc = has(&|l| matches!(l, Load::Temperature { .. } | Load::Convection { .. } | Load::Radiation { .. }));
    let has_thermal_src = has(&|l| matches!(l, Load::HeatFlux { .. } | Load::HeatGeneration { .. } | Load::Temperature { .. }));

    match kind {
        Motor => {} // answered above
        DropTest => out.push(item("drop", "Drop", format!("Hits the floor at {:.2} m/s; no support or load is needed.", crate::drop::impact_speed(&model.analysis)), PreflightStatus::Pass, "setup")),
        StaticStructural | NonlinearStructural | LinearBuckling | TransientStructural => {
            if !has_support {
                out.push(item("support", "Needs Support", "Add a Fixed Support, Displacement, or Symmetry restraint.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("support", "Support", "Structural restraint defined.".into(), PreflightStatus::Pass, "setup"));
            }
            if !has_struct_load {
                out.push(item("excitation", "Needs Load", "Add a Force, Pressure, Gravity, or non-zero Displacement.".into(), PreflightStatus::Warn, "setup"));
            }
        }
        Modal => {
            if !has_support {
                out.push(item("support", "Needs Support", "Add a Fixed Support or Displacement to remove rigid-body modes.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("support", "Support", "Modal restraint defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        HarmonicResponse => {
            if !has_support {
                out.push(item("support", "Needs Support", "Add a Fixed Support or Displacement restraint.".into(), PreflightStatus::Fail, "setup"));
            }
            if !has(&|l| matches!(l, Load::Force { .. } | Load::Pressure { .. })) {
                out.push(item("excitation", "Needs Force / Pressure", "Harmonic response needs at least one Force or Pressure amplitude.".into(), PreflightStatus::Fail, "setup"));
            } else if has_support {
                out.push(item("excitation", "Harmonic Load", "Support and harmonic excitation defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        ResponseSpectrum | RandomVibration => {
            if !has_support {
                out.push(item("support", "Needs Support", "Add a Fixed Support or Displacement restraint.".into(), PreflightStatus::Fail, "setup"));
            }
            if model.analysis.table.is_empty() {
                out.push(item("excitation", "Needs Table", "Define the excitation table (Hz vs g or g²/Hz) in Setup/Solve.".into(), PreflightStatus::Fail, "setup"));
            } else if has_support {
                out.push(item("excitation", "Excitation Table", format!("{} table point(s).", model.analysis.table.len()), PreflightStatus::Pass, "setup"));
            }
        }
        SteadyThermal | TransientThermal => {
            if !has_thermal_bc {
                out.push(item("thermal_bc", "Needs Thermal BC", "Add a Temperature, Convection, or Radiation boundary condition.".into(), PreflightStatus::Fail, "setup"));
            } else if !has_thermal_src {
                out.push(item("thermal_bc", "Thermal Load", "Thermal boundary present; add Heat Flux / Heat Generation if needed.".into(), PreflightStatus::Warn, "setup"));
            } else {
                out.push(item("thermal_bc", "Thermal BCs", "Thermal source and sink defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        ThermalStress => {
            if !has_support {
                out.push(item("support", "Needs Support", "Add a Fixed Support or Displacement restraint.".into(), PreflightStatus::Fail, "setup"));
            }
            if !has_thermal_bc {
                out.push(item("thermal_bc", "Needs Thermal BC", "Add a Temperature, Convection, or Radiation boundary condition.".into(), PreflightStatus::Fail, "setup"));
            } else if has_support {
                out.push(item("thermal_bc", "Thermal + Support", "Structural and thermal BCs defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        Electrostatic => {
            if !has(&|l| matches!(l, Load::Voltage { .. })) {
                out.push(item("excitation", "Needs Voltage", "Add at least two Voltage boundaries (e.g. +V and 0 V ground).".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("excitation", "Voltage BCs", "Voltage boundary defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        CurrentFlow | ThermalElectric => {
            let has_v = has(&|l| matches!(l, Load::Voltage { .. }));
            let has_i = has(&|l| matches!(l, Load::Current { .. }));
            if !has_v {
                out.push(item("excitation", "Needs Voltage Ref", "Ground at least one face with a 0 V Voltage boundary.".into(), PreflightStatus::Fail, "setup"));
            } else if !has_i && model.loads.iter().filter(|l| matches!(l.load, Load::Voltage { .. })).count() < 2 {
                out.push(item("excitation", "Needs Current / 2nd V", "Add a Current load or second Voltage boundary.".into(), PreflightStatus::Warn, "setup"));
            } else {
                out.push(item("excitation", "Electric BCs", "Current path defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        EddyCurrent | InductionHeating => {
            if !has(&|l| matches!(l, Load::Coil { .. })) {
                out.push(item("excitation", "Needs Coil", "Add a Coil current: its current density is the peak value of the AC current at the analysis frequency.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("excitation", "AC Coil", "Coil current defined.".into(), PreflightStatus::Pass, "setup"));
            }
            let f = model.analysis.ac_frequency_hz;
            // with local refinement the conductor may be meshed finer than the base size
            let elem_size_mm = mesh.map(|m| m.min_h_mm()).filter(|h| *h > 0.0).unwrap_or(elem_size_mm);
            if f > 0.0 && elem_size_mm > 0.0 {
                let worst = resolved_mats
                    .iter()
                    .filter(|m| m.electrical_conductivity > 0.0)
                    .map(|m| ((2.0 / (2.0 * std::f64::consts::PI * f * crate::fields::MU0 * m.relative_permeability.max(1e-6) * m.electrical_conductivity)).sqrt() * 1e3, m.name.clone()))
                    .min_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((d, name)) = worst {
                    if elem_size_mm > d / 2.0 {
                        out.push(item("skin_depth", "Mesh > Skin Depth", format!("Skin depth in {name} is {d:.2} mm at {f:.0} Hz but elements are {elem_size_mm:.2} mm: currents crowd into a thinner layer than the mesh resolves, so losses are underestimated — aim for ≥ 2 elements per skin depth near the surface (finer mesh or local refinement)."), PreflightStatus::Warn, "mesh"));
                    } else {
                        out.push(item("skin_depth", "Skin Depth Resolved", format!("Skin depth in {name}: {d:.2} mm ≥ 2 × element size"), PreflightStatus::Pass, "mesh"));
                    }
                }
            }
            if kind == InductionHeating && !has_thermal_bc {
                out.push(item("thermal_bc", "No Cooling BC", "No convection / radiation / temperature boundary: the workpiece heats adiabatically.".into(), PreflightStatus::Warn, "setup"));
            }
        }
        Magnetostatic => {
            if !has(&|l| matches!(l, Load::Coil { .. } | Load::Magnet { .. })) {
                out.push(item("excitation", "Needs Coil / Magnet", "Add a Coil or Permanent Magnet excitation.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("excitation", "Magnetic Source", "Coil or Magnet defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        Fluid | ConjugateHeatTransfer => {
            let has_in = has(&|l| matches!(l, Load::Inlet { .. }));
            let has_out = has(&|l| matches!(l, Load::Outlet { .. }));
            let has_wall = has(&|l| matches!(l, Load::MovingWall { .. }));
            let has_grav = kind == ConjugateHeatTransfer && has(&|l| matches!(l, Load::Gravity { .. }));
            if !has_in && !has_wall && !has_grav {
                out.push(item("flow_bc", "Needs Flow Drive", "Add a Velocity Inlet (+ Pressure Outlet), Moving Wall, or Gravity (natural convection).".into(), PreflightStatus::Fail, "setup"));
            } else if has_in && !has_out {
                out.push(item("flow_bc", "Needs Outlet", "A Velocity Inlet requires a Pressure Outlet (e.g. 0 Pa).".into(), PreflightStatus::Fail, "setup"));
            } else if kind == ConjugateHeatTransfer && !has_in && !has_out && !has_thermal_bc {
                out.push(item("flow_bc", "Needs Heat Sink", "CHT needs an Inlet/Outlet, Temperature, or Convection boundary for heat to leave.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("flow_bc", "Flow BCs", "Inflow / boundary conditions defined.".into(), PreflightStatus::Pass, "setup"));
            }
        }
        BroadbandEm => {
            if !has(&|l| matches!(l, Load::LumpedPort { voltage, .. } if *voltage != 0.0)) {
                out.push(item("excitation", "Needs a Driven Port", "Add a Lumped Port with a source voltage to excite the model.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("excitation", "Ports", "Driven port defined.".into(), PreflightStatus::Pass, "setup"));
            }
            let (_, fhi) = model.analysis.band();
            if elem_size_mm > 0.0 {
                let max_er = resolved_mats.iter().map(|m| m.relative_permittivity).fold(1.0f64, f64::max).max(1.0);
                let limit_mm = 299_792_458.0 / fhi * 1000.0 / max_er.sqrt() / 10.0;
                if elem_size_mm > limit_mm {
                    out.push(item("mesh_wavelength", "Mesh > λ/10", format!("Element size {elem_size_mm:.2} mm exceeds λ/10 ({limit_mm:.2} mm at the top of the band, {:.2} GHz, εr={max_er:.1}).", fhi / 1e9), PreflightStatus::Warn, "mesh"));
                } else {
                    out.push(item("mesh_wavelength", "Mesh ≤ λ/10", format!("{elem_size_mm:.2} mm ≤ {limit_mm:.2} mm at {:.2} GHz", fhi / 1e9), PreflightStatus::Pass, "mesh"));
                }
            }
        }
        FullWaveEm | MicrowaveHeating => {
            if !has(&|l| matches!(l, Load::Port { .. })) {
                out.push(item("excitation", "Needs RF Port", "Add an RF Port where electromagnetic power enters.".into(), PreflightStatus::Fail, "setup"));
            } else {
                out.push(item("excitation", "RF Port", "RF excitation port defined.".into(), PreflightStatus::Pass, "setup"));
            }
            if model.analysis.frequency_hz > 0.0 && elem_size_mm > 0.0 {
                let max_er = resolved_mats.iter().map(|m| m.relative_permittivity).fold(1.0f64, f64::max).max(1.0);
                let lambda_mm = (299_792_458.0 / model.analysis.frequency_hz) * 1000.0 / max_er.sqrt();
                let limit_mm = lambda_mm / 10.0;
                if elem_size_mm > limit_mm {
                    out.push(item(
                        "mesh_wavelength",
                        "Mesh > λ/10",
                        format!("Element size {elem_size_mm:.2} mm exceeds λ/10 ({limit_mm:.2} mm at {:.2} GHz, εr={max_er:.1}).", model.analysis.frequency_hz / 1e9),
                        PreflightStatus::Warn,
                        "mesh",
                    ));
                } else {
                    out.push(item("mesh_wavelength", "Mesh ≤ λ/10", format!("{elem_size_mm:.2} mm ≤ {limit_mm:.2} mm"), PreflightStatus::Pass, "mesh"));
                }
            }
        }
    }

    let has_octree_req = model.mesh.local_refinement || model.mesh.feature_refinement || !model.mesh.refinements.is_empty() || model.mesh.adaptive_passes > 0;
    if has_octree_req && kind.supports_octree() && (!model.contacts.is_empty() || model.loads.iter().any(|l| matches!(l.load, Load::BoltPretension { .. }))) {
        out.push(item(
            "mesh_octree_contact",
            "Uniform Grid Used",
            "Contact pairs and bolt pretension use the uniform grid; local refinement and adaptive settings are ignored for this model.".to_string(),
            PreflightStatus::Warn,
            "mesh",
        ));
    }
    if has_octree_req && !kind.supports_octree() {
        out.push(item(
            "mesh_octree_uniform",
            "Uniform Grid Required",
            format!("{} stays on a uniform voxel grid; octree refinement settings are ignored.", kind.label()),
            PreflightStatus::Warn,
            "mesh",
        ));
    }

    if let Some(m) = mesh {
        if !m.warnings.is_empty() {
            out.push(item("mesh", "Mesh Warning", m.warnings[0].clone(), PreflightStatus::Warn, "mesh"));
        } else {
            out.push(item("mesh", "Mesh Ready", if m.shell.is_empty() { format!("{} elements ({} mm)", m.elems.len(), m.h) } else { format!("{} solid + {} shell elements ({} mm)", m.elems.len(), m.shell.quads.len(), m.h) }, PreflightStatus::Pass, "mesh"));
        }
    }
    // sheet bodies (shell elements)
    let sheets: Vec<&crate::geometry::Body> = solids.iter().copied().filter(|b| b.shape.is_sheet()).collect();
    if !sheets.is_empty() {
        let names = sheets.iter().map(|b| b.name.as_str()).collect::<Vec<_>>().join(", ");
        if !matches!(kind, StaticStructural | Modal) {
            out.push(item("shells", "Shells Unsupported", format!("Sheet bodies ({names}) use shell elements, available in Static Structural and Modal only: switch the analysis or remove them."), PreflightStatus::Fail, "geometry"));
        } else if kind == StaticStructural && model.analysis.large_deflection {
            out.push(item("shells", "Shells: Small Deflection", format!("Large deflection is not available with sheet bodies ({names}) yet: turn it off."), PreflightStatus::Fail, "solve"));
        } else {
            out.push(item("shells", "Shell Elements", format!("{} sheet body(s) meshed with MITC4 shells: {names}", sheets.len()), PreflightStatus::Pass, "geometry"));
        }
        for b in &sheets {
            let span = match &b.shape {
                crate::geometry::Shape::Plate { u, v, .. } => crate::geometry::norm(*u).min(crate::geometry::norm(*v)),
                crate::geometry::Shape::CylShell { radius, length, span_deg, .. } => (radius * span_deg.to_radians()).min(*length),
                s => {
                    let (lo, hi) = s.bounds();
                    (0..3).map(|k| hi[k] - lo[k]).filter(|d| *d > 1e-9).fold(f64::INFINITY, f64::min)
                }
            };
            let t = b.shape.sheet_thickness().unwrap_or(crate::shell::DEFAULT_THICKNESS_MM);
            if span.is_finite() && t > span / 5.0 {
                out.push(item("shell_thick", "Thick Sheet", format!("'{}' is {t} mm thick over a {span:.1} mm span: shell theory is approximate beyond thickness/span ≈ 1/5 — model it as a solid for local stresses.", b.name), PreflightStatus::Warn, "geometry"));
            }
            if span.is_finite() && elem_size_mm > span / 4.0 {
                out.push(item("shell_mesh", "Coarse Shell Mesh", format!("'{}' spans {span:.1} mm but elements are {elem_size_mm:.1} mm: use at least 4 shell elements across for bending results.", b.name), PreflightStatus::Warn, "mesh"));
            }
        }
        if model.contacts.iter().any(|c| sheets.iter().any(|b| c.body_a.eq_ignore_ascii_case(&b.name) || c.body_b.eq_ignore_ascii_case(&b.name) || c.faces_a.iter().chain(&c.faces_b).any(|f| f.split('.').next().is_some_and(|p| p.eq_ignore_ascii_case(&b.name))))) {
            out.push(item("shell_contact", "Shell Contact", "Contact pairs on sheet bodies are not supported: sheets bond to solids they touch or overlap.".into(), PreflightStatus::Fail, "setup"));
        }
    }
    out
}
