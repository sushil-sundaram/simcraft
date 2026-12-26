//! Engineering materials library (SI units unless noted).

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Material {
    pub name: String,
    /// Young's modulus [GPa]
    pub youngs_modulus_gpa: f64,
    pub poisson_ratio: f64,
    /// Density [kg/m^3]
    pub density: f64,
    /// Tensile yield strength [MPa]
    pub yield_strength_mpa: f64,
    /// Ultimate tensile strength [MPa]
    pub ultimate_strength_mpa: f64,
    /// Thermal conductivity [W/(m K)]
    pub thermal_conductivity: f64,
    /// Coefficient of thermal expansion [1/K]
    pub thermal_expansion: f64,
    /// Specific heat [J/(kg K)]
    pub specific_heat: f64,
    /// Plastic tangent modulus [GPa] for bilinear hardening (0 = 1% of E).
    #[serde(default)]
    pub tangent_modulus_gpa: f64,
    /// Relative permittivity εr [-]
    #[serde(default = "one")]
    pub relative_permittivity: f64,
    /// Electrical conductivity σ [S/m]
    #[serde(default)]
    pub electrical_conductivity: f64,
    /// Relative magnetic permeability μr [-]
    #[serde(default = "one")]
    pub relative_permeability: f64,
    /// Dynamic viscosity μ [Pa·s] (fluids)
    #[serde(default)]
    pub dynamic_viscosity: f64,
    /// True for fluids (air, water, oil): usable as a CFD / field enclosure.
    #[serde(default)]
    pub is_fluid: bool,
    /// Basquin fatigue strength coefficient σf' [MPa] (0 = estimate from ultimate strength).
    #[serde(default)]
    pub fatigue_strength_coefficient_mpa: f64,
    /// Basquin exponent b (negative; 0 = estimate).
    #[serde(default)]
    pub fatigue_exponent: f64,
    /// Endurance limit [MPa] (0 = estimate for ferrous metals, none otherwise).
    #[serde(default)]
    pub endurance_limit_mpa: f64,
    /// Dielectric loss tangent tan δ = ε''/ε' at RF/microwave frequencies (full-wave EM).
    #[serde(default)]
    pub loss_tangent: f64,
    /// Orthotropic thermal conductivity [kx, ky, kz] W/(m·K) (homogenised PCBs); None = isotropic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub conductivity_xyz: Option<[f64; 3]>,
    /// Thermal conductivity vs temperature [[°C, W/(m·K)], …] (linear between points, constant
    /// outside); empty = constant `thermal_conductivity`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conductivity_table: Vec<[f64; 2]>,
    /// Specific heat vs temperature [[°C, J/(kg·K)], …]; empty = constant `specific_heat`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub specific_heat_table: Vec<[f64; 2]>,
    /// Rubber-like (hyperelastic) behaviour for large-deflection analyses; None = the material is
    /// treated as compressible neo-Hookean with the shear and bulk moduli of E and ν.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hyperelastic: Option<Hyperelastic>,
    /// Magnetisation curve [[H A/m, B T], …], both rising; empty = constant `relative_permeability`.
    /// Used by the motor analysis.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bh_curve: Vec<[f64; 2]>,
    /// Loss of the steel sheet in an alternating field; None = not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub iron_loss: Option<IronLoss>,
    /// Raw material price for rough costs, in the currency of the rates (the library's: rupees, rough guesses).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub price_per_kg: Option<f64>,
    /// Printed materials: strength along the layers [MPa]. `yield_strength_mpa` is then the weakest one, between them.
    /// Counts on bodies with a build direction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strength_along_layers_mpa: Option<f64>,
    /// Shear strength between layers [MPa]; None = strength between layers / √3.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer_shear_strength_mpa: Option<f64>,
    /// What real tests taught about it (`fit_to_tests`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tested: Option<crate::tested::Tested>,
}

/// Loss per mass [W/kg] in a field of frequency f [Hz] and peak B [T]: k_h·f·B^β + k_e·(f·B)².
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct IronLoss {
    pub k_h: f64,
    pub beta: f64,
    pub k_e: f64,
}

/// Non-oriented silicon steel M-19, 0.36 mm (29 gauge), DC magnetisation. Our own smooth fit, within 0.03 T from
/// 30 to 90 000 A/m, to the AK Steel Di-Max M-19 data in Lamination Steels, 3rd ed. (EMERF 2007), as excerpted by
/// MIT OpenCourseWare 6.685.
pub const M19_BH: [[f64; 2]; 15] = [[20.0, 0.099], [40.0, 0.323], [60.0, 0.584], [80.0, 0.803], [120.0, 1.072], [200.0, 1.274], [350.0, 1.375], [700.0, 1.441], [1500.0, 1.514], [3000.0, 1.609], [6000.0, 1.732], [12000.0, 1.855], [25000.0, 1.955], [50000.0, 2.030], [100000.0, 2.114]];
/// The same sheet from 50 to 2000 Hz and 0.4 to 1.6 T: within 17 % (7 % typical) of the same source.
pub const M19_LOSS: IronLoss = IronLoss { k_h: 0.0219, beta: 1.76, k_e: 5.90e-5 };

/// Isotropic hyperelastic strain-energy function in the deviatoric invariants Ī₁, Ī₂ and J:
/// W = Σᵢ Cᵢ₀ (Ī₁ − 3)ⁱ + C₀₁ (Ī₂ − 3) + κ/2 (J − 1)², κ from the initial shear modulus
/// μ₀ = 2 (C₁₀ + C₀₁) and the material's Poisson ratio. Neo-Hooke: C₁₀ only; Mooney–Rivlin:
/// C₁₀ and C₀₁; Yeoh: C₁₀, C₂₀, C₃₀ [MPa].
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Hyperelastic {
    /// "neo_hookean", "mooney_rivlin" or "yeoh".
    pub model: String,
    pub c10_mpa: f64,
    #[serde(default)]
    pub c01_mpa: f64,
    #[serde(default)]
    pub c20_mpa: f64,
    #[serde(default)]
    pub c30_mpa: f64,
}

pub const HYPER_MODELS: [&str; 3] = ["neo_hookean", "mooney_rivlin", "yeoh"];

impl Hyperelastic {
    /// Initial shear modulus μ₀ [MPa].
    pub fn mu0(&self) -> f64 {
        2.0 * (self.c10_mpa + self.c01_mpa)
    }
    pub fn validate(&self) -> anyhow::Result<()> {
        if !HYPER_MODELS.contains(&self.model.as_str()) {
            anyhow::bail!("hyperelastic model must be one of {HYPER_MODELS:?}");
        }
        let c = [self.c10_mpa, self.c01_mpa, self.c20_mpa, self.c30_mpa];
        if c.iter().any(|v| !v.is_finite()) || !(self.mu0() > 0.0) {
            anyhow::bail!("hyperelastic constants must be finite with C10 + C01 > 0");
        }
        Ok(())
    }
}

/// Least-squares fit of hyperelastic constants to rubber test data (incompressible closed forms).
/// `uniaxial` and `biaxial` (equibiaxial) rows are [stretch λ, nominal (engineering) stress MPa].
/// Returns the constants and the RMS relative error of the fit.
pub fn fit_hyperelastic(model: &str, uniaxial: &[[f64; 2]], biaxial: &[[f64; 2]]) -> anyhow::Result<(Hyperelastic, f64)> {
    if !HYPER_MODELS.contains(&model) {
        anyhow::bail!("hyperelastic model must be one of {HYPER_MODELS:?}");
    }
    let np = match model {
        "neo_hookean" => 1,
        "mooney_rivlin" => 2,
        _ => 3,
    };
    // rows: nominal stress P = Σ_k a_k(λ) c_k, linear in the constants
    let mut rows: Vec<(Vec<f64>, f64)> = Vec::new();
    let mut push = |l: f64, p: f64, biax: bool| -> anyhow::Result<()> {
        if !(l.is_finite() && p.is_finite() && l > 0.0) {
            anyhow::bail!("test data must be finite [stretch > 0, nominal stress MPa] pairs");
        }
        if (l - 1.0).abs() < 1e-9 {
            return Ok(());
        }
        let (g, i1, i2_fac) = if biax { (2.0 * (l - l.powi(-5)), 2.0 * l * l + l.powi(-4), l * l) } else { (2.0 * (l - l.powi(-2)), l * l + 2.0 / l, 1.0 / l) };
        let x = i1 - 3.0;
        let a = match model {
            "neo_hookean" => vec![g],
            "mooney_rivlin" => vec![g, g * i2_fac],
            _ => vec![g, g * 2.0 * x, g * 3.0 * x * x],
        };
        rows.push((a, p));
        Ok(())
    };
    for r in uniaxial {
        push(r[0], r[1], false)?;
    }
    for r in biaxial {
        push(r[0], r[1], true)?;
    }
    if rows.len() < np {
        anyhow::bail!("need at least {np} test points (other than λ = 1) to fit {model}");
    }
    // normal equations, scaled by 1/|P| so every point counts by its relative error
    let mut ata = vec![0.0; np * np];
    let mut atb = vec![0.0; np];
    let pmax = rows.iter().map(|r| r.1.abs()).fold(0.0, f64::max).max(1e-30);
    for (a, p) in &rows {
        let w = 1.0 / p.abs().max(1e-3 * pmax);
        for i in 0..np {
            atb[i] += a[i] * p * w * w;
            for j in 0..np {
                ata[i * np + j] += a[i] * a[j] * w * w;
            }
        }
    }
    let c = solve_small(&mut ata, &mut atb, np).ok_or_else(|| anyhow::anyhow!("test data cannot determine the {model} constants (singular fit)"))?;
    let mut err = 0.0;
    for (a, p) in &rows {
        let f: f64 = a.iter().zip(&c).map(|(x, y)| x * y).sum();
        err += ((f - p) / p.abs().max(1e-3 * pmax)).powi(2);
    }
    let rms = (err / rows.len() as f64).sqrt();
    let h = match model {
        "neo_hookean" => Hyperelastic { model: model.into(), c10_mpa: c[0], c01_mpa: 0.0, c20_mpa: 0.0, c30_mpa: 0.0 },
        "mooney_rivlin" => Hyperelastic { model: model.into(), c10_mpa: c[0], c01_mpa: c[1], c20_mpa: 0.0, c30_mpa: 0.0 },
        _ => Hyperelastic { model: model.into(), c10_mpa: c[0], c01_mpa: 0.0, c20_mpa: c[1], c30_mpa: c[2] },
    };
    h.validate()?;
    Ok((h, rms))
}

/// Gaussian elimination with partial pivoting for a small dense system.
fn solve_small(a: &mut [f64], b: &mut [f64], n: usize) -> Option<Vec<f64>> {
    let scale = a.iter().map(|v| v.abs()).fold(0.0, f64::max);
    for k in 0..n {
        let p = (k..n).max_by(|&i, &j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs()))?;
        if a[p * n + k].abs() <= 1e-14 * scale {
            return None;
        }
        for j in 0..n {
            a.swap(k * n + j, p * n + j);
        }
        b.swap(k, p);
        for i in k + 1..n {
            let f = a[i * n + k] / a[k * n + k];
            for j in k..n {
                a[i * n + j] -= f * a[k * n + j];
            }
            b[i] -= f * b[k];
        }
    }
    let mut x = vec![0.0; n];
    for k in (0..n).rev() {
        x[k] = (b[k] - (k + 1..n).map(|j| a[k * n + j] * x[j]).sum::<f64>()) / a[k * n + k];
    }
    Some(x)
}

fn interp(table: &[[f64; 2]], t: f64) -> f64 {
    let n = table.len();
    if t <= table[0][0] {
        return table[0][1];
    }
    if t >= table[n - 1][0] {
        return table[n - 1][1];
    }
    let i = table.windows(2).position(|w| t <= w[1][0]).unwrap_or(n - 2);
    let (a, b) = (table[i], table[i + 1]);
    let w = if b[0] > a[0] { (t - a[0]) / (b[0] - a[0]) } else { 0.0 };
    a[1] + w * (b[1] - a[1])
}

impl Material {
    /// k(T) / k as a factor (1 without a table); orthotropic conductivities scale with it.
    pub fn k_factor(&self, t: f64) -> f64 {
        if self.conductivity_table.is_empty() || self.thermal_conductivity <= 0.0 {
            1.0
        } else {
            interp(&self.conductivity_table, t) / self.thermal_conductivity
        }
    }
    /// Specific heat at temperature t [J/(kg·K)].
    pub fn cp_at(&self, t: f64) -> f64 {
        if self.specific_heat_table.is_empty() { self.specific_heat } else { interp(&self.specific_heat_table, t) }
    }
    pub fn temperature_dependent(&self) -> bool {
        !self.conductivity_table.is_empty() || !self.specific_heat_table.is_empty()
    }
}
fn one() -> f64 {
    1.0
}

/// Fatigue S-N parameters (σf' MPa, b, endurance MPa or 0) and whether they were estimated.
pub struct SnCurve {
    pub sigma_f: f64,
    pub b: f64,
    pub endurance: f64,
    pub estimated: bool,
}

impl Material {
    /// Basquin S-N curve σa = σf'(2N)^b. Missing data is estimated from the ultimate strength
    /// (σf' ≈ Su + 345 MPa, b ≈ −0.085; ferrous endurance limit ≈ 0.5 Su ≤ 700 MPa). That rule comes from metals; soft
    /// materials (plastics, wood, laminates) get σf' = Su and a quarter of it left at a million cycles.
    pub fn sn_curve(&self) -> SnCurve {
        let ferrous = ["steel", "iron"].iter().any(|k| self.name.to_lowercase().contains(k));
        let soft = self.youngs_modulus_gpa < 40.0;
        let est = self.fatigue_strength_coefficient_mpa <= 0.0 || self.fatigue_exponent >= 0.0;
        SnCurve {
            sigma_f: if self.fatigue_strength_coefficient_mpa > 0.0 { self.fatigue_strength_coefficient_mpa } else { self.ultimate_strength_mpa + if soft { 0.0 } else { 345.0 } },
            b: if self.fatigue_exponent < 0.0 { self.fatigue_exponent } else if soft { -0.0955 } else { -0.085 },
            endurance: if self.endurance_limit_mpa > 0.0 {
                self.endurance_limit_mpa
            } else if ferrous {
                (0.5 * self.ultimate_strength_mpa).min(700.0)
            } else {
                0.0
            },
            estimated: est || (self.endurance_limit_mpa <= 0.0 && ferrous),
        }
    }
    pub fn tangent_modulus(&self) -> f64 {
        if self.tangent_modulus_gpa > 0.0 { self.tangent_modulus_gpa } else { self.youngs_modulus_gpa * 0.01 }
    }
}

fn m(name: &str, e: f64, nu: f64, rho: f64, sy: f64, su: f64, k: f64, a: f64, cp: f64) -> Material {
    Material {
        name: name.into(),
        youngs_modulus_gpa: e,
        poisson_ratio: nu,
        density: rho,
        yield_strength_mpa: sy,
        ultimate_strength_mpa: su,
        thermal_conductivity: k,
        thermal_expansion: a,
        specific_heat: cp,
        tangent_modulus_gpa: 0.0,
        relative_permittivity: 1.0,
        electrical_conductivity: 0.0,
        relative_permeability: 1.0,
        dynamic_viscosity: 0.0,
        is_fluid: false,
        fatigue_strength_coefficient_mpa: 0.0,
        fatigue_exponent: 0.0,
        endurance_limit_mpa: 0.0,
        loss_tangent: 0.0,
        conductivity_xyz: None,
        conductivity_table: Vec::new(),
        specific_heat_table: Vec::new(),
        hyperelastic: None,
        bh_curve: Vec::new(),
        iron_loss: None,
        price_per_kg: None,
        strength_along_layers_mpa: None,
        layer_shear_strength_mpa: None,
        tested: None,
    }
}

impl Material {
    fn along_layers(mut self, mpa: f64) -> Self {
        self.strength_along_layers_mpa = Some(mpa);
        self
    }
    /// Electromagnetic properties: εr, σ [S/m], μr.
    fn em(mut self, eps: f64, sigma: f64, mu: f64) -> Self {
        self.relative_permittivity = eps;
        self.electrical_conductivity = sigma;
        self.relative_permeability = mu;
        self
    }
    fn price(mut self, per_kg: f64) -> Self {
        self.price_per_kg = Some(per_kg);
        self
    }
    fn magnetic(mut self, bh: &[[f64; 2]], loss: IronLoss) -> Self {
        self.bh_curve = bh.to_vec();
        self.iron_loss = Some(loss);
        self
    }
    fn fluid(mut self, viscosity: f64) -> Self {
        self.is_fluid = true;
        self.dynamic_viscosity = viscosity;
        self
    }
    /// Thermal conductivity along axis a (0 = x, 1 = y, 2 = z).
    pub fn k_axis(&self, a: usize) -> f64 {
        self.conductivity_xyz.map(|k| k[a]).unwrap_or(self.thermal_conductivity)
    }
    fn loss(mut self, tan_d: f64) -> Self {
        self.loss_tangent = tan_d;
        self
    }
    /// Effective conductivity at frequency f [Hz]: σ + ωε₀εr·tanδ.
    pub fn sigma_at(&self, f: f64) -> f64 {
        self.electrical_conductivity + std::f64::consts::TAU * f * 8.854187817e-12 * self.relative_permittivity * self.loss_tangent
    }
    /// Rubber: hyperelastic constants [MPa]; E is set to the initial modulus 2μ₀(1 + ν).
    fn rubber(mut self, model: &str, c10: f64, c01: f64, c20: f64, c30: f64) -> Self {
        let h = Hyperelastic { model: model.into(), c10_mpa: c10, c01_mpa: c01, c20_mpa: c20, c30_mpa: c30 };
        self.youngs_modulus_gpa = 2.0 * h.mu0() * (1.0 + self.poisson_ratio) * 1e-3;
        self.hyperelastic = Some(h);
        self
    }
    fn tangent(mut self, et: f64) -> Self {
        self.tangent_modulus_gpa = et;
        self
    }
}

pub fn library() -> Vec<Material> {
    vec![
        m("Structural Steel", 200.0, 0.30, 7850.0, 250.0, 460.0, 60.5, 1.2e-5, 434.0).em(1.0, 1.45e6, 100.0).tangent(1.45).price(90.0),
        m("Stainless Steel 304", 193.0, 0.29, 8000.0, 215.0, 505.0, 16.2, 1.73e-5, 500.0).em(1.0, 1.39e6, 1.008).tangent(2.0).price(300.0),
        m("Aluminum 6061-T6", 68.9, 0.33, 2700.0, 276.0, 310.0, 167.0, 2.36e-5, 896.0).em(1.0, 2.5e7, 1.0).tangent(0.7).price(450.0),
        m("Aluminum 7075-T6", 71.7, 0.33, 2810.0, 503.0, 572.0, 130.0, 2.34e-5, 960.0).em(1.0, 1.9e7, 1.0).tangent(0.7).price(900.0),
        m("Titanium Ti-6Al-4V", 113.8, 0.342, 4430.0, 880.0, 950.0, 6.7, 8.6e-6, 526.0).em(1.0, 5.8e5, 1.0).tangent(1.1).price(5000.0),
        m("Copper C101", 115.0, 0.31, 8940.0, 69.0, 220.0, 391.0, 1.7e-5, 385.0).em(1.0, 5.8e7, 1.0).tangent(1.2).price(1000.0),
        m("Brass C360", 97.0, 0.31, 8500.0, 310.0, 385.0, 115.0, 2.05e-5, 380.0).em(1.0, 1.5e7, 1.0).price(700.0),
        m("Gray Cast Iron", 110.0, 0.28, 7200.0, 170.0, 240.0, 52.0, 1.1e-5, 447.0).em(1.0, 1.5e6, 200.0).price(120.0),
        m("Electrical Steel (M19)", 200.0, 0.30, 7650.0, 350.0, 450.0, 25.0, 1.2e-5, 460.0).em(1.0, 2.0e6, 4000.0).magnetic(&M19_BH, M19_LOSS),
        m("NdFeB Magnet (N42)", 160.0, 0.24, 7500.0, 75.0, 75.0, 9.0, 5.0e-6, 440.0).em(1.0, 6.7e5, 1.05),
        m("Concrete", 30.0, 0.18, 2300.0, 3.0, 3.0, 1.7, 1.0e-5, 880.0).em(4.5, 0.01, 1.0).loss(0.1),
        m("ABS Plastic", 2.2, 0.35, 1050.0, 40.0, 44.0, 0.17, 9.0e-5, 1400.0).em(3.0, 1e-14, 1.0).loss(0.005).price(1100.0),
        m("PLA Plastic", 3.5, 0.36, 1240.0, 50.0, 60.0, 0.13, 6.8e-5, 1800.0).em(3.0, 1e-14, 1.0).loss(0.01).price(1000.0),
        m("Nylon PA12", 1.7, 0.39, 1010.0, 48.0, 50.0, 0.25, 1.0e-4, 1700.0).em(3.5, 1e-12, 1.0).loss(0.02).price(7000.0),
        // printed parts are weakest between layers; that strength is used in every direction, which is safe,
        // unless the body has a build direction. Along the layers: the strength between them is 55-60 % of it
        m("PETG (printed)", 2.0, 0.38, 1270.0, 22.0, 22.0, 0.20, 6.0e-5, 1200.0).em(3.0, 1e-14, 1.0).loss(0.01).price(1000.0).along_layers(38.0),
        m("ASA (printed)", 2.0, 0.35, 1070.0, 20.0, 20.0, 0.18, 9.5e-5, 1300.0).em(3.2, 1e-14, 1.0).loss(0.01).price(1600.0).along_layers(35.0),
        // makers' data sheets for printed PLA: 35-52 MPa along the layers, 21-40 MPa between them, 2.1-3.4 GPa
        m("PLA (printed)", 2.5, 0.36, 1240.0, 25.0, 25.0, 0.13, 6.8e-5, 1800.0).em(3.0, 1e-14, 1.0).loss(0.01).price(1000.0).along_layers(40.0),
        m("PTFE (Teflon)", 0.5, 0.46, 2200.0, 12.0, 25.0, 0.25, 1.2e-4, 1000.0).em(2.1, 1e-16, 1.0).loss(0.0002).price(2500.0),
        m("FR-4 (PCB laminate)", 22.0, 0.14, 1850.0, 300.0, 300.0, 0.3, 1.4e-5, 1100.0).em(4.4, 1e-14, 1.0).loss(0.02),
        m("Carbon Fiber (quasi-iso)", 70.0, 0.10, 1600.0, 600.0, 600.0, 5.0, 2.0e-6, 1000.0).em(10.0, 1e4, 1.0).price(8000.0),
        m("Wood (Oak, along grain)", 11.0, 0.35, 750.0, 50.0, 90.0, 0.17, 5.0e-6, 2000.0).em(2.5, 1e-10, 1.0).loss(0.05),
        m("Glass", 70.0, 0.22, 2500.0, 50.0, 50.0, 1.0, 9.0e-6, 840.0).em(6.0, 1e-12, 1.0).loss(0.005),
        m("Air", 1e-4, 0.3, 1.204, 0.0, 0.0, 0.026, 3.4e-3, 1006.0).em(1.0006, 0.0, 1.0).fluid(1.81e-5),
        m("Water", 1e-4, 0.3, 998.0, 0.0, 0.0, 0.6, 2.1e-4, 4182.0).em(78.0, 0.05, 1.0).loss(0.157).fluid(1.0e-3),
        // dielectric data at 2.45 GHz, ~20 °C (meat/vegetables ≈ εr 50, ε'' 15; potato 57/17)
        m("Food (water-rich, 2.45 GHz)", 1e-4, 0.3, 1050.0, 0.0, 0.0, 0.5, 2.0e-4, 3600.0).em(52.0, 0.0, 1.0).loss(0.3),
        // epoxy mould compound of IC packages / generic SMD component body
        m("IC Package (mold compound)", 24.0, 0.3, 1900.0, 100.0, 120.0, 0.8, 1.2e-5, 880.0).em(4.0, 1e-12, 1.0).loss(0.01),
        m("Microwave Glass Tray", 70.0, 0.22, 2500.0, 50.0, 50.0, 1.0, 9.0e-6, 840.0).em(6.0, 1e-12, 1.0).loss(0.002),
        // rubbers and soft-robotics silicones: typical published fits (fit your own test data
        // with define_material for design work); "yield" = tensile strength
        m("Silicone Ecoflex 00-30", 0.0, 0.49, 1070.0, 1.4, 1.4, 0.2, 3.0e-4, 1460.0).em(2.8, 1e-13, 1.0).rubber("yeoh", 0.0110, 0.0, 2.2e-4, 0.0),
        m("Silicone Dragon Skin 30", 0.0, 0.49, 1080.0, 3.4, 3.4, 0.2, 3.0e-4, 1460.0).em(2.8, 1e-13, 1.0).rubber("yeoh", 0.120, 0.0, 0.0020, 0.0),
        m("Silicone Elastosil M4601", 0.0, 0.49, 1130.0, 6.5, 6.5, 0.2, 3.0e-4, 1460.0).em(2.8, 1e-13, 1.0).rubber("yeoh", 0.110, 0.0, 0.020, 0.0),
        m("Natural Rubber", 0.0, 0.49, 930.0, 20.0, 20.0, 0.13, 2.2e-4, 1900.0).em(2.4, 1e-14, 1.0).rubber("mooney_rivlin", 0.16, 0.014, 0.0, 0.0),
        m("Engine Oil (SAE 30)", 1e-4, 0.3, 875.0, 0.0, 0.0, 0.145, 7.0e-4, 1900.0).em(2.2, 1e-12, 1.0).fluid(0.29).loss(0.002),
    ]
}

pub fn find(lib: &[Material], name: &str) -> Option<Material> {
    let n = name.to_lowercase();
    lib.iter()
        .find(|m| m.name.to_lowercase() == n)
        // "PLA" means "PLA Plastic", not "ABS Plastic"
        .or_else(|| lib.iter().find(|m| m.name.to_lowercase().starts_with(&n)))
        .or_else(|| lib.iter().find(|m| m.name.to_lowercase().contains(&n)))
        .cloned()
}
