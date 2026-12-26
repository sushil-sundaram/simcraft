//! Rough cost and machine time of a finished shape: to compare materials and processes, not a quote.
//! The default rates are guesses in Indian rupees; every one can be replaced.

use crate::manufacture::Process;
use crate::material::Material;
use crate::mesh::Mesh;
use anyhow::{Result, anyhow, bail};
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// What the formulas need to know about a shape. Area and outline are measured along the cubes, so a sloping
/// surface counts up to 1.7 times and a sloping cut up to 1.4 times.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ShapeNumbers {
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub size_mm: [f64; 3],
    /// Per axis: length of the cut seen along it, for a sheet of the full height [mm].
    pub outline_mm: [f64; 3],
}

impl ShapeNumbers {
    /// Of the solid elements that `counts`.
    pub fn of(mesh: &Mesh, density: &[f64], counts: &dyn Fn(usize) -> bool) -> ShapeNumbers {
        let d = mesh.dims;
        let id = |c: [usize; 3]| c[0] + d[0] * (c[1] + d[1] * c[2]);
        let mut solid = vec![false; d.iter().product()];
        let (mut lo, mut hi, mut n) = ([usize::MAX; 3], [0usize; 3], 0usize);
        for (e, c) in mesh.elem_cell.iter().enumerate() {
            if density[e] < 0.5 || !counts(e) {
                continue;
            }
            let c = c.map(|v| v as usize);
            solid[id(c)] = true;
            n += 1;
            for k in 0..3 {
                lo[k] = lo[k].min(c[k]);
                hi[k] = hi[k].max(c[k] + 1);
            }
        }
        if n == 0 {
            return ShapeNumbers::default();
        }
        let h = mesh.h;
        let mut sides = [0usize; 3];
        for i in (0..solid.len()).filter(|&i| solid[i]) {
            let c = [i % d[0], i / d[0] % d[1], i / d[0] / d[1]];
            for k in 0..3 {
                let next = |up: bool| {
                    let mut o = c;
                    o[k] = if up { c[k] + 1 } else { c[k].wrapping_sub(1) };
                    o[k] < d[k] && solid[id(o)]
                };
                sides[k] += !next(false) as usize + !next(true) as usize;
            }
        }
        let size = std::array::from_fn(|k| (hi[k] - lo[k]) as f64 * h);
        let all: usize = sides.iter().sum();
        ShapeNumbers {
            volume_mm3: n as f64 * h.powi(3),
            area_mm2: all as f64 * h * h,
            size_mm: size,
            outline_mm: std::array::from_fn(|k| (all - sides[k]) as f64 * h * h / size[k]),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fdm {
    pub per_hour: f64,
    pub setup_hours: f64,
    pub fixed_fee: f64,
    /// Plastic laid down while printing [mm³/s].
    pub deposit_mm3_s: f64,
    pub layer_mm: f64,
    /// Travel and waiting per layer [s].
    pub layer_extra_s: f64,
    /// Material bought over material in the part.
    pub material_factor: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sls {
    pub per_hour: f64,
    pub setup_hours: f64,
    pub fixed_fee: f64,
    pub height_mm_per_hour: f64,
    /// The part pays for the share of the bed its box takes [mm²].
    pub bed_mm2: f64,
    pub material_factor: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Milling {
    pub per_hour: f64,
    /// Per side the tool comes from.
    pub setup_hours: f64,
    pub fixed_fee: f64,
    /// None: by material (plastic 40, aluminium 20, titanium 2, steel and the rest 5).
    pub removal_cm3_min: Option<f64>,
    pub finish_cm2_min: f64,
    /// Added to every side of the box [mm].
    pub stock_margin_mm: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Extrusion {
    pub per_hour: f64,
    pub setup_hours: f64,
    /// The die.
    pub fixed_fee: f64,
    pub cut_s: f64,
    pub material_factor: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sheet {
    pub per_hour: f64,
    pub setup_hours: f64,
    pub fixed_fee: f64,
    /// Cut length × thickness per minute; None: by material (plastic 12 000, aluminium 6 000, titanium 4 000, steel and the rest 6 000).
    pub cut_mm2_min: Option<f64>,
    pub stock_margin_mm: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rates {
    pub fdm: Fdm,
    pub sls: Sls,
    pub milling: Milling,
    pub extrusion: Extrusion,
    pub sheet: Sheet,
}

impl Default for Rates {
    fn default() -> Self {
        Rates {
            fdm: Fdm { per_hour: 60.0, setup_hours: 0.25, fixed_fee: 0.0, deposit_mm3_s: 8.0, layer_mm: 0.2, layer_extra_s: 5.0, material_factor: 1.1 },
            sls: Sls { per_hour: 1500.0, setup_hours: 0.5, fixed_fee: 500.0, height_mm_per_hour: 15.0, bed_mm2: 90_000.0, material_factor: 1.5 },
            milling: Milling { per_hour: 1200.0, setup_hours: 0.5, fixed_fee: 500.0, removal_cm3_min: None, finish_cm2_min: 10.0, stock_margin_mm: 2.0 },
            extrusion: Extrusion { per_hour: 600.0, setup_hours: 0.5, fixed_fee: 25_000.0, cut_s: 120.0, material_factor: 1.05 },
            sheet: Sheet { per_hour: 1500.0, setup_hours: 0.25, fixed_fee: 300.0, cut_mm2_min: None, stock_margin_mm: 5.0 },
        }
    }
}

impl Rates {
    /// The defaults with `v` ({process: {rate: value}}) laid over them.
    pub fn with(v: Option<&Value>) -> Result<Rates> {
        let Some(v) = v.filter(|v| !v.is_null()) else { return Ok(Rates::default()) };
        let mut all = serde_json::to_value(Rates::default())?;
        for (process, own) in v.as_object().ok_or_else(|| anyhow!("rates must be an object, e.g. {{\"fdm\": {{\"per_hour\": 60}}}}"))? {
            let known = all.as_object().unwrap().keys().cloned().collect::<Vec<_>>().join(", ");
            let Some(slot) = all.get_mut(process) else { bail!("rates has no '{process}' (it has: {known})") };
            for (k, x) in own.as_object().ok_or_else(|| anyhow!("rates of {process} must be an object"))? {
                let known = slot.as_object().unwrap().keys().cloned().collect::<Vec<_>>().join(", ");
                let Some(old) = slot.get_mut(k) else { bail!("rates of {process} have no '{k}' (they have: {known})") };
                // what the formulas divide by must be more than zero
                let divides = ["deposit_mm3_s", "layer_mm", "height_mm_per_hour", "bed_mm2", "removal_cm3_min", "finish_cm2_min", "cut_mm2_min"].contains(&k.as_str());
                match x.as_f64() {
                    Some(n) if n > 0.0 || n == 0.0 && !divides => *old = x.clone(),
                    _ => bail!("{k} of {process} must be a number {}", if divides { "above 0" } else { "of 0 or more" }),
                }
            }
        }
        Ok(serde_json::from_value(all)?)
    }
}

/// Price per kg: the material's own, or what the library has under its name.
pub fn price(m: &Material) -> Option<f64> {
    m.price_per_kg.or_else(|| crate::material::library().into_iter().find(|l| l.name == m.name)?.price_per_kg)
}

/// For one part.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Cost {
    pub machine_hours: f64,
    /// This part's share.
    pub setup_hours: f64,
    /// Bought, with waste and stock.
    pub material_kg: f64,
    /// None: no price is known.
    pub material: Option<f64>,
    pub machine: f64,
    /// This part's share of the die or order fee.
    pub fixed: f64,
    pub total: Option<f64>,
}

pub fn estimate(s: &ShapeNumbers, p: &Process, m: &Material, r: &Rates, quantity: f64) -> Cost {
    let boxed = |grow: [f64; 3]| (0..3).map(|k| s.size_mm[k] + 2.0 * grow[k]).product::<f64>();
    // plastic, aluminium, titanium, the rest
    let class = match m.density {
        d if d < 2300.0 => 0,
        d if d < 3500.0 => 1,
        d if d < 5500.0 => 2,
        _ => 3,
    };
    let (seconds, setup, bought_mm3, per_hour, fee) = match p {
        Process::Fdm { direction, .. } => {
            let r = &r.fdm;
            let layers = (s.size_mm[direction.axis] / r.layer_mm - 1e-6).ceil();
            (s.volume_mm3 / r.deposit_mm3_s + layers * r.layer_extra_s, r.setup_hours, s.volume_mm3 * r.material_factor, r.per_hour, r.fixed_fee)
        }
        Process::Sls => {
            let r = &r.sls;
            // laid flat
            let low = s.size_mm.iter().copied().fold(f64::INFINITY, f64::min);
            let floor = if low > 0.0 { boxed([0.0; 3]) / low } else { 0.0 };
            (low / r.height_mm_per_hour * 3600.0 * floor / r.bed_mm2, r.setup_hours, s.volume_mm3 * r.material_factor, r.per_hour, r.fixed_fee)
        }
        Process::Milling { directions, .. } => {
            let r = &r.milling;
            let stock = boxed([r.stock_margin_mm; 3]);
            let removal = r.removal_cm3_min.unwrap_or([40.0, 20.0, 2.0, 5.0][class]);
            let minutes = (stock - s.volume_mm3) / 1e3 / removal + s.area_mm2 / 100.0 / r.finish_cm2_min;
            (minutes * 60.0, r.setup_hours * directions.len() as f64, stock, r.per_hour, r.fixed_fee)
        }
        Process::Extrusion { .. } => {
            let r = &r.extrusion;
            (r.cut_s, r.setup_hours, s.volume_mm3 * r.material_factor, r.per_hour, r.fixed_fee)
        }
        Process::Sheet { axis, thickness_mm, .. } => {
            let r = &r.sheet;
            let mut grow = [r.stock_margin_mm; 3];
            grow[*axis] = 0.0;
            let speed = r.cut_mm2_min.unwrap_or([12_000.0, 6_000.0, 4_000.0, 6_000.0][class]);
            (s.outline_mm[*axis] * thickness_mm / speed * 60.0, r.setup_hours, boxed(grow), r.per_hour, r.fixed_fee)
        }
    };
    let mut c = Cost { machine_hours: seconds / 3600.0, setup_hours: setup / quantity, material_kg: bought_mm3 * 1e-9 * m.density, fixed: fee / quantity, ..Default::default() };
    c.material = price(m).map(|p| c.material_kg * p);
    c.machine = (c.machine_hours + c.setup_hours) * per_hour;
    c.total = c.material.map(|m| m + c.machine + c.fixed);
    c
}

pub fn no_price(material: &str) -> anyhow::Error {
    anyhow!("no price is known for '{material}': give it with define_material (price_per_kg)")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manufacture::Dir;
    use serde_json::json;

    /// 100 × 50 × 20 mm.
    fn block() -> ShapeNumbers {
        ShapeNumbers { volume_mm3: 1e5, area_mm2: 16_000.0, size_mm: [100.0, 50.0, 20.0], outline_mm: [140.0, 240.0, 300.0] }
    }
    fn mat(density: f64, price: f64) -> Material {
        Material { density, price_per_kg: Some(price), ..crate::material::library()[0].clone() }
    }
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-3 * b.abs().max(1e-9), "{a} should be {b}");
    }
    const UP: Dir = Dir { axis: 2, positive: true };

    #[test]
    fn printing_by_hand() {
        // 1e5 / 8 = 12 500 s, 100 layers × 5 s; 0.124 kg × 1.1 at 1000; (3.6111 + 0.25) h at 60
        let c = estimate(&block(), &Process::Fdm { direction: UP, max_overhang_deg: 45.0 }, &mat(1240.0, 1000.0), &Rates::default(), 1.0);
        near(c.machine_hours, 3.6111);
        near(c.material.unwrap(), 136.4);
        near(c.total.unwrap(), 136.4 + 231.667);
        // standing up: 500 layers
        let c = estimate(&block(), &Process::Fdm { direction: Dir { axis: 0, positive: true }, max_overhang_deg: 45.0 }, &mat(1240.0, 1000.0), &Rates::default(), 1.0);
        near(c.machine_hours, 15_000.0 / 3600.0);
    }

    #[test]
    fn powder_by_hand() {
        // 20 mm at 15 mm/h on 5000 of 90 000 mm²; 0.101 kg × 1.5 at 7000; 0.5 h setup; 500 fee; ten parts share both
        let c = estimate(&block(), &Process::Sls, &mat(1010.0, 7000.0), &Rates::default(), 10.0);
        near(c.machine_hours, 0.0740741);
        near(c.material.unwrap(), 1060.5);
        near(c.total.unwrap(), 1060.5 + (0.0740741 + 0.05) * 1500.0 + 50.0);
    }

    #[test]
    fn milling_by_hand() {
        // stock 104 × 54 × 24 = 134.784 cm³; 34.784 cm³ at 20, 160 cm² at 10; two sides, 0.5 h each
        let p = Process::Milling { directions: vec![UP, Dir { axis: 2, positive: false }], tool_diameter_mm: 6.0 };
        let c = estimate(&block(), &p, &mat(2700.0, 450.0), &Rates::default(), 1.0);
        near(c.machine_hours, (1.7392 + 16.0) / 60.0);
        near(c.material_kg, 0.3639168);
        near(c.total.unwrap(), 163.7626 + (0.2956533 + 1.0) * 1200.0 + 500.0);
        // titanium is cut ten times slower
        let t = estimate(&block(), &p, &mat(4430.0, 450.0), &Rates::default(), 1.0);
        near(t.machine_hours, (17.392 + 16.0) / 60.0);
    }

    #[test]
    fn profile_and_sheet_by_hand() {
        let c = estimate(&block(), &Process::Extrusion { axis: 0 }, &mat(2700.0, 450.0), &Rates::default(), 100.0);
        near(c.total.unwrap(), 0.27 * 1.05 * 450.0 + (120.0 / 3600.0 + 0.005) * 600.0 + 250.0);
        // 300 mm × 20 mm at 6000 mm²/min = 1 min; flat box 110 × 60 × 20
        let c = estimate(&block(), &Process::Sheet { axis: 2, thickness_mm: 20.0, at_mm: None }, &mat(2700.0, 450.0), &Rates::default(), 1.0);
        near(c.machine_hours, 1.0 / 60.0);
        near(c.total.unwrap(), 0.132 * 2.7 * 450.0 + (1.0 / 60.0 + 0.25) * 1500.0 + 300.0);
    }

    #[test]
    fn rates_are_laid_over_the_defaults() {
        let r = Rates::with(Some(&json!({"fdm": {"per_hour": 90}, "milling": {"removal_cm3_min": 7}}))).unwrap();
        assert_eq!((r.fdm.per_hour, r.fdm.layer_mm, r.milling.removal_cm3_min), (90.0, 0.2, Some(7.0)));
        for (v, word) in [
            (json!({"laser": {}}), "no 'laser'"),
            (json!({"fdm": {"speed": 1}}), "no 'speed'"),
            (json!({"fdm": {"layer_mm": 0}}), "above 0"),
            (json!({"sls": {"per_hour": -1}}), "0 or more"),
            (json!({"sls": {"per_hour": "x"}}), "must be a number"),
            (json!([1]), "must be an object"),
        ] {
            let e = Rates::with(Some(&v)).unwrap_err().to_string();
            assert!(e.contains(word), "{v}: {e}");
        }
    }

    #[test]
    fn a_missing_price_is_named_and_the_library_helps_old_projects() {
        let lib = crate::material::library();
        let mut m = crate::material::find(&lib, "Aluminum 6061-T6").unwrap();
        assert!(price(&m).is_some());
        m.price_per_kg = None;
        assert!(price(&m).is_some());
        m.name = "Mystery".into();
        let c = estimate(&block(), &Process::Sls, &m, &Rates::default(), 1.0);
        assert!(c.total.is_none() && c.machine_hours > 0.0);
    }

    #[test]
    fn numbers_of_an_l_shape() {
        use crate::session::new_core;
        let c = new_core();
        for (t, a) in [
            ("add_box", json!({"name": "A", "size": [30, 10, 10]})),
            ("add_box", json!({"name": "B", "min": [0, 10, 0], "size": [10, 20, 10]})),
            ("add_box", json!({"name": "Steel", "min": [30, 0, 0], "size": [10, 10, 10]})),
            ("set_mesh", json!({"element_size_mm": 5})),
        ] {
            c.call(t, &a).unwrap();
        }
        let mesh = c.session.lock().unwrap().ensure_plain_mesh().unwrap();
        let all = vec![1.0; mesh.elems.len()];
        let n = ShapeNumbers::of(&mesh, &all, &|e| mesh.elem_body[e] != 2);
        near(n.volume_mm3, 5000.0);
        assert_eq!(n.size_mm, [30.0, 30.0, 10.0]);
        near(n.area_mm2, 2.0 * 500.0 + 120.0 * 10.0);
        near(n.outline_mm[2], 120.0);
        assert_eq!(ShapeNumbers::of(&mesh, &vec![0.0; mesh.elems.len()], &|_| true), ShapeNumbers::default());
    }

    #[test]
    fn printed_materials() {
        let lib = crate::material::library();
        for (n, e, nu, rho, s, along) in [("PETG (printed)", 2.0, 0.38, 1270.0, 22.0, 38.0), ("ASA (printed)", 2.0, 0.35, 1070.0, 20.0, 35.0), ("PLA (printed)", 2.5, 0.36, 1240.0, 25.0, 40.0)] {
            let m = crate::material::find(&lib, n).unwrap();
            assert_eq!((m.youngs_modulus_gpa, m.poisson_ratio, m.density, m.yield_strength_mpa), (e, nu, rho, s));
            assert_eq!(m.strength_along_layers_mpa, Some(along));
            assert!(m.price_per_kg.is_some());
        }
        // not "ABS Plastic", which also contains "pla"
        assert_eq!(crate::material::find(&lib, "PLA").unwrap().name, "PLA Plastic");
    }
}
