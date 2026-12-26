//! Real tests that correct a material: made-up measurements whose true answer is known.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::path::PathBuf;

const PETG: &str = "PETG (printed)"; // 2 GPa, 38 MPa along and 22 MPa between layers

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn err(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should fail")))
}
fn dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("simcraft-tested-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}
/// Force that breaks a bar of the kit at the bending stress `mpa`: 3 F L / (2 b h²).
fn force(mpa: f64, h: f64) -> f64 {
    mpa * 2.0 * 10.0 * h * h / (3.0 * 64.0)
}
/// Middle deflection of a thin bar: F L³ / (4 E b h³).
fn sag(f: f64, gpa: f64, h: f64) -> f64 {
    f * 64f64.powi(3) / (4.0 * gpa * 1e3 * 10.0 * h.powi(3))
}
struct Log {
    c: Shared,
    file: String,
}
impl Log {
    fn new(name: &str) -> Log {
        Log { c: new_core(), file: dir(name).join("tests.json").to_string_lossy().to_string() }
    }
    fn add(&self, id: &str, bar: Value, more: Value) -> Value {
        let mut a = json!({"path": self.file, "id": id, "bar": bar, "material": PETG});
        more.as_object().unwrap().iter().for_each(|(k, v)| a[k] = v.clone());
        call(&self.c, "record_test", a)
    }
    fn broke(&self, id: &str, direction: &str, n: f64) {
        self.add(id, json!({"direction": direction}), json!({"value": n, "unit": "N"}));
    }
    fn fit(&self) -> Value {
        call(&self.c, "fit_to_tests", json!({"path": self.file, "material": PETG}))
    }
}
fn factor(r: &Value, k: &str) -> f64 {
    r["factors"][k]["factor"].as_f64().unwrap_or_else(|| panic!("no factor {k}: {r:#}"))
}
/// Numbers that look random, the same every time: about normal, spread 1.
fn noise(seed: u64) -> f64 {
    let mut s = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
    (0..12).map(|_| { s ^= s << 13; s ^= s >> 7; s ^= s << 17; (s >> 11) as f64 / (1u64 << 53) as f64 }).sum::<f64>() - 6.0
}

/// Bars of printed PLA that break 20 % later than the library says, in both directions.
#[test]
fn pla_bars_correct_printed_pla() {
    let l = Log::new("pla");
    let rec = |id: String, direction: &str, mpa: f64| {
        call(&l.c, "record_test", json!({"path": l.file, "id": id, "bar": {"direction": direction}, "material": "PLA (printed)", "value": force(mpa, 4.0), "unit": "N"}));
    };
    for i in 0..5 {
        rec(format!("flat {i}"), "flat", 48.0 * (1.0 + 0.02 * noise(i)));
        rec(format!("upright {i}"), "upright", 30.0 * (1.0 + 0.02 * noise(i + 50)));
    }
    let r = call(&l.c, "fit_to_tests", json!({"path": l.file, "material": "PLA (printed)"}));
    assert_eq!(r["material"], "PLA (printed) (tested)", "{r:#}");
}

#[test]
fn records_are_kept_as_given() {
    let l = Log::new("records");
    l.add("a", json!({"direction": "flat"}), json!({"value": 6.5, "unit": "kg", "uncertainty": 0.1, "date": "2026-12-28", "printer": "A1", "filament": "black", "note": "cracked slowly"}));
    let first: Value = serde_json::from_str(&std::fs::read_to_string(&l.file).unwrap()).unwrap();
    let t = &first[0];
    assert!((t["value"].as_f64().unwrap() - 6.5 * 9.80665).abs() < 1e-9 && t["unit"] == "N", "{t}");
    assert!((t["uncertainty"].as_f64().unwrap() - 0.980665).abs() < 1e-9);
    assert!(t["printer"] == "A1" && t["filament"] == "black" && t["date"] == "2026-12-28" && t["note"] == "cracked slowly" && t["quantity"] == "break_force", "{t}");
    l.broke("b", "upright", 40.0);
    let both: Value = serde_json::from_str(&std::fs::read_to_string(&l.file).unwrap()).unwrap();
    assert!(both.as_array().unwrap().len() == 2 && both[0] == first[0]);
    assert!(err(&l.c, "record_test", json!({"path": l.file, "id": "b", "bar": {"direction": "flat"}, "material": PETG, "value": 50})).contains("already"));
    assert!(err(&l.c, "record_test", json!({"path": l.file, "bar": {"direction": "flat"}, "material": PETG, "value": -5})).contains("more than 0"));
    std::fs::write(&l.file, "{\"not\": \"tests\"}").unwrap();
    assert!(err(&l.c, "record_test", json!({"path": l.file, "bar": {"direction": "flat"}, "material": PETG, "value": 50})).contains("not a list of tests"));
    assert_eq!(std::fs::read_to_string(&l.file).unwrap(), "{\"not\": \"tests\"}");
}

#[test]
fn the_kit_has_bars_that_lie_as_printed() {
    let (c, d) = (new_core(), dir("kit"));
    let r = call(&c, "make_test_kit", json!({"folder": d.to_string_lossy()}));
    for (f, size) in [("bar-flat.stl", [80.0, 10.0, 4.0]), ("bar-on-edge.stl", [80.0, 4.0, 10.0]), ("bar-upright.stl", [10.0, 4.0, 80.0])] {
        let s = simcraft::geometry::load_stl(&d.join(f).to_string_lossy(), 1.0, [0.0; 3]).unwrap();
        let (lo, hi) = simcraft::geometry::Shape::Stl { path: String::new(), scale: 1.0, offset: [0.0; 3], data: Some(std::sync::Arc::new(s)) }.bounds();
        for k in 0..3 {
            assert!((hi[k] - lo[k] - size[k]).abs() < 1e-6 && lo[k].abs() < 1e-6, "{f}: {lo:?} {hi:?}");
        }
    }
    let guide = std::fs::read_to_string(d.join("GUIDE.md")).unwrap();
    assert!(guide.contains("64 mm") && guide.contains("record_test"), "{guide}");
    assert!(d.join("motor-warm-up.csv").is_file(), "{r}");
}

#[test]
fn true_factors_are_found_again() {
    for (name, spread) in [("exact", 0.0), ("noisy", 0.05)] {
        let l = Log::new(name);
        let (e, along, between) = (0.8, 1.25, 0.6);
        for i in 0..4u64 {
            let n = |k: u64| (spread * noise(17 * i + k)).exp();
            l.broke(&format!("flat {i}"), if i % 2 == 0 { "flat" } else { "on_edge" }, force(38.0 * along, 4.0) * n(1));
            l.broke(&format!("up {i}"), "upright", force(22.0 * between, 4.0) * n(2));
            l.add(&format!("bend {i}"), json!({"direction": "flat"}), json!({"quantity": "deflection", "force_n": 20, "value": sag(20.0, 2.0 * e, 4.0) * n(3), "unit": "mm"}));
        }
        let r = l.fit();
        let tol = if spread > 0.0 { 0.10 } else { 0.05 };
        for (k, want) in [("stiffness", e), ("strength_along_layers", along), ("strength_between_layers", between)] {
            assert!((factor(&r, k) / want - 1.0).abs() < tol, "{name}: {k} {} instead of {want}", factor(&r, k));
        }
        assert_eq!(r["material"], "PETG (printed) (tested)", "{r:#}");
        let list = call(&l.c, "list_materials", json!({}));
        let find = |n: &str| list["materials"].as_array().or(list.as_array()).unwrap().iter().find(|m| m["name"] == n).unwrap().clone();
        assert!((find(PETG)["youngs_modulus_gpa"].as_f64().unwrap() - 2.0).abs() < 1e-9);
        assert!((find("PETG (printed) (tested)")["youngs_modulus_gpa"].as_f64().unwrap() / 1.6 - 1.0).abs() < tol);
    }
}

#[test]
fn nothing_is_corrected_without_reason() {
    let l = Log::new("few");
    l.broke("a", "flat", force(50.0, 4.0));
    l.broke("b", "flat", force(50.0, 4.0));
    let r = l.fit();
    assert!(r["material"].is_null() && r.to_string().contains("at least 3"), "{r:#}");

    let l = Log::new("right already");
    for i in 0..4u64 {
        l.broke(&format!("f{i}"), "flat", force(38.0, 4.0) * (0.06f64 * [1.0, -1.0, 0.7, -0.8][i as usize]).exp());
        l.broke(&format!("u{i}"), "upright", force(22.0, 4.0) * (0.06f64 * [-0.9, 1.0, -0.7, 0.8][i as usize]).exp());
    }
    let r = l.fit();
    assert!(r["material"].is_null() && r["strength"]["accepted"] == false, "{r:#}");
}

#[test]
fn one_direction_only_leaves_the_other_untested() {
    let l = Log::new("one direction");
    (0..4).for_each(|i| l.broke(&format!("{i}"), "flat", force(38.0 * 1.3, 4.0) * (1.0 + 0.01 * i as f64)));
    let r = l.fit();
    assert!((factor(&r, "strength_along_layers") / 1.32 - 1.0).abs() < 0.05, "{r:#}");
    assert!(r["factors"]["strength_between_layers"]["tested"] == false && factor(&r, "strength_between_layers") == 1.0 && r["factors"]["stiffness"]["tested"] == false, "{r:#}");
}

#[test]
fn a_typing_slip_is_named_and_left_out() {
    let l = Log::new("slip");
    for i in 0..5 {
        l.broke(&format!("bar {i}"), "flat", force(38.0 * 0.8, 4.0) * (1.0 + 0.02 * (i as f64 - 2.0)));
    }
    l.broke("slip", "flat", force(38.0 * 0.8, 4.0) * 10.0);
    let r = l.fit();
    assert_eq!(r["left_out"].as_array().unwrap().iter().map(|t| t["id"].as_str().unwrap()).collect::<Vec<_>>(), ["slip"], "{r:#}");
    assert!((factor(&r, "strength_along_layers") / 0.8 - 1.0).abs() < 0.04, "{r:#}");
}

/// Thin bars are weaker than thick ones, which no strength value can express.
#[test]
fn a_thickness_effect_is_learned_from_eight_tests() {
    for (n, learned) in [(7, false), (10, true)] {
        let l = Log::new(&format!("thickness {n}"));
        for i in 0..n {
            let h = 2.0 + 6.0 * i as f64 / (n - 1) as f64;
            let true_strength = 38.0 * (h / 4.0f64).powf(0.35);
            l.add(&format!("{i}"), json!({"direction": "flat", "thickness": h}), json!({"value": force(true_strength, h), "unit": "N"}));
        }
        let r = l.fit();
        assert_eq!(r["strength"]["shape_effect"], learned, "{n}: {r:#}");
        if learned {
            assert!(r["strength"]["error_after_pct"].as_f64().unwrap() < 5.0 && r["strength"]["error_before_pct"].as_f64().unwrap() > 10.0, "{r:#}");
        }
    }
}

/// A bar of the kit as an ordinary model, solved in the tested material at `n` newtons.
fn expected(l: &Log, thickness: f64, n: f64) -> (Option<(f64, f64)>, String) {
    let c = &l.c;
    call(c, "clear_loads", json!({}));
    let _ = c.call("remove_body", &json!({"name": "Part"}));
    call(c, "add_box", json!({"name": "Part", "size": [32, 5, thickness], "material": "PETG (printed) (tested)", "build_direction": "+z"}));
    call(c, "set_mesh", json!({"element_size_mm": thickness / 8.0}));
    call(c, "set_analysis", json!({"compute": "cpu"}));
    call(c, "add_symmetry", json!({"faces": ["Part.xmin", "Part.ymin"]}));
    call(c, "add_displacement", json!({"faces": ["Part.xmax"], "z": 0}));
    call(c, "add_force", json!({"faces": ["Part.xmin"], "vector": [0, 0, -n / 4.0]}));
    let r = call(c, "solve", json!({}));
    let q = |k: &str| r["quantities"].as_array().unwrap().iter().find(|q| q["name"] == k).and_then(|q| q["value"].as_f64());
    (q("Expected lowest safety factor, low end").zip(q("Expected lowest safety factor, high end")), r["warnings"].to_string())
}

#[test]
fn results_show_the_expected_range_and_warn_about_unlike_parts() {
    let l = Log::new("range");
    for i in 0..5 {
        l.broke(&format!("{i}"), "flat", force(38.0 * 0.7, 4.0) * (1.0 + 0.04 * (i as f64 - 2.0)));
    }
    assert!(l.fit()["material"].is_string());
    let (range, _) = expected(&l, 4.0, force(38.0 * 0.7, 4.0) / 2.0);
    let (lo, hi) = range.expect("a range");
    assert!(lo < 2.0 && hi > 2.0 && lo > 1.6 && hi < 2.4, "{lo} to {hi}");
    let (range, warnings) = expected(&l, 0.8, 1.0);
    assert!(range.is_none() && warnings.contains("unlike"), "{range:?} {warnings}");
}

/// Over many made-up materials the 90 % range holds the next bar at least 80 % of the time.
#[test]
fn the_expected_range_holds() {
    let trials = 30;
    let mut held = 0;
    for t in 0..trials {
        let truth = (0.3 * noise(900 + t)).exp().clamp(0.55, 0.85);
        let part = |k: u64| force(38.0 * truth, 4.0) * (0.07 * noise(1000 * (t + 1) + k)).exp();
        let l = Log::new(&format!("trial {t}"));
        (0..5).for_each(|i| l.broke(&format!("{i}"), "flat", part(i)));
        let r = l.fit();
        let half = r["strength"]["range_pct"].as_f64().unwrap_or_else(|| panic!("{r:#}")) / 100.0;
        let guess = force(38.0, 4.0) * factor(&r, "strength_along_layers");
        held += ((part(99) / guess).ln().abs() <= (1.0 + half).ln()) as u32;
    }
    assert!(held as f64 >= 0.8 * trials as f64, "{held} of {trials}");
}

#[test]
fn the_next_test_is_the_direction_not_tested_yet() {
    let l = Log::new("next");
    (0..3).for_each(|i| l.broke(&format!("{i}"), "flat", force(40.0, 4.0) * (1.0 + 0.02 * i as f64)));
    (0..2).for_each(|i| { l.add(&format!("b{i}"), json!({"direction": "flat"}), json!({"quantity": "deflection", "force_n": 20, "value": sag(20.0, 1.9, 4.0)})); });
    let r = call(&l.c, "suggest_test", json!({"path": l.file, "material": PETG}));
    assert!(r["best"]["direction"] == "upright" && r["best"]["quantity"] == "break_force", "{r:#}");
}

/// Cooling cannot live in a material: the fit reports it and leaves the convection alone.
#[test]
fn cooling_is_reported() {
    let l = Log::new("cooling");
    let c = &l.c;
    for (i, w) in [2.0, 4.0, 6.0].iter().enumerate() {
        call(c, "new_model", json!({}));
        call(c, "add_box", json!({"name": "Plate", "size": [40, 40, 4], "material": PETG}));
        call(c, "set_mesh", json!({"element_size_mm": 4}));
        call(c, "set_analysis", json!({"type": "steady_thermal", "compute": "cpu"}));
        call(c, "add_convection", json!({"faces": ["all"], "coefficient": 10, "ambient": 20}));
        call(c, "add_heat_generation", json!({"bodies": ["Plate"], "power": w}));
        let t = call(c, "solve", json!({}))["fields"]["temperature"]["max"].as_f64().unwrap();
        // 25 % better cooling than modelled lowers the rise by a fifth, conduction inside aside
        call(c, "record_test", json!({"path": l.file, "id": format!("{i}"), "material": PETG, "quantity": "temperature", "value": 20.0 + (t - 20.0) / 1.25}));
    }
    let r = l.fit();
    assert!((factor(&r, "cooling") / 1.25 - 1.0).abs() < 0.08, "{r:#}");
    assert!(r["material"].is_null(), "cooling alone makes no material: {r:#}");
}
