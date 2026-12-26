//! Loads that change with time: stresses add up, cycles are counted at each point, printed layers are judged apart.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::f64::consts::TAU;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(Value::Null)
}
fn fails(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} accepted {a}")))
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == name).unwrap_or_else(|| panic!("no {name}: {v:#}"))["value"].as_f64().unwrap()
}
fn near(got: f64, want: f64, tol: f64) {
    assert!((got / want - 1.0).abs() <= tol, "{got} instead of {want}");
}
/// A 10 × 10 × 50 mm bar along z on rollers, so that it is in even tension.
fn bar(material: &str) -> Shared {
    let c = new_core();
    call(&c, "define_material", json!({"name": "Test metal", "youngs_modulus_gpa": 200, "poisson_ratio": 0.3, "density": 7850, "yield_strength_mpa": 400, "ultimate_strength_mpa": 500, "fatigue_strength_coefficient_mpa": 900, "fatigue_exponent": -0.1}));
    call(&c, "define_material", json!({"name": "Print", "youngs_modulus_gpa": 2, "poisson_ratio": 0.3, "density": 1270, "yield_strength_mpa": 20, "ultimate_strength_mpa": 20, "strength_along_layers_mpa": 40, "fatigue_strength_coefficient_mpa": 20, "fatigue_exponent": -0.1}));
    call(&c, "add_box", json!({"name": "Bar", "min": [0, 0, 0], "size": [10, 10, 50], "material": material}));
    call(&c, "set_mesh", json!({"element_size_mm": 2.5}));
    for (f, a) in [("Bar.zmin", "z"), ("Bar.xmin", "x"), ("Bar.ymin", "y")] {
        call(&c, "add_displacement", json!({"faces": [f], a: 0}));
    }
    c
}
fn pull(fz: &[f64]) -> Value {
    json!({"time": (0..fz.len()).collect::<Vec<_>>(), "loads": [{"faces": ["Bar.zmax"], "force": fz.iter().map(|f| [0.0, 0.0, *f]).collect::<Vec<_>>()}]})
}

/// The published count (8 kN per unit), with means, against Basquin, Goodman and Miner by hand.
#[test]
fn life_of_a_bar_by_hand() {
    let c = bar("Test metal");
    // starts and ends at its highest point, so the count of a repeating history is plain
    let f = [5.0, -1.0, 3.0, -4.0, 4.0, -3.0, 5.0].map(|v: f64| v * 5000.0);
    let v = call(&c, "motion_fatigue", json!({"motion": pull(&f), "check_speed": false, "repeats": 1000}));
    // MPa: 50 per unit. Cycles: −1…3, 4…−3 → by hand: (3, −1), (4, −3) and (5, −4)
    let damage: f64 = [(-1.0, 3.0), (-3.0, 4.0), (-4.0, 5.0)].iter().map(|(a, b): &(f64, f64)| 2.0 * ((25.0 * (b - a)) / (1.0 - 25.0 * (a + b) / 500.0) / 900.0f64).powf(10.0)).sum();
    near(q(&v, "Fatigue life of the motion"), 1.0 / damage, 0.03);
    near(q(&v, "Motion lowest safety factor"), 400.0 / 250.0, 0.003);
    near(q(&v, "Fatigue lowest load factor"), (1000.0 * damage).powf(-0.1), 0.003);
    assert!(q(&v, "Sum against a direct solve") < 0.1);
    assert_eq!(q(&v, "Motion worst moment"), 0.0);
    // fields can be used like those of a solve
    let r = call(&c, "get_results", json!({}));
    assert!(r["fields"]["fatigue_life"]["min"].as_f64().is_some() && r["history"].is_object() | r["curves"].is_object(), "{r:#}");
}

/// Bending both ways at the same time as a twist, gravity and a constant load: the sum equals the direct solve.
#[test]
fn many_loads_add_up() {
    let c = new_core();
    call(&c, "add_cylinder", json!({"name": "Arm", "base": [0, 0, 0], "axis": "x", "radius": 8, "height": 80, "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    let end = call(&c, "list_faces", json!({})).to_string();
    let (fix, tip) = if end.contains("Arm.left") { ("Arm.left", "Arm.right") } else { ("Arm.bottom", "Arm.top") };
    call(&c, "add_fixed_support", json!({"faces": [fix]}));
    call(&c, "add_force", json!({"faces": [tip], "vector": [500, 0, 0]}));
    let n = 60;
    let t: Vec<f64> = (0..n).map(|i| i as f64 / 30.0).collect();
    let force: Vec<_> = t.iter().map(|t| [0.0, 200.0 * (TAU * t).sin(), 150.0 * (TAU * 1.5 * t).cos()]).collect();
    let moment: Vec<_> = t.iter().map(|t| [10.0 * (TAU * 0.5 * t).sin(), 0.0, 0.0]).collect();
    let gravity: Vec<_> = t.iter().map(|t| [0.0, 0.0, -9.8 - 5.0 * (TAU * t).sin()]).collect();
    let v = call(&c, "motion_fatigue", json!({"motion": {"time": t, "loads": [{"faces": [tip], "force": force, "moment": moment}], "gravity": gravity}, "away_from": [fix]}));
    assert!(q(&v, "Sum against a direct solve") < 0.1, "{v:#}");
    // bending: 80 mm less the excluded 6 mm, plus the twist and the pull
    let least = 200.0 * 60.0 * 4.0 / (std::f64::consts::PI * 512.0);
    let stress = 276.0 / q(&v, "Motion lowest safety factor");
    assert!(stress > least && stress < 2.0 * least, "{stress} and {least}");
    assert!(v["motion"]["worst_moments"].as_array().unwrap().len() >= 2, "{v:#}");
    // slow against the arm's own vibration
    assert!(q(&v, "First natural frequency of the part") > 500.0 && q(&v, "Fastest change of the loads") < 3.0);
    assert!(!v["warnings"].to_string().contains("shake"));
}

#[test]
fn printed_layers_tire_between_them() {
    let f = [2000.0, 0.0, 2000.0];
    let life = |up: Value| {
        let c = bar("Print");
        call(&c, "edit_body", json!({"name": "Bar", "build_direction": up}));
        let v = call(&c, "motion_fatigue", json!({"motion": pull(&f), "check_speed": false, "correction": "none"}));
        (q(&v, "Fatigue life of the motion"), v["motion"]["tired"]["between_layers"] == true)
    };
    // 20 MPa from zero: amplitude 10; the curve is that of the weakest direction, twice as strong along the layers
    let (across, apart) = life(json!([0, 0, 1]));
    near(across, 0.5 * 2f64.powi(10), 0.03);
    assert!(apart);
    let (along, apart) = life(json!([1, 0, 0]));
    near(along, 0.5 * 4f64.powi(10), 0.03);
    assert!(!apart);
}

/// Twisting to and fro is a full cycle although the twist has no tension or compression side.
#[test]
fn twist_to_and_fro_is_a_full_cycle() {
    let c = new_core();
    call(&c, "add_cylinder", json!({"name": "Arm", "base": [0, 0, 0], "axis": "z", "radius": 10, "height": 60, "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2.5}));
    call(&c, "add_fixed_support", json!({"faces": ["Arm.bottom"]}));
    let twist = |m: &[f64]| json!({"time": (0..m.len()).collect::<Vec<_>>(), "loads": [{"faces": ["Arm.top"], "moment": m.iter().map(|m| [0.0, 0.0, *m]).collect::<Vec<_>>()}]});
    let factor = |m: &[f64]| q(&call(&c, "motion_fatigue", json!({"motion": twist(m), "check_speed": false, "away_from": ["Arm.bottom", "Arm.top"], "away_mm": 12})), "Fatigue lowest load factor");
    let (both, one) = (factor(&[150.0, -150.0, 150.0]), factor(&[150.0, 0.0, 150.0]));
    near(one / both, 2.0, 0.01);
    // √3·16·T/(π·d³) = 165 MPa
    near(both, 655.0 * 2e6f64.powf(-0.085) / 165.4, 0.06);
}

#[test]
fn shaking_and_wrong_input_are_told() {
    let c = new_core();
    call(&c, "add_box", json!({"name": "Bar", "min": [0, 0, 0], "size": [4, 10, 100], "material": "PLA Plastic"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    let m = json!({"time": [0, 1], "loads": [{"faces": ["Bar.zmax"], "force": [[1, 0, 0], [2, 0, 0]]}]});
    assert!(fails(&c, "motion_fatigue", json!({"motion": m})).contains("add_fixed_support"));
    call(&c, "add_fixed_support", json!({"faces": ["Bar.zmin"]}));
    let t: Vec<f64> = (0..400).map(|i| i as f64 / 4000.0).collect();
    let force: Vec<_> = t.iter().map(|t| [(TAU * 60.0 * t).sin(), 0.0, 0.0]).collect();
    // 4 mm thick, 100 mm long, 3.5 GPa: about 110 Hz
    let v = call(&c, "motion_fatigue", json!({"motion": {"time": t, "loads": [{"faces": ["Bar.zmax"], "force": force}]}}));
    near(q(&v, "First natural frequency of the part"), 108.6, 0.06);
    assert!(v["warnings"].to_string().contains("shake"), "{v:#}");
    for (bad, word) in [
        (json!({"motion": {"time": [0, 1], "loads": []}}), "no loads"),
        (json!({"motion": {"time": [0, 0], "loads": [{"faces": ["Bar.zmax"], "force": [[1, 0, 0], [2, 0, 0]]}]}}), "rise"),
        (json!({"motion": {"time": [0, 1], "loads": [{"faces": ["Bar.zmax"], "force": [[1, 0, 0]]}]}}), "1 moments"),
        (json!({"motion": {"time": [0, 1], "loads": [{"faces": ["Nowhere"], "force": [[1, 0, 0], [2, 0, 0]]}]}}), "Nowhere"),
        (json!({"motion": m, "places": {"hand": ["Bar.zmax"]}}), "hand"),
        (json!({}), "path"),
    ] {
        let e = fails(&c, "motion_fatigue", bad);
        assert!(e.contains(word), "{e}");
    }
}

/// Plastics without S-N data must not be given a steel's fatigue strength.
#[test]
fn plastics_do_not_outlive_their_strength() {
    let lib = simcraft::material::library();
    for name in ["PLA Plastic", "PLA (printed)", "PETG (printed)", "ABS Plastic", "Nylon PA12"] {
        let m = simcraft::material::find(&lib, name).unwrap();
        let c = m.sn_curve();
        let at = |n: f64| c.sigma_f * (2.0 * n).powf(c.b);
        assert!(at(0.5) <= m.ultimate_strength_mpa && at(1e6) < 0.3 * m.ultimate_strength_mpa, "{name}: {} MPa at a million", at(1e6));
    }
}

#[test]
fn a_case_file_reads_the_motion_beside_it() {
    let dir = std::env::temp_dir().join(format!("simcraft-motion-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("swing.csv"), "time, hand Fz\n0, 5000\n1, -5000\n2, 5000\n").unwrap();
    std::fs::write(dir.join("part.yaml"), "id: part\nsteps:\n  - {op: add_box, name: Bar, min: [0, 0, 0], size: [10, 10, 30], material: Structural Steel}\n  - {op: set_mesh, element_size_mm: 5}\n  - {op: add_fixed_support, faces: [Bar.zmin]}\n  - {op: motion_fatigue, path: swing.csv, repeats: 1000, places: {hand: [{body: Bar, normal: [0, 0, 1]}]}}\nsolve: false\nchecks:\n  - {name: fatigue, quantity: Fatigue lowest load factor, op: '>=', value: 1.5}\n  - {name: strength, field: safety_factor, stat: min, op: '>=', value: 1.5}\n").unwrap();
    let o = std::process::Command::new(env!("CARGO_BIN_EXE_simcraft")).arg("run").arg(dir.join("part.yaml")).arg("--root").arg(&dir).arg("--out").arg(dir.join("out")).output().unwrap();
    let text = String::from_utf8_lossy(&o.stdout).to_string() + &String::from_utf8_lossy(&o.stderr);
    let _ = std::fs::remove_dir_all(&dir);
    assert!(text.contains("PASS fatigue") && text.contains("PASS strength"), "{text}");
}
