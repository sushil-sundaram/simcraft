//! Buckling as a limit of topology optimisation, and the buckling solver behind it.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn limit<'a>(v: &'a Value, name: &str) -> &'a Value {
    v["limits"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {}", v["limits"]))
}
/// 16 × 16 × 60 block of printed plastic standing on z = 0, pressed on a pad in the middle of its top.
fn column(force: f64) -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "Pad", "min": [4, 4, 58], "size": [8, 8, 2], "material": "PETG (printed)", "role": "keep"}));
    call(&c, "add_box", json!({"name": "D", "size": [16, 16, 60], "material": "PETG (printed)", "role": "design"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["D.zmin"]}));
    call(&c, "add_force", json!({"faces": ["Pad.zmax"], "vector": [0, 0, force]}));
    c
}

/// The number that decides is the one an ordinary buckling analysis of the exported file gives.
#[test]
fn a_column_is_made_thick_enough_not_to_buckle() {
    let d = tempfile::tempdir().unwrap();
    let out = d.path().join("out.stl");
    let strong = json!({"safety_factor": 2, "stress_away_from": ["Pad.zmax", "D.zmin"], "stress_away_mm": 6});
    let mut steady = strong.clone();
    steady["buckling_factor"] = json!(20);
    let run = |limits: &Value| call(&column(-300.0), "topology_optimize", json!({"iterations": 40, "export_path": out, "limits": limits}));
    let mass = |r: &Value| r["quantities"].as_array().unwrap().iter().find(|q| q["name"] == json!("Mass of the kept shape")).unwrap()["value"].as_f64().unwrap();
    let light = mass(&run(&strong));
    let r = run(&steady);
    let l = limit(&r, "Load until buckling");
    let v = l["value"].as_f64().unwrap();
    assert!(l["met"] == json!(true) && l["at_least"] == json!(true) && v < 25.0, "{l}");
    assert!(mass(&r) > 1.4 * light, "{} and {light}", mass(&r));
    let o = new_core();
    // the pad first, so that its face keeps its name
    call(&o, "add_box", json!({"name": "Pad", "min": [4, 4, 58], "size": [8, 8, 2], "material": "PETG (printed)"}));
    call(&o, "import_stl", json!({"path": out, "name": "P"}));
    call(&o, "set_material", json!({"body": "P", "material": "PETG (printed)"}));
    call(&o, "set_mesh", json!({"element_size_mm": 2}));
    call(&o, "set_analysis", json!({"type": "linear_buckling", "modes": 1, "compute": "cpu"}));
    call(&o, "add_fixed_support", json!({"faces": ["bbox.zmin"]}));
    call(&o, "add_force", json!({"faces": ["Pad.zmax"], "vector": [0, 0, -300]}));
    let again = call(&o, "solve", json!({}))["modes"][0]["load_multiplier"].as_f64().unwrap();
    assert!((v / again - 1.0).abs() < 0.01, "{v}, solved again {again}");
}

#[test]
fn a_pulled_part_cannot_buckle() {
    let d = tempfile::tempdir().unwrap();
    let r = call(&column(300.0), "topology_optimize", json!({"iterations": 15, "export_path": d.path().join("o.stl"), "limits": {"safety_factor": 2, "buckling_factor": 3}}));
    let l = limit(&r, "Load until buckling");
    assert!(l["met"] == json!(true) && l["value"].as_f64().unwrap() > 20.0, "{l}");
}

#[test]
fn a_wrong_buckling_limit_is_refused() {
    for (v, want) in [(0.0, "more than 0"), (-2.0, "more than 0"), (1000.0, "below 1000")] {
        let e = format!("{:#}", column(-1.0).call("topology_optimize", &json!({"limits": {"safety_factor": 2, "buckling_factor": v}})).err().unwrap());
        assert!(e.contains("buckling_factor") && e.contains(want), "{e}");
    }
}

#[test]
fn a_buckling_limit_alone_is_refused() {
    let e = format!("{:#}", column(-1.0).call("topology_optimize", &json!({"limits": {"buckling_factor": 3}})).err().unwrap());
    assert!(e.contains("buckling_factor needs safety_factor"), "{e}");
}

/// A slender part under a high pull has many negative load multipliers near zero. They must not hide
/// the compressed part beside it.
#[test]
fn a_pulled_part_does_not_hide_a_buckling_one() {
    let run = |pulled: bool| {
        let c = new_core();
        call(&c, "add_box", json!({"name": "Push", "size": [4, 4, 60], "material": "Aluminum 6061-T6"}));
        call(&c, "add_box", json!({"name": "Pull", "min": [20, 0, 0], "size": [2, 2, 60], "material": "Aluminum 6061-T6"}));
        call(&c, "set_mesh", json!({"element_size_mm": 2}));
        call(&c, "set_analysis", json!({"type": "linear_buckling", "modes": 2, "compute": "cpu"}));
        call(&c, "add_fixed_support", json!({"faces": ["Push.zmin", "Pull.zmin"]}));
        call(&c, "add_force", json!({"faces": ["Push.zmax"], "vector": [0, 0, -10]}));
        if pulled {
            call(&c, "add_force", json!({"faces": ["Pull.zmax"], "vector": [0, 0, 5000]}));
        }
        c.call("solve", &json!({})).map(|o| serde_json::from_str::<Value>(&o.text).unwrap()["modes"][0]["load_multiplier"].as_f64().unwrap())
    };
    let (alone, beside) = (run(false).unwrap(), run(true).unwrap_or_else(|e| panic!("{e:#}")));
    assert!((alone / beside - 1.0).abs() < 1e-3, "{alone} and {beside}");
}
