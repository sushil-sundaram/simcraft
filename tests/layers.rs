//! Printed parts: strength along and between layers, against stresses known by hand.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn err(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should fail")))
}
/// A 40 × 10 × 10 mm bar pulled along x with 1000 N: 10 MPa everywhere.
fn pulled(extra: Value) -> Shared {
    let c = new_core();
    let mut a = json!({"name": "Bar", "size": [40, 10, 10], "material": "PETG (printed)"});
    extra.as_object().unwrap().iter().for_each(|(k, v)| a[k] = v.clone());
    call(&c, "add_box", a);
    call(&c, "set_mesh", json!({"element_size_mm": 2.5}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_symmetry", json!({"faces": ["Bar.xmin", "Bar.ymin", "Bar.zmin"]}));
    call(&c, "add_force", json!({"faces": ["Bar.xmax"], "vector": [1000, 0, 0]}));
    c
}
fn lowest(c: &Shared) -> f64 {
    call(c, "solve", json!({}))["fields"]["safety_factor"]["min"].as_f64().unwrap()
}
fn near(a: f64, b: f64) {
    assert!((a / b - 1.0).abs() < 1e-3, "{a} instead of {b}");
}

#[test]
fn printed_pla_is_judged_by_its_layers() {
    near(lowest(&pulled(json!({"material": "PLA (printed)", "build_direction": "+z"}))), 4.0);
    near(lowest(&pulled(json!({"material": "PLA (printed)", "build_direction": "x"}))), 2.5);
}

#[test]
fn a_bar_is_strongest_pulled_along_its_layers() {
    near(lowest(&pulled(json!({}))), 2.2); // no direction: the strength between layers everywhere
    near(lowest(&pulled(json!({"build_direction": "+z"}))), 3.8);
    near(lowest(&pulled(json!({"build_direction": "x"}))), 2.2);
    // layers at 45°: 5 MPa across them and 5 MPa along them, shear strength 22/√3
    near(lowest(&pulled(json!({"build_direction": [1, 0, 1]}))), 2.2 / (0.25f64 + 0.75).sqrt());
    let c = pulled(json!({"build_direction": [1, 0, 1]}));
    call(&c, "define_material", json!({"name": "Weak glue", "based_on": "PETG (printed)", "layer_shear_strength_mpa": 5}));
    call(&c, "set_material", json!({"material": "Weak glue"}));
    near(lowest(&c), 1.0 / ((5f64 / 22.0).powi(2) + 1.0).sqrt());
    // pressed together, layers do not come apart
    let c = pulled(json!({"build_direction": "x"}));
    let id = call(&c, "get_model", json!({}))["loads"].as_array().unwrap().iter().find(|l| l.to_string().contains("1000")).unwrap()["id"].clone();
    call(&c, "edit_load", json!({"id": id, "vector": [-1000, 0, 0]}));
    near(lowest(&c), 3.8);
    // a direction means nothing for a material that is the same all ways
    let c = pulled(json!({"build_direction": "x", "material": "ABS Plastic"}));
    near(lowest(&c), 4.0);
}

#[test]
fn the_comparison_finds_the_way_up_and_matches_a_real_solve() {
    let c = new_core();
    call(&c, "add_box", json!({"name": "Arm", "size": [60, 8, 12], "material": "PETG (printed)"}));
    call(&c, "add_box", json!({"name": "Wall", "min": [-10, -6, -6], "size": [10, 20, 24], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["Wall.xmin"]}));
    call(&c, "add_force", json!({"faces": ["Arm.xmax"], "vector": [0, 0, -20]}));
    assert!(err(&c, "compare_build_directions", json!({})).contains("run solve"));
    let before = lowest(&c);
    let v = call(&c, "compare_build_directions", json!({}));
    assert_eq!(v["bodies"], json!(["Arm"]));
    let of = |d: &str| v["directions"].as_array().unwrap().iter().find(|r| r["layers_across"] == json!(d)).unwrap()["lowest_safety_factor"].as_f64().unwrap();
    near(v["now"]["lowest_safety_factor"].as_f64().unwrap(), before);
    assert!(of("x") < 0.75 * of("z") && of("x") < 0.75 * of("y"), "{v}");
    assert!(!v["best"].as_array().unwrap().contains(&json!("x")), "{v}");
    for d in ["x", "y", "z"] {
        call(&c, "edit_body", json!({"name": "Arm", "build_direction": d}));
        let e = err(&c, "compare_build_directions", json!({}));
        assert!(e.contains("solve"), "{e}");
        near(lowest(&c), of(d));
    }
    // away from the clamped corner the stress is that of a beam: 6 F l / (b h²) = 6.25 MPa at the wall
    let v = call(&c, "compare_build_directions", json!({"stress_away_from": ["Wall.xmax"], "stress_away_mm": 6}));
    let z = v["directions"][2]["lowest_safety_factor"].as_f64().unwrap();
    assert!((38.0 / 6.25..38.0 / 4.9).contains(&z), "{v}");
    assert!(err(&c, "compare_build_directions", json!({"body": "Wall"})).contains("strength_along_layers"));
    assert!(err(&c, "compare_build_directions", json!({"body": "Nope"})).contains("no body"));
}

#[test]
fn settings_are_checked_kept_and_follow_a_mirror() {
    let c = pulled(json!({"build_direction": [3, 0, 4]}));
    let up = |c: &Shared, i: usize| call(c, "get_model", json!({}))["bodies"][i]["build_direction"].clone();
    assert_eq!(up(&c, 0), json!([0.6, 0.0, 0.8]));
    call(&c, "transform_body", json!({"name": "Bar", "mode": "mirror", "axis": "x", "at": 60}));
    assert_eq!(up(&c, 1), json!([-0.6, 0.0, 0.8]));
    let d = tempfile::tempdir().unwrap();
    let p = d.path().join("m.simcraft");
    call(&c, "save_project", json!({"path": p.to_string_lossy()}));
    let o = new_core();
    call(&o, "open_project", json!({"path": p.to_string_lossy()}));
    assert_eq!(up(&o, 1), json!([-0.6, 0.0, 0.8]));
    call(&c, "edit_body", json!({"name": "Bar", "build_direction": "none"}));
    assert_eq!(up(&c, 0), Value::Null);
    call(&c, "undo", json!({}));
    assert_eq!(up(&c, 0), json!([0.6, 0.0, 0.8]));
    for bad in [json!("up"), json!([0, 0, 0]), json!([1, 2]), json!(3)] {
        assert!(!err(&c, "edit_body", json!({"name": "Bar", "build_direction": bad})).is_empty());
    }
    let m = |a: Value| {
        let mut a = a;
        a["name"] = json!("M");
        a["based_on"] = json!("PETG (printed)");
        a
    };
    assert!(err(&c, "define_material", m(json!({"strength_along_layers_mpa": 10}))).contains("at least"));
    assert!(err(&c, "define_material", m(json!({"layer_shear_strength_mpa": -1}))).contains("0"));
    // a new strength between layers must not keep the old one along them
    call(&c, "define_material", m(json!({"yield_strength_mpa": 30})));
    let mat = call(&c, "list_materials", json!({})).as_array().unwrap().iter().find(|x| x["name"] == "M").unwrap().clone();
    assert!(mat.get("strength_along_layers_mpa").is_none(), "{mat}");
}

/// The same beam printed lying and standing: the standing one needs more material, and both keep their limit.
#[test]
fn the_optimiser_uses_the_print_direction() {
    let run = |dir: &str, own: Option<&str>| {
        let c = new_core();
        let mut a = json!({"name": "D", "size": [54, 12, 24], "material": "PETG (printed)"});
        if let Some(o) = own {
            a["build_direction"] = json!(o);
        }
        call(&c, "add_box", a);
        call(&c, "add_box", json!({"name": "Pad", "min": [54, 3, 9], "size": [3, 6, 6], "role": "keep", "material": "PETG (printed)"}));
        call(&c, "set_mesh", json!({"element_size_mm": 3}));
        call(&c, "set_analysis", json!({"compute": "cpu"}));
        call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
        call(&c, "add_force", json!({"faces": ["Pad.xmax"], "vector": [0, 0, -150]}));
        let d = tempfile::tempdir().unwrap();
        let v = call(&c, "topology_optimize", json!({"iterations": 40, "export_path": d.path().join("o.stl").to_string_lossy(), "limits": {"safety_factor": 3, "stress_away_from": ["D.xmin", "Pad.xmax"]}, "manufacturing": {"process": "fdm", "direction": dir, "max_overhang_deg": 63}}));
        assert_eq!(v["limits"][0]["met"], json!(true), "{v}");
        let mass = v["quantities"].as_array().unwrap().iter().find(|q| q["name"] == "Mass of the kept shape").unwrap()["value"].as_f64().unwrap();
        (mass, v["build_direction"].clone())
    };
    let (lying, standing) = (run("+z", None), run("+x", None));
    assert_eq!(standing.1, json!([1.0, 0.0, 0.0]));
    assert!(lying.0 < 0.9 * standing.0, "lying {} kg, standing {} kg", lying.0, standing.0);
}
