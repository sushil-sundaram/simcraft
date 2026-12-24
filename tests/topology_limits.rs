//! Load cases, limits and heat in topology optimisation.

use serde_json::{Value, json};
use simcraft::batch::{Options, run};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn err(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should fail")))
}
/// 60 × 24 × 30 block at 3 mm, held at x = 0.
fn block(loads: &[(&str, Value)]) -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "D", "size": [60, 24, 30], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    for (t, a) in loads {
        call(&c, t, a.clone());
    }
    c
}
fn down_and_side() -> Shared {
    block(&[
        ("add_force", json!({"faces": ["D.xmax"], "vector": [0, 0, -1500], "case": "down"})),
        ("add_force", json!({"faces": ["D.xmax"], "vector": [0, 600, 0], "case": "side"})),
    ])
}
fn topo(c: &Shared, mut a: Value) -> (Value, tempfile::TempDir) {
    let d = tempfile::tempdir().unwrap();
    a["export_path"] = json!(d.path().join("out.stl").to_string_lossy());
    (call(c, "topology_optimize", a), d)
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {}", v["quantities"]))["value"].as_f64().unwrap()
}
fn limit<'a>(v: &'a Value, name: &str) -> &'a Value {
    v["limits"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {}", v["limits"]))
}

/// The numbers that decide are those of the exported file: solve it again as an ordinary part.
#[test]
fn limits_hold_for_the_exported_shape_in_every_case() {
    let c = down_and_side();
    let (r, dir) = topo(&c, json!({"iterations": 50, "limits": {"stress_mpa": 80, "displacement": [{"faces": ["D.xmax"], "max_mm": 0.25}]}}));
    assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
    assert_eq!(r["limits"].as_array().unwrap().len(), 4);
    assert!(q(&r, "Kept material (ρ ≥ 0.5)") < 60.0, "{r}");
    assert_eq!(q(&r, "Connected pieces"), 1.0);
    let worst = r["limits"].as_array().unwrap().iter().map(|l| l["value"].as_f64().unwrap() / l["limit"].as_f64().unwrap()).fold(0.0, f64::max);
    assert!(worst > 0.85, "the lightest shape should come close to a limit: {worst}");
    for (case, f) in [("down", [0, 0, -1500]), ("side", [0, 600, 0])] {
        let o = new_core();
        call(&o, "import_stl", json!({"path": dir.path().join("out.stl"), "name": "P"}));
        call(&o, "set_material", json!({"material": "Aluminum 6061-T6"}));
        call(&o, "set_mesh", json!({"element_size_mm": 3}));
        call(&o, "add_fixed_support", json!({"faces": ["bbox.xmin"]}));
        call(&o, "add_force", json!({"faces": ["bbox.xmax"], "vector": f}));
        let s = call(&o, "solve", json!({}));
        for (field, name) in [("von_mises", format!("Highest stress ({case})")), ("total_deformation", format!("Movement of D.xmax ({case})"))] {
            let (a, b) = (s["fields"][field]["max"].as_f64().unwrap_or_else(|| panic!("{s}")), limit(&r, &name)["value"].as_f64().unwrap());
            assert!((a / b - 1.0).abs() < 0.02, "{name}: {b}, solved again {a}");
        }
    }
}

#[test]
fn a_shape_for_both_cases_is_stiffer_sideways_than_one_for_a_single_case() {
    let both = topo(&down_and_side(), json!({"iterations": 25, "volume_fraction": 0.3})).0;
    // side pushes only a little: nearly a single-case design, judged in both cases
    let one = topo(&down_and_side(), json!({"iterations": 25, "volume_fraction": 0.3, "load_cases": [{"name": "side", "weight": 1e-6}]})).0;
    let side = |v: &Value| q(v, "Largest movement (side)");
    assert!(side(&both) < 0.95 * side(&one), "{} and {}", side(&both), side(&one));
    assert!(q(&one, "Largest movement (down)") <= 1.02 * q(&both, "Largest movement (down)"));
}

#[test]
fn a_looser_limit_gives_a_lighter_part_and_an_impossible_one_is_reported() {
    let push = [("add_force", json!({"faces": ["D.xmax"], "vector": [0, 0, -1500]}))];
    let run = |mm: f64| topo(&block(&push), json!({"iterations": 30, "limits": {"displacement": [{"faces": ["D.xmax"], "direction": "z", "max_mm": mm}]}})).0;
    let (tight, loose, never) = (run(0.1), run(0.3), run(0.001));
    assert!(q(&tight, "Limits not met") == 0.0 && q(&loose, "Limits not met") == 0.0, "{tight} {loose}");
    assert!(q(&loose, "Mass of the kept shape") < 0.8 * q(&tight, "Mass of the kept shape"));
    assert_eq!(q(&never, "Limits not met"), 1.0);
    let l = limit(&never, "Movement of D.xmax");
    assert!(l["met"] == json!(false) && l["value"].as_f64().unwrap() > 0.001);
    assert!(never["warnings"].to_string().contains("Limit not met: Movement of D.xmax"), "{never}");
    assert!(never["message"].as_str().unwrap().contains("0 of 1 limits met"));
}

#[test]
fn first_frequency_is_held_up() {
    let c = block(&[("add_point_mass", json!({"faces": ["D.xmax"], "mass_kg": 0.2}))]);
    let (r, _d) = topo(&c, json!({"iterations": 30, "limits": {"frequency_hz": 1000}}));
    let l = limit(&r, "First natural frequency");
    let f = l["value"].as_f64().unwrap();
    assert!(l["met"] == json!(true) && f < 1150.0, "{r}");
    assert!(q(&r, "Kept material (ρ ≥ 0.5)") < 70.0);
}

#[test]
fn a_hot_case_and_a_safety_factor_away_from_the_support() {
    // held at both ends, so that warming the part stresses it
    let c = block(&[("add_displacement", json!({"faces": ["D.xmax"], "x": 0})), ("add_pressure", json!({"faces": ["D.zmax"], "value_mpa": 1.0, "case": "load"}))]);
    let a = |cases: Value| json!({"iterations": 25, "load_cases": cases, "limits": {"safety_factor": 1.5, "stress_away_from": ["D.xmin", "D.xmax"]}});
    let r = topo(&c, a(json!([{"name": "hot", "temperature_c": 60}]))).0;
    assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
    let sf = limit(&r, "Lowest safety factor (hot)");
    assert!(sf["at_least"] == json!(true) && sf["value"].as_f64().unwrap() >= 1.5);
    // E α ΔT ≈ 69 GPa × 23.6e-6 × 38 K ≈ 60 MPa: the heat is really in there
    assert!(q(&r, "Highest stress anywhere (hot)") > 40.0, "{r}");
}

fn sink(kind: &str) -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "Sink", "size": [30, 30, 16], "material": "Aluminum 6061-T6"}));
    call(&c, "add_box", json!({"name": "Chip", "min": [10, 10, -4], "size": [10, 10, 4], "material": "Copper", "role": "keep"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "set_analysis", json!({"type": kind, "compute": "cpu"}));
    call(&c, "add_heat_generation", json!({"body": "Chip", "power": 20}));
    call(&c, "add_convection", json!({"faces": ["Sink.zmax"], "coefficient": 1500, "ambient": 25}));
    c
}

#[test]
fn heat_path_and_lightest_heat_sink() {
    let r = topo(&sink("steady_thermal"), json!({"iterations": 25, "volume_fraction": 0.3})).0;
    assert!(q(&r, "Power × temperature rise, final") < 0.5 * q(&r, "Power × temperature rise, first iteration"), "{r}");
    assert_eq!(q(&r, "Connected pieces"), 1.0);
    let t = q(&r, "Highest temperature");
    let l = topo(&sink("steady_thermal"), json!({"iterations": 30, "limits": {"temperature_c": t + 10.0}})).0;
    assert_eq!(q(&l, "Limits not met"), 0.0, "{l}");
    assert!(q(&l, "Mass of the kept shape") < q(&r, "Mass of the kept shape"));
    assert!(l["warnings"].to_string().contains("Only the original surfaces are cooled"));
}

#[test]
fn conducted_heat_and_stress_together() {
    let c = sink("thermal_stress");
    call(&c, "add_fixed_support", json!({"faces": ["Sink.xmin"]}));
    call(&c, "add_force", json!({"faces": ["Sink.xmax"], "vector": [0, 0, -300]}));
    let r = topo(&c, json!({"iterations": 25, "limits": {"temperature_c": 90, "stress_mpa": 120, "stress_away_from": ["Sink.xmin"]}})).0;
    assert_eq!(q(&r, "Limits not met"), 0.0, "{r}");
    assert_eq!(r["limits"].as_array().unwrap().len(), 2);
}

#[test]
fn load_cases_are_saved_edited_and_shown() {
    let c = down_and_side();
    let d = tempfile::tempdir().unwrap();
    let p = d.path().join("m.simcraft");
    call(&c, "save_project", json!({"path": p}));
    let o = new_core();
    call(&o, "open_project", json!({"path": p}));
    let cases = |c: &Shared| call(c, "get_model", json!({}))["loads"].as_array().unwrap().iter().map(|l| l["case"].clone()).collect::<Vec<_>>();
    assert_eq!(cases(&o), [Value::Null, json!("down"), json!("side")]);
    let id = call(&o, "get_model", json!({}))["loads"][2]["id"].clone();
    call(&o, "edit_load", json!({"id": id, "case": ""}));
    assert_eq!(cases(&o)[2], Value::Null);
    call(&o, "undo", json!({}));
    assert_eq!(cases(&o)[2], json!("side"));
    let pre = call(&o, "preflight", json!({}));
    assert!(pre.to_string().contains("applies all loads together"), "{pre}");
    let held = call(&o, "get_model", json!({}))["loads"][0]["id"].clone();
    assert!(err(&o, "edit_load", json!({"id": held, "case": "down"})).contains("every load case"));
}

#[test]
fn bad_input_is_refused_before_iterating() {
    let c = down_and_side();
    for (a, want) in [
        (json!({"volume_fraction": 0.3, "limits": {"stress_mpa": 50}}), "not both"),
        (json!({"limits": {"stres_mpa": 50}}), "has no 'stres_mpa'"),
        (json!({"limits": {"stress_mpa": "50"}}), "must be a number"),
        (json!({"limits": {"stress_mpa": -5}}), "more than 0"),
        (json!({"limits": {"stress_mpa": 50, "safety_factor": 2}}), "not both"),
        (json!({"limits": {"temperature_c": 50}}), "Steady Thermal or Thermal Stress"),
        (json!({"limits": {"displacement": [{"faces": ["D.xmax"]}]}}), "max_mm"),
        (json!({"limits": {"displacement": [{"faces": ["Nope.x"], "max_mm": 1}]}}), "Nope.x"),
        (json!({"limits": {"frequency_hz": 100, "stress_away_from": ["D.xmin"]}}), "needs stress_mpa"),
        (json!({"load_cases": [{"name": "up"}]}), "no load belongs to load case 'up'"),
        (json!({"load_cases": [{"name": "down", "weight": 0}]}), "more than 0"),
        (json!({"load_cases": [{"name": "down"}, {"name": "Down"}]}), "given twice"),
    ] {
        let e = err(&c, "topology_optimize", a.clone());
        assert!(e.contains(want), "{a}: {e}");
    }
    let h = sink("steady_thermal");
    assert!(err(&h, "topology_optimize", json!({"limits": {"temperature_c": 20}})).contains("not above the surroundings"));
    assert!(err(&h, "topology_optimize", json!({"limits": {"stress_mpa": 20}})).contains("only has a temperature limit"));
    let m = new_core();
    call(&m, "add_box", json!({"name": "D", "size": [10, 10, 10]}));
    call(&m, "set_analysis", json!({"type": "modal"}));
    assert!(err(&m, "topology_optimize", json!({})).contains("Static Structural"));
}

/// `simcraft run` fails a case whose limit is not met, without a check written for it.
#[test]
fn a_batch_run_checks_the_limits() {
    let d = tempfile::tempdir().unwrap();
    let go = |mm: f64| {
        let case = json!({"id": "c", "solve": false, "steps": [
            {"op": "add_box", "name": "D", "size": [60, 24, 30], "material": "Aluminum 6061-T6"},
            {"op": "set_mesh", "element_size_mm": 6},
            {"op": "add_fixed_support", "faces": ["D.xmin"]},
            {"op": "add_force", "faces": ["D.xmax"], "vector": [0, 0, -1500], "case": "down"}],
            "post": [{"op": "topology_optimize", "iterations": 12, "limits": {"displacement": [{"faces": [{"body": "D", "normal": [1, 0, 0]}], "max_mm": mm}]}}]});
        let p = d.path().join("c.json");
        std::fs::write(&p, case.to_string()).unwrap();
        run(&Options { case: p, out: d.path().join("out"), root: d.path().into(), gpu: false, scripts: false })
    };
    let (ok, bad) = (go(0.3), go(0.0001));
    assert_eq!((ok.exit_code, bad.exit_code), (0, 1), "{} {}", ok.result, bad.result);
    let c = &bad.result["checks"][0];
    assert!(c["name"] == json!("limit: Movement of D.xmax (down)") && c["pass"] == json!(false), "{c}");
}

/// The window keeps meshing for display while an optimisation runs on the plain voxel mesh.
#[test]
fn the_result_stays_on_its_own_mesh_while_the_window_remeshes() {
    use std::sync::atomic::{AtomicBool, Ordering};
    let c = new_core();
    call(&c, "add_box", json!({"name": "D", "size": [40, 20, 20], "material": "Aluminum 6061-T6"}));
    call(&c, "add_cylinder", json!({"name": "H", "base": [30, 0, 10], "axis": "y", "radius": 5, "height": 20, "operation": "subtract"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2.5}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    call(&c, "add_force", json!({"faces": ["H.side"], "vector": [0, 0, -500]}));
    let stop = AtomicBool::new(false);
    std::thread::scope(|t| {
        t.spawn(|| {
            while !stop.load(Ordering::Relaxed) {
                c.session.lock().unwrap().ensure_mesh().unwrap();
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
        });
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| topo(&c, json!({"iterations": 8}))));
        std::thread::sleep(std::time::Duration::from_millis(60));
        stop.store(true, Ordering::Relaxed);
        r.unwrap();
    });
    {
        let s = c.session.lock().unwrap();
        let (m, r) = (s.mesh.as_ref().unwrap(), s.results.as_ref().expect("the result is still there"));
        assert!(s.mesh_valid() && m.fitted.is_empty());
        assert_eq!(r.node_len(), Some(m.nodes.len()));
    }
    // an ordinary solve goes back to the fitted mesh
    call(&c, "solve", json!({}));
    let s = c.session.lock().unwrap();
    assert!(!s.mesh.as_ref().unwrap().fitted.is_empty());
    assert_eq!(s.results.as_ref().unwrap().node_len(), Some(s.mesh.as_ref().unwrap().nodes.len()));
}
