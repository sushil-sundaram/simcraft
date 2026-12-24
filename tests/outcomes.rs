//! explore_outcomes: every mix of material and process, trade-offs, and what is kept between runs.

use serde_json::{Value, json};
use simcraft::batch::{Options, run};
use simcraft::session::{Shared, new_core};
use std::path::Path;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn err(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should fail")))
}
fn row<'a>(v: &'a Value, name: &str) -> &'a Value {
    v["outcomes"].as_array().unwrap().iter().find(|o| o["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {v}"))
}
fn total(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name}"))["value"].as_f64().unwrap()
}
/// 40 × 12 × 24 block at 4 mm held at x = 0, with a steel pad that is loaded.
fn steps() -> Vec<Value> {
    vec![
        json!({"op": "add_box", "name": "D", "size": [40, 12, 24], "material": "Aluminum 6061-T6"}),
        json!({"op": "add_box", "name": "Pad", "min": [40, 4, 8], "size": [4, 4, 8], "role": "keep", "material": "Structural Steel"}),
        json!({"op": "add_box", "name": "Rim", "min": [0, 12, 0], "size": [4, 4, 24], "role": "keep", "material": "Aluminum 6061-T6"}),
        json!({"op": "set_mesh", "element_size_mm": 4}),
        json!({"op": "set_analysis", "compute": "cpu"}),
        json!({"op": "add_fixed_support", "faces": ["D.xmin"]}),
        json!({"op": "add_force", "faces": ["Pad.xmax"], "vector": [0, 0, -100]}),
    ]
}
fn block() -> Shared {
    let c = new_core();
    for mut s in steps() {
        let op = s.as_object_mut().unwrap().remove("op").unwrap();
        call(&c, op.as_str().unwrap(), s);
    }
    c
}
fn printed() -> Value {
    json!({"name": "petg", "material": "PETG (printed)", "manufacturing": {"process": "sls"}})
}
fn milled() -> Value {
    json!({"name": "alu", "material": "Aluminum 6061-T6", "manufacturing": {"process": "milling", "directions": ["+y", "-y"], "tool_diameter_mm": 4}})
}
fn base(dir: &Path) -> Value {
    json!({"mixes": [printed(), milled()], "volume_fraction": 0.5, "iterations": 8, "folder": dir.to_string_lossy()})
}
fn with(mut a: Value, more: Value) -> Value {
    a.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
    a
}

#[test]
fn an_outcome_is_the_same_as_topology_optimize_alone() {
    let d = tempfile::tempdir().unwrap();
    let c = block();
    let before = call(&c, "get_model", json!({}));
    let limits = json!({"displacement": [{"faces": ["Pad.xmax"], "max_mm": 0.4}]});
    let mut a = base(d.path());
    a.as_object_mut().unwrap().remove("volume_fraction");
    let r = call(&c, "explore_outcomes", with(a, json!({"limits": limits, "strictness": [1, 1.5]})));
    assert_eq!(call(&c, "get_model", json!({})), before, "the model must stay as it is");
    assert_eq!(r["outcomes"].as_array().unwrap().len(), 4);

    let own = block();
    call(&own, "set_material", json!({"material": "PETG (printed)", "bodies": ["D", "Rim"]}));
    let strict = json!({"displacement": [{"faces": ["Pad.xmax"], "max_mm": 0.4 / 1.5}]});
    for (name, file, l) in [("petg", "petg", &limits), ("petg ×1.5", "petg-x1.5", &strict)] {
        let t = call(&own, "topology_optimize", json!({"manufacturing": {"process": "sls"}, "iterations": 8, "limits": l, "export_path": d.path().join("alone.stl")}));
        assert_eq!(std::fs::read(d.path().join("alone.stl")).unwrap(), std::fs::read(d.path().join(format!("{file}.stl"))).unwrap(), "{name}");
        assert_eq!(row(&r, name)["limits"], t["limits"], "{name}");
    }
    // a stricter limit needs more material or fails, and moves less
    let (a, b) = (row(&r, "petg"), row(&r, "petg ×1.5"));
    assert_eq!(a["valid"], json!(true), "{a}");
    assert!(b["valid"] == json!(false) || b["displacement_mm"].as_f64() < a["displacement_mm"].as_f64() && b["mass_kg"].as_f64() >= a["mass_kg"].as_f64(), "{b}");
    assert!(a["cost"]["total"].as_f64().unwrap() > 0.0 && a["cost"]["machine_hours"].as_f64().unwrap() > 0.0);
}

#[test]
fn an_impossible_mix_fails_alone_and_inserts_keep_their_steel() {
    let d = tempfile::tempdir().unwrap();
    let c = block();
    let bad = json!({"name": "thin", "material": "Nylon PA12", "manufacturing": {"process": "sls"}, "limits": {"displacement": [{"faces": ["Pad.xmax"], "max_mm": 1e-6}]}});
    let coarse = json!({"name": "coarse", "material": "Nylon PA12", "manufacturing": {"process": "sheet", "axis": "z", "thickness_mm": 1}});
    let mut a = base(d.path());
    a.as_object_mut().unwrap().remove("volume_fraction");
    a["mixes"] = json!([bad, coarse, milled()]);
    a["mixes"][1]["limits"] = json!({"safety_factor": 1});
    a["mixes"][2]["limits"] = json!({"safety_factor": 1});
    let r = call(&c, "explore_outcomes", a);
    let (bad, coarse, alu) = (row(&r, "thin"), row(&r, "coarse"), row(&r, "alu"));
    assert_eq!((&bad["valid"], &coarse["valid"], &alu["valid"], &alu["best"]), (&json!(false), &json!(false), &json!(true), &json!(true)), "{r}");
    assert!(bad["reasons"][0].as_str().unwrap().contains("must be at most"), "{bad}");
    assert!(coarse["reasons"][0].as_str().unwrap().contains("element"), "{coarse}");
    assert!(coarse["mass_kg"].is_null() && !d.path().join("coarse.stl").exists());
    assert_eq!((total(&r, "Valid outcomes"), total(&r, "Best trade-offs")), (1.0, 1.0));
    // the pad is 4 × 4 × 8 mm of steel and is not part of what is priced
    let v = alu["shape"]["volume_mm3"].as_f64().unwrap();
    let mass = v * 2700e-9 + 128.0 * 7850e-9;
    assert!((alu["mass_kg"].as_f64().unwrap() - mass).abs() < 1e-6, "{alu}");

    // open: other bodies keep their material, and it is one undo step
    let of = |c: &Shared| c.session.lock().unwrap().model.bodies.iter().map(|b| b.material.clone()).collect::<Vec<_>>();
    let (was, mut nylon) = (of(&c), of(&c));
    call(&c, "open_outcome", json!({"name": "THIN"}));
    nylon[0] = "Nylon PA12".into();
    nylon[2] = "Nylon PA12".into();
    assert_eq!(of(&c), nylon);
    assert!(call(&c, "get_results", json!({})).to_string().contains("Mass of the kept shape"));
    call(&c, "undo", json!({}));
    assert_eq!(of(&c), was);
    assert!(err(&c, "open_outcome", json!({"name": "coarse"})).contains("has no shape"));
    assert!(err(&c, "open_outcome", json!({"name": "gold"})).contains("there are: thin, coarse, alu"));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    assert!(err(&c, "open_outcome", json!({"name": "alu"})).contains("no longer fits"));
}

#[test]
fn a_second_run_only_solves_what_changed() {
    let d = tempfile::tempdir().unwrap();
    let c = block();
    let reused = |r: &Value| r["outcomes"].as_array().unwrap().iter().map(|o| o["reused"] == json!(true)).collect::<Vec<_>>();
    let first = call(&c, "explore_outcomes", base(d.path()));
    assert_eq!(reused(&first), [false, false]);
    // other prices and rates: nothing is solved, but the cost is new
    call(&c, "define_material", json!({"name": "Aluminum 6061-T6", "based_on": "Aluminum 6061-T6", "price_per_kg": 9000}));
    let r = call(&c, "explore_outcomes", with(base(d.path()), json!({"rates": {"sls": {"per_hour": 10}}, "quantity": 5})));
    assert_eq!(reused(&r), [true, true]);
    for n in ["petg", "alu"] {
        assert_eq!(row(&r, n)["mass_kg"], row(&first, n)["mass_kg"]);
        assert_ne!(row(&r, n)["cost"]["total"], row(&first, n)["cost"]["total"]);
    }
    // editing a material keeps its price
    call(&c, "define_material", json!({"name": "Aluminum 6061-T6", "based_on": "Aluminum 6061-T6", "thermal_conductivity": 167}));
    let priced = |c: &Shared| c.session.lock().unwrap().model.materials().iter().find(|m| m.name == "Aluminum 6061-T6").unwrap().price_per_kg;
    assert_eq!(priced(&c), Some(9000.0));
    // one mix more, one shape lost
    std::fs::remove_file(d.path().join("alu.density")).unwrap();
    let mut a = base(d.path());
    a["mixes"].as_array_mut().unwrap().push(json!({"name": "pla", "material": "PLA Plastic", "manufacturing": {"process": "sls"}}));
    assert_eq!(reused(&call(&c, "explore_outcomes", a)), [true, false, false]);
    assert_eq!(reused(&call(&c, "explore_outcomes", with(base(d.path()), json!({"resume": false})))), [false, false]);
    // another stiffness: that mix again; another load: all
    call(&c, "define_material", json!({"name": "PETG (printed)", "based_on": "PETG (printed)", "youngs_modulus_gpa": 1.5}));
    assert_eq!(reused(&call(&c, "explore_outcomes", base(d.path()))), [false, true]);
    call(&c, "add_force", json!({"faces": ["Pad.xmax"], "vector": [0, 5, 0]}));
    assert_eq!(reused(&call(&c, "explore_outcomes", base(d.path()))), [false, false]);
}

#[test]
fn stop_keeps_what_is_finished() {
    let d = tempfile::tempdir().unwrap();
    let c = block();
    let job = {
        let (c, a) = (c.clone(), with(base(d.path()), json!({"iterations": 60})));
        std::thread::spawn(move || c.call("explore_outcomes", &a).err().map(|e| e.to_string()))
    };
    let t = std::time::Instant::now();
    while c.session.lock().unwrap().study.as_ref().is_none_or(|s| s.outcomes.is_empty()) {
        assert!(t.elapsed().as_secs() < 100 && !job.is_finished(), "no first outcome");
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    call(&c, "cancel", json!({}));
    assert!(job.join().unwrap().expect("stopped").contains("cancelled"));
    let st = c.session.lock().unwrap().study.clone().unwrap();
    assert!(st.outcomes.len() == 1 && st.outcomes[0].valid && st.message.starts_with("Stopped after 1 of 2"), "{}", st.message);
    let r = call(&c, "explore_outcomes", with(base(d.path()), json!({"iterations": 60})));
    assert_eq!((&row(&r, "petg")["reused"], &row(&r, "alu")["reused"]), (&json!(true), &json!(false)));
}

#[test]
fn wrong_arguments_are_named_before_anything_is_solved() {
    let d = tempfile::tempdir().unwrap();
    let c = block();
    call(&c, "define_material", json!({"name": "PETG-CF", "based_on": "PETG (printed)"}));
    let sls = json!({"process": "sls"});
    for (more, word) in [
        (json!({"mixes": []}), "at least one"),
        (json!({"mixes": [{"material": "Unobtainium"}]}), "unknown material 'Unobtainium'"),
        (json!({"mixes": [{"material": "Air", "manufacturing": sls}]}), "fluid"),
        (json!({"mixes": [{"material": "PLA Plastic"}]}), "no process"),
        (json!({"mixes": [{"material": "PETG-CF", "manufacturing": sls}]}), "price_per_kg"),
        (json!({"mixes": [{"material": "PLA Plastic", "manufacturing": {"process": "laser"}}]}), "process must be"),
        (json!({"mixes": [{"material": "PLA Plastic", "colour": 1}]}), "no 'colour'"),
        (json!({"mixes": [{"name": "a b", "material": "PLA Plastic", "manufacturing": sls}, {"name": "A-B", "material": "ABS", "manufacturing": sls}]}), "same files"),
        (json!({"mixes": [{"name": "../x", "material": "PLA Plastic", "manufacturing": sls}, {"name": "x", "material": "ABS", "manufacturing": sls}]}), "same files"),
        (json!({"goals": ["beauty"]}), "goals must be of"),
        (json!({"goals": ["temperature"]}), "does not exist in a"),
        (json!({"strictness": [1, 2]}), "has none"),
        (json!({"quantity": 0}), "at least 1"),
        (json!({"rates": {"laser": {}}}), "no 'laser'"),
        (json!({"speed": 1}), "no 'speed'"),
        (json!({"volume_fraction": (1..30).map(|i| i as f64 / 50.0).collect::<Vec<_>>()}), "at most 40"),
    ] {
        let e = c.call("explore_outcomes", &with(base(d.path()), more.clone())).err().map_or("no error".into(), |e| format!("{e:#}"));
        assert!(e.contains(word), "{more}: {e}");
    }
    assert_eq!(std::fs::read_dir(d.path()).unwrap().count(), 0, "nothing may be written");
    assert!(c.session.lock().unwrap().study.is_none());
    assert!(err(&c, "open_outcome", json!({"name": "a"})).contains("no outcomes yet"));
}

#[test]
fn without_a_process_and_in_heat() {
    // no cost: goals without it; a list of fractions instead of strictness
    let d = tempfile::tempdir().unwrap();
    let c = block();
    let a = json!({"mixes": [{"name": "alu", "material": "Aluminum 6061-T6"}], "goals": ["mass", "displacement"], "volume_fraction": [0.5, 0.8], "iterations": 20, "folder": d.path()});
    let r = call(&c, "explore_outcomes", a);
    let (a, b) = (row(&r, "alu 50%"), row(&r, "alu 80%"));
    assert!(a["cost"].is_null() && a["mass_kg"].as_f64() < b["mass_kg"].as_f64() && a["displacement_mm"].as_f64() > b["displacement_mm"].as_f64(), "{r}");
    assert_eq!((&a["best"], &b["best"]), (&json!(true), &json!(true)));

    let h = new_core();
    for (t, a) in [
        ("add_box", json!({"name": "D", "size": [24, 24, 12], "material": "Aluminum 6061-T6"})),
        ("set_mesh", json!({"element_size_mm": 4})),
        ("set_analysis", json!({"type": "steady_thermal", "compute": "cpu"})),
        ("add_temperature", json!({"faces": ["D.xmin"], "value": 20})),
        ("add_heat_flux", json!({"faces": ["D.xmax"], "value": 20000})),
    ] {
        call(&h, t, a);
    }
    let d = tempfile::tempdir().unwrap();
    let r = call(&h, "explore_outcomes", with(base(d.path()), json!({"mixes": [printed(), with(printed(), json!({"name": "alu", "material": "Aluminum 6061-T6"}))]})));
    assert_eq!(r["terms"]["goals"], json!(["mass", "cost", "temperature"]));
    assert!(row(&r, "alu")["temperature_c"].as_f64().unwrap() < row(&r, "petg")["temperature_c"].as_f64().unwrap(), "{r}");
}

fn batch(dir: &Path, name: &str, post: Value, more: Value) -> simcraft::batch::Outcome {
    let case = with(json!({"id": name, "solve": false, "steps": steps(), "post": [post]}), more);
    let p = dir.join(format!("{name}.json"));
    std::fs::write(&p, case.to_string()).unwrap();
    run(&Options { case: p, out: dir.join(format!("{name}-out")), root: dir.into(), gpu: false, scripts: false })
}

#[test]
fn a_batch_run_needs_one_valid_outcome() {
    let d = tempfile::tempdir().unwrap();
    let post = |mm: f64, sf: f64| json!({"op": "explore_outcomes", "iterations": 8, "mixes": [with(printed(), json!({"limits": {"displacement": [{"faces": [{"body": "Pad", "normal": [1, 0, 0]}], "max_mm": mm}]}})), with(milled(), json!({"limits": {"safety_factor": sf}}))]});
    let open = json!({"post": [post(1e-6, 1.0), {"op": "make_report"}], "checks": [{"name": "light", "quantity": "Lowest mass", "op": "<=", "value": 1}]});
    let (ok, again, bad) = std::thread::scope(|s| {
        let a = s.spawn(|| batch(d.path(), "a", post(1e-6, 1.0), open.clone()));
        let b = s.spawn(|| batch(d.path(), "bad", post(1e-6, 1e6), json!({})));
        let a = a.join().unwrap();
        (a, batch(d.path(), "a", post(1e-6, 1.0), open.clone()), b.join().unwrap())
    });
    assert_eq!((ok.exit_code, bad.exit_code), (0, 1), "{} {}", ok.result, bad.result);
    let same = |k: &str| assert_eq!(ok.result[k], again.result[k], "a resumed run gives the same {k}");
    ["checks", "post", "files", "warnings", "pass"].into_iter().for_each(same);
    let files: Vec<&str> = ok.result["files"].as_array().unwrap().iter().filter_map(|f| f.as_str()).collect();
    for f in ["a-outcomes/petg.stl", "a-outcomes/alu.stl", "a-outcomes/alu.density", "a-outcomes/outcomes.json"] {
        assert!(files.contains(&f) && d.path().join("a-out").join(f).is_file(), "{f} in {files:?}");
    }
    let html = std::fs::read_to_string(d.path().join("a-out/a-report.html")).unwrap();
    for w in ["★ alu", "must be at most", "Machine time [h]", "alu — Aluminum 6061-T6, milled", "Limits of alu", "are guesses", "removal cm3 min by material"] {
        assert!(html.contains(w), "{w}");
    }
    assert!(!html.contains("height mm per hour") || html.contains("SLS print"), "only rates in use");
    // nothing valid: still a readable report
    let bad_report = batch(d.path(), "none", post(1e-6, 1e6), json!({"post": [post(1e-6, 1e6), {"op": "make_report"}]}));
    assert!(bad_report.exit_code == 1 && d.path().join("none-out/none-report.html").is_file(), "{}", bad_report.result);
    let last = bad.result["checks"].as_array().unwrap().last().unwrap().clone();
    assert!(last["name"] == json!("at least one valid outcome") && last["pass"] == json!(false), "{last}");
}

/// Pictures of a finished shape need the surfaces that the optimiser cut.
#[test]
fn cut_faces_close_the_surface() {
    let c = block();
    let mesh = c.session.lock().unwrap().ensure_plain_mesh().unwrap();
    let keep: Vec<bool> = (0..mesh.elems.len()).map(|e| e % 3 > 0).collect();
    let mut part = simcraft::limits::finished_mesh(&mesh, &keep);
    part.add_cut_faces();
    // the volume from the surface: each face's centre times its normal
    let v: f64 = part
        .faces
        .iter()
        .map(|f| {
            let p = f.nodes.map(|n| part.nodes[n as usize]);
            let (a, b): ([f64; 3], [f64; 3]) = (std::array::from_fn(|k| p[2][k] - p[0][k]), std::array::from_fn(|k| p[3][k] - p[1][k]));
            let n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            (0..3).map(|k| f.center[k] * n[k]).sum::<f64>() / 6.0
        })
        .sum();
    assert!((v - part.elems.len() as f64 * 64.0).abs() < 1e-6 * v, "{v}");
}

/// Files of an earlier shape must not stand beside a new one of the same name.
#[test]
fn a_new_shape_takes_its_old_files_away() {
    let d = tempfile::tempdir().unwrap();
    let c = block();
    let a = with(base(d.path()), json!({"mixes": [printed()]}));
    call(&c, "explore_outcomes", with(a.clone(), json!({"step": true})));
    assert!(d.path().join("petg.step").is_file());
    call(&c, "explore_outcomes", with(a, json!({"volume_fraction": 0.7, "resume": false})));
    assert!(d.path().join("petg.stl").is_file() && !d.path().join("petg.step").exists());
}
