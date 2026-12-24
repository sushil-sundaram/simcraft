//! `simcraft run`: case files, selectors, checks, exit codes, fingerprints and the memory estimate.

use serde_json::{Value, json};
use simcraft::batch::{self, Options, match_face, resolve_faces};
use simcraft::mesh::PatchInfo;
use std::path::Path;
use std::process::Command;

fn beam(checks: Value) -> Value {
    json!({
        "id": "beam",
        "title": "Cantilever",
        "steps": [
            {"op": "add_box", "name": "Beam", "size": [100, 10, 10], "material": "Structural Steel"},
            {"op": "set_mesh", "element_size_mm": 2.5},
            {"op": "set_analysis", "type": "static_structural"},
            {"op": "add_fixed_support", "faces": [{"body": "Beam", "normal": [-1, 0, 0]}]},
            {"op": "add_force", "faces": [{"body": "Beam", "facing": [500, 5, 5], "min_area": 50, "exclude": [{"body": "Beam", "normal": [-1, 0, 0]}]}], "vector": [0, 0, -100]}
        ],
        "checks": checks
    })
}

fn opts(dir: &Path, case: &str) -> Options {
    Options { case: dir.join(case), out: dir.join("out"), root: dir.to_path_buf(), gpu: false, scripts: false }
}

/// Write the case, run it and return (exit code, result.json as written).
fn go(dir: &Path, case: &Value) -> (i32, Value) {
    std::fs::write(dir.join("case.json"), case.to_string()).unwrap();
    let o = batch::run(&opts(dir, "case.json"));
    let on_disk: Value = serde_json::from_str(&std::fs::read_to_string(dir.join("out/result.json")).unwrap()).unwrap();
    assert_eq!(on_disk["status"], o.result["status"]);
    (o.exit_code, on_disk)
}

fn defl(op: &str, value: f64) -> Value {
    json!([{"name": "tip", "field": "total_deformation", "stat": "max", "op": op, "value": value}])
}

fn face(name: &str, centroid: [f64; 3], normal: [f64; 3], area: f64) -> PatchInfo {
    PatchInfo { name: name.into(), area_mm2: area, centroid, normal, n_faces: 1 }
}

#[test]
fn selectors_match_like_run_fea() {
    let f = face("Lever.face3", [2.0, 0.0, 5.0], [-1.0, 0.0, 0.0], 40.0);
    for (sel, want) in [
        (json!({"body": "Lever"}), true),
        (json!({"body": "Lev"}), false),
        (json!({"normal": [-1, 0, 0]}), true),
        (json!({"normal": [-1, null, 0.04]}), true),
        (json!({"normal": [1, 0, 0]}), false),
        (json!({"centroid": [2.4, null, null]}), true),
        (json!({"centroid": [2.6, null, null]}), false),
        (json!({"centroid": [2.6, null, null], "tol": 1}), true),
        (json!({"min_area": 41}), false),
        (json!({"facing": [-50, 0, 5]}), true),
        (json!({"facing": [50, 0, 5]}), false),
        (json!({"away_from": [50, 0, 5]}), true),
    ] {
        assert_eq!(match_face(&f, &sel).unwrap(), want, "{sel}");
    }
    assert!(match_face(&f, &json!({"nromal": [-1, 0, 0]})).is_err(), "misspelt selector keys are errors");
    assert!(match_face(&f, &json!({"normal": [-1, 0]})).is_err());
}

#[test]
fn selectors_resolve_with_exclude_and_reject_empty_matches() {
    let fs = [face("A.f0", [0.0; 3], [1.0, 0.0, 0.0], 1.0), face("A.f1", [0.0; 3], [0.0, 1.0, 0.0], 1.0), face("B.f0", [0.0; 3], [1.0, 0.0, 0.0], 1.0)];
    let r = |v: Value| resolve_faces(v.as_array().unwrap(), &fs);
    assert_eq!(r(json!(["B.f0", {"body": "A", "exclude": [{"normal": [1, 0, 0]}]}, {"body": "A"}])).unwrap(), ["B.f0", "A.f1", "A.f0"]);
    assert!(r(json!([{"body": "C"}])).unwrap_err().to_string().contains("matched nothing"));
    assert!(r(json!([{"body": "A", "exclude": [{"body": "C"}]}])).unwrap_err().to_string().contains("exclude"));
}

#[test]
fn passes_fails_and_records_what_produced_the_result() {
    let d = tempfile::tempdir().unwrap();
    // PL³/3EI = 0.2 mm for E = 200 GPa
    let (code, r) = go(d.path(), &beam(json!([
        {"name": "tip", "field": "total_deformation", "stat": "max", "op": "<=", "value": 0.25},
        {"name": "steel", "field": "von_mises", "stat": "max", "material": "Structural Steel", "op": ">=", "value": 30}
    ])));
    assert_eq!((code, &r["status"], &r["pass"]), (0, &json!("pass"), &json!(true)), "{r}");
    let tip = r["checks"][0]["value"].as_f64().unwrap();
    assert!((tip - 0.2).abs() < 0.01, "tip {tip}");
    assert_eq!(r["simcraft"]["version"], env!("CARGO_PKG_VERSION"));
    assert!(r["simcraft"]["commit"].as_str().unwrap().len() >= 7);
    assert_eq!(r["compute"], "cpu");
    // warnings are about this model, not about other materials in the library
    assert_eq!(r["warnings"], json!([]));
    assert_eq!(r["seed"], 0);
    // SHA-256 of the case as `sha256sum` would print it
    use sha2::Digest;
    let want: String = sha2::Sha256::digest(std::fs::read(d.path().join("case.json")).unwrap()).iter().map(|b| format!("{b:02x}")).collect();
    assert_eq!(r["inputs"]["case.json"], json!(want));

    let (code, r) = go(d.path(), &beam(defl("<=", 0.1)));
    assert_eq!((code, &r["status"]), (1, &json!("fail")));
}

#[test]
fn identical_runs_give_identical_results() {
    let d = tempfile::tempdir().unwrap();
    let c = beam(defl("<=", 0.25));
    let (mut a, mut b) = (go(d.path(), &c).1, go(d.path(), &c).1);
    for r in [&mut a, &mut b] {
        r.as_object_mut().unwrap().remove("run").unwrap();
    }
    assert_eq!(a, b);
}

#[test]
fn an_error_never_leaves_an_old_pass_behind() {
    let d = tempfile::tempdir().unwrap();
    assert_eq!(go(d.path(), &beam(defl("<=", 0.25))).0, 0);
    for (why, bad) in [
        ("unknown tool", json!({"steps": [{"op": "fix", "faces": ["all"]}]})),
        ("missing file", json!({"steps": [{"op": "import_step", "path": "nope.step"}]})),
        ("no support", json!({"steps": [{"op": "add_box", "name": "B", "size": [10, 10, 10]}, {"op": "add_force", "faces": ["B.xmax"], "vector": [1, 0, 0]}]})),
        ("empty selector", json!({"steps": [{"op": "add_box", "name": "B", "size": [10, 10, 10]}, {"op": "add_fixed_support", "faces": [{"body": "Z"}]}]})),
        ("no steps", json!({"checks": []})),
        ("tag", json!({"steps": [{"op": "add_force", "tag": "lever press"}]})),
        ("value_from", json!({"steps": [{"op": "new_model"}], "checks": [{"field": "von_mises", "stat": "max", "op": "<=", "value_from": "a.b"}]})),
        ("operator", json!({"steps": [{"op": "new_model"}], "checks": [{"field": "von_mises", "stat": "max", "op": "<", "value": 1}]})),
        ("id", json!({"id": "../x", "steps": [{"op": "new_model"}]})),
        ("window tool", json!({"steps": [{"op": "screenshot_gui"}]})),
        ("overwrite", json!({"steps": [{"op": "add_box", "name": "B", "size": [10, 10, 10]}, {"op": "save_project", "path": "../case.json"}]})),
    ] {
        let (code, r) = go(d.path(), &bad);
        assert_eq!((code, &r["status"], &r["pass"]), (2, &json!("error"), &json!(false)), "{why}: {r}");
        assert!(!r["error"].as_str().unwrap().is_empty(), "{why}");
        println!("{why}: {}", r["error"]);
    }
    // unreadable case: the result still says so
    let o = batch::run(&opts(d.path(), "absent.json"));
    assert_eq!(o.exit_code, 2);
    std::fs::write(d.path().join("broken.json"), "{\"steps\": [").unwrap();
    assert_eq!(batch::run(&opts(d.path(), "broken.json")).exit_code, 2);
    // the case itself is safe when --out points at its own folder
    std::fs::write(d.path().join("result.json"), beam(defl("<=", 1.0)).to_string()).unwrap();
    let o = batch::run(&Options { out: d.path().to_path_buf(), ..opts(d.path(), "result.json") });
    assert_eq!(o.exit_code, 2);
    assert!(std::fs::read_to_string(d.path().join("result.json")).unwrap().contains("add_box"));
}

#[test]
fn checks_that_cannot_be_evaluated_fail() {
    let d = tempfile::tempdir().unwrap();
    let (code, r) = go(d.path(), &beam(json!([
        {"name": "field", "field": "von_misses", "stat": "max", "op": "<=", "value": 1e9},
        {"name": "material", "field": "von_mises", "stat": "max", "material": "Unobtainium", "op": "<=", "value": 1e9},
        {"name": "quantity", "quantity": "Nothing", "op": "<=", "value": 1e9},
        {"name": "convergence", "convergence": "max:von_mises", "op": "<=", "value": 1e9}
    ])));
    assert_eq!(code, 1);
    for c in r["checks"].as_array().unwrap() {
        assert_eq!(c["pass"], false, "{c}");
        assert!(c["error"].as_str().is_some_and(|e| !e.is_empty()), "{c}");
    }
}

#[test]
fn misspelt_keys_and_gpu_requests_are_reported() {
    let d = tempfile::tempdir().unwrap();
    let mut c = beam(defl("<=", 0.25));
    c["cheks"] = json!([]);
    c["steps"][2] = json!({"op": "set_analysis", "type": "static_structural", "compute": "gpu", "modez": 3});
    let (code, r) = go(d.path(), &c);
    assert_eq!(code, 0);
    let w = r["warnings"].to_string();
    for s in ["cheks", "modez", "--gpu"] {
        assert!(w.contains(s), "no warning about {s}: {w}");
    }
    assert!(r["mesh"]["solver"].as_str().unwrap().contains("CPU"), "{}", r["mesh"]);
}

#[test]
fn yaml_case_files_and_outputs() {
    let d = tempfile::tempdir().unwrap();
    // a STEP-free case that reads an input (STL) and writes several files
    let stl = d.path().join("in/cube.stl");
    std::fs::create_dir_all(stl.parent().unwrap()).unwrap();
    std::fs::write(&stl, cube_stl(20.0)).unwrap();
    std::fs::write(
        d.path().join("cube.yaml"),
        "title: Cube\nsteps:\n  - {op: import_stl, path: in/cube.stl, name: Cube}\n  - {op: set_mesh, element_size_mm: 4}\n  - op: add_fixed_support\n    faces: [{body: Cube, normal: [0, 0, -1]}]\n  - op: add_pressure\n    faces: [{body: Cube, normal: [0, 0, 1]}]\n    value_mpa: 1\npost:\n  - {op: export_vtk}\n  - {op: save_project, path: sub/cube.simcraft}\nchecks:\n  - {name: stress, field: von_mises, stat: min, op: '>=', value: 0.1}\nrender: [von_mises]\n",
    )
    .unwrap();
    let o = batch::run(&opts(d.path(), "cube.yaml"));
    assert_eq!(o.exit_code, 0, "{}", o.result);
    let r = &o.result;
    assert_eq!(r["id"], "cube");
    assert_eq!(r["files"], json!(["cube.vtk", "sub/cube.simcraft", "cube_von_mises.png"]));
    for f in r["files"].as_array().unwrap() {
        assert!(d.path().join("out").join(f.as_str().unwrap()).metadata().unwrap().len() > 100, "{f}");
    }
    assert!(r["inputs"]["in/cube.stl"].is_string() && r["inputs"]["cube.yaml"].is_string());

    // a project file brings the CAD it refers to along as an input
    let (code, r) = go(d.path(), &json!({"steps": [{"op": "open_project", "path": "out/sub/cube.simcraft"}], "checks": []}));
    assert_eq!(code, 0, "{r}");
    assert!(r["inputs"]["in/cube.stl"].is_string(), "{}", r["inputs"]);
}

#[test]
fn post_steps_quantities_convergence_and_modes() {
    let d = tempfile::tempdir().unwrap();
    let mut c = beam(json!([{"name": "life", "quantity": "Fatigue minimum life", "op": ">=", "value": 1000}]));
    c["post"] = json!([{"op": "fatigue_life", "loading": "zero_based", "design_life": 100000}]);
    let (code, r) = go(d.path(), &c);
    assert_eq!(code, 0, "{r}");

    let mut c = beam(json!([{"name": "converged", "convergence": "max:total_deformation", "op": "<=", "value": 10}]));
    c["steps"][1]["element_size_mm"] = json!(5);
    c["post"] = json!([{"op": "mesh_convergence", "responses": ["max:total_deformation"], "base_element_size_mm": 5}]);
    let (code, r) = go(d.path(), &c);
    assert_eq!(code, 0, "{r}");
    assert!(r["checks"][0]["value"].is_number());

    let mut c = beam(json!([]));
    c["steps"] = json!([c["steps"][0], c["steps"][1], c["steps"][3], {"op": "set_analysis", "type": "modal", "modes": 2}]);
    // first bending mode ≈ 0.162/L² √(EI/ρA)·… ≈ 815 Hz
    c["excitation_hz"] = json!([50, 100]);
    let (code, r) = go(d.path(), &c);
    assert_eq!(code, 0, "{r}");
    let f1 = r["modes"][0]["frequency_hz"].as_f64().unwrap();
    c["excitation_hz"] = json!(f1 * 1.1);
    assert_eq!(go(d.path(), &c).0, 1, "excited at resonance");
}

#[test]
fn seed_changes_the_sampled_designs_only_when_asked() {
    let d = tempfile::tempdir().unwrap();
    let study = |seed: Option<u64>| {
        let mut c = beam(json!([]));
        c["steps"][1]["element_size_mm"] = json!(5);
        c["solve"] = json!(false);
        c["post"] = json!([{"op": "run_parameter_study", "parameters": [{"target": "Beam.size.z", "min": 8, "max": 14}, {"target": "Beam.size.y", "min": 8, "max": 14}], "responses": ["mass"], "samples": 5}]);
        if let Some(s) = seed {
            c["seed"] = json!(s);
        }
        let (code, r) = go(d.path(), &c);
        assert_eq!(code, 0, "{r}");
        r["post"][0]["runs"].clone()
    };
    let base = study(None);
    assert!(base.as_array().is_some_and(|r| r.len() == 5), "{base}");
    assert_eq!(base, study(Some(0)));
    assert_ne!(base, study(Some(7)));
    assert_eq!(study(Some(7)), study(Some(7)));
}

#[test]
fn command_line_exit_codes() {
    let d = tempfile::tempdir().unwrap();
    let bin = env!("CARGO_BIN_EXE_simcraft");
    let run = |args: &[&str]| {
        let o = Command::new(bin).current_dir(d.path()).args(args).output().unwrap();
        (o.status.code().unwrap(), String::from_utf8_lossy(&o.stdout).to_string(), String::from_utf8_lossy(&o.stderr).to_string())
    };
    std::fs::write(d.path().join("ok.json"), beam(defl("<=", 0.25)).to_string()).unwrap();
    std::fs::write(d.path().join("bad.json"), beam(defl("<=", 0.05)).to_string()).unwrap();
    let (c, out, err) = run(&["run", "ok.json", "--out", "o"]);
    assert_eq!(c, 0, "{out}{err}");
    assert!(out.contains("PASS tip"));
    assert_eq!(run(&["run", "bad.json", "--out", "o"]).0, 1);
    for a in [&["run"][..], &["run", "ok.json"], &["run", "ok.json", "--out"], &["run", "ok.json", "bad.json", "--out", "o"], &["run", "ok.json", "--outt", "o"], &["run", "none.json", "--out", "o"], &["run", "ok.json", "--out", "o", "--root", "nowhere"]] {
        assert_eq!(run(a).0, 2, "{a:?}");
    }
    let (c, out, err) = run(&["run", "ok.json", "--estimate"]);
    assert_eq!(c, 0, "{err}");
    let e: Value = serde_json::from_str(&out).expect("only JSON on stdout");
    assert_eq!(e["elements"], 640);
    assert!(e["ram_gb"].as_f64().unwrap() > 0.0);
}

/// Binary STL of a cube with its corner at the origin.
fn cube_stl(a: f32) -> Vec<u8> {
    let mut out = vec![0u8; 80];
    out.extend(12u32.to_le_bytes());
    for ax in 0..3 {
        for side in [0.0, a] {
            let (b, c) = ((ax + 1) % 3, (ax + 2) % 3);
            let p = |u: f32, v: f32| {
                let mut q = [0f32; 3];
                (q[ax], q[b], q[c]) = (side, u, v);
                q
            };
            let mut quad = [p(0.0, 0.0), p(a, 0.0), p(a, a), p(0.0, a)];
            if side == 0.0 {
                quad.reverse();
            }
            let mut n = [0f32; 3];
            n[ax] = if side == 0.0 { -1.0 } else { 1.0 };
            for t in [[0, 1, 2], [0, 2, 3]] {
                for v in [n, quad[t[0]], quad[t[1]], quad[t[2]]] {
                    v.iter().for_each(|x| out.extend(x.to_le_bytes()));
                }
                out.extend([0, 0]);
            }
        }
    }
    out
}

/// Peak memory of a separate process must stay below its own estimate.
#[test]
fn memory_estimate_is_an_upper_bound() {
    let d = tempfile::tempdir().unwrap();
    let bin = env!("CARGO_BIN_EXE_simcraft");
    let block = |h: f64, kind: &str, loads: Value| {
        let mut steps = vec![json!({"op": "add_box", "name": "B", "size": [100, 50, 20]}), json!({"op": "set_mesh", "element_size_mm": h}), json!({"op": "set_analysis", "type": kind, "modes": 3})];
        steps.extend(loads.as_array().unwrap().clone());
        json!({"steps": steps})
    };
    let force = json!([{"op": "add_fixed_support", "faces": ["B.xmin"]}, {"op": "add_force", "faces": ["B.xmax"], "vector": [0, 0, -100]}]);
    let remote = json!([{"op": "add_fixed_support", "faces": ["B.xmin"]}, {"op": "add_remote_force", "faces": ["B.xmax"], "point": [110, 25, 10], "force": [0, 0, -100]}]);
    let heat = json!([{"op": "add_temperature", "faces": ["B.xmin"], "value": 20}, {"op": "add_heat_flux", "faces": ["B.xmax"], "value": 1000}]);
    for (name, case) in [
        ("direct", block(3.3, "static_structural", force.clone())),
        ("iterative", block(1.25, "static_structural", remote)),
        ("multigrid", block(0.8, "static_structural", force)),
        ("thermal", block(0.8, "steady_thermal", heat)),
        ("motor", json!({"steps": [{"op": "set_motor", "steps": 12}]})),
        ("modal", block(4.0, "modal", json!([{"op": "add_fixed_support", "faces": ["B.xmin"]}]))),
    ] {
        let f = format!("{name}.json");
        std::fs::write(d.path().join(&f), case.to_string()).unwrap();
        let est = Command::new(bin).current_dir(d.path()).args(["run", &f, "--estimate", "--gpu"]).output().unwrap();
        let e: Value = serde_json::from_slice(&est.stdout).unwrap();
        let o = Command::new(bin).current_dir(d.path()).args(["run", &f, "--out", name]).output().unwrap();
        assert!(o.status.success(), "{name}: {}", String::from_utf8_lossy(&o.stderr));
        let r: Value = serde_json::from_str(&std::fs::read_to_string(d.path().join(name).join("result.json")).unwrap()).unwrap();
        let need = e["ram_gb"].as_f64().unwrap();
        println!("{name}: estimate {need} GB, peak {} GB, GPU {} ({})", r["run"]["peak_memory_gb"], e["gpu_gb"], e["gpu_need"]);
        if let Some(peak) = r["run"]["peak_memory_gb"].as_f64() {
            assert!(peak <= need, "{name}: peak {peak} GB above the estimate {need} GB");
        }
        if name == "iterative" {
            assert_eq!(e["gpu_need"], "1G");
        }
    }
}

/// The generative-design example of the user guide, as shipped.
#[test]
fn the_gen_design_example_passes_its_own_checks() {
    let d = tempfile::tempdir().unwrap();
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let o = batch::run(&Options { case: root.join("examples/gen_design.yaml"), out: d.path().to_path_buf(), root: root.to_path_buf(), gpu: false, scripts: false });
    assert_eq!(o.exit_code, 0, "{}", o.result);
    assert_eq!(o.result["warnings"], json!([]));
    assert_eq!(o.result["post"][0]["regions"].as_array().unwrap().len(), 3);
}

#[test]
fn keep_faces_take_selectors_and_warnings_reach_the_result() {
    let d = tempfile::tempdir().unwrap();
    let mut case = beam(json!([]));
    case["solve"] = json!(false);
    case["post"] = json!([{"op": "topology_optimize", "iterations": 5, "keep_faces": [{"body": "Beam", "normal": [0, 0, 1]}], "repeat": {"axis": "x", "center": [0, 5, 5], "count": 3}}]);
    let (code, r) = go(d.path(), &case);
    assert_eq!(code, 0, "{r}");
    assert_eq!(r["post"][0]["regions"][0]["name"], "Beam.zmax");
    assert!(r["warnings"].to_string().contains("within an element"), "{r}");
}
