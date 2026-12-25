//! Warping of printed parts: layer by layer against exact strips, the bed, and the shape bent the other way.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(Value::Null)
}
fn fails(c: &Shared, a: Value) -> String {
    format!("{:#}", c.call("print_warp", &a).err().unwrap_or_else(|| panic!("accepted {a}")))
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == name).unwrap_or_else(|| panic!("no {name}: {v:#}"))["value"].as_f64().unwrap()
}
fn near(got: f64, want: f64, tol: f64) {
    assert!((got / want - 1.0).abs() <= tol, "{got} instead of {want}");
}
fn strip(size: [f64; 3], h: f64) -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "Strip", "min": [0, 0, 0], "size": size, "material": "PETG (printed)"}));
    call(&c, "set_mesh", json!({"element_size_mm": h}));
    c
}
/// PETG in the library.
const ALPHA: f64 = 6.0e-5;

/// Bending [1/mm] when a layer of thickness t shrinks by e onto a strip of thickness h, all of one stiffness
/// (Timoshenko, 1925).
fn bimetal(e: f64, t: f64, h: f64) -> f64 {
    let m = t / h;
    6.0 * e * (1.0 + m).powi(2) / ((t + h) * (3.0 * (1.0 + m).powi(2) + (1.0 + m) * (m * m + 1.0 / m)))
}

#[test]
fn two_layers_bend_like_a_bimetal_strip() {
    let c = strip([80.0, 4.0, 2.0], 1.0);
    let v = call(&c, "print_warp", json!({"bed": "free", "solid_c": 80, "chamber_c": 25}));
    let k = bimetal(ALPHA * 55.0, 1.0, 1.0);
    near(q(&v, "Corner lift"), k * (80.0f64.powi(2) + 4.0f64.powi(2)) / 8.0, 0.02);
    // the same lying on its side, printed along y
    let c = new_core();
    call(&c, "add_box", json!({"name": "Strip", "min": [0, 0, 0], "size": [80, 2, 4], "material": "PETG (printed)", "build_direction": "-y"}));
    call(&c, "set_mesh", json!({"element_size_mm": 1}));
    near(q(&call(&c, "print_warp", json!({"bed": "free", "solid_c": 80, "chamber_c": 25})), "Corner lift"), k * (6400.0 + 16.0) / 8.0, 0.02);
}

#[test]
fn many_layers_add_their_bends_up() {
    let c = strip([80.0, 4.0, 5.0], 1.0);
    let v = call(&c, "print_warp", json!({"bed": "free", "solid_c": 80, "chamber_c": 25}));
    let k: f64 = (1..5).map(|i| bimetal(ALPHA * 55.0, 1.0, i as f64)).sum();
    near(q(&v, "Corner lift"), k * 6400.0 / 8.0, 0.03);
}

/// On the bed: one layer only gets smaller; a flat plate stays nearly flat; a tall block lifts its corners.
#[test]
fn the_bed_holds_the_part_until_it_is_cold() {
    let c = strip([40.0, 10.0, 2.0], 2.0);
    let v = call(&c, "print_warp", json!({"solid_c": 80, "room_c": 20}));
    assert!(q(&v, "Corner lift") < 1e-4, "{v:#}");
    near(v["info"]["mass_kg"].as_f64().unwrap(), 800e-9 * 1270.0, 1e-6);
    near(q(&v, "Shrinkage along x"), 40.0 * ALPHA * 60.0, 0.001);

    let free = |bed: &str| q(&call(&strip([60.0, 10.0, 4.0], 1.0), "print_warp", json!({"bed": bed})), "Corner lift");
    assert!(free("held") < 0.5 * free("free"));

    let c = strip([60.0, 10.0, 12.0], 2.0);
    let v = call(&c, "print_warp", json!({}));
    let lift = q(&v, "Corner lift");
    assert!(lift > 0.01 && q(&v, "Pull of the bed") > 0.0, "{v:#}");
    let top = call(&c, "probe", json!({"point": [0, 5, 0]}));
    let mid = call(&c, "probe", json!({"point": [30, 5, 0]}));
    assert!(top["values"]["deformation_z"].as_f64().unwrap() > mid["values"]["deformation_z"].as_f64().unwrap(), "the ends lift: {top:#}");
    // a warm chamber helps, and a measured lift gives the factor
    assert!(q(&call(&c, "print_warp", json!({"chamber_c": 60, "bed_c": 80})), "Pull of the bed") < q(&v, "Pull of the bed"));
    let m = call(&c, "print_warp", json!({"measured_lift_mm": 2.0 * lift}));
    near(m["warp"]["scale_from_measurement"].as_f64().unwrap(), 2.0, 0.001);
    near(q(&call(&c, "print_warp", json!({"scale": 2})), "Corner lift"), 2.0 * lift, 0.001);
}

/// The file bent the other way: every point goes back to its place when the part warps.
#[test]
fn the_file_is_bent_the_other_way() {
    let dir = std::env::temp_dir().join(format!("sc-warp-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("bent.stl");
    let c = strip([60.0, 8.0, 8.0], 2.0);
    let v = call(&c, "print_warp", json!({"scale": 5, "export_path": file}));
    assert_eq!(v["warp"]["stl"], json!(file.to_string_lossy()));
    let stl = simcraft::geometry::load_stl(file.to_str().unwrap(), 1.0, [0.0; 3]).unwrap();
    for p in [[0.0, 0.0, 0.0], [60.0, 8.0, 0.0], [60.0, 0.0, 8.0], [30.0, 0.0, 8.0]] {
        let u = call(&c, "probe", json!({"point": p}))["values"].clone();
        let want: [f64; 3] = std::array::from_fn(|k| p[k] - u[["deformation_x", "deformation_y", "deformation_z"][k]].as_f64().unwrap());
        let d = stl.tris.iter().flatten().map(|v| (0..3).map(|k| (v[k] - want[k]).powi(2)).sum::<f64>().sqrt()).fold(f64::MAX, f64::min);
        assert!(d < 1e-3, "{p:?} is {d} mm off");
    }
    // an imported part keeps its own surface; long triangles are divided so that they can bend
    let c = new_core();
    call(&c, "import_stl", json!({"path": file, "name": "Part", "material": "PETG (printed)"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "print_warp", json!({"export_path": dir.join("again.stl")}));
    assert!(dir.join("again.stl").exists());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A hook hangs lower than where it joins the post: supports carry the undersides, whatever the size of the cells.
#[test]
fn overhangs_lie_on_supports() {
    let moved = |h: f64| {
        let c = strip([10.0, 10.0, 30.0], h);
        call(&c, "add_box", json!({"name": "Beam", "min": [10, 0, 20], "size": [20, 10, 10], "material": "PETG (printed)"}));
        call(&c, "add_box", json!({"name": "Hook", "min": [20, 0, 10], "size": [10, 10, 10], "material": "PETG (printed)"}));
        let v = call(&c, "print_warp", json!({}));
        assert!(v["warnings"].to_string().contains("support"), "{v:#}");
        q(&v, "Largest movement")
    };
    near(moved(2.0), moved(1.0), 0.15);
}

/// A case file writes the bent shape beside its results and checks the lift.
#[test]
fn the_example_passes() {
    let out = std::env::temp_dir().join(format!("sc-warp-case-{}", std::process::id()));
    let o = std::process::Command::new(env!("CARGO_BIN_EXE_simcraft")).args(["run", "examples/print_warping.yaml", "--out"]).arg(&out).output().unwrap();
    assert!(o.status.success(), "{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr));
    assert!(std::fs::read_dir(&out).unwrap().flatten().any(|f| f.file_name().to_string_lossy().ends_with("-bent.stl")));
    std::fs::remove_dir_all(&out).unwrap();
}

#[test]
fn it_says_what_it_cannot_do_and_that_it_is_approximate() {
    let c = strip([20.0, 10.0, 4.0], 2.0);
    assert!(call(&c, "print_warp", json!({}))["warnings"].to_string().contains("pproximate"));
    for (a, want) in [(json!({"bed": "glue"}), "held"), (json!({"solid_c": 10}), "solid_c"), (json!({"scale": 0}), "scale"), (json!({"measured_lift_mm": -1}), "measured_lift_mm")] {
        let e = fails(&c, a);
        assert!(e.contains(want), "{e}");
    }
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [20, 10, 4], "material": "Aluminum 6061-T6"}));
    assert!(fails(&c, json!({})).contains("solid_c"));
}

/// A part big enough for multigrid agrees with the direct solver on coarser cells, and finer cells change little, because the answer is extended
/// from the computed layers to the printed ones.
#[test]
fn large_parts_agree_with_small_ones() {
    let lift = |h: f64| {
        let t = std::time::Instant::now();
        let v = call(&strip([60.0, 24.0, 12.0], h), "print_warp", json!({}));
        println!("h {h}: lift {} pull {} in {:?}, {}", q(&v, "Corner lift"), q(&v, "Pull of the bed"), t.elapsed(), v["info"]["solver"]);
        (q(&v, "Corner lift"), v["info"]["solver"].to_string())
    };
    let (a, b) = (lift(2.0), lift(1.0));
    assert!(a.1.contains("direct") && b.1.contains("multigrid"));
    near(a.0, b.0, 0.1);
}
