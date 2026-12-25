//! Bending of circuit boards from uneven copper against layered-plate theory and a 3D solve.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::path::PathBuf;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(Value::Null)
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == name).unwrap_or_else(|| panic!("no {name}: {v:#}"))["value"].as_f64().unwrap()
}
fn near(got: f64, want: f64, tol: f64) {
    assert!((got / want - 1.0).abs() <= tol, "{got} instead of {want}");
}
/// A board of `size` mm with copper `t` mm thick; `pours`: (layer, x0, x1) over the full depth.
fn board(name: &str, size: [f64; 2], t: f64, pours: &[(&str, f64, f64)]) -> PathBuf {
    let zones: String = pours
        .iter()
        .map(|(l, a, b)| format!(r#"(zone (net 1) (layer "{l}") (filled_polygon (layer "{l}") (pts (xy {a} 0) (xy {b} 0) (xy {b} {h}) (xy {a} {h}))))"#, h = size[1]))
        .collect();
    let text = format!(
        r#"(kicad_pcb (version 20240108) (general (thickness 1.6)) (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (stackup (layer "F.Cu" (type "copper") (thickness {t})) (layer "dielectric 1" (type "core") (thickness {})) (layer "B.Cu" (type "copper") (thickness {t}))))
  (net 0 "") (net 1 "GND") (gr_rect (start 0 0) (end {} {}) (layer "Edge.Cuts") (width 0.1)) {zones})"#,
        1.6 - 2.0 * t, size[0], size[1]
    );
    let p = std::env::temp_dir().join(format!("sc-bend-{name}-{}.kicad_pcb", std::process::id()));
    std::fs::write(&p, text).unwrap();
    p
}
fn load(path: &PathBuf, material: &str, h: f64) -> Shared {
    let c = new_core();
    // copper's own Poisson ratio, so that the strip's formula holds for a plate too
    call(&c, "define_material", json!({"name": "Laminate", "based_on": "FR-4 (PCB laminate)", "youngs_modulus_gpa": 22, "poisson_ratio": 0.31, "thermal_expansion": 1.4e-5}));
    call(&c, "import_kicad", json!({"path": path, "material": material}));
    call(&c, "set_mesh", json!({"element_size_mm": h}));
    let _ = std::fs::remove_file(path);
    c
}
/// Bend of a two-layer plate [1/mm] with thicknesses t1, t2 and stiffnesses e1, e2 (Timoshenko, 1925).
fn bimetal(strain: f64, t1: f64, t2: f64, e1: f64, e2: f64) -> f64 {
    let (m, n) = (t1 / t2, e1 / e2);
    6.0 * strain * (1.0 + m).powi(2) / ((t1 + t2) * (3.0 * (1.0 + m).powi(2) + (1.0 + m * n) * (m * m + 1.0 / (m * n))))
}

#[test]
fn copper_on_one_side_bends_like_a_bimetal_plate() {
    for t in [0.035, 0.2] {
        let c = load(&board("one", [100.0, 60.0], t, &[("F.Cu", 0.0, 100.0)]), "Laminate", 0.8);
        let v = call(&c, "board_bending", json!({"from_c": 150, "to_c": 20}));
        let k = bimetal(3e-6 * 130.0, t, 1.6 - t, 115.0, 22.0);
        near(q(&v, "Out of flat"), k * (1e4 + 3.6e3) / 8.0, 0.01);
        near(q(&v, "Bow along x"), 100.0 * k * 100.0 / 8.0, 0.01);
        assert!(q(&v, "Twist") < 1e-6);
        // copper shrinks more than the laminate, so the edges come up on its side
        let z = |x: f64, y: f64| call(&c, "probe", json!({"point": [x, y, 0]}))["values"]["deformation_z"].as_f64().unwrap();
        assert!(z(0.0, 0.0) > z(50.0, 30.0));
    }
}

#[test]
fn even_copper_stays_flat_and_a_warm_side_bends_it() {
    let both = board("both", [80.0, 40.0], 0.035, &[("F.Cu", 0.0, 80.0), ("B.Cu", 0.0, 80.0)]);
    let c = load(&both, "Laminate", 0.8);
    assert!(q(&call(&c, "board_bending", json!({})), "Out of flat") < 1e-6);
    let bare = load(&board("bare", [80.0, 40.0], 0.035, &[]), "Laminate", 0.8);
    let v = call(&bare, "board_bending", json!({"from_c": 20, "to_c": 60, "top_minus_bottom_c": 10}));
    near(q(&v, "Out of flat"), 1.4e-5 * 10.0 / 1.6 * (6400.0 + 1600.0) / 8.0, 0.01);
}

/// Copper on the left half only, thick enough to be seen by a 3D mesh.
#[test]
fn half_covered_board_like_a_3d_solve() {
    let c = load(&board("half", [20.0, 8.0], 0.2, &[("F.Cu", 0.0, 10.0)]), "FR-4 (PCB laminate)", 0.4);
    call(&c, "board_bending", json!({"from_c": 150, "to_c": 20, "cell_mm": 0.4}));
    let s = new_core();
    for (n, x, z, d, m) in [("Core", 0.0, 0.0, [20.0, 4.0, 1.4], "FR-4 (PCB laminate)"), ("Cu", 0.0, 1.4, [10.0, 4.0, 0.2], "Copper C101"), ("Rest", 10.0, 1.4, [10.0, 4.0, 0.2], "FR-4 (PCB laminate)")] {
        call(&s, "add_box", json!({"name": n, "min": [x, 0, z], "size": d, "material": m}));
    }
    call(&s, "set_mesh", json!({"element_size_mm": 0.2}));
    call(&s, "set_analysis", json!({"type": "thermal_stress", "reference_temperature": 150}));
    call(&s, "add_temperature", json!({"faces": ["all"], "value": 20}));
    call(&s, "add_symmetry", json!({"faces": ["Core.ymin", "Cu.ymin", "Rest.ymin"]}));
    call(&s, "add_remote_displacement", json!({"faces": ["Core.xmin"], "x": 0, "z": 0, "ry": 0}));
    call(&s, "solve", json!({}));
    // three points of the lower face: whole-body movement drops out
    let bend = |c: &Shared, y: f64, x: [f64; 3]| {
        let z = x.map(|x| call(c, "probe", json!({"point": [x, y, 0]}))["values"]["deformation_z"].as_f64().unwrap());
        z[0] - 2.0 * z[1] + z[2]
    };
    // the board's middle line is y = 4; the 3D model is its half
    let (covered, bare, all) = ([0.0, 4.0, 8.0], [12.0, 16.0, 20.0], [0.0, 10.0, 20.0]);
    near(bend(&c, 4.0, covered), bend(&s, 0.0, covered), 0.05);
    near(bend(&c, 4.0, all), bend(&s, 0.0, all), 0.05);
    assert!(bend(&c, 4.0, bare).abs() < 0.05 * bend(&c, 4.0, covered).abs());
}

/// The board's own temperatures from a thermal solution, and what cannot be done.
#[test]
fn heat_from_a_solution_and_wrong_input() {
    let c = load(&board("heat", [40.0, 20.0], 0.035, &[("F.Cu", 0.0, 40.0)]), "FR-4 (PCB laminate)", 0.8);
    let e = format!("{:#}", c.call("board_bending", &json!({"temperatures": "solution"})).err().unwrap());
    assert!(e.contains("thermal"), "{e}");
    call(&c, "set_analysis", json!({"type": "steady_thermal"}));
    call(&c, "add_temperature", json!({"faces": ["all"], "value": 85}));
    call(&c, "solve", json!({}));
    let v = call(&c, "board_bending", json!({"temperatures": "solution", "from_c": 150}));
    let w = call(&c, "board_bending", json!({"from_c": 150, "to_c": 85}));
    near(q(&v, "Out of flat"), q(&w, "Out of flat"), 0.001);
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [10, 10, 2]}));
    assert!(format!("{:#}", c.call("board_bending", &json!({})).err().unwrap()).contains("import_kicad"));
}
