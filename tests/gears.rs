//! Gears and bearings against published examples, and tooth stress against a 3D solve.

use serde_json::{Value, json};
use simcraft::gears::{Gear, Pair, pressure};
use simcraft::material::library;
use simcraft::session::{Shared, new_core};
use std::f64::consts::PI;

const REFERENCE: [(u32, f64, f64, f64); 11] = [(20, 0.0, 10.152, 2.848), (12, 0.0, 6.157, 3.473), (12, 0.4, 6.677, 2.728), (20, 0.4, 10.622, 2.518), (40, 0.0, 20.149, 2.530),
    // solved after the formula was settled
    (15, 0.2, 7.95, 2.877), (17, 0.0, 8.75, 3.096), (25, 0.6, 13.5, 2.573), (30, -0.2, 15.0, 2.833), (60, 0.3, 30.6, 2.571), (100, 0.0, 50.3, 2.596)];

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(Value::Null)
}
fn refused(a: Value) -> String {
    format!("{:#}", new_core().call("design_gears", &a).err().unwrap_or_else(|| panic!("accepted {a}")))
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == name).unwrap_or_else(|| panic!("no {name}: {v:#}"))["value"].as_f64().unwrap()
}
fn near(got: f64, want: f64, tol: f64) {
    assert!((got / want - 1.0).abs() <= tol, "{got} instead of {want}");
}

/// Budynas & Nisbett, Shigley's Mechanical Engineering Design, examples 14-3 and 14-4 (metric edition).
#[test]
fn contact_pressure_matches_the_textbook() {
    let of = |e: f64, nu: f64| simcraft::material::Material { youngs_modulus_gpa: e, poisson_ratio: nu, ..library()[0].clone() };
    let (steel, iron) = (of(207.0, 0.292), of(100.0, 0.211));
    let a = 20f64.to_radians();
    near(pressure(1.5 * 1700.0, 38.0, [24.0, 75.0], a, [&steel, &iron]), 511.5, 0.01);
    // 17 and 52 teeth, 0.4 teeth per mm; the factors on the load are the book's
    let s = of(206.8, 0.3);
    near(pressure(744.67 * 1.377 * 1.4708 * 1.22, 38.1, [21.25, 65.0], a, [&s, &s]), 585.3, 0.01);
}

/// The book's geometry factors for these teeth are 0.30 and 0.40, read from a chart: stress = force / (width × module × J).
/// The chart is for teeth cut by a sharper tool, so this only guards against a gross error; the solves below judge the teeth.
#[test]
fn root_stress_is_near_the_textbook_chart() {
    let p = Pair::new(2.5, [17, 52], [0.0; 2]);
    for (first, g, j) in [(true, p.a, 0.30), (false, p.b, 0.40)] {
        near(g.root_stress(p.outer_single(first)), 1.0 / j, 0.20);
    }
    // by hand: (√(23.75² − 19.968²) + √(67.5² − 61.080²) − 86.25 sin 20°) / (2.5 π cos 20°)
    near(p.contact_ratio(), 1.638, 0.001);
    assert!((p.distance - 86.25).abs() < 1e-9 && (p.a.tip() - 23.75).abs() < 1e-9 && (p.a.root() - 18.125).abs() < 1e-9);
}

/// A separate 2D solve on a mesh that follows the tooth (nine-node elements, settled to 0.1 %), load 1 N along the line of
/// action: teeth, shift, radius of the load [modules], highest pull × module × width / tangential force.
#[test]
fn root_stress_agrees_with_a_fine_2d_solve() {
    for (z, shift, at, want) in REFERENCE {
        let g = Gear { z, module: 1.0, shift, cut: 0.0 };
        let got = g.root_stress(at);
        eprintln!("{z} teeth, shift {shift}: {got:.3} against {want} ({:+.1} %)", 100.0 * (got / want - 1.0));
        assert!((got / want - 1.0).abs() < 0.10);
    }
}

/// One tooth with a piece of the rim, as wide as a whole gear would hold it; it points along y.
fn tooth_stl(g: Gear, t: f64) -> String {
    let (z, m, half) = (g.z, g.module, g.outline(60));
    let deep = g.root() - 3.0 * m;
    // right side from below upwards; the tooth points along y
    // the rim reaches past the gap on both sides, as in a whole gear
    let (gap, wide) = (PI / z as f64, 1.6 * m);
    let mut side: Vec<[f64; 2]> = vec![[g.root() * gap.sin() + wide, deep], [g.root() * gap.sin() + wide, g.root() * gap.cos()]];
    side.extend(half.iter().map(|p| [p[0] * p[1].sin(), p[0] * p[1].cos()]));
    side.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-6);
    let mut stl = String::from("solid t\n");
    let mut tri = |p: [[f64; 3]; 3]| {
        stl += "facet normal 0 0 0\nouter loop\n";
        p.iter().for_each(|p| stl += &format!("vertex {} {} {}\n", p[0], p[1], p[2]));
        stl += "endloop\nendfacet\n";
    };
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        tri([a, b, c]);
        tri([a, c, d]);
    };
    for w in side.windows(2) {
        let ([x0, y0], [x1, y1]) = (w[0], w[1]);
        quad([-x0, y0, t], [x0, y0, t], [x1, y1, t], [-x1, y1, t]);
        quad([-x1, y1, 0.0], [x1, y1, 0.0], [x0, y0, 0.0], [-x0, y0, 0.0]);
        quad([x0, y0, 0.0], [x1, y1, 0.0], [x1, y1, t], [x0, y0, t]);
        quad([-x0, y0, t], [-x1, y1, t], [-x1, y1, 0.0], [-x0, y0, 0.0]);
    }
    let ([x0, y0], [x1, y1]) = (side[0], side[side.len() - 1]);
    quad([-x0, y0, 0.0], [x0, y0, 0.0], [x0, y0, t], [-x0, y0, t]);
    quad([-x1, y1, t], [x1, y1, t], [x1, y1, 0.0], [-x1, y1, 0.0]);
    stl += "endsolid t\n";
    stl
}

/// A tooth cut free with a block of its rim, pushed along the line of action where it carries alone, solved in 3D.
#[test]
fn root_stress_agrees_with_a_3d_solve() {
    for (z, mate, shift, h) in [(20u32, 40u32, 0.0, 0.45), (12, 40, 0.4, 0.45)] {
        let m = 10.0;
        let pair = Pair::new(m, [z, mate], [shift, 0.0]);
        let (g, t) = (pair.a, 4.0);
        let half = g.outline(60);
        let stl = tooth_stl(g, t);
        let path = std::env::temp_dir().join(format!("simcraft-tooth-{z}-{}.stl", std::process::id()));
        std::fs::write(&path, stl).unwrap();

        let c = new_core();
        call(&c, "import_stl", json!({"path": path, "name": "Tooth"}));
        call(&c, "set_material", json!({"material": "Structural Steel"}));
        // a small roller where the load acts, on the right flank
        let r = pair.outer_single(true);
        let a = half.windows(2).find(|w| w[1][0] >= r).map(|w| w[0][1] + (w[1][1] - w[0][1]) * (r - w[0][0]) / (w[1][0] - w[0][0])).unwrap();
        let at = [r * a.sin(), r * a.cos()];
        call(&c, "add_cylinder", json!({"name": "Roller", "base": [at[0], at[1], 0.0], "axis": "z", "radius": 0.12 * m, "height": t, "material": "Structural Steel"}));
        call(&c, "set_mesh", json!({"element_size_mm": h}));
        let faces = call(&c, "list_faces", json!({})).to_string();
        call(&c, "add_fixed_support", json!({"faces": ["bbox.ymin"]}));
        // the flank's normal: its slope against the tooth's axis is the pressure angle there less the half tooth
        let slope = (g.base() / r).acos() - a;
        let normal = 1000.0;
        assert!(faces.contains("Roller"), "{faces}");
        call(&c, "add_force", json!({"faces": ["Roller.side"], "vector": [-normal * slope.cos(), -normal * slope.sin(), 0.0]}));
        call(&c, "solve", json!({}));
        let _ = std::fs::remove_file(&path);
        // the highest pull along the fillet, half way through the thickness
        let end = half.iter().position(|p| p[0] > g.root() + 0.9 * m).unwrap();
        let along: Vec<f64> = half[1..end].iter().map(|p| {
            let x = p[0] - 0.02 * m;
            let v = call(&c, "probe", json!({"point": [x * p[1].sin(), x * p[1].cos(), t / 2.0]}));
            v["values"]["max_principal"].as_f64().or(v["max_principal"].as_f64()).unwrap_or_else(|| panic!("{v:#}"))
        }).collect();
        // single nodes of a voxel mesh stick out: the middle one of five neighbours counts
        let pull = along.windows(5).map(|w| { let mut w = w.to_vec(); w.sort_by(f64::total_cmp); w[2] }).fold(0.0, f64::max);
        let want = normal * 20f64.to_radians().cos() / (t * m) * g.root_stress(r);
        eprintln!("{z} teeth, shift {shift}: 3D {pull:.2} MPa, formula {want:.2} MPa ({:+.1} %)", 100.0 * (want / pull - 1.0));
        near(want, pull, 0.10);
    }
}

#[test]
fn a_pair_goes_through_the_tools() {
    let c = new_core();
    let v = call(&c, "design_gears", json!({"module": 1.0, "teeth": [18, 54], "width": 8, "materials": ["Structural Steel"], "torque": 6, "speed_rpm": 60, "load_factor": 1.25}));
    near(q(&v, "Ratio"), 3.0, 1e-9);
    near(q(&v, "Centre distance"), 36.0, 1e-9);
    let e = q(&v, "Efficiency");
    assert!(e > 97.0 && e < 99.9, "{e}");
    near(q(&v, "Input torque"), 2.0 / (e / 100.0), 1e-4);
    near(q(&v, "Force on the teeth"), 2000.0 / 9.0, 1e-4);
    assert!(q(&v, "Lowest bending safety") > 0.5 && q(&v, "Lowest contact safety") > 0.05);
    // twice the width halves the root stress
    let w = call(&c, "design_gears", json!({"module": 1.0, "teeth": [18, 54], "width": 16, "materials": ["Structural Steel"], "torque": 6, "load_factor": 1.25}));
    near(q(&w, "Root stress of the pinion") * 2.0, q(&v, "Root stress of the pinion"), 1e-4);
    // printed gears are marked, and few teeth are undercut
    let p = call(&c, "design_gears", json!({"module": 1.5, "teeth": [10, 40], "width": 10, "materials": ["PETG (printed)"], "torque": 1}));
    let says = |w: &str| p["warnings"].as_array().unwrap().iter().any(|x| x.as_str().unwrap().contains(w));
    assert!(says("approximate") && says("undercut") && says("contact_limit_mpa"), "{p:#}");
    let s = call(&c, "design_gears", json!({"module": 1.5, "teeth": [10, 40], "shift": [0.5, -0.2], "width": 10, "materials": ["PETG (printed)"], "torque": 1}));
    assert!(!s["warnings"].to_string().contains("undercut"), "{s:#}");
    for (a, word) in [
        (json!({"module": 1, "teeth": [18], "width": 8, "materials": ["Structural Steel"], "torque": 6}), "two numbers"),
        (json!({"module": 1, "teeth": [18, 54], "width": 8, "materials": ["Structural Steel"]}), "torque"),
        (json!({"module": 1, "teeth": [18, 54], "width": 8, "torque": 6}), "materials"),
        (json!({"module": 0, "teeth": [18, 54], "width": 8, "materials": ["Structural Steel"], "torque": 6}), "module"),
        (json!({"modul": 1, "teeth": [18, 54]}), "modul"),
        (json!({"module": 1, "teeth": [18, 54], "width": 8, "materials": ["Unobtainium"], "torque": 6}), "Unobtainium"),
        (json!({"module": 1, "teeth": [18, 54], "width": 8, "materials": ["Structural Steel"], "torque": 6, "bore": [17]}), "bore"),
    ] {
        let e = refused(a);
        assert!(e.contains(word), "{e}");
    }
}

#[test]
fn a_planetary_stage_adds_up() {
    let c = new_core();
    let a = json!({"type": "planetary", "module": 1, "teeth": [12, 18], "planets": 3, "width": 10, "materials": ["Structural Steel"], "torque": 10, "speed_rpm": 30});
    let v = call(&c, "design_gears", a.clone());
    // ring 48: ratio 1 + 48 / 12
    near(q(&v, "Ratio"), 5.0, 1e-9);
    near(q(&v, "Planet circle radius"), 15.0, 1e-9);
    // sun torque 2 N·m on a radius of 6 mm, three planets that share it 5 % unevenly
    near(q(&v, "Force on the teeth"), 2000.0 / 6.0 / 3.0 * 1.05, 1e-4);
    assert_eq!(v["parts"][2]["teeth"], 48);
    let e = q(&v, "Efficiency");
    assert!(e > 96.0 && e < 99.9, "{e}");
    let bad = |k: &str, x: Value| {
        let mut b = a.clone();
        b[k] = x;
        refused(b)
    };
    assert!(bad("planets", json!(7)).contains("evenly"));
    assert!(bad("planets", json!(5)).contains("touch"));
}

#[test]
fn a_bought_gearbox_is_judged_by_its_datasheet() {
    let c = new_core();
    let v = call(&c, "design_gears", json!({"type": "bought", "ratio": 50, "rated_torque": 5, "peak_torque": 18, "efficiency_pct": 75, "rated_life_h": 7000, "rated_speed_rpm": 2000, "max_input_rpm": 1500,
        "cycle": [{"seconds": 1, "torque": 9, "speed_rpm": 20}, {"seconds": 3, "torque": 3, "speed_rpm": 40}]}));
    // cube mean over the turns made: 20 of 140 turns at 9 N·m
    let mean = ((20.0 * 729.0 + 120.0 * 27.0) / 140.0f64).cbrt();
    near(q(&v, "Mean torque"), mean, 1e-4);
    near(q(&v, "Reserve at peak torque"), 2.0, 1e-9);
    near(q(&v, "Life"), 7000.0 * (5.0 / mean).powi(3) * 2000.0 / (35.0 * 50.0), 1e-3);
    assert!(v["warnings"].to_string().contains("1500 rpm") && v["warnings"].to_string().contains("rated"), "{v:#}");
}

/// JTEKT (Koyo), applied calculation examples 1, 2 and 6 for the bearings 6308 and 6309.
#[test]
fn bearing_life_matches_the_makers_examples() {
    let c = new_core();
    let b = |a: Value| call(&c, "bearing_life", a);
    let v = b(json!({"dynamic_rating_kn": 50.9, "static_rating_kn": 24.0, "f0": 13.2, "radial_n": 3500, "axial_n": 1000, "speed_rpm": 800}));
    near(q(&v, "Equivalent load"), 3780.0, 0.003);
    near(q(&v, "Life"), 50_900.0, 0.01);
    let v = b(json!({"dynamic_rating_kn": 58.7, "static_rating_kn": 29.5, "f0": 13.3, "radial_n": 4000, "axial_n": 2400, "speed_rpm": 1000}));
    near(q(&v, "Equivalent load"), 0.56 * 4000.0 + 1.54 * 2400.0, 0.004);
    // no axial load; 96 % reliability keeps 0.55 of the life
    let one = b(json!({"dynamic_rating_kn": 50.9, "static_rating_kn": 24.0, "radial_n": 3500, "speed_rpm": 800}));
    near(q(&one, "Life"), (50.9f64 / 3.5).powi(3) * 1e6 / 48_000.0, 1e-4);
    let sure = b(json!({"dynamic_rating_kn": 50.9, "static_rating_kn": 24.0, "radial_n": 3500, "speed_rpm": 800, "reliability_pct": 96}));
    near(q(&sure, "Life") / q(&one, "Life"), 0.55, 1e-4);
    // a quarter turn to and fro rolls half a turn
    let swing = b(json!({"dynamic_rating_kn": 50.9, "static_rating_kn": 24.0, "radial_n": 3500, "speed_rpm": 800, "swing_deg": 90}));
    near(q(&swing, "Life") / q(&one, "Life"), 2.0, 1e-4);
    // standing still only the static rating counts
    let still = b(json!({"dynamic_rating_kn": 5, "static_rating_kn": 2, "radial_n": 3000}));
    near(q(&still, "Static safety"), 2.0 / 3.0, 1e-4);
    assert!(still["warnings"].to_string().contains("dents"));
    let e = format!("{:#}", c.call("bearing_life", &json!({"type": "roller", "dynamic_rating_kn": 5, "static_rating_kn": 2, "axial_n": 10})).err().unwrap());
    assert!(e.contains("catalogue"), "{e}");
}

#[test]
fn printable_gears_mesh_as_solids() {
    let c = new_core();
    let dir = std::env::temp_dir().join(format!("simcraft-gears-{}", std::process::id()));
    call(&c, "design_gears", json!({"type": "planetary", "module": 2, "teeth": [12, 18], "planets": 3, "width": 6, "bore": [5, 8], "materials": ["PETG (printed)"], "torque": 1, "stl_folder": dir}));
    for (n, r) in [("sun", 14.0), ("planet", 20.0), ("ring", 56.5)] {
        let s = std::fs::read_to_string(dir.join(format!("{n}.stl"))).unwrap();
        let p: Vec<[f64; 3]> = s.lines().filter_map(|l| l.strip_prefix("vertex ")).map(|l| { let v: Vec<f64> = l.split(' ').map(|x| x.parse().unwrap()).collect(); [v[0], v[1], v[2]] }).collect();
        near(p.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max), r, 1e-4);
        // closed: every edge is used once in each direction
        let key = |p: [f64; 3]| p.map(|v| (v * 1e5).round() as i64);
        let mut edges = std::collections::HashMap::new();
        for t in p.chunks(3).filter(|t| key(t[0]) != key(t[1]) && key(t[1]) != key(t[2]) && key(t[2]) != key(t[0])) {
            for k in 0..3 {
                *edges.entry((key(t[k]), key(t[(k + 1) % 3]))).or_insert(0) += 1;
            }
        }
        assert!(edges.iter().all(|((a, b), n)| edges.get(&(*b, *a)) == Some(n)), "{n} is not closed");
        let volume: f64 = p.chunks(3).map(|t| (t[0][0] * (t[1][1] * t[2][2] - t[1][2] * t[2][1]) - t[0][1] * (t[1][0] * t[2][2] - t[1][2] * t[2][0]) + t[0][2] * (t[1][0] * t[2][1] - t[1][1] * t[2][0])) / 6.0).sum();
        assert!(volume > 0.0, "{n}: {volume}");
        if n == "sun" {
            assert!(volume < PI * 14.0 * 14.0 * 6.0 && volume > PI * 9.5 * 9.5 * 6.0 - PI * 2.5 * 2.5 * 6.0);
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    // teeth of a plain gear are as wide as the gaps on the pitch circle
    let g = Gear { z: 30, module: 2.0, shift: 0.0, cut: 0.0 };
    let o = g.outline(400);
    let w = o.windows(2).find(|w| w[1][0] >= 30.0).unwrap()[1];
    near(w[1], PI / 60.0, 0.01);
}

/// At this mesh size two cells of the tooth's fillet used to be sound at their corners but inside out within, and the solver
/// gave up on a part that is held well.
#[test]
fn a_tooth_solves_at_an_awkward_mesh_size() {
    let c = new_core();
    let path = std::env::temp_dir().join(format!("simcraft-awkward-{}.stl", std::process::id()));
    std::fs::write(&path, tooth_stl(Pair::new(10.0, [20, 40], [0.0; 2]).a, 4.0)).unwrap();
    call(&c, "import_stl", json!({"path": path, "name": "Tooth"}));
    let _ = std::fs::remove_file(&path);
    call(&c, "set_material", json!({"material": "Structural Steel"}));
    call(&c, "set_mesh", json!({"element_size_mm": 0.6}));
    call(&c, "add_fixed_support", json!({"faces": ["bbox.ymin"]}));
    call(&c, "add_force", json!({"faces": ["bbox.ymax"], "vector": [-900.0, -400.0, 0.0]}));
    call(&c, "solve", json!({}));
}

#[test]
fn a_case_file_checks_gears_without_a_model() {
    let dir = std::env::temp_dir().join(format!("simcraft-gearcase-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let case = |limit: f64| json!({"id": "gears", "steps": [], "solve": false, "post": [
        {"op": "design_gears", "module": 1, "teeth": [18, 54], "width": 8, "materials": ["Structural Steel"], "torque": 2, "stl_folder": "shapes"},
        {"op": "bearing_life", "dynamic_rating_kn": 5, "static_rating_kn": 2.5, "radial_n": 200, "speed_rpm": 60}],
        "checks": [{"name": "teeth", "quantity": "Lowest bending safety", "op": ">=", "value": limit}, {"name": "bearing", "quantity": "Life", "op": ">=", "value": 1000}]});
    for (limit, code) in [(0.5, 0), (50.0, 1)] {
        let file = dir.join("case.json");
        std::fs::write(&file, case(limit).to_string()).unwrap();
        let o = std::process::Command::new(env!("CARGO_BIN_EXE_simcraft")).arg("run").arg(&file).arg("--out").arg(dir.join("out")).output().unwrap();
        assert_eq!(o.status.code(), Some(code), "{}\n{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr));
    }
    assert!(dir.join("out/shapes/pinion.stl").exists());
    let _ = std::fs::remove_dir_all(&dir);
}
