//! Keep and keep-out regions, starting shape and symmetry in topology optimisation.

use serde_json::{Value, json};
use simcraft::geometry::{Axis, Shape, V3, load_stl};
use simcraft::session::{Shared, new_core};
use std::path::{Path, PathBuf};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn err(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should fail")))
}

/// 60 × 30 × 30 block at 3 mm, held at x = 0 and pushed down at x = 60.
fn block() -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "D", "size": [60, 30, 30], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    call(&c, "add_force", json!({"faces": ["D.xmax"], "vector": [0, 0, -500]}));
    c
}

struct Shapes {
    dir: tempfile::TempDir,
}
impl Shapes {
    fn new() -> Self {
        Self { dir: tempfile::tempdir().unwrap() }
    }
    fn path(&self) -> PathBuf {
        self.dir.path().join("out.stl")
    }
    fn run(&self, c: &Shared, mut a: Value) -> Value {
        a["export_path"] = json!(self.path().to_string_lossy());
        if a.get("iterations").is_none() {
            a["iterations"] = json!(12);
        }
        call(c, "topology_optimize", a)
    }
}

/// Whether points are inside the exported shape, judged from the file alone.
fn inside(stl: &Path, pts: &[V3]) -> Vec<bool> {
    let d = load_stl(&stl.to_string_lossy(), 1.0, [0.0; 3]).unwrap();
    pts.iter().map(|p| d.x_crossings(p[1] + 1.1e-4, p[2] + 0.7e-4).iter().filter(|&&x| x < p[0]).count() % 2 == 1).collect()
}
fn cloud(lo: V3, hi: V3, step: f64) -> Vec<V3> {
    let n = |k: usize| ((hi[k] - lo[k]) / step).round() as usize;
    let mut v = vec![];
    for i in 0..n(0) {
        for j in 0..n(1) {
            for k in 0..n(2) {
                v.push([lo[0] + (i as f64 + 0.5) * step, lo[1] + (j as f64 + 0.5) * step, lo[2] + (k as f64 + 0.5) * step]);
            }
        }
    }
    v
}
fn quantity(r: &Value, name: &str) -> f64 {
    r["quantities"].as_array().unwrap().iter().find(|q| q["name"] == name).unwrap_or_else(|| panic!("no {name}"))["value"].as_f64().unwrap()
}

#[test]
fn keep_stays_solid_and_keep_out_with_clearance_stays_empty() {
    let (c, s) = (block(), Shapes::new());
    call(&c, "add_box", json!({"name": "Boss", "min": [27, 0, 24], "size": [6, 6, 6], "role": "keep"}));
    call(&c, "add_cylinder", json!({"name": "Shaft", "base": [31, 0, 13], "axis": "y", "radius": 4, "height": 30, "role": "keep_out", "clearance_mm": 2}));
    let r = s.run(&c, json!({"volume_fraction": 0.3}));
    assert!(inside(&s.path(), &cloud([27.0, 0.0, 24.0], [33.0, 6.0, 30.0], 1.0)).iter().all(|&i| i), "the boss has holes");
    // independent of the element rule: no point within 4 + 2 mm of the axis is solid
    let near: Vec<V3> = cloud([24.0, 0.0, 6.0], [38.0, 30.0, 20.0], 0.5).into_iter().filter(|p| (p[0] - 31.0).hypot(p[2] - 13.0) < 6.0).collect();
    assert!(near.len() > 5000);
    assert!(!inside(&s.path(), &near).iter().any(|&i| i), "material inside the clearance");
    for g in r["regions"].as_array().unwrap() {
        assert_eq!(g["respected"], true, "{g}");
    }
    assert_eq!(quantity(&r, "Regions not respected"), 0.0);
    // mass: the volume of the exported shape times the density
    let kept = inside(&s.path(), &cloud([0.0; 3], [60.0, 30.0, 30.0], 3.0)).iter().filter(|&&i| i).count() as f64;
    let rho = 2700.0;
    assert!((quantity(&r, "Mass of the kept shape") / (kept * 27e-9 * rho) - 1.0).abs() < 0.01, "{r}");
}

#[test]
fn the_default_role_changes_nothing() {
    // two identical runs, one through the default role written out
    let (a, b, s) = (block(), block(), Shapes::new());
    call(&b, "edit_body", json!({"name": "D", "role": "design"}));
    let ra = s.run(&a, json!({"volume_fraction": 0.3}));
    let rb = s.run(&b, json!({"volume_fraction": 0.3}));
    assert_eq!(ra["history"], rb["history"]);
    assert!(ra.get("regions").is_none());
}

#[test]
fn elements_touching_a_keep_out_match_exact_distance() {
    let c = block();
    let mesh = c.session.lock().unwrap().ensure_plain_mesh().unwrap();
    let centers: Vec<V3> = mesh.elem_cell.iter().map(|c| std::array::from_fn(|k| mesh.origin[k] + (c[k] as f64 + 0.5) * mesh.h)).collect();
    // the same box as a shape and as triangles
    let (lo, size) = ([10.0, 7.0, 4.0], [17.0, 11.0, 13.0]);
    let bx = Shape::Box { min: lo, size };
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("b.stl");
    box_stl(&p, lo, size);
    let tri = Shape::Stl { path: String::new(), scale: 1.0, offset: [0.0; 3], data: Some(std::sync::Arc::new(load_stl(&p.to_string_lossy(), 1.0, [0.0; 3]).unwrap())) };
    let cyl = Shape::Cylinder { base: [30.0, 15.0, 2.0], axis: Axis::Z, radius: 7.0, height: 20.0 };
    for half in [0.0, 1.5, 3.2] {
        let want: Vec<bool> = centers.iter().map(|q| (0..3).all(|k| q[k] + half > lo[k] && q[k] - half < lo[k] + size[k])).collect();
        assert_eq!(simcraft::design::elements_meeting(&mesh, &centers, &bx, half), want, "box {half}");
        assert_eq!(simcraft::design::elements_meeting(&mesh, &centers, &tri, half), want, "triangles {half}");
        // brute force: some point of a fine grid over the element's box is in the cylinder
        let got = simcraft::design::elements_meeting(&mesh, &centers, &cyl, half);
        for (q, g) in centers.iter().zip(got) {
            let hit = if half == 0.0 { cyl.contains(*q) } else { cloud(q.map(|v| v - half), q.map(|v| v + half), half / 6.0).iter().any(|p| cyl.contains(*p)) };
            assert!(g || !hit, "missed an element at {q:?}, half {half}");
        }
    }
}

fn box_stl(p: &Path, lo: V3, size: V3) {
    let v = |i: usize| -> V3 { std::array::from_fn(|k| lo[k] + if i >> k & 1 == 1 { size[k] } else { 0.0 }) };
    let mut s = String::from("solid b\n");
    for q in [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]] {
        for t in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
            s += "facet normal 0 0 0\nouter loop\n";
            for i in t {
                let p = v(i);
                s += &format!("vertex {} {} {}\n", p[0], p[1], p[2]);
            }
            s += "endloop\nendfacet\n";
        }
    }
    std::fs::write(p, s + "endsolid b\n").unwrap();
}

#[test]
fn an_stl_part_works_as_keep_out() {
    let (c, s) = (block(), Shapes::new());
    let p = s.dir.path().join("part.stl");
    box_stl(&p, [20.0, 10.0, 10.0], [12.0, 10.0, 10.0]);
    call(&c, "import_stl", json!({"path": p.to_string_lossy(), "name": "Motor", "role": "keep_out", "clearance_mm": 1}));
    s.run(&c, json!({"volume_fraction": 0.4}));
    assert!(!inside(&s.path(), &cloud([19.0, 9.0, 9.0], [33.0, 21.0, 21.0], 0.5)).iter().any(|&i| i));
}

#[test]
fn faces_keep_a_solid_layer_behind_them() {
    let (c, s) = (block(), Shapes::new());
    call(&c, "add_cylinder", json!({"name": "Bore", "base": [30, 0, 15], "axis": "y", "radius": 6, "height": 30, "operation": "subtract"}));
    let r = s.run(&c, json!({"volume_fraction": 0.2, "keep_faces": ["Bore.side"], "keep_depth_mm": 5}));
    let ring: Vec<V3> = cloud([15.0, 0.0, 0.0], [45.0, 30.0, 30.0], 3.0).into_iter().filter(|p| (8.0..9.5).contains(&(p[0] - 30.0).hypot(p[2] - 15.0))).collect();
    assert!(!ring.is_empty());
    assert!(inside(&s.path(), &ring).iter().all(|&i| i), "the bearing seat has holes");
    assert_eq!(r["regions"][0]["role"], "keep_faces");
    assert_eq!(r["regions"][0]["respected"], true);
    assert!(err(&c, "topology_optimize", json!({"keep_depth_mm": 5})).contains("needs keep_faces"));
    assert!(err(&c, "topology_optimize", json!({"keep_faces": ["Bore.side"], "keep_depth_mm": -1})).contains("must be > 0"));
}

#[test]
fn mirror_gives_an_equal_shape_under_an_unequal_load() {
    let (c, s) = (block(), Shapes::new());
    // twist the load off centre
    call(&c, "add_box", json!({"name": "Pad", "min": [54, 0, 30], "size": [6, 6, 3]}));
    call(&c, "add_force", json!({"faces": ["Pad.zmax"], "vector": [0, 0, -2000]}));
    let pts = cloud([0.0; 3], [60.0, 30.0, 30.0], 3.0);
    let flip: Vec<V3> = pts.iter().map(|p| [p[0], 30.0 - p[1], p[2]]).collect();
    let differ = |s: &Shapes| inside(&s.path(), &pts).iter().zip(inside(&s.path(), &flip)).filter(|(a, b)| *a != b).count();
    s.run(&c, json!({"volume_fraction": 0.3}));
    assert!(differ(&s) > 0, "the test load should give a lopsided shape");
    s.run(&c, json!({"volume_fraction": 0.3, "mirror": [{"axis": "y", "at": 15}]}));
    assert_eq!(differ(&s), 0);
    assert!(err(&c, "topology_optimize", json!({"mirror": [{"axis": "y", "at": 500}]})).contains("does not fit"));
    assert!(err(&c, "topology_optimize", json!({"mirror": [{"axis": "y", "at": 15}, {"axis": "y", "at": 10}]})).contains("one mirror plane per axis"));
}

#[test]
fn repeat_around_an_axis() {
    let (c, s) = (new_core(), Shapes::new());
    call(&c, "add_box", json!({"name": "D", "size": [42, 42, 12], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "add_box", json!({"name": "Hub", "min": [18, 18, 0], "size": [6, 6, 12], "role": "keep"}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    call(&c, "add_force", json!({"faces": ["D.xmax"], "vector": [0, 0, -100]}));
    let pts = cloud([0.0; 3], [42.0, 42.0, 12.0], 3.0);
    let run = |n: u32| s.run(&c, json!({"volume_fraction": 0.4, "repeat": {"axis": "z", "center": [21, 21, 0], "count": n}}));
    let r = run(4);
    assert!(r["warnings"].as_array().is_none_or(|w| !w.iter().any(|w| w.as_str().unwrap().contains("line up"))), "{r}");
    let turned: Vec<V3> = pts.iter().map(|p| [21.0 - (p[1] - 21.0), 21.0 + (p[0] - 21.0), p[2]]).collect();
    assert_eq!(inside(&s.path(), &pts), inside(&s.path(), &turned));
    let r = run(3);
    assert!(r["warnings"].to_string().contains("within an element"), "{r}");
    assert!(err(&c, "topology_optimize", json!({"repeat": {"axis": "z", "center": [21, 21, 0], "count": 1}})).contains("2 to 64"));
    assert!(err(&c, "topology_optimize", json!({"mirror": [{"axis": "y", "at": 21}], "repeat": {"axis": "z", "center": [21, 21, 0], "count": 2}})).contains("not both"));
}

#[test]
fn starting_shape_steers_the_first_iteration_and_keeps_the_volume() {
    let (c, s) = (block(), Shapes::new());
    call(&c, "add_box", json!({"name": "Beam", "min": [0, 9, 0], "size": [60, 12, 30], "role": "start"}));
    let r = s.run(&c, json!({"volume_fraction": 0.3, "iterations": 5}));
    let plain = s.run(&block(), json!({"volume_fraction": 0.3, "iterations": 5}));
    assert_ne!(r["history"][0]["compliance_j"], plain["history"][0]["compliance_j"]);
    assert!((r["history"][0]["volume_fraction"].as_f64().unwrap() - 0.3).abs() < 0.01);
    call(&c, "edit_body", json!({"name": "Beam", "min": [500, 0, 0]}));
    assert!(err(&c, "topology_optimize", json!({})).contains("starting shape 'Beam'"));
}

#[test]
fn impossible_spaces_are_refused_before_iterating() {
    let c = block();
    call(&c, "add_box", json!({"name": "Boss", "min": [27, 0, 24], "size": [6, 6, 6], "role": "keep"}));
    call(&c, "add_box", json!({"name": "Cable", "min": [36, 0, 0], "size": [3, 6, 30], "role": "keep_out"}));
    Shapes::new().run(&c, json!({"iterations": 5})); // side by side is fine
    call(&c, "edit_body", json!({"name": "Cable", "clearance_mm": 5}));
    let e = err(&c, "topology_optimize", json!({}));
    assert!(e.contains("'Boss'") && e.contains("'Cable'") && e.contains("5 mm clearance"), "{e}");
    // a wall of keep-out between load and support
    call(&c, "remove_body", json!({"name": "Boss"}));
    call(&c, "edit_body", json!({"name": "Cable", "size": [3, 30, 30], "clearance_mm": 0}));
    let e = err(&c, "topology_optimize", json!({}));
    assert!(e.contains("no solid path to a support"), "{e}");
    // on top of the load
    call(&c, "edit_body", json!({"name": "Cable", "min": [57, 0, 0], "size": [3, 6, 30]}));
    let e = err(&c, "topology_optimize", json!({}));
    assert!(e.contains("Force") && e.contains("'Cable'"), "{e}");
    // too thin to hold an element centre
    call(&c, "edit_body", json!({"name": "Cable", "min": [30.2, 0, 0], "size": [0.5, 30, 30], "role": "keep"}));
    assert!(err(&c, "topology_optimize", json!({})).contains("contains no element"));
}

#[test]
fn a_keep_region_nothing_pulls_on_is_reported() {
    let (c, s) = (block(), Shapes::new());
    call(&c, "add_box", json!({"name": "Sensor", "min": [18, 3, 36], "size": [24, 24, 12], "role": "keep"}));
    let r = s.run(&c, json!({"volume_fraction": 0.3}));
    assert!(quantity(&r, "Connected pieces") >= 2.0);
    assert!(r["warnings"].to_string().contains("'Sensor' is not joined"), "{r}");
    assert_eq!(r["regions"][0]["connected"], false);
}

#[test]
fn gravity_does_not_weigh_emptied_space() {
    let run = |keep_out: bool| {
        let (c, s) = (new_core(), Shapes::new());
        call(&c, "add_box", json!({"name": "D", "size": [30, 30, 30], "material": "Aluminum 6061-T6"}));
        call(&c, "set_mesh", json!({"element_size_mm": 3}));
        call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
        call(&c, "add_gravity", json!({"acceleration": [0, 0, -9.81]}));
        if keep_out {
            call(&c, "add_box", json!({"name": "K", "min": [15, 0, 0], "size": [15, 30, 30], "role": "keep_out"}));
        }
        s.run(&c, json!({"volume_fraction": 0.9, "iterations": 5}))["history"][0]["compliance_j"].as_f64().unwrap()
    };
    let (full, half) = (run(false), run(true));
    assert!(half < full, "emptied half: {half:e} J, full block: {full:e} J");
}

/// Volume and distance of its centre from x = 0, of a closed binary STL [mm³, mm].
fn volume_and_centre(path: &std::path::Path) -> (f64, f64) {
    let b = std::fs::read(path).unwrap();
    let f = |at: usize| f32::from_le_bytes(b[at..at + 4].try_into().unwrap()) as f64;
    let (mut v, mut m) = (0.0, 0.0);
    for t in 0..(b.len() - 84) / 50 {
        let p: [[f64; 3]; 3] = std::array::from_fn(|c| std::array::from_fn(|k| f(84 + 50 * t + 12 + 12 * c + 4 * k)));
        let six = p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
        v += six / 6.0;
        m += six / 24.0 * (p[0][0] + p[1][0] + p[2][0]);
    }
    (v, m / v)
}

/// A shelf that carries only itself: material removed far from the wall no longer pulls down.
#[test]
fn removed_material_weighs_nothing() {
    let c = new_core();
    call(&c, "add_box", json!({"name": "D", "size": [96, 12, 30], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
    call(&c, "add_gravity", json!({"acceleration": [0, 0, -9.81]}));
    let d = tempfile::tempdir().unwrap();
    let p = d.path().join("s.stl");
    call(&c, "topology_optimize", json!({"volume_fraction": 0.4, "iterations": 40, "export_path": p.to_string_lossy()}));
    let (v, x) = volume_and_centre(&p);
    println!("{v:.0} mm³, centre at {x:.1} mm");
    assert!(v > 0.3 * 96.0 * 12.0 * 30.0 && v < 0.5 * 96.0 * 12.0 * 30.0, "{v}");
    // 29 mm when removed material still weighed in full
    assert!(x < 25.0, "{x}");
}

/// A light load at the end of a shelf that mostly carries itself: the end is hardly worth its weight, but must stay on.
#[test]
fn a_light_load_stays_joined_to_the_support() {
    for (force, mirror) in [(0.3, false), (0.3, true), (0.03, false)] {
        let (c, s) = (new_core(), Shapes::new());
        call(&c, "add_box", json!({"name": "D", "size": [96, 12, 30], "material": "Aluminum 6061-T6"}));
        call(&c, "set_mesh", json!({"element_size_mm": 3}));
        call(&c, "add_fixed_support", json!({"faces": ["D.xmin"]}));
        call(&c, "add_gravity", json!({"acceleration": [0, 0, -9.81]}));
        call(&c, "add_force", json!({"faces": ["D.xmax"], "vector": [0, 0, -force]}));
        let mut a = json!({"volume_fraction": 0.5, "iterations": 40});
        if mirror {
            a["mirror"] = json!([{"axis": "y", "at": 6}]);
        }
        let r = s.run(&c, a);
        println!("{force} N, mirror {mirror}: {} {}", r["quantities"], r["warnings"]);
        assert_eq!(quantity(&r, "Loads joined to a support"), 1.0, "{force} N, mirror {mirror}: {}", r["warnings"]);
        let kept = quantity(&r, "Kept material (ρ ≥ 0.5)");
        assert!((44.0..58.0).contains(&kept), "{kept} %");
        assert!(r["warnings"].to_string().contains("link to a support"), "{}", r["warnings"]);
    }
}

#[test]
fn markers_leave_ordinary_solves_alone() {
    let solve = |c: &Shared| {
        let r = call(c, "solve", json!({}));
        (r["info"]["elements"].clone(), r["fields"]["displacement"]["max"].clone())
    };
    let (a, b) = (block(), block());
    call(&b, "add_box", json!({"name": "K", "min": [20, 0, 0], "size": [9, 30, 60], "role": "keep_out", "clearance_mm": 2}));
    call(&b, "add_sphere", json!({"name": "S", "center": [100, 0, 0], "radius": 9, "role": "start"}));
    assert_eq!(solve(&a), solve(&b));
    // a keep body is ordinary material
    call(&b, "edit_body", json!({"name": "D", "role": "keep"}));
    assert_eq!(solve(&a), solve(&b));
}

#[test]
fn roles_are_checked_saved_and_undone() {
    let c = block();
    assert!(err(&c, "add_box", json!({"size": [1, 1, 1], "role": "nope"})).contains("role must be"));
    assert!(err(&c, "add_box", json!({"size": [1, 1, 1], "role": "keep", "operation": "subtract"})).contains("cannot also subtract"));
    assert!(err(&c, "add_box", json!({"size": [1, 1, 1], "clearance_mm": 1})).contains("only applies to a keep_out"));
    assert!(err(&c, "add_box", json!({"size": [1, 1, 1], "role": "keep_out", "clearance_mm": -1})).contains("0 or more"));
    assert!(err(&c, "edit_body", json!({"name": "D", "role": "keep_out"})).contains("remove that load first"));
    call(&c, "add_box", json!({"name": "K", "size": [3, 3, 3], "role": "keep_out", "clearance_mm": 1.5}));
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("m.simcraft").to_string_lossy().to_string();
    call(&c, "save_project", json!({"path": p}));
    let d = new_core();
    call(&d, "open_project", json!({"path": p}));
    let b = call(&d, "get_model", json!({}))["bodies"][1].clone();
    assert_eq!((b["role"].clone(), b["clearance_mm"].clone()), (json!("keep_out"), json!(1.5)));
    call(&d, "edit_body", json!({"name": "K", "role": "start"}));
    assert_eq!(call(&d, "get_model", json!({}))["bodies"][1]["clearance_mm"], 0.0);
    call(&d, "undo", json!({}));
    assert_eq!(call(&d, "get_model", json!({}))["bodies"][1]["role"], "keep_out");
}
