//! Solid skin with a graded lattice inside. The written STL is judged with plain code of its own.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::collections::HashMap;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn topo(c: &Shared, mut a: Value) -> (Value, Stl, tempfile::TempDir) {
    let d = tempfile::tempdir().unwrap();
    let p = d.path().join("out.stl");
    a["export_path"] = json!(p.to_string_lossy());
    let v = call(c, "topology_optimize", a);
    (v, Stl::read(&p), d)
}
fn refused(c: &Shared, mut a: Value) -> String {
    let d = tempfile::tempdir().unwrap();
    a["export_path"] = json!(d.path().join("out.stl").to_string_lossy());
    let e = format!("{:#}", c.call("topology_optimize", &a).err().unwrap_or_else(|| panic!("{a} should be refused")));
    assert!(!d.path().join("out.stl").exists());
    e
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == json!(name)).unwrap_or_else(|| panic!("no {name} in {}", v["quantities"]))["value"].as_f64().unwrap()
}

type P = [f32; 3];
struct Stl(Vec<[P; 3]>);
impl Stl {
    fn read(p: &std::path::Path) -> Stl {
        let b = std::fs::read(p).unwrap();
        let n = u32::from_le_bytes(b[80..84].try_into().unwrap()) as usize;
        assert_eq!(b.len(), 84 + 50 * n);
        let f = |o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap());
        Stl((0..n).map(|i| std::array::from_fn(|v| std::array::from_fn(|k| f(84 + 50 * i + 12 + 12 * v + 4 * k)))).collect())
    }
    /// Every edge is used as often one way as the other.
    fn closed(&self) -> bool {
        let key = |p: P| p.map(|v| (v + 0.0).to_bits());
        let mut n: HashMap<_, i32> = HashMap::new();
        for t in &self.0 {
            for i in 0..3 {
                let (a, b) = (key(t[i]), key(t[(i + 1) % 3]));
                if a < b {
                    *n.entry((a, b)).or_default() += 1;
                } else if b < a {
                    *n.entry((b, a)).or_default() -= 1;
                }
            }
        }
        n.values().all(|v| *v == 0)
    }
    fn volume(&self) -> f64 {
        self.0
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|p| p.map(f64::from));
                (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
            })
            .sum()
    }
}

/// A bar of 60 × 24 × 24 held at x = 0 and pushed down at the other end.
fn bar(h: f64) -> Shared {
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [60, 24, 24], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": h}));
    call(&c, "set_analysis", json!({"compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["B.xmin"]}));
    call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": [0, 0, -500]}));
    c
}

#[test]
fn a_bar_becomes_one_closed_shell_with_a_lattice() {
    let (v, s, d) = topo(&bar(2.0), json!({"lattice": {}, "volume_fraction": 0.65, "iterations": 25}));
    println!("{} tris, volume {} against {} from weight; {}", s.0.len(), s.volume(), 60.0 * 24.0 * 24.0 * 0.65, serde_json::to_string_pretty(&v["quantities"]).unwrap());
    assert!((q(&v, "Share of the solid part's mass") - 65.0).abs() < 0.5);
    assert!(s.closed(), "open edges");
    assert!((s.volume() / (60.0 * 24.0 * 24.0 * 0.65) - 1.0).abs() < 0.03, "{}", s.volume());
    // the outside is where it was drawn
    for k in 0..3 {
        let (lo, hi) = s.0.iter().flatten().fold((f32::MAX, f32::MIN), |m, p| (m.0.min(p[k]), m.1.max(p[k])));
        assert!(lo.abs() < 0.01 && (hi - [60.0, 24.0, 24.0][k]).abs() < 0.01, "{lo} {hi}");
    }
    assert!(q(&v, "Largest movement") > q(&v, "Solid part: largest movement"));
    assert!(d.path().join("out.section.png").exists());
    assert_eq!(v["section_path"], json!(d.path().join("out.section.png").to_string_lossy()));
}

#[test]
fn grading_beats_an_even_lattice_of_the_same_weight() {
    let c = bar(3.0);
    let run = |g: bool| topo(&c, json!({"lattice": {"graded": g}, "volume_fraction": 0.6, "iterations": 30})).0;
    let (graded, even) = (run(true), run(false));
    let m = |v: &Value| q(v, "Largest movement");
    println!("graded {} even {} solid {}", m(&graded), m(&even), q(&even, "Solid part: largest movement"));
    assert!((q(&graded, "Mass of the finished part") / q(&even, "Mass of the finished part") - 1.0).abs() < 0.005);
    assert!((q(&even, "Lattice density, lowest") - q(&even, "Lattice density, highest")).abs() < 0.01);
    assert!(q(&graded, "Lattice density, highest") > q(&graded, "Lattice density, lowest") + 5.0);
    assert!(m(&graded) < 0.99 * m(&even), "{} {}", m(&graded), m(&even));
}

#[test]
fn the_lightest_lattice_within_limits() {
    let c = bar(3.0);
    let solid = q(&topo(&c, json!({"lattice": {}, "iterations": 5})).0, "Solid part: largest movement");
    let (v, ..) = topo(&c, json!({"lattice": {}, "iterations": 20, "limits": {"displacement": [{"faces": ["B.xmax"], "max_mm": solid * 1.85}], "safety_factor": 1.5, "stress_away_from": ["B.xmin"]}}));
    println!("solid {solid}: {}", serde_json::to_string_pretty(&v["limits"]).unwrap());
    assert_eq!(q(&v, "Limits not met"), 0.0, "{v}");
    let used = q(&v, "Movement of B.xmax") / (solid * 1.85);
    assert!(used > 0.97 && used <= 1.0, "{used}");
    assert!(q(&v, "Share of the solid part's mass") < 75.0);
}

#[test]
fn powder_needs_a_way_out() {
    let c = bar(3.0);
    let sls = |l: Value| topo(&c, json!({"lattice": l, "iterations": 5, "manufacturing": {"process": "sls"}}));
    let (shut, s, _) = sls(json!({}));
    assert!(q(&shut, "Trapped powder") > 5000.0 && q(&shut, "Limits not met") == 1.0);
    assert!(s.closed());
    let (open, s, _) = sls(json!({"openings": {"faces": ["B.ymin", "B.ymax"], "diameter_mm": 5}}));
    assert_eq!((q(&open, "Trapped powder"), q(&open, "Limits not met")), (0.0, 0.0), "{open}");
    assert!(s.closed());
}

#[test]
fn a_round_hole_gets_a_skin_of_its_own() {
    let c = bar(2.0);
    call(&c, "add_cylinder", json!({"name": "H", "base": [30, -1, 12], "axis": "y", "radius": 4, "height": 26, "operation": "subtract"}));
    let (v, s, _) = topo(&c, json!({"lattice": {"cell_mm": 7}, "iterations": 8}));
    assert!(s.closed());
    // nothing pokes into the hole, and its wall is there all round
    let mut turns = [false; 24];
    for t in &s.0 {
        // points along the edges: large triangles have few corners
        for i in 0..60 {
            let (a, b, k) = (t[i / 20], t[(i / 20 + 1) % 3], (i % 20) as f64 / 20.0);
            let p: [f64; 3] = std::array::from_fn(|c| a[c] as f64 * (1.0 - k) + b[c] as f64 * k);
            if p[1] < 2.0 || p[1] > 22.0 {
                continue;
            }
            let (x, z) = (p[0] - 30.0, p[2] - 12.0);
            let r = x.hypot(z);
            assert!(r > 3.97, "{p:?}");
            if r < 4.01 {
                turns[((z.atan2(x) + std::f64::consts::PI) / std::f64::consts::TAU * 23.999) as usize] = true;
            }
        }
    }
    assert!(turns.iter().all(|t| *t), "{turns:?}");
    println!("{} {}", s.volume(), q(&v, "Volume in the STL file"));
}

#[test]
fn what_cannot_be_made_is_refused() {
    let c = bar(3.0);
    let says = |a: Value, words: &[&str]| {
        let e = refused(&c, a);
        println!("{e}");
        words.iter().for_each(|w| assert!(e.contains(w), "'{w}' in: {e}"));
    };
    says(json!({"lattice": {}, "manufacturing": {"process": "milling", "directions": ["+z"]}}), &["fdm or sls"]);
    says(json!({"lattice": {}, "manufacturing": {"process": "sls", "min_member_mm": 6}}), &["min_wall_mm"]);
    says(json!({"lattice": {}, "step": true}), &["STEP"]);
    says(json!({"lattice": {"cells": 8}}), &["cells"]);
    says(json!({"lattice": 8}), &["lattice must be"]);
    says(json!({"lattice": {"cell_mm": 3}}), &["cells of at least"]);
    says(json!({"lattice": {"max_density": 0.95}}), &["max_density"]);
    says(json!({"lattice": {"cell_mm": 40, "min_wall_mm": 3}}), &["no lattice fits", "thicker"]);
    says(json!({"lattice": {}, "volume_fraction": 0.3}), &["out of reach", "of the solid part"]);
    says(json!({"lattice": {"cell_mm": 2, "min_wall_mm": 0.25}}), &["million triangles", "Cells of"]);
    says(json!({"lattice": {"openings": {"faces": []}}}), &["faces"]);
    says(json!({"lattice": {"openings": {"faces": ["B.ymin"], "diameter_mm": 40}}}), &["no 40 mm opening fits"]);
}

/// The averaged lattice against the walls themselves: the written STL cut into fine cubes.
#[test]
fn averaged_numbers_match_finely_meshed_walls() {
    use simcraft::{fem::Progress, geometry::StlData, limits};
    for (force, name) in [([0, 0, -100], "bending"), ([100, 0, 0], "pulling")] {
        let c = new_core();
        call(&c, "add_box", json!({"name": "B", "size": [48, 20, 20], "material": "Nylon PA12"}));
        call(&c, "set_mesh", json!({"element_size_mm": 2}));
        call(&c, "set_analysis", json!({"compute": "cpu"}));
        call(&c, "add_fixed_support", json!({"faces": ["B.xmin"]}));
        call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": force}));
        let (v, s, _) = topo(&c, json!({"lattice": {}, "iterations": 25}));
        let tris: Vec<_> = s.0.iter().map(|t| t.map(|p| p.map(f64::from))).collect();
        let n = tris.len();
        let walls = StlData::from_segmented(tris, vec![[0.0, 0.0, 1.0]; n], vec![0; n], 1).unwrap();
        call(&c, "set_mesh", json!({"element_size_mm": 0.4}));
        let (m, mesh) = {
            let mut s = c.session.lock().unwrap();
            let k = s.ensure_plain_mesh().unwrap();
            (s.model.clone(), k)
        };
        let mut rows = HashMap::new();
        let inside: Vec<bool> = mesh
            .elem_cell
            .iter()
            .map(|q| {
                let p: [f64; 3] = std::array::from_fn(|k| mesh.origin[k] + (q[k] as f64 + 0.5) * mesh.h);
                let xs = rows.entry((q[1], q[2])).or_insert_with(|| walls.x_crossings(p[1] + 1.1e-5, p[2] + 0.7e-5));
                xs.iter().filter(|x| **x < p[0]).count() % 2 == 1
            })
            .collect();
        let fine = limits::finished_mesh(&mesh, &inside);
        let f = limits::check(&m, &fine, &limits::cases(&m, &[]).unwrap(), &Default::default(), Progress::noop()).unwrap();
        let real = f.numbers.iter().find(|x| x.0 == "Largest movement").unwrap().1;
        let got = q(&v, "Largest movement");
        println!("{name}: {got} averaged, {real} with {} fine elements", fine.elems.len());
        assert!((got / real - 1.0).abs() < 0.15, "{name}: {got} averaged, {real} finely meshed");
    }
}

#[test]
fn elements_that_do_not_fit_the_part_are_reported() {
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [48, 20, 20]}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "add_fixed_support", json!({"faces": ["B.xmin"]}));
    call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": [0, 0, -100]}));
    let (v, ..) = topo(&c, json!({"lattice": {}, "iterations": 5}));
    assert!(v["warnings"].to_string().contains("divides the part's sides"), "{}", v["warnings"]);
}

/// Weight, heat, load cases, vibration and symmetry together with a lattice.
#[test]
fn a_lattice_works_with_heat_cases_and_symmetry() {
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [60, 24, 24], "material": "Aluminum 6061-T6"}));
    call(&c, "set_mesh", json!({"element_size_mm": 3}));
    call(&c, "set_analysis", json!({"type": "thermal_stress", "compute": "cpu"}));
    call(&c, "add_fixed_support", json!({"faces": ["B.xmin"]}));
    call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": [0, 0, -500], "case": "down"}));
    call(&c, "add_gravity", json!({"acceleration": [0, 0, -9810], "case": "down"}));
    call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": [0, 300, 0], "case": "side"}));
    call(&c, "add_temperature", json!({"faces": ["B.xmin"], "value": 20}));
    call(&c, "add_heat_flux", json!({"faces": ["B.xmax"], "value": 20000}));
    let (v, s, _) = topo(&c, json!({"lattice": {}, "iterations": 15, "mirror": [{"axis": "y", "at": 12}], "limits": {"temperature_c": 60, "frequency_hz": 2000, "displacement": [{"faces": ["B.xmax"], "max_mm": 0.08}]}}));
    println!("{}", v["limits"]);
    assert_eq!(q(&v, "Limits not met"), 0.0, "{}", v["limits"]);
    assert!(s.closed());
    let mut session = c.session.lock().unwrap();
    let mesh = session.ensure_plain_mesh().unwrap();
    let rho = &session.results.as_ref().unwrap().extra[&simcraft::results::Field::Density];
    let at: HashMap<[i64; 3], f64> = mesh.nodes.iter().zip(rho).map(|(p, r)| (p.map(|v| (v * 100.0).round() as i64), *r)).collect();
    for (p, r) in &at {
        assert!((at[&[p[0], 2400 - p[1], p[2]]] - r).abs() < 1e-6);
    }
}

#[test]
fn only_thin_places_are_called_thin() {
    // 17.6 mm between the skins holds two 8 mm cells, 11.6 mm does not
    for (t, thin) in [(20, false), (14, true)] {
        let c = new_core();
        call(&c, "add_box", json!({"name": "B", "size": [48, 20, t]}));
        call(&c, "set_mesh", json!({"element_size_mm": 2}));
        call(&c, "add_fixed_support", json!({"faces": ["B.xmin"]}));
        call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": [0, 0, -100]}));
        let (v, ..) = topo(&c, json!({"lattice": {}, "iterations": 5}));
        assert_eq!(v["warnings"].to_string().contains("fewer than two cells"), thin, "{t}: {}", v["warnings"]);
    }
}

#[test]
fn a_wide_hollow_part_is_refused_before_memory_runs_out() {
    let c = new_core();
    // three slender legs along the axes: little lattice in a large box
    for (n, size) in [("X", [308, 22, 22]), ("Y", [22, 308, 22]), ("Z", [22, 22, 308])] {
        call(&c, "add_box", json!({"name": n, "size": size}));
    }
    call(&c, "set_mesh", json!({"element_size_mm": 11}));
    call(&c, "add_fixed_support", json!({"faces": ["Z.zmax"]}));
    call(&c, "add_force", json!({"faces": ["X.xmax"], "vector": [0, 0, -100]}));
    let e = refused(&c, json!({"lattice": {"min_wall_mm": 0.7, "skin_mm": 1.0}, "iterations": 5}));
    assert!(e.contains("million points"), "{e}");
}

/// The robot link of the user guide, as shipped.
#[test]
fn the_link_example_passes_its_own_checks() {
    use simcraft::batch::{Options, run};
    let d = tempfile::tempdir().unwrap();
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let o = run(&Options { case: root.join("examples/gen_lattice.yaml"), out: d.path().into(), root: root.into(), gpu: false, scripts: false });
    assert_eq!(o.exit_code, 0, "{}", o.result);
    // the limit is what decides the weight
    let used = o.result["checks"].as_array().unwrap().iter().find(|c| c["name"] == "limit: Movement of Bore.side").unwrap()["value"].as_f64().unwrap();
    assert!(used > 0.76, "{used}");
    assert!(d.path().join("lattice_link-topology.section.png").exists() && o.result.to_string().contains("section.png"));
    assert!(std::fs::read_to_string(d.path().join("lattice_link-report.html")).unwrap().contains("Cut through the lattice"));
}

/// A pressed lattice column: denser where that keeps it from buckling, and a warning for soft walls.
#[test]
fn a_lattice_column_does_not_buckle() {
    let run = |material: &str, limits: Value| {
        let c = new_core();
        call(&c, "add_box", json!({"name": "B", "size": [21, 21, 120], "material": material}));
        call(&c, "set_mesh", json!({"element_size_mm": 3}));
        call(&c, "set_analysis", json!({"compute": "cpu"}));
        call(&c, "add_fixed_support", json!({"faces": ["B.zmin"]}));
        call(&c, "add_force", json!({"faces": ["B.zmax"], "vector": [0, 0, -if material == "Natural Rubber" { 1 } else { 500 }]}));
        topo(&c, json!({"lattice": {}, "iterations": 15, "limits": limits})).0
    };
    let v = run("PETG (printed)", json!({"buckling_factor": 6}));
    let l = v["limits"].as_array().unwrap().iter().find(|l| l["name"] == json!("Load until buckling")).unwrap();
    assert!(l["met"] == json!(true) && l["value"].as_f64().unwrap() < 7.0, "{l}");
    assert!(!v["warnings"].to_string().contains("wrinkle"), "{}", v["warnings"]);
    assert!(run("Natural Rubber", json!({"displacement": [{"faces": ["B.zmax"], "max_mm": 30}]}))["warnings"].to_string().contains("wrinkle"));
}
