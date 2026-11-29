//! P2.11 validation: MITC4 shell elements for sheet bodies.
//!
//! * Simply supported and clamped square plates under uniform pressure vs Kirchhoff plate theory
//!   (Navier series / Timoshenko & Woinowsky-Krieger tables).
//! * Scordelis–Lo roof (MacNeal & Harder 1985 standard benchmark): mid-side vertical deflection
//!   of the free edge 0.3024 ft.
//! * Pinched cylinder with rigid diaphragms (MacNeal & Harder): deflection under the load
//!   1.8248e-5 · P / E.
//! * A sheet bonded to a solid block, and the natural frequency of a simply supported plate.
use monstertruck_core::bounding_box::BoundingBox;
use monstertruck_core::cgmath64::Point3;
use monstertruck_io::step::save::{CompleteStepDisplay, StepModel};
use monstertruck_modeling::{Shell, Solid, primitive};
use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::f64::consts::PI;

fn run(c: &Shared, calls: &[(&str, Value)]) -> Value {
    let mut last = Value::Null;
    for (t, a) in calls {
        let o = c.call(t, a).unwrap_or_else(|e| panic!("{t} failed: {e:#}"));
        last = serde_json::from_str(&o.text).unwrap_or(Value::String(o.text));
    }
    last
}
fn q(r: &Value, name: &str) -> f64 {
    r["quantities"].as_array().unwrap().iter().find(|x| x["name"].as_str().unwrap().starts_with(name)).unwrap_or_else(|| panic!("no quantity {name} in {r}"))["value"].as_f64().unwrap()
}
fn probe(c: &Shared, p: [f64; 3], f: &str) -> f64 {
    let o = c.call("probe", &json!({"point": p})).unwrap();
    let v: Value = serde_json::from_str(&o.text).unwrap();
    v["values"][f].as_f64().unwrap_or_else(|| panic!("probe: no {f} in {v}"))
}
fn close(name: &str, got: f64, want: f64, tol: f64) {
    let err = (got - want).abs() / want.abs();
    println!("{name}: got {got:.6e}, theory {want:.6e}, error {:.2}%", err * 100.0);
    assert!(err < tol, "{name} off by {:.1}%", err * 100.0);
}

/// Navier series for the centre deflection of a simply supported a × b plate, uniform load q.
fn navier_w(q: f64, a: f64, b: f64, d: f64) -> f64 {
    let mut w = 0.0;
    for m in (1..200).step_by(2) {
        for n in (1..200).step_by(2) {
            let (mf, nf) = (m as f64, n as f64);
            let s = ((mf * PI / 2.0).sin() * (nf * PI / 2.0).sin()) / (mf * nf * (mf * mf / (a * a) + nf * nf / (b * b)).powi(2));
            w += s;
        }
    }
    16.0 * q / (PI.powi(6) * d) * w
}

fn plate_model(c: &Shared, a: f64, t: f64, h: f64) {
    run(
        c,
        &[
            ("new_model", json!({})),
            ("define_material", json!({"name": "PlateSteel", "based_on": "Structural Steel", "youngs_modulus_gpa": 200.0, "poisson_ratio": 0.3, "density": 7850.0})),
            ("add_plate", json!({"name": "P", "origin": [0, 0, 0], "u": [a, 0, 0], "v": [0, a, 0], "thickness": t, "material": "PlateSteel"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": h})),
        ],
    );
}

#[test]
fn simply_supported_plate_vs_kirchhoff() {
    let c = new_core();
    let (a, t, p) = (100.0, 1.0, 0.01);
    plate_model(&c, a, t, 5.0);
    let r = run(
        &c,
        &[
            ("add_displacement", json!({"faces": ["P.edge0", "P.edge1", "P.edge2", "P.edge3"], "x": 0, "y": 0, "z": 0})),
            ("add_pressure", json!({"faces": ["P.face"], "value_mpa": p})),
            ("solve", json!({})),
        ],
    );
    let (e, nu) = (200e3, 0.3);
    let d = e * t.powi(3) / (12.0 * (1.0 - nu * nu));
    let w = navier_w(p, a, a, d);
    let got = -probe(&c, [a / 2.0, a / 2.0, 0.0], "deformation_z");
    close("SS plate centre deflection", got, w, 0.02);
    // centre bending stress σ = 0.2874 q a² / t² (ν = 0.3)
    let s = probe(&c, [a / 2.0, a / 2.0, 0.0], "von_mises");
    close("SS plate centre stress", s, 0.2874 * p * a * a / (t * t), 0.04);
    assert!(q(&r, "Shell elements") >= 400.0);
}

#[test]
fn clamped_plate_vs_kirchhoff() {
    let c = new_core();
    let (a, t, p) = (100.0, 1.0, 0.01);
    plate_model(&c, a, t, 5.0);
    let r = run(
        &c,
        &[
            ("add_fixed_support", json!({"faces": ["P.edge0", "P.edge1", "P.edge2", "P.edge3"]})),
            ("add_pressure", json!({"faces": ["P.face"], "value_mpa": p})),
            ("solve", json!({})),
        ],
    );
    let d = 200e3 * t.powi(3) / (12.0 * 0.91);
    // Timoshenko & Woinowsky-Krieger table 35: w = 0.00126 q a⁴ / D
    let got = -probe(&c, [a / 2.0, a / 2.0, 0.0], "deformation_z");
    close("clamped plate centre deflection", got, 0.00126 * p * a.powi(4) / d, 0.03);
    // the edge reactions carry the whole pressure load (moments on the rotation dofs excluded)
    let rz = r["reactions"][0]["force_n"][2].as_f64().unwrap_or_else(|| panic!("{}", r["reactions"]));
    close("clamped plate edge reaction", rz, p * a * a, 1e-3);
}

#[test]
fn scordelis_lo_roof() {
    // R = 25 ft, L = 50 ft, t = 0.25 ft, 40° half-angle, E = 4.32e8 lb/ft², ν = 0, weight
    // 90 lb/ft². Work in mm with 1 ft = 1 mm scaled consistently: lengths in "ft" as mm,
    // E in "lb/ft²" as MPa·1e-6 ... the deflection is linear, so use E = 432 MPa and a pressure
    // of 9e-5 MPa: w = 0.3024 (same number).
    let c = new_core();
    run(
        &c,
        &[
            ("new_model", json!({})),
            ("define_material", json!({"name": "Roof", "based_on": "Structural Steel", "youngs_modulus_gpa": 0.432, "poisson_ratio": 0.0, "density": 1000.0})),
            // quarter model: x along the axis (0..L/2), the arc from the crown (90°) to 50°
            ("add_cylinder_shell", json!({"name": "R", "base": [0, 0, 0], "axis": "x", "radius": 25.0, "length": 25.0, "start_deg": 50.0, "span_deg": 40.0, "thickness": 0.25, "material": "Roof"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": 1.1})),
            // rigid diaphragm at x = 0: uy = uz = 0 (angle measured from y toward z)
            ("add_displacement", json!({"faces": ["R.edge0"], "y": 0, "z": 0})),
            // symmetry at mid-length (x = L/2, edge2) and along the crown (90°, edge1); edge3 at 50° is free
            ("add_symmetry", json!({"faces": ["R.edge1", "R.edge2"]})),
            ("add_force", json!({"faces": ["R.face"], "vector": [0, 0, -90.0 * 25.0 * (40.0f64).to_radians() * 25.0 * 1e-6]})),
            ("solve", json!({})),
        ],
    );
    // free edge (edge3, at 50°) mid-length point: x = 25, angle 50°
    let th = 50f64.to_radians();
    let w = -probe(&c, [25.0, 25.0 * th.cos(), 25.0 * th.sin()], "deformation_z");
    close("Scordelis-Lo free-edge deflection", w, 0.3024, 0.03);
}

#[test]
fn pinched_cylinder() {
    // R = 300, L = 600, t = 3, E = 3e6 → 3 MPa scaled, ν = 0.3, P = 1; rigid diaphragms at the
    // ends; w under the load = 1.8248e-5 · P/E (E in the original units 3e6: 1.8248e-5 · 1/3e6
    // · 3e6 = 1.8248e-5 with E = 3e6, i.e. w·E/P = 54.744). One eighth: 0 ≤ x ≤ L/2, 0..90°.
    let c = new_core();
    let e = 3.0; // MPa
    let p = 1.0; // N, total
    run(
        &c,
        &[
            ("new_model", json!({})),
            ("define_material", json!({"name": "Cyl", "based_on": "Structural Steel", "youngs_modulus_gpa": e * 1e-3, "poisson_ratio": 0.3, "density": 1000.0})),
            ("add_cylinder_shell", json!({"name": "C", "base": [0, 0, 0], "axis": "x", "radius": 300.0, "length": 300.0, "start_deg": 0.0, "span_deg": 90.0, "thickness": 3.0, "material": "Cyl"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": 9.8})),
            // diaphragm at x = 0: uy = uz = 0
            ("add_displacement", json!({"faces": ["C.edge0"], "y": 0, "z": 0})),
            // symmetry: x = L/2 (edge2), the z = 0 plane (edge3 at 0°) and the y = 0 plane (edge1 at 90°)
            ("add_symmetry", json!({"faces": ["C.edge1", "C.edge2", "C.edge3"]})),
            // the load point (x = L/2, top) is corner2; a quarter of P acts on the eighth
            ("add_force", json!({"faces": ["C.corner2"], "vector": [0, 0, -p / 4.0]})),
            ("solve", json!({})),
        ],
    );
    let w = -probe(&c, [300.0, 0.0, 300.0], "deformation_z");
    // w = C·P/(E·R) for fixed proportions: C = 1.8248e-5 · 3e6 · 300 in the original units
    let want = 1.8248e-5 * 3e6 * 300.0 / (e * 1e6 * 0.3) * p * 1e3;
    close("pinched cylinder deflection", w, want, 0.06);
}

#[test]
fn sheet_bonded_to_solid_cantilever() {
    // a 100 × 20 × 2 mm strip whose first 10 mm are embedded in a fixed block: tip load F gives
    // w = F L³ / (3 E I) with L = 90 mm (the free length)
    let c = new_core();
    let r = run(
        &c,
        &[
            ("new_model", json!({})),
            ("add_box", json!({"name": "Block", "min": [-10, -5, -10], "size": [20, 30, 20], "material": "Structural Steel"})),
            ("add_plate", json!({"name": "Strip", "origin": [0, 0, 0], "u": [100, 0, 0], "v": [0, 20, 0], "thickness": 2.0, "material": "Structural Steel"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": 2.5})),
            ("add_fixed_support", json!({"faces": ["Block.xmin"]})),
            ("add_force", json!({"faces": ["Strip.edge1"], "vector": [0, 0, -10.0]})),
            ("solve", json!({})),
        ],
    );
    let e = 200e3;
    let i = 20.0 * 8.0 / 12.0;
    let want = 10.0 * 90f64.powi(3) / (3.0 * e * i);
    let got = -probe(&c, [100.0, 10.0, 0.0], "deformation_z");
    // the block itself flexes a little and the embedded root is not perfectly rigid
    close("bonded strip tip deflection", got, want, 0.08);
    assert!(q(&r, "Shell nodes bonded to solids") > 0.0);
}

#[test]
fn simply_supported_plate_frequency() {
    // f11 = (π/2) (2/a²) √(D / (ρ t))
    let c = new_core();
    let (a, t) = (200.0, 2.0);
    plate_model(&c, a, t, 10.0);
    let r = run(
        &c,
        &[
            ("set_analysis", json!({"type": "modal", "modes": 3})),
            ("add_displacement", json!({"faces": ["P.edge0", "P.edge1", "P.edge2", "P.edge3"], "x": 0, "y": 0, "z": 0})),
            ("solve", json!({})),
        ],
    );
    let d = 200e9 * (t * 1e-3).powi(3) / (12.0 * 0.91);
    let am = a * 1e-3;
    let f11 = PI / 2.0 * (2.0 / (am * am)) * (d / (7850.0 * t * 1e-3)).sqrt();
    let f = r["modes"][0]["frequency_hz"].as_f64().unwrap_or_else(|| panic!("{r}"));
    close("SS plate first frequency", f, f11, 0.03);
}

/// An L-shaped open sheet: the z = 0 face (100 × 40) and the x = 100 face (40 × 40) of a box.
fn l_sheet_step() -> String {
    let solid: Solid = primitive::cuboid(BoundingBox::from_iter([Point3::new(0.0, 0.0, 0.0), Point3::new(100.0, 40.0, 40.0)]));
    let faces: Vec<_> = solid.boundaries()[0]
        .face_iter()
        .filter(|f| {
            let p: Vec<Point3> = f.vertex_iter().map(|v| v.point()).collect();
            p.iter().all(|q| q.z.abs() < 1e-9) || p.iter().all(|q| (q.x - 100.0).abs() < 1e-9)
        })
        .cloned()
        .collect();
    assert_eq!(faces.len(), 2);
    let shell: Shell = faces.into();
    let cs = shell.compress();
    format!("{}", CompleteStepDisplay::new(StepModel::from(&cs), Default::default()))
}

fn edge_near(c: &Shared, body: &str, at: [f64; 3]) -> String {
    let o = c.call("list_faces", &json!({})).unwrap();
    let v: Value = serde_json::from_str(&o.text).unwrap();
    let list = v["faces"].as_array().or_else(|| v.as_array()).unwrap_or_else(|| panic!("{v}"));
    list.iter()
        .filter(|f| f["name"].as_str().unwrap().starts_with(&format!("{body}.edge")))
        .min_by(|a, b| {
            let d = |f: &Value| (0..3).map(|k| (f["centroid"][k].as_f64().unwrap() - at[k]).powi(2)).sum::<f64>();
            d(a).total_cmp(&d(b))
        })
        .unwrap()["name"]
        .as_str()
        .unwrap()
        .to_string()
}

#[test]
fn step_sheet_matches_plates() {
    // the same L-bracket from a STEP surface model and from two plates with a shared fold line
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("lsheet.step");
    std::fs::write(&path, l_sheet_step()).unwrap();
    let tip = |c: &Shared| -probe(c, [100.0, 20.0, 40.0], "deformation_z");
    let c = new_core();
    let r = run(
        &c,
        &[
            ("new_model", json!({})),
            ("import_step", json!({"path": path.to_string_lossy(), "name": "L", "thickness": 2.0, "material": "Structural Steel"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": 4.0})),
        ],
    );
    let _ = r;
    let root = edge_near(&c, "L", [0.0, 20.0, 0.0]);
    let top = edge_near(&c, "L", [100.0, 20.0, 40.0]);
    run(&c, &[("add_fixed_support", json!({"faces": [root]})), ("add_force", json!({"faces": [top], "vector": [0, 0, -50.0]})), ("solve", json!({}))]);
    let w_step = tip(&c);

    let p = new_core();
    run(
        &p,
        &[
            ("new_model", json!({})),
            ("add_plate", json!({"name": "A", "origin": [0, 0, 0], "u": [100, 0, 0], "v": [0, 40, 0], "thickness": 2.0, "material": "Structural Steel"})),
            ("add_plate", json!({"name": "B", "origin": [100, 0, 0], "u": [0, 40, 0], "v": [0, 0, 40], "thickness": 2.0, "material": "Structural Steel"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": 4.0})),
            ("add_fixed_support", json!({"faces": ["A.edge3"]})),
            ("add_force", json!({"faces": ["B.edge2"], "vector": [0, 0, -50.0]})),
            ("solve", json!({})),
        ],
    );
    let w_plates = tip(&p);
    // the bottom leg is a 40 mm wide cantilever: between a beam (E) and a plate strip
    // (E / (1 - ν²)); the flange adds a little more
    let i = 40.0 * 8.0 / 12.0;
    let strip = 50.0 * 100f64.powi(3) / (3.0 * 200e3 / (1.0 - 0.09) * i);
    let beam = 50.0 * 100f64.powi(3) / (3.0 * 200e3 * i);
    println!("STEP sheet tip {w_step:.5} mm, plates {w_plates:.5} mm, plate strip {strip:.5} mm, beam {beam:.5} mm");
    close("STEP sheet vs plates", w_step, w_plates, 0.02);
    assert!(w_plates > strip && w_plates < 1.05 * beam, "tip {w_plates} outside [{strip}, {beam}]");
}

#[test]
fn shell_robustness() {
    let c = new_core();
    let err = |t: &str, a: Value| c.call(t, &a).err().map(|e| format!("{e:#}")).unwrap_or_else(|| panic!("{t} should fail"));
    // bad inputs
    assert!(err("add_plate", json!({"u": [10, 0, 0], "v": [20, 0, 0], "thickness": 1})).contains("parallel"));
    assert!(err("add_plate", json!({"u": [10, 0, 0], "v": [0, 10, 0], "thickness": 0})).contains("thickness"));
    assert!(c.call("add_plate", &json!({"u": [10, 0, 0], "v": [0, 10, 0], "thickness": f64::NAN})).is_err());
    assert!(err("add_cylinder_shell", json!({"radius": 10, "length": 10, "span_deg": 400, "thickness": 1})).contains("span"));
    run(&c, &[("add_plate", json!({"name": "P", "u": [100, 0, 0], "v": [0, 50, 0], "thickness": 1}))]);
    assert!(err("edit_body", json!({"name": "P", "operation": "subtract"})).contains("sheet"));
    run(&c, &[("edit_body", json!({"name": "P", "thickness": 2.0}))]);

    // symmetry on a sheet surface and pressure on an edge are rejected with a clear message
    run(&c, &[("set_analysis", json!({"type": "static_structural"})), ("set_mesh", json!({"element_size_mm": 10})), ("add_fixed_support", json!({"faces": ["P.edge3"]}))]);
    run(&c, &[("add_symmetry", json!({"faces": ["P.face"]}))]);
    assert!(err("solve", json!({})).contains("edges"));
    run(&c, &[("clear_loads", json!({})), ("add_fixed_support", json!({"faces": ["P.edge3"]})), ("add_pressure", json!({"faces": ["P.edge1"], "value_mpa": 0.1}))]);
    assert!(err("solve", json!({})).contains("surface"));
    run(&c, &[("clear_loads", json!({})), ("add_fixed_support", json!({"faces": ["P.edge3"]})), ("add_force", json!({"faces": ["P.edge1", "P.face"], "vector": [0, 0, -1]}))]);
    assert!(err("solve", json!({})).contains("not both"));

    // a sheet with no supports cannot fly away silently
    run(&c, &[("clear_loads", json!({})), ("add_force", json!({"faces": ["P.edge1"], "vector": [0, 0, -1]}))]);
    assert!(err("solve", json!({})).contains("support"));

    // analyses without shell support fail in preflight and in the solver
    run(&c, &[("clear_loads", json!({})), ("set_analysis", json!({"type": "steady_thermal"})), ("add_temperature", json!({"faces": ["P.edge0"], "value": 50}))]);
    let pf = run(&c, &[("preflight", json!({}))]);
    assert!(pf["items"].as_array().unwrap().iter().any(|x| x["code"] == "shells" && x["status"] == "fail"), "{pf}");
    assert!(err("solve", json!({})).contains("Static Structural and Modal"));
    run(&c, &[("set_analysis", json!({"type": "static_structural", "large_deflection": true}))]);
    assert!(err("solve", json!({})).contains("large deflection"));

    // save / open keeps the sheet and its thickness; VTK export writes the shell quads
    let dir = tempfile::tempdir().unwrap();
    let proj = dir.path().join("sheet.simcraft");
    run(&c, &[("set_analysis", json!({"type": "static_structural", "large_deflection": false})), ("clear_loads", json!({})), ("add_fixed_support", json!({"faces": ["P.edge3"]})), ("add_force", json!({"faces": ["P.edge1"], "vector": [0, 0, -10]})), ("solve", json!({}))]);
    let w0 = -probe(&c, [100.0, 25.0, 0.0], "deformation_z");
    let vtk = dir.path().join("sheet.vtk");
    run(&c, &[("export_vtk", json!({"path": vtk.to_string_lossy()})), ("save_project", json!({"path": proj.to_string_lossy()}))]);
    let text = std::fs::read_to_string(&vtk).unwrap();
    assert!(text.contains("shell_thickness_mm"));
    let c2 = new_core();
    run(&c2, &[("open_project", json!({"path": proj.to_string_lossy()})), ("solve", json!({}))]);
    let w1 = -probe(&c2, [100.0, 25.0, 0.0], "deformation_z");
    assert!((w0 - w1).abs() < 1e-9 * w0.abs().max(1e-12) && w0 > 0.0, "{w0} vs {w1}");
    // 2 mm thick: cantilever plate strip w ≈ F L³ / (3 E' I)
    let i = 50.0 * 8.0 / 12.0;
    assert!(w0 > 10.0 * 1e6 / (3.0 * 200e3 / 0.91 * i) && w0 < 10.0 * 1e6 / (3.0 * 200e3 * i) * 1.05, "{w0}");
}

#[test]
fn tutorial_sheet_bracket() {
    // docs/TUTORIALS.md Tutorial 7, step by step through the tool API
    let c = new_core();
    let solve = |c: &Shared, t: f64| -> (Value, f64) {
        let r = run(
            c,
            &[
                ("edit_body", json!({"name": "Arm", "thickness": t})),
                ("edit_body", json!({"name": "Flange", "thickness": t})),
                ("solve", json!({})),
            ],
        );
        (r, -probe(c, [120.0, 20.0, 25.0], "deformation_z"))
    };
    run(
        &c,
        &[
            ("new_model", json!({})),
            ("add_box", json!({"name": "Post", "min": [-10, -10, -40], "size": [20, 60, 50]})),
            ("add_plate", json!({"name": "Arm", "origin": [0, 0, 0], "u": [120, 0, 0], "v": [0, 40, 0], "thickness": 3})),
            ("add_plate", json!({"name": "Flange", "origin": [120, 0, 0], "u": [0, 40, 0], "v": [0, 0, 25], "thickness": 3})),
            ("set_material", json!({"material": "Aluminum 6061-T6"})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("add_fixed_support", json!({"faces": ["Post.zmin"]})),
            ("add_force", json!({"faces": ["Flange.edge2"], "vector": [0, 0, -20]})),
            ("set_mesh", json!({"element_size_mm": 4})),
        ],
    );
    let (r2, w2) = solve(&c, 3.0);
    assert!(q(&r2, "Shell nodes bonded to solids") > 0.0);
    assert!(q(&r2, "Shell elements") > 0.0);
    // peak shell stress at the arm root (x ≈ 10 mm) rather than out at the flange
    let root = probe(&c, [12.0, 20.0, 0.0], "von_mises");
    let mid = probe(&c, [70.0, 20.0, 0.0], "von_mises");
    assert!(root > 1.5 * mid, "root {root} vs mid {mid}");
    let (_, w3) = solve(&c, 4.0);
    let ratio = w3 / w2;
    println!("tip w: t = 3 → {w2:.4} mm, t = 4 → {w3:.4} mm, ratio {ratio:.3} (thin-sheet (3/4)³ = 0.42)");
    assert!((1.0..2.0).contains(&w2), "tip {w2} mm (tutorial says about 1.5)");
    assert!((ratio - 0.42).abs() < 0.05, "ratio {ratio}");
}

#[test]
fn sheet_bonded_to_octree_solid() {
    // the bonded strip again, with the block on a locally refined (octree) mesh: hanging nodes in
    // the solid must not disturb the shell ties
    let tip = |refine: bool| -> f64 {
        let c = new_core();
        let mut mesh = json!({"element_size_mm": 2.5});
        if refine {
            mesh = json!({"element_size_mm": 5.0, "refinements": [{"body": "Strip", "size_mm": 2.5}, {"body": "Block", "size_mm": 2.5}], "max_levels": 2});
        }
        run(
            &c,
            &[
                ("new_model", json!({})),
                ("add_box", json!({"name": "Block", "min": [-10, -5, -10], "size": [20, 30, 20], "material": "Structural Steel"})),
                ("add_plate", json!({"name": "Strip", "origin": [0, 0, 0], "u": [100, 0, 0], "v": [0, 20, 0], "thickness": 2.0, "material": "Structural Steel"})),
                ("set_analysis", json!({"type": "static_structural"})),
                ("set_mesh", mesh),
                ("add_fixed_support", json!({"faces": ["Block.xmin"]})),
                ("add_force", json!({"faces": ["Strip.edge1"], "vector": [0, 0, -10.0]})),
                ("solve", json!({})),
            ],
        );
        -probe(&c, [100.0, 10.0, 0.0], "deformation_z")
    };
    let (u, o) = (tip(false), tip(true));
    println!("uniform {u:.5} mm, octree {o:.5} mm");
    close("octree vs uniform bonded strip", o, u, 0.03);
}

#[test]
fn shells_render() {
    // geometry and result pictures include the sheets (both sides lit, no panics on shell faces)
    let c = new_core();
    run(
        &c,
        &[
            ("add_box", json!({"name": "Post", "min": [-10, -10, -40], "size": [20, 60, 50]})),
            ("add_plate", json!({"name": "Arm", "origin": [0, 0, 0], "u": [120, 0, 0], "v": [0, 40, 0], "thickness": 2})),
            ("add_cylinder_shell", json!({"name": "Pipe", "base": [-5, 20, -20], "axis": "x", "radius": 6, "length": 60, "thickness": 1})),
            ("set_analysis", json!({"type": "static_structural"})),
            ("set_mesh", json!({"element_size_mm": 4})),
            ("add_fixed_support", json!({"faces": ["Post.zmin"]})),
            ("add_force", json!({"faces": ["Arm.edge1"], "vector": [0, 0, -200]})),
        ],
    );
    let geo = c.call("render_image", &json!({"show_results": false, "view": "iso", "width": 640, "height": 420})).unwrap();
    run(&c, &[("solve", json!({}))]);
    let res = c.call("render_image", &json!({"field": "von_mises", "view": "iso", "width": 640, "height": 420})).unwrap();
    let res0 = c.call("render_image", &json!({"field": "von_mises", "view": "iso", "deformation_scale": 0, "width": 640, "height": 420})).unwrap();
    let sec = c.call("render_image", &json!({"field": "von_mises", "view": "iso", "section": "y", "section_position": 0.5, "width": 640, "height": 420})).unwrap();
    for (name, o) in [("geometry", &geo), ("von_mises", &res), ("von_mises_undeformed", &res0), ("section", &sec)] {
        let png = o.image_png.as_ref().expect("png");
        assert!(png.len() > 2000, "{name} image too small");
        if let Ok(dir) = std::env::var("SIMCRAFT_TEST_IMAGES") {
            std::fs::write(format!("{dir}/shells_{name}.png"), png).unwrap();
        }
    }
}
