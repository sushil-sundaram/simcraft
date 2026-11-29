//! P2.9 validation: large deflection and hyperelasticity against closed-form solutions.
use serde_json::{Value, json};
use simcraft::hyper::Law;
use simcraft::session::{Shared, new_core};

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
fn fld(r: &Value, f: &str, which: &str) -> f64 {
    r["fields"][f][which].as_f64().unwrap_or_else(|| panic!("no field {f} in {r}"))
}
fn reaction(r: &Value, id: u64) -> [f64; 3] {
    let v = &r["reactions"].as_array().unwrap().iter().find(|x| x["load_id"] == id).unwrap()["force_n"];
    [0, 1, 2].map(|i| v[i].as_f64().unwrap())
}
fn close(name: &str, got: f64, want: f64, tol: f64) {
    let err = (got - want).abs() / want.abs();
    println!("{name}: got {got:.6e}, theory {want:.6e}, error {:.2}%", err * 100.0);
    assert!(err < tol, "{name} off by {:.1}%", err * 100.0);
}

/// Homogeneous stretch (λ along x; y and z free if `biaxial` is false, else λ along y too):
/// exact nominal stress P_xx [MPa] of the compressible law, solving for the free stretch.
fn homogeneous(law: &Law, l: f64, biaxial: bool) -> f64 {
    let s_free = |t: f64| {
        let c = if biaxial { [[l * l, 0.0, 0.0], [0.0, l * l, 0.0], [0.0, 0.0, t * t]] } else { [[l * l, 0.0, 0.0], [0.0, t * t, 0.0], [0.0, 0.0, t * t]] };
        law.stress_tangent(&c).0
    };
    let free = if biaxial { 2 } else { 1 };
    let (mut lo, mut hi) = (0.05, 2.0);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if s_free(mid)[free] > 0.0 { hi = mid } else { lo = mid }
    }
    let t = 0.5 * (lo + hi);
    l * s_free(t)[0] * 1e-6
}

fn rubber_block(c: &Shared, biaxial: bool, stretch: f64) -> Value {
    let mut calls = vec![
        ("define_material", json!({"name": "Rubber", "based_on": "Natural Rubber", "hyperelastic_model": "mooney_rivlin", "c10_mpa": 0.16, "c01_mpa": 0.014, "poisson_ratio": 0.49})),
        ("add_box", json!({"name": "Block", "size": [10, 10, 10], "material": "Rubber"})),
        ("set_mesh", json!({"element_size_mm": 2.5})),
        ("set_analysis", json!({"type": "static_structural", "large_deflection": true, "load_steps": 10})),
        ("add_displacement", json!({"faces": ["Block.xmin"], "x": 0})),
        ("add_displacement", json!({"faces": ["Block.ymin"], "y": 0})),
        ("add_displacement", json!({"faces": ["Block.zmin"], "z": 0})),
        ("add_displacement", json!({"faces": ["Block.xmax"], "x": 10.0 * (stretch - 1.0)})),
    ];
    if biaxial {
        calls.push(("add_displacement", json!({"faces": ["Block.ymax"], "y": 10.0 * (stretch - 1.0)})));
    }
    calls.push(("solve", json!({})));
    run(c, &calls)
}

#[test]
fn uniaxial_and_biaxial_rubber_vs_closed_form() {
    let mut m = simcraft::material::find(&simcraft::material::library(), "Natural Rubber").unwrap();
    m.poisson_ratio = 0.49;
    m.hyperelastic = Some(simcraft::material::Hyperelastic { model: "mooney_rivlin".into(), c10_mpa: 0.16, c01_mpa: 0.014, c20_mpa: 0.0, c30_mpa: 0.0 });
    let law = Law::of(&m);
    for (biaxial, l) in [(false, 2.0), (false, 0.7), (true, 1.6)] {
        let c = new_core();
        let r = rubber_block(&c, biaxial, l);
        let p_fe = reaction(&r, 4)[0] / 100.0;
        let p_exact = homogeneous(&law, l, biaxial);
        // incompressible Mooney–Rivlin closed forms
        let p_inc = if biaxial { 2.0 * (l - l.powi(-5)) * (0.16 + 0.014 * l * l) } else { 2.0 * (l - l.powi(-2)) * (0.16 + 0.014 / l) };
        let name = format!("{} λ = {l}", if biaxial { "equibiaxial" } else { "uniaxial" });
        close(&format!("{name}: nominal stress vs exact homogeneous (ν 0.49)"), p_fe, p_exact, 0.005);
        close(&format!("{name}: nominal stress vs incompressible closed form"), p_fe, p_inc, 0.04);
    }
}

#[test]
fn fit_recovers_mooney_rivlin_constants() {
    let uni: Vec<[f64; 2]> = (1..12).map(|i| {
        let l = 1.0 + 0.2 * i as f64;
        [l, 2.0 * (l - l.powi(-2)) * (0.16 + 0.014 / l)]
    }).collect();
    let (h, rms) = simcraft::material::fit_hyperelastic("mooney_rivlin", &uni, &[]).unwrap();
    assert!(rms < 1e-9 && (h.c10_mpa - 0.16).abs() < 1e-9 && (h.c01_mpa - 0.014).abs() < 1e-9, "{h:?}, rms {rms}");
    // through the tool: Yeoh fit to the same data stays close
    let c = new_core();
    let r = run(&c, &[("define_material", json!({"name": "Fitted", "based_on": "Natural Rubber", "hyperelastic_model": "yeoh", "uniaxial_data": uni}))]);
    assert!(r["fit"]["rms_relative_error"].as_f64().unwrap() < 0.05, "{r}");
}

/// Steel cantilever 100 × 5 × 5 mm with ν = 0, dead tip load P = k EI / L².
fn cantilever(c: &Shared, k: f64, steps: usize) -> Value {
    let ei = 200e9 * (5e-3f64).powi(4) / 12.0;
    let p = k * ei / 0.1f64.powi(2);
    run(c, &[
        ("define_material", json!({"name": "Steel nu0", "based_on": "Structural Steel", "poisson_ratio": 0.0})),
        ("add_box", json!({"name": "Beam", "size": [100, 5, 5], "material": "Steel nu0"})),
        ("set_mesh", json!({"element_size_mm": 1.25})),
        ("set_analysis", json!({"type": "static_structural", "large_deflection": true, "load_steps": steps})),
        ("add_fixed_support", json!({"faces": ["Beam.xmin"]})),
        ("add_force", json!({"faces": ["Beam.xmax"], "vector": [0, 0, -p]})),
        ("solve", json!({})),
    ])
}

#[test]
fn bisshopp_drucker_cantilever() {
    // tip deflections of the elastica under a dead vertical tip load (Bisshopp & Drucker 1945;
    // Mattiasson 1981): k = PL²/EI → (horizontal u/L, vertical v/L)
    for (k, u_ref, v_ref) in [(1.0, 0.05643, 0.30172), (3.0, 0.25442, 0.60325), (10.0, 0.55500, 0.81061)] {
        let c = new_core();
        let r = cantilever(&c, k, 10);
        assert!((q(&r, "Load factor reached") - 1.0).abs() < 1e-9, "{r}");
        // mid-thickness tip node
        let pr = run(&c, &[("probe", json!({"point": [100, 2.5, 2.5]}))]);
        let ux = -pr["values"]["deformation_x"].as_f64().unwrap() / 100.0;
        let vz = -pr["values"]["deformation_z"].as_f64().unwrap() / 100.0;
        close(&format!("k = {k}: vertical tip deflection v/L"), vz, v_ref, 0.02);
        close(&format!("k = {k}: horizontal tip deflection u/L"), ux, u_ref, 0.04);
        println!("  increments {}, Newton iterations {}, {} s", q(&r, "Load increments"), q(&r, "Newton iterations"), r["info"]["seconds"]);
    }
}

#[test]
fn linear_limit_matches_linear_solver() {
    // a tiny load: large-deflection result = linear static result
    let c = new_core();
    let r = cantilever(&c, 0.001, 1);
    let v_nl = -fld(&r, "deformation_z", "min");
    let c2 = new_core();
    let ei = 200e9 * (5e-3f64).powi(4) / 12.0;
    let p = 0.001 * ei / 0.01;
    let r2 = run(&c2, &[
        ("define_material", json!({"name": "Steel nu0", "based_on": "Structural Steel", "poisson_ratio": 0.0})),
        ("add_box", json!({"name": "Beam", "size": [100, 5, 5], "material": "Steel nu0"})),
        ("set_mesh", json!({"element_size_mm": 1.25})),
        ("set_analysis", json!({"type": "static_structural"})),
        ("add_fixed_support", json!({"faces": ["Beam.xmin"]})),
        ("add_force", json!({"faces": ["Beam.xmax"], "vector": [0, 0, -p]})),
        ("solve", json!({})),
    ]);
    let v_lin = -fld(&r2, "deformation_z", "min");
    close("small load: large-deflection vs linear tip deflection", v_nl, v_lin, 0.002);
}

#[test]
fn elastica_column_post_buckling() {
    // cantilever column under an axial tip load P = 1.1517 P_cr (Euler elastica with tip
    // rotation 60°: P/P_cr = (2K(k)/π)², k = sin 30°): lateral tip deflection δ/L = 2k/K(k) =
    // 0.5932, axial shortening 1 − (2E(k)/K(k) − 1) = 0.2590
    let ei = 200e9 * (5e-3f64).powi(4) / 12.0;
    let pcr = std::f64::consts::PI.powi(2) * ei / (4.0 * 0.1f64.powi(2));
    let p = 1.1517 * pcr;
    let c = new_core();
    let r = run(&c, &[
        ("define_material", json!({"name": "Steel nu0", "based_on": "Structural Steel", "poisson_ratio": 0.0})),
        ("add_box", json!({"name": "Column", "size": [5, 5, 100], "material": "Steel nu0"})),
        ("set_mesh", json!({"element_size_mm": 1.25})),
        ("set_analysis", json!({"type": "static_structural", "large_deflection": true, "load_steps": 20})),
        ("add_fixed_support", json!({"faces": ["Column.zmin"]})),
        // axial load with a 0.1 % lateral imperfection force
        ("add_force", json!({"faces": ["Column.zmax"], "vector": [p * 1e-3, 0, -p]})),
        ("solve", json!({})),
    ]);
    assert!((q(&r, "Load factor reached") - 1.0).abs() < 1e-9, "{r}");
    let pr = run(&c, &[("probe", json!({"point": [2.5, 2.5, 100]}))]);
    let dx = pr["values"]["deformation_x"].as_f64().unwrap() / 100.0;
    let dz = -pr["values"]["deformation_z"].as_f64().unwrap() / 100.0;
    close("post-buckled lateral tip deflection δ/L", dx, 0.5932, 0.03);
    close("post-buckled axial shortening", dz, 0.2590, 0.04);
}

#[test]
fn inflated_thick_cylinder_follower_pressure() {
    // plane-strain neo-Hookean tube A = 10, B = 20 mm, μ = 0.2 MPa, internal pressure p = 0.4 μ:
    // p = μ [ln(λa/λb) + 1/(2λb²) − 1/(2λa²)] with b² = B² + a² − A² (incompressible)
    let (aa, bb, mu) = (10.0f64, 20.0f64, 0.2f64);
    let p = 0.4 * mu;
    let p_of = |la: f64| {
        let a = la * aa;
        let lb = (bb * bb + a * a - aa * aa).sqrt() / bb;
        mu * ((la / lb).ln() + 0.5 / (lb * lb) - 0.5 / (la * la))
    };
    let (mut lo, mut hi) = (1.0, 5.0);
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if p_of(mid) > p { hi = mid } else { lo = mid }
    }
    let la = 0.5 * (lo + hi);
    let c = new_core();
    let r = run(&c, &[
        ("define_material", json!({"name": "NH", "based_on": "Natural Rubber", "hyperelastic_model": "neo_hookean", "c10_mpa": mu / 2.0, "poisson_ratio": 0.499})),
        ("add_cylinder", json!({"name": "Tube", "base": [0, 0, 0], "axis": "z", "radius": bb, "height": 2, "material": "NH"})),
        ("add_cylinder", json!({"name": "Bore", "base": [0, 0, -1], "axis": "z", "radius": aa, "height": 4, "operation": "subtract"})),
        ("add_box", json!({"name": "CutX", "min": [-25, -25, -1], "size": [25, 50, 4], "operation": "subtract"})),
        ("add_box", json!({"name": "CutY", "min": [0, -25, -1], "size": [25, 25, 4], "operation": "subtract"})),
        ("set_mesh", json!({"element_size_mm": 1})),
        ("set_analysis", json!({"type": "static_structural", "large_deflection": true, "load_steps": 10})),
        ("add_symmetry", json!({"faces": ["CutX.xmax", "CutY.ymax", "Tube.bottom", "Tube.top"]})),
        ("add_pressure", json!({"faces": ["Bore.side"], "value_mpa": p})),
        ("solve", json!({})),
    ]);
    assert!((q(&r, "Load factor reached") - 1.0).abs() < 1e-9, "{r}");
    let ua = fld(&r, "total_deformation", "max");
    close("inner radius stretch λa (follower pressure)", 1.0 + ua / aa, la, 0.03);
}

#[test]
fn pneumatic_bending_actuator() {
    // a silicone finger (Ecoflex 00-30) with an air channel near its top and a stiffer silicone
    // strain-limiting layer (Elastosil, ~10× stiffer) at the bottom bends downwards when the channel is pressurised (no closed form: a
    // behaviour check of the soft-robotics workflow)
    let c = new_core();
    let r = run(&c, &[
        ("add_box", json!({"name": "Finger", "size": [60, 10, 10], "material": "Silicone Ecoflex 00-30"})),
        ("add_box", json!({"name": "Channel", "min": [5, 2, 4], "size": [50, 6, 4], "operation": "subtract"})),
        ("add_box", json!({"name": "Layer", "min": [0, 0, -2], "size": [60, 10, 2], "material": "Silicone Elastosil M4601"})),
        ("set_mesh", json!({"element_size_mm": 1})),
        ("set_analysis", json!({"type": "static_structural", "large_deflection": true, "load_steps": 10})),
        ("add_fixed_support", json!({"faces": ["Finger.xmin", "Layer.xmin"]})),
        ("add_pressure", json!({"faces": ["Channel.xmin", "Channel.xmax", "Channel.ymin", "Channel.ymax", "Channel.zmin", "Channel.zmax"], "value_mpa": 0.008})),
        ("solve", json!({})),
    ]);
    println!("{}\n{}", r["quantities"], r["info"]);
    assert!((q(&r, "Load factor reached") - 1.0).abs() < 1e-9, "{r}");
    let pr = run(&c, &[("probe", json!({"point": [60, 5, 5]}))]);
    let dz = pr["values"]["deformation_z"].as_f64().unwrap();
    let dx = pr["values"]["deformation_x"].as_f64().unwrap();
    println!("tip: dx {dx:.2} mm, dz {dz:.2} mm, bending angle ≈ {:.0}°", (-dz).atan2(60.0 + dx).to_degrees());
    assert!(dz < -5.0, "the finger should bend towards the strain-limiting layer: dz = {dz}");
    assert!(q(&r, "Chamber volume change") > 0.0);
    // the history is monotonic in load
    let h = r["history"]["samples"].as_array().unwrap();
    assert!(h.windows(2).all(|w| w[1][1].as_f64() >= w[0][1].as_f64()));
}
