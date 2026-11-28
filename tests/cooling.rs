//! P2.7 electronics-cooling components: grilles, porous media, fans, two-resistor packages.
use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, args: Value) -> Value {
    let r = c.call(tool, &args).unwrap_or_else(|e| panic!("{tool}({args}) failed: {e:#}"));
    serde_json::from_str(&r.text).unwrap_or_else(|_| json!({ "text": r.text }))
}

fn solve(c: &Shared) -> Value {
    let _ = call(c, "solve", json!({}));
    while c.is_busy() {
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    let st = call(c, "get_status", json!({}));
    if let Some(e) = st["last_error"].as_str() {
        panic!("async job failed: {e}");
    }
    call(c, "get_results", json!({}))
}

fn qty(r: &Value, name: &str) -> f64 {
    r["quantities"].as_array().unwrap().iter().find(|q| q["name"].as_str().unwrap().contains(name)).unwrap_or_else(|| panic!("no '{name}' in {}", r["quantities"]))["value"].as_f64().unwrap()
}

const RHO_AIR: f64 = 1.204;
const MU_AIR: f64 = 1.81e-5;

/// 200 × 40 × 40 mm frictionless duct (slip walls) with a body across it at x = 96..`96+t`.
fn duct(c: &Shared, part_thick: f64) {
    call(c, "new_model", json!({}));
    call(c, "add_box", json!({"name": "Part", "min": [96, 0, 0], "size": [part_thick, 40, 40], "material": "Aluminum 6061-T6"}));
    call(c, "add_enclosure", json!({"min": [0, 0, 0], "size": [200, 40, 40], "material": "Air"}));
    call(c, "set_analysis", json!({"type": "fluid", "cfd_scheme": "simple", "max_iterations": 3000}));
    call(c, "set_mesh", json!({"element_size_mm": 4}));
    call(c, "add_symmetry", json!({"faces": ["Enclosure.ymin", "Enclosure.ymax", "Enclosure.zmin", "Enclosure.zmax"]}));
}

/// Perforated plate (50 % open): Δp = ζ ½ρu² with Idelchik's ζ.
#[test]
fn grille_pressure_drop() {
    let c = new_core();
    duct(&c, 8.0);
    call(&c, "add_grille", json!({"body": "Part", "open_area": 0.5}));
    call(&c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": 2.0}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    let r = solve(&c);
    let zeta = (0.707 * 0.5f64.powf(0.375) + 0.5).powi(2) / 0.25;
    let want = zeta * 0.5 * RHO_AIR * 4.0;
    let dp = qty(&r, "(Part): pressure drop");
    let q = qty(&r, "(Part): flow");
    eprintln!("ζ {zeta:.3}: Δp {dp:.3} Pa (Idelchik {want:.3}), flow {q:.2} m³/h; {}", r["warnings"]);
    assert!((dp - want).abs() < 0.04 * want, "grille Δp {dp} vs {want}");
    assert!((q - 2.0 * 0.04 * 0.04 * 3600.0).abs() < 0.02 * q);
}

/// Porous block (Darcy, K = 1e-7 m², 40 mm thick): Δp = μuL/K.
#[test]
fn porous_darcy_pressure_drop() {
    let c = new_core();
    duct(&c, 40.0);
    call(&c, "add_porous_medium", json!({"body": "Part", "permeability_m2": 1e-7}));
    call(&c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": 0.05}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    let r = solve(&c);
    let want = MU_AIR * 0.05 * 0.040 / 1e-7;
    let dp = qty(&r, "(Part): pressure drop");
    eprintln!("Darcy Δp {dp:.4} Pa (μuL/K {want:.4})");
    assert!((dp - want).abs() < 0.04 * want, "porous Δp {dp} vs {want}");
}

/// Intake fan against a grille: the operating point is where the fan curve meets the system
/// curve Δp = ζ ½ρ(Q/A)².
#[test]
fn fan_operating_point() {
    let c = new_core();
    duct(&c, 8.0);
    call(&c, "add_grille", json!({"body": "Part", "open_area": 0.5}));
    call(&c, "add_fan", json!({"faces": ["Enclosure.xmin"], "curve": [[0, 30], [50, 18], [100, 0]]}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    let r = solve(&c);
    let q = qty(&r, "Fan #3: operating flow");
    let dp = qty(&r, "Fan #3: operating pressure rise");
    // intersection by bisection
    let zeta = (0.707 * 0.5f64.powf(0.375) + 0.5).powi(2) / 0.25;
    let fan = |q: f64| if q <= 50.0 { 30.0 - 12.0 * q / 50.0 } else { 18.0 - 18.0 * (q - 50.0) / 50.0 };
    let sys = |q: f64| zeta * 0.5 * RHO_AIR * (q / 3600.0 / 0.0016f64).powi(2);
    let (mut lo, mut hi) = (0.0, 100.0);
    for _ in 0..60 {
        let m = 0.5 * (lo + hi);
        if fan(m) > sys(m) { lo = m } else { hi = m }
    }
    eprintln!("fan operating point {q:.2} m³/h at {dp:.2} Pa; fan ∩ system {lo:.2} m³/h at {:.2} Pa", fan(lo));
    for qq in r["quantities"].as_array().unwrap() { eprintln!("   {} = {}", qq["name"], qq["value"]); }
    eprintln!("warnings {}", r["warnings"]);
    assert!((q - lo).abs() < 0.03 * lo, "operating flow {q} vs {lo}");
    assert!((dp - fan(lo)).abs() < 0.05 * fan(lo), "operating Δp {dp} vs {}", fan(lo));
}

/// A fan inside the duct (thin body) pushing air from one vent to another through a grille.
#[test]
fn internal_fan_operating_point() {
    let c = new_core();
    call(&c, "new_model", json!({}));
    call(&c, "add_box", json!({"name": "Grille", "min": [136, 0, 0], "size": [8, 40, 40], "material": "Aluminum 6061-T6"}));
    call(&c, "add_box", json!({"name": "Fan", "min": [48, 0, 0], "size": [8, 40, 40], "material": "Aluminum 6061-T6"}));
    call(&c, "add_enclosure", json!({"min": [0, 0, 0], "size": [200, 40, 40], "material": "Air"}));
    call(&c, "set_analysis", json!({"type": "fluid", "cfd_scheme": "simple", "max_iterations": 3000}));
    call(&c, "set_mesh", json!({"element_size_mm": 4}));
    call(&c, "add_symmetry", json!({"faces": ["Enclosure.ymin", "Enclosure.ymax", "Enclosure.zmin", "Enclosure.zmax"]}));
    call(&c, "add_grille", json!({"body": "Grille", "open_area": 0.5}));
    call(&c, "add_fan", json!({"body": "Fan", "curve": [[0, 30], [50, 18], [100, 0]], "direction": [1, 0, 0]}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmin"], "pressure": 0}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    let r = solve(&c);
    let q = qty(&r, "(Fan): flow");
    let zeta = (0.707 * 0.5f64.powf(0.375) + 0.5).powi(2) / 0.25;
    let fan = |q: f64| if q <= 50.0 { 30.0 - 12.0 * q / 50.0 } else { 18.0 - 18.0 * (q - 50.0) / 50.0 };
    // system: the grille plus the dynamic pressure the air picks up entering from rest
    let sys = |q: f64| (zeta + 1.0) * 0.5 * RHO_AIR * (q / 3600.0 / 0.0016f64).powi(2);
    let (mut lo, mut hi) = (0.0, 100.0);
    for _ in 0..60 {
        let m = 0.5 * (lo + hi);
        if fan(m) > sys(m) { lo = m } else { hi = m }
    }
    eprintln!("internal fan {q:.2} m³/h at {:.2} Pa; fan ∩ system {lo:.2} m³/h; {}", qty(&r, "(Fan): operating pressure rise"), r["warnings"]);
    assert!((q - lo).abs() < 0.06 * lo, "internal fan flow {q} vs {lo}");
}
