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

/// Two-resistor package (θJC 5, θJB 10 K/W, 2 W) with its board side held at 40 °C and
/// convection h = 50 W/m²K to 25 °C on the 20 × 20 mm top: the hand calculation of the network.
#[test]
fn compact_package_junction_temperature() {
    let c = new_core();
    call(&c, "new_model", json!({}));
    call(&c, "add_box", json!({"name": "U1", "min": [0, 0, 0], "size": [20, 20, 2], "material": "Structural Steel"}));
    call(&c, "set_analysis", json!({"type": "steady_thermal"}));
    call(&c, "set_mesh", json!({"element_size_mm": 1}));
    call(&c, "add_temperature", json!({"faces": ["U1.zmin"], "value": 40}));
    call(&c, "add_convection", json!({"faces": ["U1.zmax"], "coefficient": 50, "ambient": 25}));
    call(&c, "add_compact_package", json!({"body": "U1", "power": 2, "theta_jc": 5, "theta_jb": 10}));
    let r = solve(&c);
    let tj = qty(&r, "Junction temperature of U1");
    // network: P = (Tj − Tc)/θJC + (Tj − Tb)/θJB, (Tj − Tc)/θJC = hA (Tc − Ta), Tb = 40
    let (p, jc, jb, ha, ta, tb) = (2.0, 5.0, 10.0, 50.0 * 0.0004, 25.0, 40.0);
    // Tc = (Tj/θJC + hA Ta) / (1/θJC + hA)
    let a = 1.0 / jc - (1.0 / jc) * (1.0 / jc) / (1.0 / jc + ha);
    let tj_exact = (p + (1.0 / jc) * ha * ta / (1.0 / jc + ha) + tb / jb) / (a + 1.0 / jb);
    eprintln!("Tj {tj:.3} °C (network {tj_exact:.3} °C), case {:.3}, board heat {:.3} W", qty(&r, "Case (top) temperature of U1"), qty(&r, "Heat to the board from U1"));
    assert!((tj - tj_exact).abs() < 0.01, "Tj {tj} vs {tj_exact}");
}

/// The same package in conjugate heat transfer: on a copper block held at 40 °C with air flowing
/// over it. The θJB path must satisfy Tj ≈ T_board + θJB·Q_board, and the energy balance close.
#[test]
fn compact_package_in_cht() {
    let c = new_core();
    call(&c, "new_model", json!({}));
    call(&c, "add_box", json!({"name": "Block", "min": [10, 10, 0], "size": [40, 40, 4], "material": "Copper C101"}));
    call(&c, "add_box", json!({"name": "U1", "min": [20, 20, 4], "size": [20, 20, 2], "material": "Structural Steel"}));
    call(&c, "add_enclosure", json!({"min": [0, 0, 0], "size": [60, 60, 20], "material": "Air"}));
    call(&c, "set_analysis", json!({"type": "conjugate_heat_transfer", "reference_temperature": 25}));
    call(&c, "set_mesh", json!({"element_size_mm": 2}));
    call(&c, "add_temperature", json!({"faces": ["Block.zmin"], "value": 40}));
    call(&c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": 1, "temperature": 25}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    call(&c, "add_compact_package", json!({"body": "U1", "power": 2, "theta_jc": 5, "theta_jb": 10}));
    let r = solve(&c);
    let tj = qty(&r, "Junction temperature of U1");
    let qb = qty(&r, "Heat to the board from U1");
    let tb = qty(&r, "Max temperature of Block");
    eprintln!("Tj {tj:.3} °C, board heat {qb:.3} W, block {tb:.3} °C, energy balance {:.2} %", qty(&r, "Energy balance"));
    assert!(qb > 0.5 && qb < 2.0, "board heat {qb}");
    assert!((tj - (tb + 10.0 * qb)).abs() < 0.05 * (tj - 40.0), "Tj {tj} vs block {tb} + θJB·Q {qb}");
    assert!((qty(&r, "Energy balance") - 100.0).abs() < 2.0);
}

/// DC copper loss of a KiCad track (2 A through 19 mm of 0.5 mm × 35 µm copper) as a heat source:
/// the loss equals I²R from pcb_dc and all of it leaves through the board edge held at 25 °C.
#[test]
fn pcb_copper_loss_heat_source() {
    let board = r#"(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "dielectric 1" (type "core") (thickness 1.53)) (layer "B.Cu" (type "copper") (thickness 0.035))))
  (net 0 "") (net 1 "VBUS")
  (gr_rect (start 95 45) (end 125 55) (layer "Edge.Cuts") (width 0.1))
  (footprint "TestPoint" (layer "F.Cu") (at 100 50)
    (property "Reference" "TP1" (at 0 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VBUS")))
  (footprint "TestPoint" (layer "F.Cu") (at 120 50)
    (property "Reference" "TP2" (at 0 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VBUS")))
  (segment (start 100 50) (end 120 50) (width 0.5) (layer "F.Cu") (net 1))
)"#;
    let path = std::env::temp_dir().join(format!("simcraft-cooling-{}-dc.kicad_pcb", std::process::id()));
    std::fs::write(&path, board).unwrap();
    let path = path.to_string_lossy().to_string();
    let c = new_core();
    call(&c, "new_model", json!({}));
    call(&c, "import_kicad", json!({"path": path, "components": false}));
    call(&c, "set_analysis", json!({"type": "steady_thermal", "reference_temperature": 25}));
    call(&c, "set_mesh", json!({"element_size_mm": 0.5}));
    call(&c, "add_temperature", json!({"faces": ["Board.edge"], "value": 25}));
    call(&c, "add_pcb_copper_loss", json!({"body": "Board", "from": "TP1.1", "to": "TP2.1", "current": 2}));
    let dc = call(&c, "pcb_dc", json!({"from": "TP1.1", "to": "TP2.1", "current": 2}));
    let r = solve(&c);
    let loss = qty(&r, "Copper loss #2");
    let want = dc["power_w"].as_f64().unwrap();
    let out: f64 = r["reactions"].as_array().unwrap().iter().map(|x| x["heat_flow_w"].as_f64().unwrap_or(0.0)).sum();
    eprintln!("copper loss {loss:.4} W (pcb_dc I²R {want:.4} W), through the edge {out:.4} W, Tmax {}", r["fields"]["temperature"]["max"]);
    assert!((loss - want).abs() < 0.02 * want, "loss {loss} vs {want}");
    assert!((out.abs() - loss).abs() < 0.02 * loss, "edge heat {out} vs generated {loss}");
}
