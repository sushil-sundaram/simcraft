//! P2.8 transient CFD: implicit time stepping (flow and conjugate heat transfer) and k-ω SST.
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
    r["quantities"].as_array().unwrap().iter().find(|q| q["name"].as_str().unwrap().starts_with(name)).unwrap_or_else(|| panic!("no '{name}' in {}", r["quantities"]))["value"].as_f64().unwrap()
}

fn block_in_duct(c: &Shared) {
    call(c, "new_model", json!({}));
    call(c, "add_box", json!({"name": "Block", "min": [30, 5, 5], "size": [10, 10, 10], "material": "Aluminum 6061-T6"}));
    call(c, "add_enclosure", json!({"min": [0, 0, 0], "size": [100, 20, 20], "material": "Air"}));
    call(c, "set_analysis", json!({"type": "conjugate_heat_transfer", "reference_temperature": 20}));
    call(c, "set_mesh", json!({"element_size_mm": 2.5}));
    call(c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": 1.0, "temperature": 20}));
    call(c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    call(c, "add_heat_generation", json!({"body": "Block", "power": 1.0}));
}

/// Heat-up of a block in a duct (Bi ≪ 1): the mean temperature follows the lumped model
/// ΔT(t) = ΔT_ss (1 − e^{−t/τ}), τ = m c ΔT_ss / P, with ΔT_ss from the steady solution.
#[test]
fn block_heat_up_vs_lumped_model() {
    let c = new_core();
    block_in_duct(&c);
    call(&c, "set_analysis", json!({"type": "conjugate_heat_transfer", "reference_temperature": 20}));
    let ss = solve(&c);
    let dtss = qty(&ss, "Mean temperature of Block") - 20.0;
    let (rho, cp) = (2700.0, 896.0);
    let tau = rho * 1e-6 * cp * dtss / 1.0;
    call(&c, "set_analysis", json!({"type": "conjugate_heat_transfer", "flow_time": "transient", "end_time": tau, "time_steps": 40, "reference_temperature": 20}));
    let tr = solve(&c);
    let dt_end = qty(&tr, "Mean temperature of Block") - 20.0;
    let want = dtss * (1.0 - (-1f64).exp());
    eprintln!("ΔT_ss {dtss:.3} K, τ {tau:.2} s; after τ: {dt_end:.3} K (lumped {want:.3} K); frames {}", tr["time_points"]);
    assert!((dt_end - want).abs() < 0.03 * want, "ΔT(τ) {dt_end} vs lumped {want}");
    assert!(tr["time_points"].as_u64().unwrap() >= 20);
}

/// Circular cylinder at Re = 100 (quasi-2D, slip side walls), D = 10 mm, cell `hh` mm: vortex
/// shedding Strouhal number and mean drag coefficient.
fn cylinder(hh: f64, upstream: f64, end: f64, steps: usize) -> (f64, f64) {
    let (d, u) = (0.010f64, 0.150f64);
    let c = new_core();
    call(&c, "new_model", json!({}));
    call(&c, "add_cylinder", json!({"name": "Cyl", "base": [upstream, 100.0 + 0.4 * hh, 0], "axis": "z", "radius": 5, "height": hh}));
    call(&c, "add_enclosure", json!({"min": [0, 0, 0], "size": [upstream + 120.0, 200, hh], "material": "Air"}));
    call(&c, "set_analysis", json!({"type": "fluid", "flow_time": "transient", "end_time": end, "time_steps": steps, "inner_iterations": 20, "average_from": 0.5}));
    call(&c, "set_mesh", json!({"element_size_mm": hh}));
    call(&c, "add_symmetry", json!({"faces": ["Enclosure.ymin", "Enclosure.ymax", "Enclosure.zmin", "Enclosure.zmax"]}));
    call(&c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": u}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    let t0 = std::time::Instant::now();
    let r = solve(&c);
    let st = qty(&r, "Shedding frequency") * d / u;
    let cd = qty(&r, "Mean force on solids X") / (0.5 * 1.204 * u * u * d * hh * 1e-3);
    eprintln!("h {hh} mm: St {st:.3} (0.164), Cd {cd:.3} (1.33); {:.0} s", t0.elapsed().as_secs_f64());
    (st, cd)
}

/// Re = 100 cylinder at D/h = 10 (5 % blockage): shedding appears and its Strouhal number and
/// drag are within the discretisation error of a coarse voxel cylinder.
#[test]
#[ignore]
fn cylinder_re100_shedding() {
    let (st, cd) = cylinder(1.0, 40.0, 8.0, 400);
    assert!((st - 0.164).abs() < 0.10 * 0.164, "Strouhal {st}");
    assert!((cd - 1.33).abs() < 0.20 * 1.33, "Cd {cd}");
}

/// The same at D/h = 20 with 5 D upstream: closer to the unconfined St 0.164, Cd 1.33.
#[test]
#[ignore]
fn cylinder_re100_fine() {
    let (st, cd) = cylinder(0.5, 50.0, 8.0, 400);
    assert!((st - 0.164).abs() < 0.07 * 0.164, "Strouhal {st}");
    assert!((cd - 1.33).abs() < 0.12 * 1.33, "Cd {cd}");
}

const NU_AIR: f64 = 1.81e-5 / 1.204;

fn probe(c: &Shared, p: [f64; 3], f: &str) -> f64 {
    call(c, "probe", json!({"point": p}))["values"][f].as_f64().unwrap()
}

/// Fully developed turbulent channel (2δ = 20 mm, U = 15 m/s, Re ≈ 20 000): pressure gradient vs
/// Dean's correlation c_f = 0.073 Re^−¼, with k-ω SST and with LVEL.
fn channel(model: &str) -> f64 {
    let c = new_core();
    let (ub, two_delta) = (15.0, 0.02);
    call(&c, "add_enclosure", json!({"min": [0, 0, 0], "size": [1000, 1, 20]}));
    call(&c, "set_analysis", json!({"type": "fluid", "turbulence": model, "cfd_scheme": "simple", "max_iterations": 20000}));
    call(&c, "set_mesh", json!({"element_size_mm": 1}));
    call(&c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": ub}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    call(&c, "add_symmetry", json!({"faces": ["Enclosure.ymin", "Enclosure.ymax"]}));
    let r = solve(&c);
    let dpdx = (probe(&c, [600.0, 0.5, 10.0], "fluid_pressure") - probe(&c, [900.0, 0.5, 10.0], "fluid_pressure")) / 0.3;
    let re = ub * two_delta / NU_AIR;
    let tau = 0.073 * re.powf(-0.25) * 0.5 * 1.204 * ub * ub;
    let want = tau / (two_delta / 2.0);
    let err = (dpdx - want) / want;
    eprintln!("{model}: dp/dx {dpdx:.2} Pa/m (Dean {want:.2}), error {:+.1} %; ν ratio {}; {} — {}", err * 100.0, qty(&r, "Peak turbulent"), r["info"]["solver"], r["warnings"]);
    err
}

#[test]
fn sst_channel_friction_vs_dean() {
    let e_sst = channel("sst");
    let e_lvel = channel("lvel");
    assert!(e_sst.abs() < 0.12, "SST error {e_sst}");
    assert!(e_sst.abs() <= e_lvel.abs() + 0.01, "SST {e_sst} should be at least as close to Dean as LVEL {e_lvel}");
}

/// Backward-facing step (Driver & Seegmiller 1985) at cell `hh` mm: step H = 10 mm, expansion 9/8,
/// Re_H = 37 500, k-ω SST. Returns x_r/H where the near-floor velocity changes sign (6.26 measured).
fn bfs(hh: f64, its: usize) -> f64 {
    let u = 37_500.0 * NU_AIR / 0.010;
    let c = new_core();
    call(&c, "new_model", json!({}));
    call(&c, "add_box", json!({"name": "Step", "min": [0, 0, 0], "size": [100, hh, 10], "material": "Aluminum 6061-T6"}));
    call(&c, "add_enclosure", json!({"min": [0, 0, 0], "size": [400, hh, 90], "material": "Air"}));
    call(&c, "set_analysis", json!({"type": "fluid", "turbulence": "sst", "cfd_scheme": "simple", "max_iterations": its}));
    call(&c, "set_mesh", json!({"element_size_mm": hh}));
    call(&c, "add_inlet", json!({"faces": ["Enclosure.xmin"], "velocity": u}));
    call(&c, "add_outlet", json!({"faces": ["Enclosure.xmax"], "pressure": 0}));
    call(&c, "add_symmetry", json!({"faces": ["Enclosure.ymin", "Enclosure.ymax"]}));
    let t0 = std::time::Instant::now();
    let r = solve(&c);
    let mut prev = f64::NAN;
    let mut xr = f64::NAN;
    let mut x = 100.0 + 0.5 * hh;
    while x < 399.0 {
        let v = probe(&c, [x, 0.5 * hh, 0.5 * hh], "velocity_x");
        if prev < 0.0 && v >= 0.0 {
            xr = x - 100.0 - hh * v / (v - prev);
            break;
        }
        prev = v;
        x += hh;
    }
    eprintln!("h {hh}: reattachment x_r/H = {:.2} (6.26); {:.0} s; {} — {}", xr / 10.0, t0.elapsed().as_secs_f64(), r["info"]["solver"], r["warnings"]);
    xr / 10.0
}

#[test]
#[ignore]
fn backward_facing_step_reattachment() {
    // 20 cells per step height (x_r/H 4.03 at 5, 4.62 at 10, 5.36 at 20: converging upwards)
    let xr = bfs(0.5, 20000);
    assert!((xr - 6.26).abs() < 0.15 * 6.26, "x_r/H {xr}");
}


