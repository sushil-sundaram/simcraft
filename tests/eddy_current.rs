//! P2.10 validation: eddy currents and induction heating against closed-form solutions.
//!
//! The skin-effect cases are 2-D: a thin slice of an infinitely long solenoid with flux-normal
//! (Symmetry) end planes, so the exact infinite-length solutions apply with no end effects.
//! Inside an infinite solenoid the air field is uniform, H0 = coil current per unit length.
use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::f64::consts::PI;

const MU0: f64 = 1.256_637_062_12e-6;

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
fn freq_for_delta(sigma: f64, delta_mm: f64) -> f64 {
    2.0 / (2.0 * PI * MU0 * sigma * (delta_mm * 1e-3).powi(2))
}

type Cx = (f64, f64);
fn cmul(a: Cx, b: Cx) -> Cx {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}
fn cdiv(a: Cx, b: Cx) -> Cx {
    let d = b.0 * b.0 + b.1 * b.1;
    ((a.0 * b.0 + a.1 * b.1) / d, (a.1 * b.0 - a.0 * b.1) / d)
}
fn cabs2(a: Cx) -> f64 {
    a.0 * a.0 + a.1 * a.1
}
/// Modified Bessel I_n(z), n = 0 or 1, by its power series (fine for |z| < 20).
fn bessel_i(n: u32, z: Cx) -> Cx {
    let q = cmul(z, z);
    let q = (q.0 / 4.0, q.1 / 4.0);
    let mut term: Cx = if n == 0 { (1.0, 0.0) } else { (z.0 / 2.0, z.1 / 2.0) };
    let mut sum = term;
    for k in 1..300 {
        term = cmul(term, q);
        let d = (k * (k + n as usize)) as f64;
        term = (term.0 / d, term.1 / d);
        sum = (sum.0 + term.0, sum.1 + term.1);
        if cabs2(term) < 1e-34 * cabs2(sum) {
            break;
        }
    }
    sum
}

/// Round bar (radius R [m]) in a uniform axial field H0: |J(r)| = H0 |γ I1(γr) / I0(γR)|,
/// γ = (1+j)/δ.
fn bar_j(r: f64, big_r: f64, delta: f64, h0: f64) -> f64 {
    let g: Cx = (1.0 / delta, 1.0 / delta);
    let ratio = cdiv(cmul(g, bessel_i(1, (g.0 * r, g.1 * r))), bessel_i(0, (g.0 * big_r, g.1 * big_r)));
    h0 * cabs2(ratio).sqrt()
}
/// Time-averaged loss per unit length [W/m] of the round bar.
fn round_bar_loss(big_r: f64, delta: f64, sigma: f64, h0: f64) -> f64 {
    let n = 20000;
    let dr = big_r / n as f64;
    (0..n)
        .map(|i| {
            let r = (i as f64 + 0.5) * dr;
            bar_j(r, big_r, delta, h0).powi(2) / (2.0 * sigma) * 2.0 * PI * r * dr
        })
        .sum()
}
/// Time-averaged loss per unit length [W/m] of a rectangular bar a × b [m] in a uniform axial
/// field H0: H = H0 + Σ u_mn sin(mπx/a) sin(nπy/b) with u_mn = −γ²H0 c_mn / (λ_mn + γ²),
/// c_mn = 16/(mnπ²) (m, n odd), so ∫|J|² = Σ |u_mn|² λ_mn ab/4.
fn rect_bar_loss(a: f64, b: f64, delta: f64, sigma: f64, h0: f64) -> f64 {
    let g2: Cx = (0.0, 2.0 / (delta * delta));
    let mut s = 0.0;
    for m in (1..3000).step_by(2) {
        for n in (1..3000).step_by(2) {
            let lam = (m as f64 * PI / a).powi(2) + (n as f64 * PI / b).powi(2);
            let c = 16.0 / (m as f64 * n as f64 * PI * PI);
            let u = cdiv((-g2.0 * h0 * c, -g2.1 * h0 * c), (lam + g2.0, g2.1));
            s += cabs2(u) * lam;
        }
    }
    s * a * b / 4.0 / (2.0 * sigma)
}

const LZ: f64 = 2.0;
/// Thin slice of an infinite solenoid (coil radius r1..r2 mm, current density 5 A/mm²) around
/// a conductor added by `part`, flux-normal end planes.
#[allow(clippy::too_many_arguments)]
fn slice(c: &Shared, part: (&str, Value), part_name: &str, sigma: f64, delta_mm: f64, r1: f64, r2: f64, base: f64, fine: f64) -> Value {
    let half = r2 + 6.0;
    run(c, &[
        ("define_material", json!({"name": "Test Conductor", "based_on": "Aluminum 6061-T6", "electrical_conductivity": sigma, "relative_permeability": 1.0})),
        ("add_cylinder", json!({"name": "Coil", "base": [0, 0, 0], "radius": r2, "height": LZ, "material": "Copper C101"})),
        ("add_cylinder", json!({"name": "Bore", "base": [0, 0, 0], "radius": r1, "height": LZ, "operation": "subtract"})),
        part,
        ("set_material", json!({"body": part_name, "material": "Test Conductor"})),
        ("add_enclosure", json!({"min": [-half, -half, 0], "size": [2.0 * half, 2.0 * half, LZ]})),
        ("set_analysis", json!({"type": "eddy_current", "ac_frequency_hz": freq_for_delta(sigma, delta_mm)})),
        ("set_mesh", json!({"element_size_mm": base, "refinements": [{"body": part_name, "size_mm": fine}], "max_levels": 3})),
        ("add_coil", json!({"body": "Coil", "current_density": 5, "axis": "z", "center": [0, 0, 0]})),
        ("add_symmetry", json!({"faces": ["Enclosure"]})),
        ("solve", json!({})),
    ])
}

fn show(r: &Value) {
    println!("info {}", r["info"]);
    for x in r["quantities"].as_array().unwrap() {
        println!("  {} = {} {}", x["name"], x["value"], x["unit"]);
    }
    for w in r["warnings"].as_array().into_iter().flatten() {
        println!("  warning: {w}");
    }
}

#[test]
fn round_bar_skin_effect() {
    let sigma = 1e7;
    for (delta, base, fine, tol) in [(4.0, 1.0, 0.5, 0.03), (2.0, 1.0, 0.25, 0.03)] {
        let c = new_core();
        let t = std::time::Instant::now();
        let r = slice(&c, ("add_cylinder", json!({"name": "Bar", "base": [0, 0, 0], "radius": 10, "height": LZ})), "Bar", sigma, delta, 12.0, 14.0, base, fine);
        println!("--- δ = {delta} mm, solve {:.1} s", t.elapsed().as_secs_f64());
        show(&r);
        // the air field inside an ideal solenoid equals the coil current per unit length
        let h0 = probe(&c, [11.0, 0.0, 1.0], "magnetic_flux_density") / MU0;
        close("gap field vs coil current per length", h0, q(&r, "Coil ampere-turns") / (LZ * 1e-3), 0.02);
        close("skin depth", q(&r, "Skin depth"), delta, 1e-9);
        let p = q(&r, "Loss in Bar") / (LZ * 1e-3);
        close("loss per metre vs Bessel solution", p, round_bar_loss(0.01, delta * 1e-3, sigma, h0), tol);
        for rr in [4.0, 6.0, 8.0, 9.0] {
            let j = probe(&c, [rr, 0.0, 1.0], "current_density") * 1e6;
            close(&format!("|J| at r = {rr} mm"), j, bar_j(rr * 1e-3, 0.01, delta * 1e-3, h0), 0.05);
        }
    }
}

#[test]
fn rectangular_slab_skin_effect() {
    // 4 mm × 24 mm slab, δ = 1.5 mm: loss vs the exact 2-D Fourier-series solution
    let (sigma, delta) = (1e7, 1.5);
    let c = new_core();
    let t = std::time::Instant::now();
    let r = slice(&c, ("add_box", json!({"name": "Slab", "min": [-2, -12, 0], "size": [4, 24, LZ]})), "Slab", sigma, delta, 14.0, 16.0, 1.0, 0.25);
    println!("solve {:.1} s", t.elapsed().as_secs_f64());
    show(&r);
    let h0 = probe(&c, [0.0, 13.0, 1.0], "magnetic_flux_density") / MU0;
    close("gap field vs coil current per length", h0, q(&r, "Coil ampere-turns") / (LZ * 1e-3), 0.02);
    let p = q(&r, "Loss in Slab") / (LZ * 1e-3);
    close("slab loss per metre vs Fourier series", p, rect_bar_loss(0.004, 0.024, delta * 1e-3, sigma, h0), 0.03);
}

/// Short air-cored coil: inductance factor from the eddy-current solver at low frequency (no
/// conductors) vs the magnetostatic stored energy, and vs Wheeler's formula for a short coil.
#[test]
fn coil_inductance_matches_magnetostatics() {
    let setup = |kind: &str| {
        let c = new_core();
        let r = run(&c, &[
            ("add_cylinder", json!({"name": "Coil", "base": [0, 0, -5], "radius": 22, "height": 10, "material": "Copper C101"})),
            ("add_cylinder", json!({"name": "Bore", "base": [0, 0, -5], "radius": 18, "height": 10, "operation": "subtract"})),
            ("add_enclosure", json!({"padding_mm": [60, 60, 60, 60, 60, 60]})),
            ("set_analysis", json!({"type": kind, "ac_frequency_hz": 50})),
            ("set_mesh", json!({"element_size_mm": 4.0, "refinements": [{"body": "Coil", "size_mm": 1.0}], "max_levels": 3})),
            ("add_coil", json!({"body": "Coil", "current_density": 10, "axis": "z", "center": [0, 0, 0]})),
            ("solve", json!({})),
        ]);
        show(&r);
        r
    };
    let t = std::time::Instant::now();
    let ms = setup("magnetostatic");
    let ec = setup("eddy_current");
    println!("both solves {:.1} s", t.elapsed().as_secs_f64());
    let (l_ms, l_ec) = (q(&ms, "Coil inductance factor A_L"), q(&ec, "Coil inductance factor A_L"));
    close("A_L eddy (50 Hz, air) vs magnetostatic", l_ec, l_ms, 0.01);
    // Wheeler (multilayer): L[µH] = 0.8 r² N² / (6r + 9l + 10b), r mean radius, l length, b depth [in]
    let (r_in, l_in, b_in) = (20.0 / 25.4, 10.0 / 25.4, 4.0 / 25.4);
    let wheeler_nh = 0.8 * r_in * r_in / (6.0 * r_in + 9.0 * l_in + 10.0 * b_in) * 1e3;
    close("A_L vs Wheeler's formula", l_ec, wheeler_nh, 0.05);
    assert!(q(&ec, "Coil AC resistance factor").abs() < 1e-6, "an air coil has no eddy-current loss");
}

/// Induction heating of the round bar slice (adiabatic, Symmetry everywhere): the mean
/// temperature rise equals the induced energy over the heat capacity, and the heating power
/// equals the Bessel-solution loss.
#[test]
fn induction_heating_energy_balance() {
    let (sigma, delta) = (1e7, 4.0);
    let c = new_core();
    let r = run(&c, &[
        ("define_material", json!({"name": "Test Conductor", "based_on": "Aluminum 6061-T6", "electrical_conductivity": sigma, "relative_permeability": 1.0})),
        ("add_cylinder", json!({"name": "Coil", "base": [0, 0, 0], "radius": 14, "height": LZ, "material": "Copper C101"})),
        ("add_cylinder", json!({"name": "Bore", "base": [0, 0, 0], "radius": 12, "height": LZ, "operation": "subtract"})),
        ("add_cylinder", json!({"name": "Bar", "base": [0, 0, 0], "radius": 10, "height": LZ, "material": "Test Conductor"})),
        ("add_enclosure", json!({"min": [-20, -20, 0], "size": [40, 40, LZ]})),
        ("set_analysis", json!({"type": "induction_heating", "ac_frequency_hz": freq_for_delta(sigma, delta), "end_time": 2.0, "time_steps": 20, "initial_temperature": 20})),
        ("set_mesh", json!({"element_size_mm": 1.0, "refinements": [{"body": "Bar", "size_mm": 0.5}], "max_levels": 3})),
        ("add_coil", json!({"body": "Coil", "current_density": 50, "axis": "z", "center": [0, 0, 0]})),
        ("add_symmetry", json!({"faces": ["Enclosure"]})),
        ("solve", json!({})),
    ]);
    show(&r);
    let h0 = probe(&c, [11.0, 0.0, 1.0], "magnetic_flux_density") / MU0;
    let p = q(&r, "Heating power");
    close("heating power vs Bessel solution", p, round_bar_loss(0.01, delta * 1e-3, sigma, h0) * LZ * 1e-3, 0.03);
    // aluminium 6061: ρ = 2700 kg/m³, c = 896 J/(kg K)
    let m = q(&r, "Mean workpiece temperature");
    let rho_c = 2700.0 * 896.0;
    let vol = PI * 0.01f64.powi(2) * LZ * 1e-3;
    close("mean temperature rise vs E/(ρcV)", m - 20.0, p * 2.0 / (rho_c * vol), 0.03);
}
