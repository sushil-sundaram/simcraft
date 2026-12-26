//! Copper of an imported KiCad board in the broadband field solver, on a grid with thin cells through the board.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::f64::consts::{PI, TAU};

const C0: f64 = 299_792_458.0;

fn call(c: &Shared, tool: &str, args: Value) -> Value {
    let o = c.call(tool, &args).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!({"message": o.text}))
}
fn qty(r: &Value, name: &str) -> f64 {
    r["quantities"].as_array().unwrap().iter().find(|q| q["name"].as_str().unwrap().starts_with(name)).unwrap_or_else(|| panic!("no {name}: {}", r["quantities"]))["value"].as_f64().unwrap()
}

/// A board from (0, 0) to `size`: `inner` adds In1.Cu 0.2 mm below the top. y points down in the file.
fn board(name: &str, size: [f64; 2], inner: bool, copper: &str) -> String {
    let (layers, stack) = if inner {
        (r#"(0 "F.Cu" signal) (1 "In1.Cu" signal) (31 "B.Cu" signal)"#, r#"(layer "dielectric 1" (type "prepreg") (thickness 0.2)) (layer "In1.Cu" (type "copper") (thickness 0.035)) (layer "dielectric 2" (type "core") (thickness 1.265))"#)
    } else {
        (r#"(0 "F.Cu" signal) (31 "B.Cu" signal)"#, r#"(layer "dielectric 1" (type "core") (thickness 1.5))"#)
    };
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.57)) (layers {layers} (44 "Edge.Cuts" user))
  (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035)) {stack} (layer "B.Cu" (type "copper") (thickness 0.035))))
  (net 0 "") (net 1 "GND") (net 2 "SIG") (net 3 "CLK")
  (gr_rect (start 0 0) (end {} {}) (layer "Edge.Cuts") (width 0.1)) {copper})"#,
        size[0], size[1]
    );
    let p = std::env::temp_dir().join(format!("simcraft-board-em-{}-{name}.kicad_pcb", std::process::id()));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
fn plane(layer: &str, [x, y]: [f64; 2]) -> String {
    format!(r#"(zone (net 1) (net_name "GND") (layer "{layer}") (filled_polygon (layer "{layer}") (pts (xy 0 0) (xy {x} 0) (xy {x} {y}) (xy 0 {y}))))"#)
}
fn track(a: [f64; 2], b: [f64; 2], w: f64, layer: &str, net: u32) -> String {
    format!(r#"(segment (start {} {}) (end {} {}) (width {w}) (layer "{layer}") (net {net}))"#, a[0], a[1], b[0], b[1])
}
/// A straight trace with square ends on F.Cu, y as in the file.
fn strip(x0: f64, x1: f64, y: f64, w: f64) -> String {
    let (a, b) = (y - w / 2.0, y + w / 2.0);
    format!(r#"(zone (net 2) (net_name "SIG") (layer "F.Cu") (filled_polygon (layer "F.Cu") (pts (xy {x0} {a}) (xy {x1} {a}) (xy {x1} {b}) (xy {x0} {b}))))"#)
}
/// Board in an air box `air` mm larger on every side.
fn model(path: &str, size: [f64; 2], air: f64, cell: f64, band: [f64; 2]) -> Shared {
    let c = new_core();
    call(&c, "import_kicad", json!({"path": path, "name": "Board"}));
    call(&c, "add_enclosure", json!({"min": [-air, -air, -air], "size": [size[0] + 2.0 * air, size[1] + 2.0 * air, 2.0 * air + 1.6]}));
    call(&c, "set_analysis", json!({"type": "broadband_em", "freq_min_ghz": band[0], "freq_max_ghz": band[1], "em_boundary": "open", "freq_steps": 41}));
    call(&c, "set_mesh", json!({"element_size_mm": cell}));
    c
}
/// The larger boards take minutes each without a graphics card: there only the wide trace is solved.
fn no_gpu() -> bool {
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [40, 40, 40]}));
    call(&c, "set_mesh", json!({"element_size_mm": 5}));
    call(&c, "add_fixed_support", json!({"faces": ["B.xmin"]}));
    call(&c, "add_force", json!({"faces": ["B.xmax"], "vector": [0, 0, -1]}));
    call(&c, "set_analysis", json!({"compute": "gpu"}));
    let none = !call(&c, "solve", json!({}))["info"]["solver"].as_str().unwrap_or("").contains("GPU");
    if none {
        println!("SKIP: no usable GPU");
    }
    none
}
fn port(c: &Shared, from: [f64; 3], to: [f64; 3], volts: f64) {
    call(c, "add_lumped_port", json!({"from": from, "to": to, "impedance": 50, "voltage": volts}));
}

#[derive(Clone, Copy, Debug)]
struct C(f64, f64);
impl C {
    fn add(self, o: C) -> C { C(self.0 + o.0, self.1 + o.1) }
    fn sub(self, o: C) -> C { C(self.0 - o.0, self.1 - o.1) }
    fn mul(self, o: C) -> C { C(self.0 * o.0 - self.1 * o.1, self.0 * o.1 + self.1 * o.0) }
    fn div(self, o: C) -> C { let d = o.0 * o.0 + o.1 * o.1; C((self.0 * o.0 + self.1 * o.1) / d, (self.1 * o.0 - self.0 * o.1) / d) }
}
fn spectrum(r: &Value, key: &str) -> Vec<C> {
    r["s_parameters"][key].as_array().unwrap_or_else(|| panic!("no {key}")).iter().map(|v| C(v[0].as_f64().unwrap(), v[1].as_f64().unwrap())).collect()
}
fn freqs(r: &Value) -> Vec<f64> {
    r["s_parameters"]["freq_hz"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect()
}
fn abcd(s11: C, s21: C) -> [C; 4] {
    let one = C(1.0, 0.0);
    let d = s21.add(s21);
    let a = one.add(s11).mul(one.sub(s11)).add(s21.mul(s21)).div(d);
    let b = one.add(s11).mul(one.add(s11)).sub(s21.mul(s21)).div(d).mul(C(50.0, 0.0));
    let c = one.sub(s11).mul(one.sub(s11)).sub(s21.mul(s21)).div(d).mul(C(1.0 / 50.0, 0.0));
    [a, b, c, a]
}

/// Zc and εeff of a trace of width `w` over a plane `h` below, from two lengths, against Hammerstad–Jensen.
fn trace(name: &str, w: f64, h: f64, inner: bool, cell: f64, long: f64, band: [f64; 2]) {
    let size = [long + 10.0 * w.min(1.0), 16.0 * long / 40.0];
    let (mid, y) = (size[0] / 2.0, size[1] / 2.0);
    let under = if inner { "In1.Cu" } else { "B.Cu" };
    let top = 1.57;
    let run = |len: f64| {
        let (x0, x1) = (mid - len / 2.0, mid + len / 2.0);
        let p = board(&format!("{name}-{len}"), size, inner, &(plane(under, size) + &strip(x0, x1, y, w)));
        let c = model(&p, size, 0.3 * long, cell, band);
        port(&c, [x0, y, top - h], [x0, y, top], 1.0);
        port(&c, [x1, y, top - h], [x1, y, top], 0.0);
        let r = call(&c, "solve", json!({}));
        (freqs(&r), spectrum(&r, "S11"), spectrum(&r, "S21"))
    };
    let ((f, a11, a21), (_, b11, b21)) = (run(long), run(long / 2.0));
    let (er, u) = (4.4f64, w / h);
    let eeff = (er + 1.0) / 2.0 + (er - 1.0) / 2.0 / (1.0 + 12.0 / u).sqrt();
    let z0 = if u >= 1.0 { 120.0 * PI / (eeff.sqrt() * (u + 1.393 + 0.667 * (u + 1.444).ln())) } else { 60.0 / eeff.sqrt() * (8.0 / u + u / 4.0).ln() };
    let mut checked = 0;
    for i in (1..f.len()).step_by(4) {
        let (m1, m2) = (abcd(a11[i], a21[i]), abcd(b11[i], b21[i]));
        let tr = m1[0].mul(m2[3]).sub(m1[1].mul(m2[2])).add(m1[3].mul(m2[0]).sub(m1[2].mul(m2[1])));
        let beta = (tr.0 / 2.0).clamp(-1.0, 1.0).acos() / (long * 0.5e-3);
        let ee = (beta * C0 / (TAU * f[i])).powi(2);
        let zc = C(0.0, (beta * long * 1e-3).sin()).div(m1[2]);
        eprintln!("{name} {:.2} GHz: Zc {:.1}{:+.1}j Ω (theory {z0:.1}), εeff {ee:.3} (theory {eeff:.3})", f[i] / 1e9, zc.0, zc.1);
        assert!((ee / eeff - 1.0).abs() < 0.05, "εeff {ee} instead of {eeff}");
        // beyond a quarter wave, Zc from one line magnifies the small reactance of the ports
        if beta * long * 1e-3 < PI / 2.0 {
            assert!((zc.0 / z0 - 1.0).abs() < 0.05, "Zc {} instead of {z0}", zc.0);
            checked += 1;
        }
    }
    assert!(checked >= 3);
}

#[test]
fn a_wide_trace_over_the_bottom_plane_has_its_textbook_impedance() {
    trace("wide", 3.0, 1.5, false, 0.5, 40.0, [0.4, 2.4]);
}

#[test]
fn a_thin_trace_over_an_inner_plane_has_its_textbook_impedance() {
    if no_gpu() {
        return;
    }
    trace("thin", 0.35, 0.2, true, 0.05, 6.0, [2.0, 12.0]);
}

/// A small square loop of track on a board that is electrically air: E = η π A I / (r λ²) broadside, from the loop's own current.
#[test]
fn a_small_loop_radiates_as_the_textbook_says() {
    if no_gpu() {
        return;
    }
    let size = [30.0, 30.0];
    let s = |a, b| track(a, b, 1.0, "F.Cu", 2);
    let copper = s([5.0, 5.0], [25.0, 5.0]) + &s([25.0, 5.0], [25.0, 25.0]) + &s([25.0, 25.0], [16.0, 25.0]) + &s([14.0, 25.0], [5.0, 25.0]) + &s([5.0, 25.0], [5.0, 5.0]);
    let p = board("loop", size, false, &copper);
    let c = model(&p, size, 250.0, 0.5, [0.3, 0.6]);
    call(&c, "define_material", json!({"name": "Foam", "based_on": "FR-4 (PCB laminate)", "relative_permittivity": 1.0, "loss_tangent": 0.0, "electrical_conductivity": 0.0}));
    call(&c, "set_material", json!({"material": "Foam", "bodies": ["Board"]}));
    port(&c, [14.5, 5.0, 1.57], [15.5, 5.0, 1.57], 1.0);
    let r = call(&c, "solve", json!({}));
    let (f, z) = (freqs(&r), spectrum(&r, "Zin1"));
    let points = r["curves"]["series"]["E at 3 m [dBµV/m] (free space, strongest direction)"].as_array().unwrap_or_else(|| panic!("{}", r["curves"]));
    let mut seen = 0;
    for q in points {
        let (fg, got) = (q[0].as_f64().unwrap() * 1e9, q[1].as_f64().unwrap());
        if fg > 0.45e9 {
            continue; // the loop is no longer small
        }
        let i = (0..f.len()).min_by(|&a, &b| (f[a] - fg).abs().total_cmp(&(f[b] - fg).abs())).unwrap();
        let amps = 1.0 / ((z[i].0 + 50.0).powi(2) + z[i].1.powi(2)).sqrt();
        let lambda = C0 / fg;
        let e = 376.73 * PI * 400e-6 * amps / (3.0 * lambda * lambda);
        let want = 20.0 * (e / 2f64.sqrt() * 1e6).log10();
        eprintln!("{:.0} MHz: {got:.2} dBµV/m, theory {want:.2}, loop {:.2}{:+.1}j Ω", fg / 1e6, z[i].0, z[i].1);
        assert!((got - want).abs() < 1.5, "{got} instead of {want} dBµV/m at {fg} Hz");
        seen += 1;
    }
    assert!(seen >= 5);
    let ratio = qty(&r, "Radiated / delivered power");
    assert!((ratio - 100.0).abs() < 5.0, "radiated / delivered {ratio} %");
}

/// The far end of a short trace over the plane: open it is a capacitor, through a via to the plane an inductor.
#[test]
fn a_via_joins_the_layers_it_passes_and_only_its_own_net() {
    if no_gpu() {
        return;
    }
    let size = [30.0, 12.0];
    let reactance = |name: &str, net: u32, extra: &str| {
        let p = board(name, size, false, &(plane("B.Cu", size) + &track([8.0, 6.0], [22.0, 6.0], 1.0, "F.Cu", net) + extra));
        let c = model(&p, size, 15.0, 0.5, [0.2, 0.6]);
        port(&c, [8.0, 6.0, 0.035], [8.0, 6.0, 1.535], 1.0);
        spectrum(&call(&c, "solve", json!({})), "Zin1")[20].1
    };
    let open = reactance("open", 2, "");
    let short = reactance("short", 1, r#"(via (at 22 6) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))"#);
    // another net's via beside the trace touches neither it nor, through its clearance hole, the plane
    let apart = reactance("apart", 2, r#"(via (at 15 9) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 3))"#);
    eprintln!("reactance: open {open:.1}, short {short:.1}, apart {apart:.1} Ω");
    assert!(open < -20.0 && short > 5.0, "open {open}, short {short}");
    assert!((apart / open - 1.0).abs() < 0.05, "open {open}, with a foreign via {apart}");
}

#[test]
fn copper_closer_than_the_cells_is_reported() {
    let size = [20.0, 12.0];
    let p = board("close", size, false, &(plane("B.Cu", size) + &track([4.0, 6.0], [16.0, 6.0], 0.2, "F.Cu", 2) + &track([4.0, 6.4], [16.0, 6.4], 0.2, "F.Cu", 3)));
    let warned = |cell: f64| {
        let c = model(&p, size, 10.0, cell, [0.5, 2.0]);
        call(&c, "set_analysis", json!({"max_periods": 4}));
        port(&c, [4.0, 6.0, 0.035], [4.0, 6.0, 1.535], 1.0);
        call(&c, "solve", json!({}))["warnings"].to_string().contains("closer together than the cells")
    };
    assert!(warned(1.0));
    assert!(!warned(0.2));
}

#[test]
fn layer_heights_are_reported_for_placing_ports() {
    let c = new_core();
    let r = call(&c, "import_kicad", json!({"path": board("heights", [20.0, 10.0], true, ""), "name": "Board"}));
    let find = |v: &Value| -> Vec<f64> { v.as_array().unwrap().iter().map(|l| l["height_mm"].as_f64().unwrap()).collect() };
    let h = find(&r["copper_layers"]);
    for (a, b) in h.iter().zip([1.535, 1.335, 0.035]) {
        assert!((a - b).abs() < 0.03, "{h:?}");
    }
}

#[test]
fn a_port_beside_the_copper_is_reported() {
    let size = [20.0, 12.0];
    let p = board("beside", size, false, &(plane("B.Cu", size) + &track([4.0, 6.0], [16.0, 6.0], 1.0, "F.Cu", 2)));
    let warned = |y: f64| {
        let c = model(&p, size, 10.0, 0.5, [0.5, 2.0]);
        call(&c, "set_analysis", json!({"max_periods": 4}));
        port(&c, [4.0, y, 0.035], [4.0, y, 1.535], 1.0);
        call(&c, "solve", json!({}))["warnings"].to_string().contains("touches no copper")
    };
    assert!(warned(9.0));
    assert!(!warned(6.7)); // just off the edge: moved onto the trace
}
