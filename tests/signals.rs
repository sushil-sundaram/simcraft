//! Signal check of a whole board against exact results for lines between and over planes.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn check(c: &Shared, a: Value) -> Value {
    let o = c.call("pcb_signals", &a).unwrap_or_else(|e| panic!("{e:#}"));
    serde_json::from_str(&o.text).unwrap()
}
fn fails(c: &Shared, a: Value) -> String {
    format!("{:#}", c.call("pcb_signals", &a).err().expect("should fail"))
}
fn near(what: &str, got: f64, want: f64, tol: f64) {
    println!("{what}: {got:.4}, reference {want:.4} ({:+.2} %)", 100.0 * (got / want - 1.0));
    assert!((got / want - 1.0).abs() <= tol, "{what}: {got} instead of {want}");
}
fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("not a number: {v}"))
}
fn net<'a>(r: &'a Value, name: &str) -> &'a Value {
    r["nets"].as_array().unwrap().iter().find(|n| n["net"] == name).unwrap_or_else(|| panic!("no {name} in {}", r["nets"]))
}
fn spots(r: &Value) -> String {
    r["weak_spots"].as_array().unwrap().iter().map(|s| format!("[{}] {}\n", s["severity"].as_str().unwrap(), s["what"].as_str().unwrap())).collect()
}

fn track(a: [f64; 2], b: [f64; 2], w: f64, layer: &str, net: &str) -> String {
    format!(r#"(segment (start {} {}) (end {} {}) (width {w}) (layer "{layer}") (net_name "{net}"))"#, a[0], a[1], b[0], b[1])
}
fn fill(pts: &[[f64; 2]], layer: &str, net: &str) -> String {
    let p: String = pts.iter().map(|p| format!("(xy {} {})", p[0], p[1])).collect();
    format!(r#"(zone (net 1) (net_name "{net}") (layer "{layer}") (filled_polygon (layer "{layer}") (pts {p})))"#)
}
fn plane(layer: &str) -> String {
    fill(&[[0.0, 0.0], [120.0, 0.0], [120.0, 40.0], [0.0, 40.0]], layer, "GND")
}
fn save(name: &str, thickness: f64, layers: &str, stack: &str, items: &[String]) -> String {
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness {thickness})) (layers {layers} (44 "Edge.Cuts" user)) (setup {stack})
  (gr_rect (start 0 0) (end 120 40) (layer "Edge.Cuts") (width 0.1)) {})"#,
        items.join("\n")
    );
    let dir = std::env::temp_dir().join(format!("simcraft-signals-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join(format!("{name}.kicad_pcb"));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
/// Thin copper on three layers, 0.3 mm of εr 4.3 between them, ground above and below.
fn strip(name: &str, items: &[String]) -> String {
    let cu = |l: &str| format!(r#"(layer "{l}" (type "copper") (thickness 0.001))"#);
    let d = |l: &str| format!(r#"(layer "{l}" (type "core") (thickness 0.3) (epsilon_r 4.3))"#);
    let stack = format!("(stackup {} {} {} {} {})", cu("F.Cu"), d("a"), cu("In1.Cu"), d("b"), cu("B.Cu"));
    let all: Vec<String> = [plane("F.Cu"), plane("B.Cu")].into_iter().chain(items.iter().cloned()).collect();
    save(name, 0.603, r#"(0 "F.Cu" signal) (1 "In1.Cu" signal) (31 "B.Cu" signal)"#, &stack, &all)
}
/// Two layers, 0.2 mm apart, no solder mask.
fn thin(name: &str, items: &[String]) -> String {
    let stack = r#"(stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "d" (type "core") (thickness 0.2) (epsilon_r 4.3)) (layer "B.Cu" (type "copper") (thickness 0.035)))"#;
    save(name, 0.27, r#"(0 "F.Cu" signal) (31 "B.Cu" signal)"#, stack, items)
}

/// Cohn's exact impedances between two planes 0.602 mm apart: even and odd mode of two strips.
fn cohn(w: f64, s: f64) -> (f64, f64) {
    let k_ratio = |k: f64| {
        let agm = |mut a: f64, mut b: f64| {
            for _ in 0..40 {
                (a, b) = (0.5 * (a + b), (a * b).sqrt());
            }
            a
        };
        agm(1.0, k) / agm(1.0, (1.0 - k * k).sqrt())
    };
    let q = std::f64::consts::PI / (2.0 * 0.602);
    let (a, b) = ((q * w).tanh(), (q * (w + s)).tanh());
    let z = |k: f64| 376.730_313_668 / (4.0 * 4.3f64.sqrt() * k_ratio(k));
    (z(a * b), z(a / b))
}
const PS_PER_MM: f64 = 6.916_97; // √4.3 / c

#[test]
fn lines_between_planes_match_the_exact_theory() {
    let c = new_core();
    let run = |net: &str, y: f64, x: f64| track([10.0, y], [x, y], 0.2, "In1.Cu", net);
    // a pair that belongs together, a net alone, two that only run side by side: a long and a short way
    let b = strip("strip", &[run("/USB_D+", 5.0, 110.0), run("/USB_D-", 5.4, 110.0), run("/ALONE", 12.0, 110.0), run("/LONG_A", 20.0, 110.0), run("/LONG_B", 20.4, 110.0), run("/SHORT_A", 30.0, 30.0), run("/SHORT_B", 30.4, 30.0)]);
    let r = check(&c, json!({"path": b, "nets": {"/SHORT_A": {"rise_ns": 1, "volts": 3.3}}}));
    let (even, odd) = cohn(0.2, 0.2);
    let alone = cohn(0.2, 1e3).0;
    let usb = net(&r, "/USB_D+");
    assert_eq!(usb["pair_with"], "/USB_D-");
    assert_eq!(usb["what"], "USB 2");
    // the theory is for strips without thickness: a micrometre of copper takes off nearly 1 %
    near("pair [Ω]", f(&usb["differential_ohm"]["usual"]), 2.0 * odd, 0.025);
    let one = net(&r, "/ALONE");
    near("alone [Ω]", f(&one["impedance_ohm"]["usual"]), alone, 0.02);
    near("its delay [ps]", f(&one["delay_ps"]), 100.0 * PS_PER_MM, 0.002);
    assert!(f(&one["crosstalk_percent"]) < 0.01, "{one}");
    // backward noise: all of it once the run is longer than half the edge, and in proportion below
    let k = 50.0 * (even - odd) / (even + odd);
    near("long run [%]", f(&net(&r, "/LONG_A")["crosstalk_percent"]), k, 0.06);
    near("short run [%]", f(&net(&r, "/SHORT_B")["crosstalk_percent"]), k * 2.0 * 20.0 * PS_PER_MM / 1000.0, 0.06);
    assert_eq!(net(&r, "/LONG_A")["crosstalk_from"][0]["net"], "/LONG_B");
    // a pair hears less than its nearer track
    assert!(f(&usb["crosstalk_percent"]) < 0.2);
    assert_eq!(r["stack_up"]["from_file"], true);
    println!("{}", spots(&r));
}

/// The width that the answer proposes gives the impedance that was asked for.
#[test]
fn the_proposed_width_is_right() {
    let c = new_core();
    let make = |w: f64| thin("width", &[plane("B.Cu"), track([10.0, 20.0], [110.0, 20.0], w, "F.Cu", "/RF_OUT")]);
    let ask = |w: f64| check(&c, json!({"path": make(w)}));
    let r = ask(0.15);
    let n = net(&r, "/RF_OUT");
    assert_eq!((n["target_ohm"].clone(), n["on_target"].clone()), (json!(50.0), json!(false)));
    assert!(n["estimated"].as_array().unwrap().contains(&json!("target_ohm")));
    // a guess alone never says "fix"
    assert_eq!(r["ok"], true);
    let t = spots(&r);
    println!("{t}");
    let w: f64 = t.split("a track ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    // Wheeler: about twice the height
    assert!((0.33..0.40).contains(&w), "{w}");
    let r = ask(w);
    near("with the proposed width", f(&net(&r, "/RF_OUT")["impedance_ohm"]["usual"]), 50.0, 0.015);
    assert!(r["weak_spots"].as_array().unwrap().is_empty());
}

#[test]
fn the_ground_below_a_track_counts() {
    let c = new_core();
    let line = track([10.0, 20.0], [110.0, 20.0], 0.3, "F.Cu", "/CLK");
    let z = |name: &str, items: Vec<String>| {
        let r = check(&c, json!({"path": thin(name, &items), "nets": {"/CLK": {"rise_ns": 0.2}}}));
        (net(&r, "/CLK")["impedance_ohm"].clone(), spots(&r))
    };
    let (whole, t) = z("whole", vec![plane("B.Cu"), line.clone()]);
    assert_eq!(t, "");
    // a hole joined to the outline by a slit without width, right under the track, changes nothing beyond the hole
    let hole = [[0.0, 0.0], [120.0, 0.0], [120.0, 40.0], [60.0, 40.0], [60.0, 32.0], [62.0, 32.0], [62.0, 30.0], [60.0, 30.0], [60.0, 32.0], [60.0, 40.0], [0.0, 40.0]];
    let (slit, _) = z("slit", vec![fill(&hole, "B.Cu", "GND"), line.clone()]);
    assert_eq!(whole["usual"], slit["usual"]);
    // the plane ends half way: the impedance jumps
    let half = fill(&[[0.0, 0.0], [70.0, 0.0], [70.0, 40.0], [0.0, 40.0]], "B.Cu", "GND");
    let far = fill(&[[70.0, 0.0], [120.0, 0.0], [120.0, 17.0], [70.0, 17.0]], "B.Cu", "GND");
    let (_, t) = z("half", vec![half.clone(), far, line.clone()]);
    assert!(t.contains("impedance changes from"), "{t}");
    // nothing at all for the way back
    let (_, t) = z("none", vec![half, line]);
    assert!(t.contains("40 mm run without any ground"), "{t}");
}

#[test]
fn neighbours_are_told_apart() {
    let c = new_core();
    let run = |net: &str, y: f64| track([10.0, y], [110.0, y], 0.15, "F.Cu", net);
    // a supply is quiet and shields; a level in the name of a signal does not make it one
    let b = thin("quiet", &[plane("B.Cu"), run("/A", 10.0), run("/B", 10.6), run("/C", 20.0), run("+3V3", 20.3), run("/D", 20.6), run("/SCL_1V8", 30.0), run("/E", 30.3)]);
    let r = check(&c, json!({"path": b}));
    let x = |n: &str| f(&net(&r, n)["crosstalk_percent"]);
    println!("open {} %, behind a supply {} %: {}", x("/A"), x("/C"), net(&r, "/C"));
    assert!(x("/C") < 0.5 * x("/A"));
    assert!(r["nets"].as_array().unwrap().iter().all(|n| n["net"] != "+3V3"));
    assert_eq!(net(&r, "/SCL_1V8")["what"], "I²C");
    assert!(x("/E") > 0.0 && x("/SCL_1V8") > 10.0 * x("/E"), "a slow net disturbs less than it is disturbed");
    // faster edges disturb more over a run shorter than the edge; more distance helps as the answer says
    let c = new_core();
    let pair = |gap: f64| thin("gap", &[plane("B.Cu"), run("/A", 10.0), run("/B", 10.15 + gap)]);
    let r = check(&c, json!({"path": pair(0.1), "max_noise_percent": 5}));
    let t = spots(&r);
    println!("{t}");
    let d: f64 = t.split("neighbours ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    let r = check(&c, json!({"path": pair(d + 0.005), "max_noise_percent": 5}));
    near("noise at the proposed distance [%]", f(&net(&r, "/A")["crosstalk_percent"]), 4.9, 0.05);
    assert_eq!(spots(&r), "");
}

#[test]
fn classes_and_typed_values_are_kept() {
    let c = new_core();
    let b = thin("kept", &[plane("B.Cu"), track([10.0, 10.0], [110.0, 10.0], 0.2, "F.Cu", "/X+"), track([10.0, 10.4], [110.0, 10.4], 0.2, "F.Cu", "/X-"), track([10.0, 30.0], [110.0, 30.0], 0.3, "F.Cu", "/ANT")]);
    std::fs::write(b.replace(".kicad_pcb", ".kicad_pro"), r#"{"net_settings": {"classes": [{"name": "85Ohm-diff"}], "netclass_assignments": null, "netclass_patterns": [{"netclass": "85Ohm-diff", "pattern": "/X*"}]}}"#).unwrap();
    c.call("import_kicad", &json!({"path": b})).unwrap();
    let r = check(&c, json!({}));
    let x = net(&r, "/X+");
    assert_eq!((f(&x["target_ohm"]), x["target_from"].as_str().unwrap()), (85.0, "net class 85Ohm-diff"));
    assert_eq!(r["ok"], false, "a class asks for it, so it must be put right: {}", spots(&r));
    // one half of the pair stands for both
    let r = check(&c, json!({"nets": {"/X-": {"target_ohm": 100, "volts": 1.8}}, "outer_gap_mm": 0.1}));
    let x = net(&r, "/X+");
    assert_eq!((f(&x["target_ohm"]), f(&x["volts"]), x["target_from"].as_str().unwrap()), (100.0, 1.8, "given"));
    assert_eq!(x["estimated"], json!(["rise_ns"]));
    assert_eq!(r["stack_up"]["insulation"][0]["mm"], 0.1);
    let closer = f(&x["differential_ohm"]["usual"]);
    // what was typed holds for the next check and in the project file; null takes it back
    let file = std::env::temp_dir().join(format!("simcraft-signals-{}.simcraft", std::process::id())).to_string_lossy().to_string();
    c.call("save_project", &json!({"path": file})).unwrap();
    let c = new_core();
    c.call("open_project", &json!({"path": file})).unwrap();
    let r = check(&c, json!({"outer_gap_mm": null}));
    let x = net(&r, "/X+");
    assert_eq!(f(&x["target_ohm"]), 100.0);
    assert!(f(&x["differential_ohm"]["usual"]) > 1.1 * closer);
    // pictures
    assert!(format!("{:#}", new_core().call("pcb_signals_map", &json!({})).err().unwrap()).contains("run pcb_signals first"));
    let pics: Vec<Vec<u8>> = ["impedance", "crosstalk"].iter().map(|s| c.call("pcb_signals_map", &json!({"show": s, "layer": "F.Cu"})).unwrap().image_png.unwrap()).collect();
    assert!(pics[0] != pics[1]);
    assert!(c.call("pcb_signals_map", &json!({"layer": "In7.Cu"})).err().unwrap().to_string().contains("F.Cu, B.Cu"));
}

#[test]
fn what_cannot_be_checked_is_said() {
    let c = new_core();
    let line = track([10.0, 30.0], [110.0, 30.0], 0.3, "F.Cu", "/A");
    let b = thin("said", &[plane("B.Cu"), line.clone()]);
    for (extra, want) in [
        (json!({"nets": {"/NO": {}}}), "no net '/NO'"),
        (json!({"nets": {"GND": {}}}), "is a ground or supply"),
        (json!({"nets": {"/A": {"rise_ns": 0}}}), "must be more than 0"),
        (json!({"nets": {"/A": {"ohm": 50}}}), "ohm"),
        (json!({"rise_ns": -1}), "rise_ns must be more than 0"),
        (json!({"outer_gap_mm": 0.5}), "does not fit"),
    ] {
        let mut a = extra;
        a["path"] = json!(b);
        let e = fails(&c, a);
        assert!(e.contains(want), "{e}");
    }
    assert!(fails(&c, json!({"path": thin("nothing", &[plane("B.Cu")])})).contains("no signal tracks"));
    // KiCad's own even spacing and a missing stack-up are pointed out
    let four = r#"(0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal)"#;
    let r = check(&c, json!({"path": save("bare", 1.6, four, "", &[plane("In1.Cu"), line])}));
    assert_eq!(r["stack_up"]["from_file"], false);
    assert!(r["warnings"].to_string().contains("stack-up"), "{}", r["warnings"]);
}

/// Many lines in the ground, far away and close together: rounding their places must not put one on another.
#[test]
fn crowded_neighbours_stay_apart() {
    let c = new_core();
    let mut v = vec![fill(&[[0.0, 0.0], [120.0, 0.0], [120.0, 5.0], [0.0, 5.0]], "B.Cu", "GND"), plane("F.Cu"), track([10.0, 20.0], [110.0, 20.0], 0.3, "F.Cu", "/A")];
    v.extend((0..5).map(|i| track([10.0, 29.05 + 0.13 * i as f64], [110.0, 29.05 + 0.13 * i as f64], 0.1, "F.Cu", &format!("/N{i}"))));
    let r = check(&c, json!({"path": thin("crowd", &v)}));
    let nets = r["nets"].as_array().unwrap();
    assert_eq!(nets.len(), 6);
    for n in nets {
        assert!(f(&n["impedance_ohm"]["usual"]) > 10.0 && f(&n["crosstalk_percent"]) >= 0.0, "{n}");
        assert!(n["crosstalk_from"].as_array().unwrap().iter().all(|x| f(&x["percent"]) > 0.0), "{n}");
    }
    let to = net(&r, "/N2")["crosstalk_from"].as_array().unwrap();
    assert!(to.len() >= 4 && f(&to[0]["percent"]) > f(&to[3]["percent"]), "{to:?}");
}
