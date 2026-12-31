//! Emissions check of a whole board: what must follow from the physics, and what is filled in from the board. The formulas
//! themselves are held against the full field solver and a published case in `src/kicad/emissions.rs`.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn check(c: &Shared, a: Value) -> Value {
    let o = c.call("pcb_emissions", &a).unwrap_or_else(|e| panic!("{e:#}"));
    serde_json::from_str(&o.text).unwrap()
}
fn near(what: &str, got: f64, want: f64, tol: f64) {
    println!("{what}: {got:.2}, expected {want:.2}");
    assert!((got - want).abs() <= tol, "{what}: {got} instead of {want}");
}
fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("not a number: {v}"))
}
fn find<'a>(r: &'a Value, net: &str) -> Option<&'a Value> {
    r["nets"].as_array().unwrap().iter().find(|n| n["net"] == net)
}
fn net<'a>(r: &'a Value, name: &str) -> &'a Value {
    find(r, name).unwrap_or_else(|| panic!("no {name} in {}", r["nets"]))
}
fn over(r: &Value, name: &str) -> f64 {
    f(&net(r, name)["worst"]["over_db"])
}
fn way(r: &Value, name: &str) -> String {
    net(r, name)["worst"]["way"]["by"].as_str().unwrap().to_string()
}
fn cable<'a>(r: &'a Value, part: &str) -> &'a Value {
    r["cables"].as_array().unwrap().iter().find(|n| n["part"] == part).unwrap_or_else(|| panic!("no {part} in {}", r["cables"]))
}
fn spots(r: &Value) -> String {
    r["weak_spots"].as_array().unwrap().iter().map(|s| format!("[{}] {}\n", s["severity"].as_str().unwrap(), s["what"].as_str().unwrap())).collect()
}

fn plane(layer: &str) -> String {
    format!(r#"(zone (net_name "GND") (layer "{layer}") (filled_polygon (layer "{layer}") (pts (xy 0 0) (xy 120 0) (xy 120 40) (xy 0 40))))"#)
}
fn track(a: [f64; 2], b: [f64; 2], layer: &str, net: &str) -> String {
    format!(r#"(segment (start {} {}) (end {} {}) (width 0.2) (layer "{layer}") (net_name "{net}"))"#, a[0], a[1], b[0], b[1])
}
fn part(name: &str, value: &str, foot: &str, at: [f64; 2], pads: &[(&str, [f64; 2], &str)]) -> String {
    let p: String = pads.iter().enumerate().map(|(i, (n, q, kind))| format!(r#"(pad "{}" thru_hole circle (at {} {}) (size 0.8 0.8) (drill 0.4) (layers "*.Cu") (net "{n}") (pintype "{kind}"))"#, i + 1, q[0], q[1])).collect();
    format!(r#"(footprint "{foot}" (layer "F.Cu") (at {} {}) (property "Reference" "{name}") (property "Value" "{value}") {p})"#, at[0], at[1])
}
/// Four layers, 0.2, 0.6 and 0.2 mm apart.
fn save(name: &str, items: &[String]) -> String {
    let cu = |l: &str| format!(r#"(layer "{l}" (type "copper") (thickness 0.035))"#);
    let d = |l: &str, t: f64| format!(r#"(layer "{l}" (type "core") (thickness {t}) (epsilon_r 4.3))"#);
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.14)) (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (stackup {} {} {} {} {} {} {}))
  (gr_rect (start 0 0) (end 120 40) (layer "Edge.Cuts") (width 0.1)) {})"#,
        cu("F.Cu"), d("a", 0.2), cu("In1.Cu"), d("b", 0.6), cu("In2.Cu"), d("c", 0.2), cu("B.Cu"),
        items.join("\n")
    );
    let dir = std::env::temp_dir().join(format!("simcraft-emissions-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join(format!("{name}.kicad_pcb"));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
/// A clock from U1 to U2 on a layer, over a ground on the second one, and a plug at the right end that it does not touch.
fn clock(name: &str, layer: &str, more: &[String]) -> String {
    let mut v = vec![
        plane("In1.Cu"),
        track([20.0, 20.0], [100.0, 20.0], layer, "/CLK"),
        part("U1", "MCU", "QFN", [20.0, 20.0], &[("/CLK", [0.0, 0.0], "output"), ("GND", [0.0, 3.0], "power_in")]),
        part("U2", "ADC", "SOIC", [100.0, 20.0], &[("/CLK", [0.0, 0.0], "input"), ("GND", [0.0, 3.0], "power_in")]),
        part("J1", "Conn_01x02", "TerminalBlock_1x02", [117.0, 20.0], &[("GND", [0.0, 0.0], "passive"), ("GND", [0.0, 5.0], "passive")]),
    ];
    v.extend_from_slice(more);
    save(name, &v)
}

#[test]
fn what_must_follow_from_the_physics() {
    let c = new_core();
    let b = clock("outer", "F.Cu", &[]);
    let ask = |v: Value, cable: Value| check(&c, json!({"path": b, "nets": {"/CLK": v}, "cables": {"J1": cable}}));
    let base = json!({"mhz": 50, "rise_ns": 1, "volts": 3.3});
    let r = ask(base.clone(), json!({}));
    assert_eq!((way(&r, "/CLK").as_str(), cable(&r, "J1")["what"].as_str().unwrap()), ("cable", "wires"));
    assert_eq!(net(&r, "/CLK")["estimated"], json!([]));
    // twice the swing is 6 dB more, everywhere
    let twice = ask(json!({"mhz": 50, "rise_ns": 1, "volts": 6.6}), json!({}));
    near("twice the swing [dB]", over(&twice, "/CLK") - over(&r, "/CLK"), 6.02, 0.11);
    // far above 1/(π·t), ten times slower edges are 20 dB less
    let last = |r: &Value| f(&r["spectrum"].as_array().unwrap().last().unwrap()[1]);
    let slow = ask(json!({"mhz": 50, "rise_ns": 10, "volts": 3.3}), json!({}));
    near("ten times slower edges at 1 GHz [dB]", last(&slow) - last(&r), -20.0, 0.11);
    // a ferrite helps (less at low frequencies, where little current flows this near the board's end), no cable helps more;
    // class A allows more
    let ferrite = ask(base.clone(), json!({"ferrite_ohm": 200}));
    let none = ask(base.clone(), json!({"attached": false}));
    for (what, r) in [("cable", &r), ("ferrite", &ferrite), ("none", &none)] {
        println!("{what}: {}", net(r, "/CLK")["worst"]);
    }
    assert!(over(&none, "/CLK") < over(&ferrite, "/CLK") - 3.0 && over(&ferrite, "/CLK") < over(&r, "/CLK") - 2.0);
    assert!(way(&none, "/CLK") != "cable");
    let a = check(&c, json!({"path": b, "nets": {"/CLK": base}, "class": "A"}));
    assert!(over(&a, "/CLK") < over(&r, "/CLK") - 7.0);
    // between two grounds the same track is quieter, but its vias still drive the space between them
    let deep = |name: &str, mhz: f64, more: &[String]| check(&c, json!({"path": clock(name, "In2.Cu", &[&[plane("B.Cu")], more].concat()), "nets": {"/CLK": {"mhz": mhz, "rise_ns": 1, "volts": 3.3}}}));
    let beside = [20.0, 100.0].map(|x| [(-2, 0), (2, 0), (0, -2), (0, 2)].map(|(a, b)| format!(r#"(via (at {} {}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net_name "GND"))"#, x + a as f64, 20 + b))).concat();
    // ground vias all around its own keep that in at most frequencies. Not at all: they shift the resonances, and the worst line
    // of this symmetric board is no better, as the track's two ends happen to cancel its own resonance
    let (open, kept) = (deep("open", 5.0, &[]), deep("kept", 5.0, &beside));
    let level = |r: &Value| r["spectrum"].as_array().unwrap().iter().filter(|p| f(&p[0]) > 200.0).map(|p| f(&p[1])).collect::<Vec<f64>>();
    let mut less: Vec<f64> = level(&open).iter().zip(level(&kept)).map(|(a, b)| a - b).collect();
    less.sort_by(f64::total_cmp);
    println!("ground vias take off {:.1} to {:.1} dB, half of the time {:.1} or more", less[0], less[less.len() - 1], less[less.len() / 2]);
    assert!(less[less.len() / 2] > 10.0);
    let deep = deep("inner", 50.0, &[]);
    assert_eq!(way(&deep, "/CLK"), "space between planes");
    assert_eq!(net(&deep, "/CLK")["worst"]["way"]["planes"], json!(["In1.Cu", "B.Cu"]));
    assert!(over(&deep, "/CLK") < over(&r, "/CLK") - 15.0, "{} against {}", over(&deep, "/CLK"), over(&r, "/CLK"));
    assert_eq!(f(&net(&deep, "/CLK")["open_length_mm"]), 0.0);
    assert!(f(&net(&r, "/CLK")["open_length_mm"]) > 75.0);
}

/// The edge that the answer proposes brings the signal under the limit.
#[test]
fn the_proposed_edge_helps() {
    let c = new_core();
    let b = clock("remedy", "F.Cu", &[]);
    let ask = |v: Value| check(&c, json!({"path": b, "nets": {"/CLK": v}}));
    let r = ask(json!({"mhz": 10, "volts": 3.3, "rise_ns": 0.5}));
    let t = spots(&r);
    println!("{t}");
    assert!(t.contains("/CLK (10 MHz clock): "), "{t}");
    let ns: f64 = t.split("edges of ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    let r = ask(json!({"mhz": 10, "volts": 3.3, "rise_ns": ns}));
    near("over the limit with slower edges [dB]", over(&r, "/CLK"), -0.3, 0.6);
    assert!(over(&r, "/CLK") <= 0.05);
}

/// Signals that leave on a cable, and what a shield does about it.
#[test]
fn signals_that_leave_on_a_cable() {
    let c = new_core();
    let plug = |name: &str, value: &str, foot: &str| {
        clock(name, "In2.Cu", &[
            plane("B.Cu"),
            track([30.0, 30.0], [110.0, 30.0], "In2.Cu", "/DATA"),
            // beside it for a while
            track([30.0, 30.4], [90.0, 30.4], "In2.Cu", "/SCK"),
            part("U3", "MCU", "QFN", [30.0, 30.0], &[("/DATA", [0.0, 0.0], "output"), ("/SCK", [0.0, 0.4], "output")]),
            part("J2", value, foot, [110.0, 30.0], &[("/DATA", [0.0, 0.0], "passive"), ("GND", [0.0, 3.0], "passive")]),
        ])
    };
    let b = plug("wires", "Conn_01x02", "JST_XH_1x02");
    let nets = json!({"/DATA": {"mhz": 1}, "/SCK": {"mhz": 20, "clock": true}});
    let r = check(&c, json!({"path": b, "nets": nets}));
    assert_eq!((way(&r, "/DATA").as_str(), way(&r, "/SCK").as_str()), ("its own wire in a cable", "crosstalk to a net that leaves"));
    assert_eq!(net(&r, "/SCK")["worst"]["way"]["net"], "/DATA");
    let shielded = check(&c, json!({"path": b, "nets": nets, "cables": {"J2": {"shielded": true}}}));
    for n in ["/DATA", "/SCK"] {
        assert!(over(&shielded, n) < over(&r, n) - 20.0, "{n}: {} against {}", over(&shielded, n), over(&r, n));
    }
    // the kind of connector tells
    let r = check(&c, json!({"path": plug("usb", "USB_C_Receptacle", "USB_C")}));
    let u = cable(&r, "J2");
    assert_eq!((u["what"].as_str().unwrap(), u["shielded"].clone(), u["attached"].clone(), u["estimated"].clone()), ("USB cable", json!(true), json!(true), json!(true)));
}

#[test]
fn rates_are_read_from_the_board() {
    let c = new_core();
    let v = [
        track([50.0, 5.0], [60.0, 5.0], "F.Cu", "/OSC"), track([70.0, 5.0], [80.0, 5.0], "F.Cu", "/SYNC"), track([20.0, 10.0], [30.0, 10.0], "F.Cu", "Net-(D1-K)"), track([20.0, 15.0], [40.0, 15.0], "F.Cu", "/LED1"),
        part("Y1", "25MHz", "Oscillator_SMD", [50.0, 5.0], &[("/OSC", [0.0, 0.0], "output"), ("+3V3", [0.0, -2.0], "power_in"), ("GND", [2.0, -2.0], "power_in")]),
        part("R1", "33", "R_0402", [60.0, 5.0], &[("/OSC", [0.0, 0.0], "passive"), ("/SYNC", [10.0, 0.0], "passive")]),
        part("U3", "PHY", "QFN", [80.0, 5.0], &[("/SYNC", [0.0, 0.0], "input"), ("GND", [0.0, 2.0], "power_in")]),
        // the way in of the supply
        part("J3", "Conn_01x02", "TerminalBlock_1x02", [20.0, 10.0], &[("Net-(D1-K)", [0.0, 0.0], "passive"), ("GND", [0.0, 2.0], "passive")]),
        part("D1", "SS14", "D_SMA", [30.0, 10.0], &[("Net-(D1-K)", [0.0, 0.0], "passive"), ("+5V", [2.0, 0.0], "passive")]),
    ];
    let r = check(&c, json!({"path": clock("rates", "F.Cu", &v)}));
    for n in ["/OSC", "/SYNC"] {
        let q = net(&r, n);
        assert_eq!((f(&q["mhz"]), q["clock"].clone(), q["rate_from"].as_str().unwrap()), (25.0, json!(true), "oscillator Y1 (25MHz)"));
        assert!(!q["estimated"].as_array().unwrap().contains(&json!("mhz")));
    }
    assert!(net(&r, "/CLK")["estimated"].as_array().unwrap().contains(&json!("mhz")));
    assert!(find(&r, "Net-(D1-K)").is_none() && find(&r, "/LED1").is_none());
    // a module drives, whatever it is called
    let m = [track([20.0, 30.0], [60.0, 30.0], "F.Cu", "/GPIO4"), part("Module1", "CM5", "CM5", [20.0, 30.0], &[("/GPIO4", [0.0, 0.0], "passive")]), part("J4", "Conn_01x01", "JST_1x01", [60.0, 30.0], &[("/GPIO4", [0.0, 0.0], "passive")])];
    assert_eq!(way(&check(&c, json!({"path": clock("module", "F.Cu", &m)})), "/GPIO4"), "its own wire in a cable");
    // a guess is never a reason to say "fix"
    assert!(!spots(&r).lines().any(|l| l.starts_with("[fix]") && l.contains("a guess")), "{}", spots(&r));
}

#[test]
fn typed_values_are_kept() {
    let c = new_core();
    c.call("import_kicad", &json!({"path": clock("kept", "F.Cu", &[])})).unwrap();
    let r = check(&c, json!({"nets": {"/CLK": {"mhz": 24}}, "cables": {"J1": {"length_m": 2.5}}}));
    assert_eq!((f(&net(&r, "/CLK")["mhz"]), f(&cable(&r, "J1")["length_m"])), (24.0, 2.5));
    // in the project file and for the next check; null takes them back
    let file = std::env::temp_dir().join(format!("simcraft-emissions-{}.simcraft", std::process::id())).to_string_lossy().to_string();
    c.call("save_project", &json!({"path": file})).unwrap();
    let c = new_core();
    c.call("open_project", &json!({"path": file})).unwrap();
    let r = check(&c, json!({"cables": null}));
    assert_eq!((f(&net(&r, "/CLK")["mhz"]), f(&cable(&r, "J1")["length_m"])), (24.0, 1.0));
    // edges typed for the signal check are as good
    c.call("pcb_signals", &json!({"nets": {"/CLK": {"rise_ns": 4}}})).unwrap();
    let r = check(&c, json!({}));
    assert_eq!((f(&net(&r, "/CLK")["rise_ns"]), net(&r, "/CLK")["estimated"].clone()), (4.0, json!(["volts"])));
    // a net that is said not to switch
    assert!(find(&check(&c, json!({"nets": {"/CLK": {"mhz": 0}}})), "/CLK").is_none());
    let r = check(&c, json!({"nets": null}));
    assert!(find(&r, "/CLK").is_some());
    // pictures
    assert!(format!("{:#}", new_core().call("pcb_emissions_map", &json!({})).err().unwrap()).contains("run pcb_emissions first"));
    let pics: Vec<Vec<u8>> = [json!({}), json!({"layer": "B.Cu"}), json!({"show": "spectrum"}), json!({"net": "/CLK"})].iter().map(|a| c.call("pcb_emissions_map", a).unwrap().image_png.unwrap()).collect();
    assert!((1..4).all(|i| pics[i - 1] != pics[i]));
    for (a, want) in [(json!({"layer": "In7.Cu"}), "F.Cu"), (json!({"net": "/NIX"}), "no switching signal '/NIX'")] {
        let e = format!("{:#}", c.call("pcb_emissions_map", &a).err().unwrap());
        assert!(e.contains(want), "{e}");
    }
}

#[test]
fn what_cannot_be_checked_is_said() {
    let c = new_core();
    let b = clock("said", "F.Cu", &[]);
    for (extra, want) in [
        (json!({"nets": {"/NIX": {"mhz": 1}}}), "/NIX"),
        (json!({"nets": {"/CLK": {"mhz": -1}}}), "mhz at least 0"),
        (json!({"nets": {"/CLK": {"rise_ns": 0}}}), "must be more than 0"),
        (json!({"nets": {"/CLK": {"speed": 1}}}), "speed"),
        (json!({"cables": {"J9": {"attached": true}}}), "no connector 'J9'"),
        (json!({"cables": {"J1": {"length_m": 0}}}), "must be more than 0"),
        (json!({"class": "C"}), "unknown variant"),
        (json!({"rise_ns": 0}), "rise_ns must be more than 0"),
    ] {
        let mut a = extra;
        a["path"] = json!(b);
        let e = format!("{:#}", c.call("pcb_emissions", &a).err().expect("should fail"));
        assert!(e.contains(want), "{e}");
    }
    let r = check(&c, json!({"path": b}));
    let w = r["warnings"].to_string();
    assert!(w.contains("is a guess from their names") && w.contains("which connectors have a cable"), "{w}");
}
