//! Supply noise check of a whole board against the theory of sheets over a plane and of circuits.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};
use std::f64::consts::{PI, TAU};

/// µ0 times the insulation of the test boards, 0.2 mm: inductance of a square [nH].
const SQUARE: f64 = 0.4 * PI * 0.2;

fn check(c: &Shared, a: Value) -> Value {
    let o = c.call("pcb_supply", &a).unwrap_or_else(|e| panic!("{e:#}"));
    serde_json::from_str(&o.text).unwrap()
}
fn near(what: &str, got: f64, want: f64, tol: f64) {
    println!("{what}: {got:.4}, reference {want:.4} ({:+.2} %)", 100.0 * (got / want - 1.0));
    assert!((got / want - 1.0).abs() <= tol, "{what}: {got} instead of {want}");
}
fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("not a number: {v}"))
}
fn chip<'a>(r: &'a Value, part: &str) -> &'a Value {
    r["chips"].as_array().unwrap().iter().find(|n| n["part"] == part).unwrap_or_else(|| panic!("no {part} in {}", r["chips"]))
}
fn cap<'a>(r: &'a Value, part: &str) -> &'a Value {
    r["capacitors"].as_array().unwrap().iter().find(|n| n["part"] == part).unwrap_or_else(|| panic!("no {part} in {}", r["capacitors"]))
}
fn loop_nh(r: &Value, part: &str, c: &str) -> f64 {
    f(&chip(r, part)["nearest_capacitors"].as_array().unwrap().iter().find(|n| n["part"] == c).unwrap()["loop_nh"])
}
fn spots(r: &Value) -> String {
    r["weak_spots"].as_array().unwrap().iter().map(|s| format!("[{}] {}\n", s["severity"].as_str().unwrap(), s["what"].as_str().unwrap())).collect()
}

fn fill(lo: [f64; 2], hi: [f64; 2], layer: &str, net: &str) -> String {
    format!(r#"(zone (net_name "{net}") (layer "{layer}") (filled_polygon (layer "{layer}") (pts (xy {} {}) (xy {} {}) (xy {} {}) (xy {} {}))))"#, lo[0], lo[1], hi[0], lo[1], hi[0], hi[1], lo[0], hi[1])
}
fn ground() -> String {
    fill([0.0, 0.0], [120.0, 40.0], "B.Cu", "GND")
}
/// A supply 20 mm wide and 100 mm long.
fn band(net: &str) -> String {
    fill([10.0, 10.0], [110.0, 30.0], "F.Cu", net)
}
/// A pad: number, net, layer, place in the part, size, shape, kind of pin.
fn pad(n: u32, net: &str, layer: &str, at: [f64; 2], size: [f64; 2], shape: &str, kind: &str) -> String {
    format!(r#"(pad "{n}" smd {shape} (at {} {}) (size {} {}) (layers "{layer}") (net "{net}") (pintype "{kind}"))"#, at[0], at[1], size[0], size[1])
}
fn part(name: &str, value: &str, foot: &str, at: [f64; 2], pads: &[String]) -> String {
    format!(r#"(footprint "{foot}" (layer "F.Cu") (at {} {}) (property "Reference" "{name}") (property "Value" "{value}") {})"#, at[0], at[1], pads.join(" "))
}
/// A part across the whole band at `x`, with its other pad right on the ground plane.
fn across(name: &str, value: &str, x: f64, net: &str) -> String {
    let kind = if name.starts_with('U') { "power_in" } else { "passive" };
    part(name, value, "C_0603_1608Metric", [x, 20.0], &[pad(1, net, "F.Cu", [0.0; 2], [1.0, 20.0], "rect", kind), pad(2, "GND", "B.Cu", [0.0; 2], [1.0, 1.0], "rect", kind)])
}
/// Two layers, 0.2 mm apart.
fn save(name: &str, items: &[String]) -> String {
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness 0.27)) (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "d" (type "core") (thickness 0.2) (epsilon_r 4.3)) (layer "B.Cu" (type "copper") (thickness 0.035))))
  (gr_rect (start 0 0) (end 120 40) (layer "Edge.Cuts") (width 0.1)) {})"#,
        items.join("\n")
    );
    let dir = std::env::temp_dir().join(format!("simcraft-supply-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join(format!("{name}.kicad_pcb"));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
/// Nothing but the board: a feed that gives nothing at these frequencies, a chip that draws next to nothing.
fn alone(path: String, caps: Value) -> Value {
    json!({"path": path, "amps": {"+3V3": {"U1": 1e-6}}, "rails": {"+3V3": {"feed_nh": 1e9}}, "caps": caps})
}

#[test]
fn copper_over_a_plane_matches_the_theory() {
    let c = new_core();
    // a band: length over width, less what the field beside it takes off (Hammerstad)
    let b = save("band", &[ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("C1", "1uF", 20.0, "+3V3"), across("U1", "", 100.0, "+3V3")]);
    let r = check(&c, alone(b.clone(), json!({"C1": {"uf": 1, "mohm": 20, "nh": 0}})));
    let (w, long) = (20.0f64 / 0.2, 79.0);
    let l = 0.4 * PI * long / (w + 1.393 + 0.667 * (w + 1.444).ln());
    near("loop along a band [nH]", loop_nh(&r, "U1", "C1"), l, 0.02);
    // the capacitor alone at low frequencies, the inductance alone at high ones, its resistance between
    let at = |r: &Value, f0: &str| f(&chip(r, "U1")["ohm_at_mhz"][f0]);
    near("1 µF at 10 kHz [Ω]", at(&r, "0.01"), 1.0 / (TAU * 1e4 * 1e-6), 0.01);
    near("loop at 30 MHz [Ω]", at(&r, "30"), TAU * 30e6 * l * 1e-9, 0.04);
    let l = loop_nh(&r, "U1", "C1") * 1e-9;
    let tuned = check(&c, alone(b, json!({"C1": {"mohm": 20, "nh": 0, "uf": 1e6 / ((TAU * 1e7).powi(2) * l)}})));
    // 1.72e-8 Ωm, 35 µm thick
    near("in resonance at 10 MHz [Ω]", at(&tuned, "10"), 0.02 + 1.75e-8 / 35e-6 * long / 20.0, 0.03);
    // without capacitors the copper itself is one
    let b = save("bare", &[ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("U1", "", 60.0, "+3V3")]);
    let r = check(&c, alone(b, json!({})));
    near("capacitance of the copper at 1 MHz [Ω]", at(&r, "1"), 1.0 / (TAU * 1e6 * 8.854e-12 * 4.3 * 0.1 * 0.02 / 0.2e-3), 0.02);
    // two round pads on a wide plane, 10 mm apart
    let dot = |name: &str, x: f64| part(name, "1uF", "C_0603", [x, 20.0], &[pad(1, "+3V3", "F.Cu", [0.0; 2], [1.0, 1.0], "circle", "passive"), pad(2, "GND", "B.Cu", [0.0; 2], [1.0, 1.0], "rect", "passive")]);
    let b = save("dots", &[ground(), fill([0.0, 0.0], [120.0, 40.0], "F.Cu", "+3V3"), dot("U1", 55.0), dot("C1", 65.0), dot("J1", 10.0)]);
    let r = check(&c, alone(b, json!({"C1": {"nh": 0}})));
    near("loop between two pads on a plane [nH]", loop_nh(&r, "U1", "C1"), SQUARE / PI * 10f64.acosh(), 0.05);
}

/// A large and a small capacitor: between their resonances one is a coil and the other still a capacitor, and the impedance
/// peaks. The same circuit worked out by hand.
#[test]
fn two_capacitors_against_each_other() {
    let c = new_core();
    let b = save("two", &[ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("C1", "10uF", 20.0, "+3V3"), across("C2", "100nF", 98.5, "+3V3"), across("U1", "", 100.0, "+3V3")]);
    // up to where the two of them are alone
    let mut ask = alone(b, json!({"C1": {"uf": 100, "mohm": 10, "nh": 1}, "C2": {"uf": 0.1, "mohm": 10, "nh": 0.5}}));
    ask["top_mhz"] = json!(22);
    let r = check(&c, ask);
    let (l1, l2) = (loop_nh(&r, "U1", "C1") * 1e-9, loop_nh(&r, "U1", "C2") * 1e-9);
    let peak = (0..4000).map(|i| 1e6 * 10f64.powf(i as f64 / 4000.0 * 50f64.log10())).map(|f0| {
        let w = TAU * f0;
        let (x1, x2) = (w * l1 - 1.0 / (w * 100e-6), w * l2 - 1.0 / (w * 0.1e-6));
        let (r1, r2) = (0.01 + 5e-4 * 3.95, 0.01);
        // z1·z2 / (z1 + z2)
        (f0, (r1 * r2 - x1 * x2).hypot(r1 * x2 + r2 * x1) / (r1 + r2).hypot(x1 + x2))
    }).filter(|p| p.0 < 2.2e7).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
    let u = chip(&r, "U1");
    near("peak at [MHz]", f(&u["at_mhz"]), peak.0 * 1e-6, 0.03);
    near("peak [Ω]", f(&u["worst_ohm"]), peak.1, 0.08);
}

/// The capacitor that the answer proposes brings what it promises.
#[test]
fn the_proposed_capacitor_helps() {
    let c = new_core();
    let mut items = vec![ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("C1", "10uF", 20.0, "+3V3"), across("U1", "", 100.0, "+3V3")];
    let ask = |items: &[String], caps: Value| check(&c, json!({"path": save("remedy", items), "amps": {"+3V3": {"U1": 1.5}}, "caps": caps}));
    let r = ask(&items, json!({}));
    let t = spots(&r);
    println!("{t}");
    assert!(t.starts_with("[fix] U1 on +3V3"), "{t}");
    assert_eq!(r["ok"], false);
    let cure = t.split("nH; ").nth(1).unwrap();
    let (what, z) = cure.split_once(" right at the pins would bring it to ").unwrap();
    let (n, one) = what.split_once(" × ").map_or((1, what), |(n, o)| (n.parse().unwrap(), o));
    let promised = z.trim().split(' ').next().unwrap().parse::<f64>().unwrap() * if z.contains("mΩ") { 1e-3 } else { 1.0 };
    let typed = match one {
        "100 nF 0402" => json!({"uf": 0.095, "mohm": 25, "nh": 1.1}),
        "1 µF 0402" => json!({"uf": 0.65, "mohm": 10, "nh": 1.1}),
        "4.7 µF 0603" => json!({"uf": 3, "mohm": 6, "nh": 1.37}),
        "10 µF 0805" => json!({"uf": 7, "mohm": 5, "nh": 1.55}),
        _ => json!({"uf": 100, "mohm": 100, "nh": 3.5}),
    };
    let mut caps = json!({});
    for i in 0..n {
        let name = format!("C{}", 10 + i);
        items.push(across(&name, "1uF", 101.2 + 1.2 * i as f64, "+3V3"));
        caps[&name] = typed.clone();
    }
    let r = ask(&items, caps);
    near("after adding it [Ω]", f(&chip(&r, "U1")["worst_ohm"]), promised, 0.12);
    // a capacitor whose pad lies wholly under the chip's is no closer than its own inductance
    let mut under = items[..5].to_vec();
    under.push(across("C2", "1uF", 100.0, "+3V3"));
    let r = ask(&under, json!({"C2": {"uf": 1, "mohm": 10, "nh": 0.9}}));
    near("loop to a capacitor right under the chip [nH]", loop_nh(&r, "U1", "C2"), 0.9, 0.01);
    // the same current as a guess never says "fix"
    items.truncate(5);
    let r = check(&c, json!({"path": save("guess", &items), "ripple_percent": 0.01}));
    assert!(chip(&r, "U1")["amps_from"].as_str().unwrap().starts_with("guess"));
    assert_eq!((r["ok"].clone(), spots(&r).starts_with("[look]")), (json!(true), true), "{}", spots(&r));
}

#[test]
fn values_are_filled_in_and_can_be_typed_over() {
    let c = new_core();
    let b = save("kept", &[ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("C1", "10uF", 60.0, "+3V3"), across("C2", "?", 65.0, "+3V3"), across("U1", "", 100.0, "+3V3")]);
    c.call("import_kicad", &json!({"path": b})).unwrap();
    let r = check(&c, json!({}));
    let c1 = cap(&r, "C1");
    assert_eq!((f(&c1["marked_uf"]), c1["estimated"].clone()), (10.0, json!(["uf", "mohm", "nh"])));
    assert!(f(&c1["uf"]) < 6.0, "10 µF in 0603 lose much of it at 3.3 V: {c1}");
    assert_eq!(f(&c1["nh"]), 0.87);
    assert!(r["warnings"].to_string().contains("taken as 100 nF (give 'caps'): C2"), "{}", r["warnings"]);
    let r = check(&c, json!({"caps": {"C1": {"uf": 7}}, "amps": {"+3V3": {"U1": 0.4}}, "step_percent": 30}));
    let (c1, u) = (cap(&r, "C1"), chip(&r, "U1"));
    assert_eq!((f(&c1["uf"]), c1["estimated"].clone()), (7.0, json!(["mohm", "nh"])));
    assert_eq!((f(&u["amps"]), u["amps_from"].as_str().unwrap()), (0.4, "given"));
    near("noise [mV]", f(&u["noise_mv"]), 0.3 * 0.4 * f(&u["worst_ohm"]) * 1e3, 0.01);
    near("wanted [Ω]", f(&u["wanted_ohm"]), 0.05 * 3.3 / (0.3 * 0.4), 0.01);
    // what was typed holds for the next check and in the project file; null takes it back
    let file = std::env::temp_dir().join(format!("simcraft-supply-{}.simcraft", std::process::id())).to_string_lossy().to_string();
    c.call("save_project", &json!({"path": file})).unwrap();
    let c = new_core();
    c.call("open_project", &json!({"path": file})).unwrap();
    let r = check(&c, json!({"caps": null}));
    assert_eq!(f(&chip(&r, "U1")["amps"]), 0.4);
    assert!(f(&cap(&r, "C1")["uf"]) < 6.0);
    // a current typed for the power check is as good
    let r = check(&c, json!({"amps": null}));
    assert_ne!(chip(&r, "U1")["amps_from"], "given");
    c.call("pcb_power", &json!({"rails": [{"net": "+3V3", "volts": 3.3, "source": "J1", "loads": [{"part": "U1", "amps": 0.7}]}]})).unwrap();
    let r = check(&c, json!({}));
    assert_eq!((f(&chip(&r, "U1")["amps"]), chip(&r, "U1")["amps_from"].as_str().unwrap()), (0.7, "given"));
    // pictures
    assert!(format!("{:#}", new_core().call("pcb_supply_map", &json!({})).err().unwrap()).contains("run pcb_supply first"));
    let pics: Vec<Vec<u8>> = [json!({}), json!({"layer": "B.Cu"}), json!({"part": "U1"})].iter().map(|a| c.call("pcb_supply_map", a).unwrap().image_png.unwrap()).collect();
    assert!(pics[0] != pics[1] && pics[1] != pics[2]);
    for (a, want) in [(json!({"layer": "In7.Cu"}), "F.Cu, B.Cu"), (json!({"part": "U9"}), "no chip 'U9'"), (json!({"net": "+9V"}), "no supply '+9V'")] {
        assert!(c.call("pcb_supply_map", &a).err().unwrap().to_string().contains(want));
    }
}

/// Voltages and feeds that the names of the nets do not tell, and a chip that makes a supply for others.
#[test]
fn regulators_are_read() {
    let c = new_core();
    let block = |net: &str, y: f64| fill([10.0, y], [110.0, y + 8.0], "F.Cu", net);
    let pins = |name: &str, value: &str, x: f64, on: &[(&str, f64, &str)], more: u32| {
        let mut v: Vec<String> = on.iter().enumerate().map(|(i, (n, y, k))| pad(i as u32 + 1, n, "F.Cu", [0.0, *y - 20.0], [1.0, 1.0], "rect", k)).collect();
        v.push(pad(98, "GND", "B.Cu", [0.0; 2], [1.0, 1.0], "rect", "power_in"));
        v.extend((0..more).map(|i| pad(100 + i, &format!("S{i}"), "F.Cu", [0.4 * i as f64 - 4.0, 17.0], [0.2, 0.5], "rect", "input")));
        part(name, value, "QFN", [x, 20.0], &v)
    };
    let c1 = |name: &str, x: f64, net: &str, y: f64| part(name, "1uF", "C_0402_1005Metric", [x, y], &[pad(1, net, "F.Cu", [0.0; 2], [0.5, 0.5], "rect", "passive"), pad(2, "GND", "B.Cu", [0.0; 2], [0.5, 0.5], "rect", "passive")]);
    let b = save("made", &[
        ground(), block("VDD", 4.0), block("VCORE", 16.0), block("+5V", 27.0),
        pins("U1", "AMS1117-3.3", 20.0, &[("VDD", 8.0, "power_out"), ("+5V", 30.0, "power_in")], 0),
        pins("U2", "HUB99", 60.0, &[("VDD", 8.0, "power_in"), ("VCORE", 20.0, "power_out")], 20),
        pins("U3", "THING", 90.0, &[("VCORE", 20.0, "power_in")], 0),
        c1("C1", 55.0, "VDD", 8.0), c1("C2", 65.0, "VCORE", 20.0),
        across("J1", "", 12.0, "+5V"),
    ]);
    let r = check(&c, json!({"path": b}));
    println!("{:#}", r["chips"]);
    let hub = chip(&r, "U2");
    assert_eq!((hub["net"].as_str().unwrap(), f(&hub["volts"]), hub["volts_from"].as_str().unwrap()), ("VDD", 3.3, "from U1, AMS1117-3.3"));
    assert!(hub["fed_by"].as_str().unwrap().starts_with("regulator U1"), "{hub}");
    assert!(chip(&r, "U3")["volts_from"].as_str().unwrap().starts_with("a guess"));
    assert!(r["chips"].as_array().unwrap().iter().all(|q| q["part"] != "U1"), "a regulator is no load here");
    let r = check(&c, json!({"path": b, "rails": {"VCORE": {"volts": 1.2}}}));
    assert_eq!((f(&chip(&r, "U3")["volts"]), chip(&r, "U3")["volts_from"].clone()), (1.2, Value::Null));
}

#[test]
fn what_cannot_be_checked_is_said() {
    let c = new_core();
    let all = [ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("C1", "1uF", 60.0, "+3V3"), across("U1", "", 100.0, "+3V3")];
    let b = save("said", &all);
    let fails = |a: Value| format!("{:#}", c.call("pcb_supply", &a).err().expect("should fail"));
    for (extra, want) in [
        (json!({"amps": {"+9V": {"U1": 1}}}), "no net '+9V'"),
        (json!({"amps": {"+3V3": {"U7": 1}}}), "no part 'U7' on net '+3V3'"),
        (json!({"amps": {"+3V3": {"U1": -1}}}), "must be 0 A or more"),
        (json!({"caps": {"C9": {"uf": 1}}}), "no part 'C9'"),
        (json!({"caps": {"C1": {"uf": 0}}}), "must be more than 0"),
        (json!({"caps": {"C1": {"farad": 1}}}), "farad"),
        (json!({"rails": {"+3V3": {"volts": 0}}}), "must be more than 0"),
        (json!({"ripple_percent": 0}), "ripple_percent must be more than 0"),
        (json!({"step_percent": 120}), "at most 100"),
        (json!({"outer_gap_mm": 0.5}), "does not fit"),
    ] {
        let mut a = extra;
        a["path"] = json!(b);
        let e = fails(a);
        assert!(e.contains(want), "{e}");
    }
    assert!(fails(json!({"path": save("nothing", &all[..4])})).contains("no chip with a supply"));
    // a chip that no copper reaches
    let r = check(&c, json!({"path": save("cut", &[ground(), band("+3V3"), across("J1", "", 12.0, "+3V3"), across("U1", "", 100.0, "+3V3"), across("U2", "", 115.0, "+3V3")])}));
    assert!(r["warnings"].to_string().contains("no copper joins them") && r["warnings"].to_string().contains("U2 on +3V3"), "{}", r["warnings"]);
    assert!(chip(&r, "U1")["nearest_capacitors"].as_array().unwrap().is_empty());
}
