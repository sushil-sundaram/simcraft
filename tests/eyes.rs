//! Eye diagrams of whole boards: what is found, followed and left out, and what each fault costs.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn check(c: &Shared, a: Value) -> Value {
    let o = c.call("pcb_eyes", &a).unwrap_or_else(|e| panic!("{e:#}"));
    serde_json::from_str(&o.text).unwrap()
}
fn fails(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().expect("should fail"))
}
fn near(what: &str, got: f64, want: f64, tol: f64) {
    println!("{what}: {got:.4}, reference {want:.4} ({:+.2} %)", 100.0 * (got / want - 1.0));
    assert!((got / want - 1.0).abs() <= tol, "{what}: {got} instead of {want}");
}
fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("not a number: {v}"))
}
fn net<'a>(r: &'a Value, name: &str) -> &'a Value {
    r["nets"].as_array().unwrap().iter().find(|n| n["net"] == name).unwrap_or_else(|| panic!("no {name} in {r:#}"))
}
fn high(r: &Value, name: &str) -> f64 {
    f(&net(r, name)["eye"]["height_mv"])
}
fn cost(r: &Value, name: &str, cause: &str) -> f64 {
    net(r, name)["closed_by"].as_array().unwrap().iter().find(|c| c["cause"] == cause).map_or(0.0, |c| f(&c["mv"]))
}
fn spots(r: &Value) -> String {
    r["weak_spots"].as_array().unwrap().iter().map(|s| format!("[{}] {}\n", s["severity"].as_str().unwrap(), s["what"].as_str().unwrap())).collect()
}
fn warnings(r: &Value) -> String {
    r["warnings"].to_string()
}

fn plane(layer: &str) -> String {
    format!(r#"(zone (net_name "GND") (layer "{layer}") (filled_polygon (layer "{layer}") (pts (xy 0 0) (xy 120 0) (xy 120 40) (xy 0 40))))"#)
}
/// A track through these places.
fn track(net: &str, layer: &str, w: f64, at: &[[f64; 2]]) -> String {
    at.windows(2).map(|p| format!(r#"(segment (start {} {}) (end {} {}) (width {w}) (layer "{layer}") (net_name "{net}"))"#, p[0][0], p[0][1], p[1][0], p[1][1])).collect()
}
fn via(net: &str, at: [f64; 2]) -> String {
    format!(r#"(via (at {} {}) (size 0.5) (drill 0.25) (layers "F.Cu" "B.Cu") (net_name "{net}"))"#, at[0], at[1])
}
/// A part with small pads on the front: net, place on the board, kind of pin.
fn part(name: &str, value: &str, foot: &str, pads: &[(&str, [f64; 2], &str)]) -> String {
    let p: String = pads.iter().enumerate().map(|(i, (n, q, kind))| format!(r#"(pad "{}" smd rect (at {} {}) (size 0.3 0.3) (layers "F.Cu") (net "{n}") (pintype "{kind}"))"#, i + 1, q[0], q[1])).collect();
    format!(r#"(footprint "{foot}" (layer "F.Cu") (at 0 0) (property "Reference" "{name}") (property "Value" "{value}") {p})"#)
}
/// Layers with the gaps between them [mm]; all but the named ones are ground.
fn save(name: &str, gaps: &[f64], signal: &[&str], items: &[String]) -> String {
    let n = gaps.len() + 1;
    let layer = |i: usize| if i == 0 { "F.Cu".to_string() } else if i == n - 1 { "B.Cu".into() } else { format!("In{i}.Cu") };
    let list: String = (0..n).map(|i| format!(r#"({} "{}" signal)"#, if i == n - 1 { 31 } else { i }, layer(i))).collect();
    let mut stack = String::new();
    for i in 0..n {
        stack += &format!(r#"(layer "{}" (type "copper") (thickness 0.02))"#, layer(i));
        if let Some(g) = gaps.get(i) {
            stack += &format!(r#"(layer "d{i}" (type "core") (thickness {g}) (epsilon_r 4.3) (loss_tangent 0.02))"#);
        }
    }
    let planes: String = (0..n).map(layer).filter(|l| !signal.contains(&l.as_str())).map(|l| plane(&l)).collect();
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness {})) (layers {list} (44 "Edge.Cuts" user)) (setup (stackup {stack}))
  (gr_rect (start 0 0) (end 120 40) (layer "Edge.Cuts") (width 0.1)) {planes} {})"#,
        gaps.iter().sum::<f64>() + 0.02 * n as f64,
        items.join("\n")
    );
    let dir = std::env::temp_dir().join(format!("simcraft-eyes-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join(format!("{name}.kicad_pcb"));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
/// Two layers of tracks around two of ground.
const FOUR: [f64; 3] = [0.2, 0.6, 0.2];
const OUTER: [&str; 2] = ["F.Cu", "B.Cu"];

/// A pair from U1 to the plug J1, 100 mm long on the front; `longer`: detour of its second half [mm].
fn usb(chip: &str, longer: f64) -> Vec<String> {
    let d = 0.5 * longer;
    vec![
        part("U1", chip, "QFN", &[("/USB_D+", [10.0, 10.0], "bidirectional"), ("/USB_D-", [10.0, 10.4], "bidirectional"), ("GND", [10.0, 12.0], "power_in")]),
        part("J1", "USB_C", "USB_C_Receptacle", &[("/USB_D+", [110.0, 10.0], "bidirectional"), ("/USB_D-", [110.0, 10.4], "bidirectional"), ("GND", [110.0, 12.0], "passive")]),
        track("/USB_D+", "F.Cu", 0.2, &[[10.0, 10.0], [110.0, 10.0]]),
        track("/USB_D-", "F.Cu", 0.2, &[[10.0, 10.4], [90.0, 10.4], [90.0, 10.4 + d], [90.5, 10.4 + d], [90.5, 10.4], [110.0, 10.4]]),
    ]
}

#[test]
fn a_usb_link_is_found_and_open() {
    let c = new_core();
    let r = check(&c, json!({"path": save("usb", &FOUR, &OUTER, &usb("USB3300", 0.0))}));
    let u = net(&r, "/USB_D+");
    println!("{u:#}");
    assert_eq!((&u["what"], &u["pair_with"], &u["from"], &u["to"], &u["leaves_the_board"]), (&json!("USB 2"), &json!("/USB_D-"), &json!("U1"), &json!("J1"), &json!(true)));
    near("length [mm]", f(&u["length_mm"]), 100.0, 0.002);
    // twice 400 mV less what 100 mm take
    let h = high(&r, "/USB_D+");
    assert!(h < 800.0 && h > 700.0, "{h}");
    assert_eq!((&r["ok"], &u["ok"]), (&json!(true), &json!(true)));
    assert!(u["estimated"].as_array().unwrap().len() == 9);
    // a chip with a port of 12 Mbit/s needs no eye
    let r = check(&c, json!({"path": save("slow", &FOUR, &OUTER, &usb("RP2040", 0.0))}));
    assert_eq!(r["signals"], 0);
    assert!(warnings(&r).contains("1 USB pairs are left out"), "{r:#}");
}

/// Between planes all of the field is in the insulation: what a larger loss tangent takes more is exact.
#[test]
fn losses_are_those_of_the_insulation() {
    let c = new_core();
    let pair = |n: &str, y: f64| track(n, "In1.Cu", 0.15, &[[10.0, y], [110.0, y]]);
    let mut items = vec![pair("/HDMI_D0+", 10.0), pair("/HDMI_D0-", 10.4)];
    for (p, x) in [("U1", 10.0), ("U2", 110.0)] {
        items.push(part(p, "TMDS", "QFN", &[("/HDMI_D0+", [x, 10.0], "passive"), ("/HDMI_D0-", [x, 10.4], "passive"), ("GND", [x, 12.0], "power_in")]));
        items.extend([via("/HDMI_D0+", [x, 10.0]), via("/HDMI_D0-", [x, 10.4])]);
    }
    let b = save("strip", &[0.2, 0.2], &["In1.Cu"], &items);
    let loss = |tan: f64| {
        let r = check(&c, json!({"path": b, "loss_tangent": tan, "nets": {"/HDMI_D0+": {"mbps": 5000}}}));
        (f(&net(&r, "/HDMI_D0+")["loss_db"]), high(&r, "/HDMI_D0+"))
    };
    let ((none, open), (some, less), (more, least)) = (loss(0.0), loss(0.02), loss(0.04));
    let want = 8.685_889_6 * std::f64::consts::PI * 2.5e9 * 0.02 * 4.3f64.sqrt() / 299_792_458.0 * 0.1;
    near("tan 0.02 over 100 mm at 2.5 GHz [dB]", some - none, want, 0.05);
    near("and as much again [dB]", more - some, want, 0.05);
    assert!(open > less && less > least, "{open} {less} {least}");
}

/// A signal that leaves its via at once hears the rest of it; one that takes it to its end does not.
#[test]
fn open_ends_of_vias_cost_height() {
    let c = new_core();
    let gaps = [0.2, 0.2, 0.2, 2.0, 0.2];
    let link = |name: &str, layer: &str| {
        let mut items = vec![];
        for (n, y) in [("/PCIE_TX0_P", 10.0), ("/PCIE_TX0_N", 10.8)] {
            items.extend([track(n, "F.Cu", 0.2, &[[10.0, y], [20.0, y]]), via(n, [20.0, y]), track(n, layer, 0.15, &[[20.0, y], [60.0, y]]), via(n, [60.0, y]), track(n, "F.Cu", 0.2, &[[60.0, y], [70.0, y]])]);
        }
        for (p, x) in [("U1", 10.0), ("U2", 70.0)] {
            items.push(part(p, "SWITCH", "BGA", &[("/PCIE_TX0_P", [x, 10.0], "passive"), ("/PCIE_TX0_N", [x, 10.8], "passive"), ("GND", [x, 12.0], "power_in")]));
        }
        let b = save(name, &gaps, &["F.Cu", "In2.Cu", "B.Cu"], &items);
        check(&c, json!({"path": b, "nets": {"/PCIE_TX0_P": {"mbps": 16000, "rise_ns": 0.02}}}))
    };
    let (near_side, far_side) = (link("near", "In2.Cu"), link("far", "B.Cu"));
    let (a, b) = (net(&near_side, "/PCIE_TX0_P"), net(&far_side, "/PCIE_TX0_P"));
    println!("{a:#}\n{b:#}");
    assert_eq!((&a["vias"], &b["vias"]), (&json!(2), &json!(2)));
    near("open end [mm]", f(&a["longest_via_stub_mm"]), 2.46, 0.01);
    assert_eq!(f(&b["longest_via_stub_mm"]), 0.0);
    assert!(cost(&near_side, "/PCIE_TX0_P", "vias") > 2.0 * cost(&far_side, "/PCIE_TX0_P", "vias") + 20.0, "{a} {b}");
}

#[test]
fn a_longer_half_shows_as_skew() {
    let c = new_core();
    let r = check(&c, json!({"path": save("skew", &FOUR, &OUTER, &usb("USB3300", 24.0)), "loss_tangent": 0.001, "nets": {"/USB_D+": {"mbps": 5000, "rise_ns": 0.05}}}));
    let u = net(&r, "/USB_D+");
    near("longer by [mm]", f(&u["skew"]["mm"]), 24.0, 0.01);
    // a microstrip alone runs at some 5.5 to 6 ps per mm
    let ps = f(&u["skew"]["ps"]) / 24.0;
    assert!((5.3..6.3).contains(&ps), "{ps} ps/mm");
    println!("{u:#}\n{}", spots(&r));
    assert_eq!(u["closed_by"][0]["cause"], "different length of the two tracks");
    assert!(spots(&r).contains("make /USB_D+ 24.0 mm longer"), "{}", spots(&r));
}

/// A line of logic from U1 to U2 through R1, with a branch in the middle.
fn logic(ohm: &str, branch: f64, more: &[String]) -> Vec<String> {
    let mut v = vec![
        part("U1", "FPGA", "BGA", &[("/SDIO_CLK", [10.0, 10.0], "output"), ("GND", [10.0, 12.0], "power_in")]),
        part("R1", ohm, "R_0402", &[("/SDIO_CLK", [12.0, 10.0], "passive"), ("/CLK_FAR", [13.0, 10.0], "passive")]),
        part("U2", "CARD", "QFN", &[("/CLK_FAR", [90.0, 10.0], "input"), ("GND", [90.0, 12.0], "power_in")]),
        track("/SDIO_CLK", "F.Cu", 0.2, &[[10.0, 10.0], [12.0, 10.0]]),
        track("/CLK_FAR", "F.Cu", 0.2, &[[13.0, 10.0], [90.0, 10.0]]),
    ];
    if branch > 0.0 {
        v.push(track("/CLK_FAR", "F.Cu", 0.2, &[[50.0, 10.0], [50.0, 10.0 + branch]]));
    }
    v.extend_from_slice(more);
    v
}

#[test]
fn logic_is_followed_through_its_resistor() {
    let c = new_core();
    let ask = json!({"/SDIO_CLK": {"mbps": 400, "rise_ns": 0.3, "driver_ohm": 15}});
    let run = |name: &str, items: &[String]| check(&c, json!({"path": save(name, &FOUR, &OUTER, items), "nets": ask}));
    let hard = run("hard", &logic("0R", 0.0, &[]));
    let soft = run("soft", &logic("50", 0.0, &[]));
    let (a, b) = (net(&hard, "/SDIO_CLK"), net(&soft, "/SDIO_CLK"));
    assert_eq!((&b["from"], &b["to"], &b["nets"]), (&json!("U1"), &json!("U2"), &json!(["/SDIO_CLK", "/CLK_FAR"])));
    near("length [mm]", f(&b["length_mm"]), 79.1, 0.005);
    println!("{a:#}\n{b:#}\n{}", spots(&hard));
    // without a resistor the line rings far beyond the supply, and the answer says what helps
    assert!(f(&a["beyond_the_swing_percent"]) > 40.0 && f(&b["beyond_the_swing_percent"]) < 5.0);
    assert!(spots(&hard).starts_with("[look] /SDIO_CLK") && spots(&hard).contains("beyond the supply") && spots(&hard).contains("Ω in series right at U1"), "{}", spots(&hard));
    assert_eq!(spots(&soft), "");
    // a branch is seen, measured, and costs something
    let fork = run("fork", &logic("50", 20.0, &[]));
    let n = net(&fork, "/SDIO_CLK");
    near("branch [mm]", f(&n["longest_branch_mm"]), 20.0, 0.01);
    assert!(high(&fork, "/SDIO_CLK") < high(&soft, "/SDIO_CLK"), "{n}");
    assert!(cost(&fork, "/SDIO_CLK", "pads, parts and branches") > cost(&soft, "/SDIO_CLK", "pads, parts and branches"));
    // a large capacitor to ground makes a steady voltage of it
    let held = check(&c, json!({"path": save("held", &FOUR, &OUTER, &logic("50", 0.0, &[part("C1", "100n", "C_0402", &[("/CLK_FAR", [60.0, 10.0], "passive"), ("GND", [60.0, 11.0], "passive")])]))}));
    assert_eq!(held["signals"], 0, "{held:#}");
}

/// Tracks of one bus switch together and are quiet when they are read; a stranger beside them is not.
#[test]
fn neighbours_of_the_same_bus_disturb_less() {
    let c = new_core();
    let far = |other: &str, chips: [&str; 2]| {
        let mut items = logic("50", 0.0, &[track(other, "F.Cu", 0.2, &[[13.0, 10.4], [90.0, 10.4]])]);
        for (p, x) in chips.iter().zip([13.0, 90.0]) {
            items.push(part(p, "CHIP", "QFN", &[(other, [x, 10.4], "passive")]));
        }
        // the same name for both parts of the bus
        items.iter_mut().for_each(|t| *t = t.replace("/CLK_FAR", "/SDIO_CK_FAR"));
        let r = check(&c, json!({"path": save(&format!("bus{}", chips[0]), &FOUR, &OUTER, &items), "nets": {"/SDIO_CLK": {"mbps": 50}}}));
        (cost(&r, "/SDIO_CLK", "crosstalk"), f(&net(&r, "/SDIO_CLK")["crosstalk_mv"]))
    };
    let (mates, strangers) = (far("/SDIO_D0", ["U1", "U2"]), far("/SDIO_D0", ["U3", "U4"]));
    println!("[mV] of the bus {mates:?}, of a stranger {strangers:?}");
    near("the noise itself", mates.1, strangers.1, 0.001);
    assert!(strangers.0 > 100.0 && mates.0 < 0.2 * strangers.0);
}

#[test]
fn typed_values_count_and_stay() {
    let c = new_core();
    let b = save("typed", &FOUR, &OUTER, &usb("USB3300", 0.0));
    let usual = check(&c, json!({"path": b}));
    // a weaker swing and a receiver that wants more: too small
    let r = check(&c, json!({"path": b, "nets": {"/USB_D-": {"volts": 0.2, "need_mv": 500, "jitter_ui": 0.0}}}));
    let u = net(&r, "/USB_D+");
    near("half the swing, half the eye", high(&r, "/USB_D+"), 0.5 * high(&usual, "/USB_D+"), 0.03);
    assert_eq!((&u["ok"], &r["ok"], &u["needs"]["from"]), (&json!(false), &json!(false), &json!("given")));
    assert!(!u["estimated"].as_array().unwrap().contains(&json!("volts")));
    assert!(spots(&r).starts_with("[fix]") && spots(&r).contains("needs 500 mV"), "{}", spots(&r));
    // 0 Mbit/s: not looked at
    assert_eq!(check(&c, json!({"path": b, "nets": {"/USB_D+": {"mbps": 0}}}))["signals"], 0);
    for (a, say) in [
        (json!({"nets": {"/NOPE": {}}}), "no net '/NOPE'"),
        (json!({"nets": {"/USB_D+": {"need_ui": 1.5}}}), "less than 1"),
        (json!({"nets": {"/USB_D+": {"volts": -1}}}), "more than 0"),
        (json!({"nets": {"/USB_D+": {"to": "U77"}}}), "no part 'U77'"),
        (json!({"nets": {"/USB_D+": {"speed": 1}}}), "speed"),
        (json!({"loss_tangent": 0.9}), "loss_tangent"),
        (json!({"nets": {"GND": {}}}), "not a signal"),
    ] {
        let mut a = a;
        a["path"] = json!(b);
        let e = fails(&c, "pcb_eyes", a);
        assert!(e.contains(say), "{e}");
    }
}

#[test]
fn pictures_of_the_board_and_of_an_eye() {
    let c = new_core();
    assert!(fails(&c, "pcb_eyes_map", json!({})).contains("run pcb_eyes first"));
    check(&c, json!({"path": save("map", &FOUR, &OUTER, &usb("USB3300", 0.0))}));
    let png = |a: Value| {
        let o = c.call("pcb_eyes_map", &a).unwrap();
        println!("{}", o.text);
        assert!(o.image_png.unwrap().len() > 2000);
        o.text
    };
    assert!(png(json!({})).contains("F.Cu"));
    assert!(png(json!({"net": "/usb_d-", "width": 600, "height": 400})).contains("/USB_D+"));
    assert!(fails(&c, "pcb_eyes_map", json!({"net": "/NOPE"})).contains("no fast signal"));
    assert!(fails(&c, "pcb_eyes_map", json!({"layer": "In9.Cu"})).contains("In9.Cu"));
}
