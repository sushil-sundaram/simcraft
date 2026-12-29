//! Power check of a whole board against hand calculations.

use serde_json::{Value, json};
use simcraft::kicad::power::{Show, volts_in_name};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, t: &str, a: Value) -> Value {
    let o = c.call(t, &a).unwrap_or_else(|e| panic!("{t}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(Value::String(o.text))
}
fn fails(c: &Shared, a: Value) -> String {
    format!("{:#}", c.call("pcb_power", &a).err().expect("should fail"))
}
fn near(what: &str, got: f64, want: f64, tol: f64) {
    println!("{what}: {got:.5}, by hand {want:.5} ({:+.2} %)", 100.0 * (got / want - 1.0));
    assert!((got - want).abs() <= tol * want.abs(), "{what}: {got} instead of {want}");
}
fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or_else(|| panic!("not a number: {v}"))
}
fn load<'a>(r: &'a Value, rail: usize, part: &str) -> &'a Value {
    r["rails"][rail]["loads"].as_array().unwrap().iter().find(|l| l["part"] == part).unwrap()
}

const T: f64 = 0.035;
/// Track resistance [Ω] at 20 °C.
fn track_ohm(length: f64, width: f64) -> f64 {
    1.72e-8 * length * 1e-3 / (width * T * 1e-6)
}
fn part(name: &str, at: [f64; 2], pads: &str) -> String {
    format!(r#"(footprint "X" (layer "F.Cu") (at {} {}) (property "Reference" "{name}" (at 0 0 0)) {pads})"#, at[0], at[1])
}
/// Square 1 mm pad.
fn pad(nr: &str, x: f64, y: f64, layer: &str, net: &str, kind: &str) -> String {
    format!(r#"(pad "{nr}" smd rect (at {x} {y}) (size 1 1) (layers "{layer}") (net 9 "{net}") (pintype "{kind}"))"#)
}
fn track(a: [f64; 2], b: [f64; 2], w: f64, layer: &str, net: &str) -> String {
    format!(r#"(segment (start {} {}) (end {} {}) (width {w}) (layer "{layer}") (net_name "{net}"))"#, a[0], a[1], b[0], b[1])
}
fn board(name: &str, size: [f64; 2], items: &[String]) -> String {
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6)) (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "d" (type "core") (thickness 1.53)) (layer "B.Cu" (type "copper") (thickness 0.035))))
  (gr_rect (start 0 0) (end {} {}) (layer "Edge.Cuts") (width 0.1)) {})"#,
        size[0],
        size[1],
        items.join("\n")
    );
    let p = std::env::temp_dir().join(format!("simcraft-power-{}-{name}.kicad_pcb", std::process::id()));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
/// J1 feeds U1 (50, 20) and U2 (30, 40) through a trunk that splits at (30, 20); the ground runs the same way below.
fn tee(name: &str) -> String {
    let mut v = vec![];
    for (layer, net) in [("F.Cu", "+5V"), ("B.Cu", "GND")] {
        v.push(track([10.0, 20.0], [30.0, 20.0], 1.0, layer, net));
        v.push(track([30.0, 20.0], [50.0, 20.0], 0.5, layer, net));
        v.push(track([30.0, 20.0], [30.0, 40.0], 0.5, layer, net));
    }
    for (r, at) in [("J1", [10.0, 20.0]), ("U1", [50.0, 20.0]), ("U2", [30.0, 40.0])] {
        v.push(part(r, at, &(pad("1", 0.0, 0.0, "F.Cu", "+5V", "passive") + &pad("2", 0.0, 0.0, "B.Cu", "GND", "passive"))));
    }
    board(name, [60.0, 50.0], &v)
}

/// Two loads share a trunk: the drop of each is made by both currents, there and back.
#[test]
fn loads_share_a_trunk_and_the_ground() {
    let c = new_core();
    let r = call(&c, "pcb_power", json!({"path": tee("tee"), "copper_c": 20, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1", "amps": 1.0}, {"part": "U2", "amps": 0.5}]}]}));
    let trunk = 1.5 * track_ohm(19.5, 1.0);
    let (one, two) = (trunk + track_ohm(19.5, 0.5), trunk + 0.5 * track_ohm(19.5, 0.5));
    for (p, want) in [("U1", one), ("U2", two)] {
        let l = load(&r, 0, p);
        near(&format!("{p} rail drop [mV]"), f(&l["rail_drop_mv"]), want * 1e3, 0.02);
        near(&format!("{p} ground rise [mV]"), f(&l["ground_rise_mv"]), want * 1e3, 0.02);
        near(&format!("{p} voltage"), f(&l["volts_at_part"]), 5.0 - 2.0 * want, 0.001);
    }
    // what the copper heats is what the parts miss
    near("copper loss [W]", f(&r["copper_loss_w"]), ["U1", "U2"].iter().map(|p| f(&load(&r, 0, p)["amps"]) * f(&load(&r, 0, p)["total_drop_mv"]) * 1e-3).sum(), 1e-4);
    let t = r["tracks"].as_array().unwrap();
    assert!(t.iter().any(|t| (f(&t["amps"]) - 1.5).abs() < 0.03 && f(&t["width_mm"]) == 1.0), "{t:?}");
    assert_eq!(r["ground"]["zero_at"], "J1");
}

/// J1 → U1 (regulator) → U2, ground plane tracks below.
fn chain(name: &str) -> String {
    let mut v = vec![track([10.0, 20.0], [30.0, 20.0], 1.0, "F.Cu", "+5V"), track([32.0, 20.0], [52.0, 20.0], 0.5, "F.Cu", "+3V3")];
    v.push(track([10.0, 20.0], [30.0, 20.0], 1.0, "B.Cu", "GND"));
    v.push(track([30.0, 20.0], [52.0, 20.0], 1.0, "B.Cu", "GND"));
    v.push(part("J1", [10.0, 20.0], &(pad("1", 0.0, 0.0, "F.Cu", "+5V", "passive") + &pad("2", 0.0, 0.0, "B.Cu", "GND", "passive"))));
    v.push(part("U1", [30.0, 20.0], &(pad("1", 0.0, 0.0, "F.Cu", "+5V", "power_in") + &pad("2", 0.0, 0.0, "B.Cu", "GND", "power_in") + &pad("3", 2.0, 0.0, "F.Cu", "+3V3", "power_out"))));
    v.push(part("U2", [52.0, 20.0], &(pad("1", 0.0, 0.0, "F.Cu", "+3V3", "power_in") + &pad("2", 0.0, 0.0, "B.Cu", "GND", "power_in"))));
    board(name, [60.0, 40.0], &v)
}

/// A regulator between two rails: its input current and heat are worked out, and the ground only carries what comes back.
#[test]
fn a_regulator_joins_two_rails() {
    let c = new_core();
    let p = chain("chain");
    let ask = |more: Value| {
        let mut rail = json!({"net": "+3V3", "source": "U1", "loads": [{"part": "U2", "amps": 1.0}]});
        rail.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        json!({"path": p, "copper_c": 20, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1"}]}, rail]})
    };
    let r = call(&c, "pcb_power", ask(json!({})));
    near("linear: input current", f(&load(&r, 0, "U1")["amps"]), 1.0, 1e-9);
    assert_eq!(load(&r, 0, "U1")["amps_worked_out"], true);
    let heat = |r: &Value| f(&r["temperature"]["parts"].as_array().unwrap().iter().find(|p| p["part"] == "U1").unwrap()["heat_w"]);
    near("linear: heat", heat(&r), 1.7, 1e-6);
    // the whole 1 A goes by the regulator's ground pad on its way back; the rail is measured from that pad
    near("U2 ground rise [mV]", f(&load(&r, 1, "U2")["ground_rise_mv"]), track_ohm(21.0, 1.0) * 1e3, 0.02);
    near("highest ground [mV]", f(&r["ground"]["highest_mv"]), track_ohm(19.0 + 21.0, 1.0) * 1e3, 0.03);
    let r = call(&c, "pcb_power", ask(json!({"efficiency": 0.9})));
    let amps = 3.3 / (5.0 * 0.9);
    near("switching: input current", f(&load(&r, 0, "U1")["amps"]), amps, 1e-5);
    near("switching: heat", heat(&r), 3.3 / 0.9 - 3.3, 1e-4);
    near("switching: highest ground [mV]", f(&r["ground"]["highest_mv"]), (amps * track_ohm(19.0, 1.0) + track_ohm(21.0, 1.0)) * 1e3, 0.03);
}

/// A track across a bare board: strip heating on a cooled slab, by its Fourier series.
#[test]
fn a_track_warms_the_board_as_theory_says() {
    let (size, wide, thick, k, film) = ([40.0, 20.0], 1.0, 1.6e-3, 0.3, 10.0);
    let p = board("warm", size, &[track([0.5, 10.0], [39.5, 10.0], wide, "F.Cu", "+5V"), part("J1", [0.5, 10.0], &pad("1", 0.0, 0.0, "F.Cu", "+5V", "passive")), part("J2", [39.5, 10.0], &pad("1", 0.0, 0.0, "F.Cu", "+5V", "passive"))]);
    let c = new_core();
    call(&c, "pcb_power", json!({"path": p, "copper_c": 20, "film": film, "ambient_c": 25, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "J2", "amps": 3}]}]}));
    let flux = 9.0 * track_ohm(1.0, wide) * 1e3 / (wide * 1e-3); // W/m²
    let (w, a) = (size[1] * 1e-3, wide * 1e-3);
    // the board's mean, then even modes about its middle; averaged over the strip, which the copper holds at one temperature
    let mut want = flux * a / w * (1.0 + film * thick / k) / (film * (2.0 + film * thick / k));
    for n in (2..4000).step_by(2) {
        let l = n as f64 * std::f64::consts::PI / w;
        let share = (l * a / 2.0).sin() / (l * a / 2.0);
        let (th, b) = ((l * thick).tanh(), film / (k * l));
        want += 2.0 * flux * a / w * share * share * (1.0 + b * th) / (k * l * (th + b) + film * (1.0 + b * th));
    }
    let r = c.session.lock().unwrap().power.clone().unwrap();
    near("rise of the track", r.value(Show::Heat, 0, [20.0, 10.0]).unwrap().1 - 25.0, want, 0.05);
}

/// A chip on a small board: the mean temperature of its two faces follows from the heat alone, P / (2 h A).
#[test]
fn heat_of_a_part_leaves_by_both_faces() {
    let plane = |l: &str| format!(r#"(zone (net_name "GND") (layer "{l}") (filled_polygon (layer "{l}") (pts (xy 0 0) (xy 20 0) (xy 20 10) (xy 0 10))))"#);
    let mut v = vec![plane("B.Cu"), plane("F.Cu")];
    v.extend((0..36).map(|i| format!(r#"(via (at {} {}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net_name "GND"))"#, 2 + 2 * (i % 9), 2 + 2 * (i / 9))));
    v.push(part("J1", [2.0, 5.0], &(pad("1", 0.0, 0.0, "F.Cu", "+5V", "") + &pad("2", 0.0, 2.0, "F.Cu", "GND", ""))));
    v.push(part("U1", [4.0, 5.0], &(pad("1", 0.0, 0.0, "F.Cu", "+5V", "") + &pad("2", 0.0, 2.0, "F.Cu", "GND", ""))));
    v.push(track([2.0, 5.0], [4.0, 5.0], 1.0, "F.Cu", "+5V"));
    let p = board("slab", [20.0, 10.0], &v);
    let c = new_core();
    let r = call(&c, "pcb_power", json!({"path": p, "ambient_c": 25, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1", "amps": 0.02}]}]}));
    near("chip heat [W]", f(&r["temperature"]["parts"][0]["heat_w"]), 0.1, 1e-6);
    let map = c.session.lock().unwrap().power.clone().unwrap();
    let mean = (0..400).map(|i| map.value(Show::Heat, i % 2, [0.5 + (i / 2 % 20) as f64, 0.5 + (i / 40) as f64]).unwrap().1).sum::<f64>() / 400.0;
    near("mean temperature, rise", mean - 25.0, 0.1 / (2.0 * 10.0 * 200e-6), 0.01);
    assert!(f(&r["temperature"]["hottest_c"]) > mean);
    let r = call(&new_core(), "pcb_power", json!({"path": p, "heat_w": {"U1": 0.0}, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1", "amps": 0.02}]}]}));
    assert!(f(&r["temperature"]["hottest_c"]) < 25.1);
}

#[test]
fn weak_spots_and_maps() {
    let c = new_core();
    assert!(format!("{:#}", c.call("pcb_power_map", &json!({})).err().unwrap()).contains("pcb_power"));
    let r = call(&c, "pcb_power", json!({"path": tee("weak"), "max_drop_percent": 3, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1", "amps": 3.0}, {"part": "U2", "amps": 0.2}]}]}));
    assert_eq!(r["ok"], false);
    let spots = r["weak_spots"].as_array().unwrap();
    assert!(spots.iter().any(|s| s["layer"] == "F.Cu" && s["severity"] == "fix" && s["what"].as_str().unwrap().contains("0.50 mm track")), "{spots:?}");
    assert!(spots.iter().any(|s| s["what"].as_str().unwrap().starts_with("U1 gets")), "{spots:?}");
    let p = c.session.lock().unwrap().power.clone().unwrap();
    // y is up on the board: (50, 20) in the file is 30 from the bottom
    let (net, mv) = p.value(Show::Drop, 0, [50.0, 30.0]).unwrap();
    assert_eq!(net, Some("+5V"));
    near("drop on the map", mv, f(&load(&r, 0, "U1")["rail_drop_mv"]), 1e-4);
    let (_, j) = p.value(Show::Current, 0, [40.0, 30.0]).unwrap();
    near("density on the map", j, 3.0 / (0.5 * T), 0.05);
    assert!(p.value(Show::Drop, 0, [5.0, 5.0]).is_none() && p.value(Show::Heat, 0, [5.0, 5.0]).is_some() && p.value(Show::Heat, 0, [-1.0, 5.0]).is_none());
    for show in ["voltage", "current", "heat"] {
        let o = c.call("pcb_power_map", &json!({"show": show, "layer": "F.Cu"})).unwrap();
        assert!(o.image_png.unwrap().len() > 2000);
        assert!(o.text.contains("F.Cu"));
    }
    assert!(format!("{:#}", c.call("pcb_power_map", &json!({"layer": "In5.Cu"})).err().unwrap()).contains("B.Cu"));
}

#[test]
fn what_cannot_be_checked_is_said() {
    let c = new_core();
    let p = tee("wrong");
    let rail = |loads: Value| json!({"path": p, "rails": [{"net": "+5V", "source": "J1", "loads": loads}]});
    assert!(fails(&c, rail(json!([{"part": "U9", "amps": 1}]))).contains("parts on it: J1, U1, U2"));
    assert!(fails(&c, rail(json!([{"part": "U1", "amps": 0}]))).contains("0 A"));
    assert!(fails(&c, rail(json!([{"part": "U1", "amps": -1}]))).contains("0 A or more"));
    assert!(fails(&c, rail(json!([{"part": "U1", "amps": 1}, {"part": "u1.1", "amps": 1}]))).contains("twice"));
    assert!(fails(&c, rail(json!([{"part": "J1", "amps": 1}]))).contains("also a load"));
    assert!(fails(&c, json!({"path": p, "rails": [], "film": 5})).contains("at least one rail"));
    assert!(fails(&c, json!({"path": p, "rails": [{"net": "+9V", "source": "J1", "loads": []}]})).contains("pcb_rails"));
    assert!(fails(&c, json!({"path": p, "rails": [], "fan": 5})).contains("fan"));
    // U3 sits on the net without a track to it
    let p = board("apart", [40.0, 20.0], &[track([5.0, 10.0], [20.0, 10.0], 0.5, "F.Cu", "+5V"), part("J1", [5.0, 10.0], &pad("1", 0.0, 0.0, "F.Cu", "+5V", "")), part("U1", [20.0, 10.0], &pad("1", 0.0, 0.0, "F.Cu", "+5V", "")), part("U3", [35.0, 10.0], &pad("1", 0.0, 0.0, "F.Cu", "+5V", ""))]);
    let r = call(&c, "pcb_power", json!({"path": p, "rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1", "amps": 0.1}, {"part": "U3", "amps": 0.1}]}]}));
    assert_eq!(r["ok"], false);
    assert_eq!(load(&r, 0, "U3")["joined"], false);
    let w = r["warnings"].to_string();
    assert!(w.contains("U3 is not joined to J1") && w.contains("no ground net"), "{w}");
}

#[test]
fn rails_are_suggested() {
    for (n, v) in [("+3V3", Some(3.3)), ("/Power/VDD_1V8", Some(1.8)), ("+12V", Some(12.0)), ("+3.3V", Some(3.3)), ("5V0", Some(5.0)), ("VBUS", Some(5.0)), ("VCC", None), ("SDA", None), ("V33", None)] {
        assert_eq!(volts_in_name(n), v, "{n}");
    }
    let c = new_core();
    let r = call(&c, "pcb_rails", json!({"path": chain("rails")}));
    assert_eq!(r["ground"], "GND");
    let rail = |r: &Value, n: &str| r["rails"].as_array().unwrap().iter().find(|x| x["net"] == n).unwrap().clone();
    assert_eq!(rail(&r, "+5V")["source"], "J1");
    let loads = |r: Value| r["loads"].as_array().unwrap().iter().map(|l| (l["part"].as_str().unwrap().to_string(), l["feeds_another_rail"] == true)).collect::<Vec<_>>();
    assert_eq!(loads(rail(&r, "+5V")), [("U1".to_string(), true)]);
    assert_eq!(rail(&r, "+3V3")["source"], "U1");
    assert_eq!(loads(rail(&r, "+3V3")), [("U2".to_string(), false)]);
    // a switching regulator feeds its rail through an inductor
    let p = board("buck", [40.0, 20.0], &[part("U1", [5.0, 10.0], &(pad("1", 0.0, 0.0, "F.Cu", "+12V", "power_in") + &pad("2", 2.0, 0.0, "F.Cu", "SW", "output"))), part("L1", [12.0, 10.0], &(pad("1", 0.0, 0.0, "F.Cu", "SW", "passive") + &pad("2", 3.0, 0.0, "F.Cu", "+5V", "passive"))), part("U2", [30.0, 10.0], &pad("1", 0.0, 0.0, "F.Cu", "+5V", "power_in"))]);
    let r = rail(&call(&c, "pcb_rails", json!({"path": p})), "+5V");
    assert_eq!((r["source"].as_str(), r["regulator"].as_str()), (Some("L1"), Some("U1")));
}

/// The project keeps the rails and currents: a later check needs only what changes, also after opening the file again.
#[test]
fn the_project_keeps_the_currents() {
    let c = new_core();
    let path = tee("kept");
    call(&c, "import_kicad", json!({"path": path}));
    let first = call(&c, "pcb_power", json!({"rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U1", "amps": 1.0}, {"part": "U2", "amps": 0.5}]}]}));
    let file = std::env::temp_dir().join(format!("simcraft-power-{}.simcraft", std::process::id()));
    call(&c, "save_project", json!({"path": file}));
    let c = new_core();
    call(&c, "open_project", json!({"path": file}));
    let again = call(&c, "pcb_power", json!({"max_drop_percent": 0.5}));
    std::fs::remove_file(&file).ok();
    assert_eq!(first["rails"][0]["loads"][0]["total_drop_mv"], again["rails"][0]["loads"][0]["total_drop_mv"]);
    assert_eq!((&first["ok"], &again["ok"]), (&json!(true), &json!(false)), "{again}");
}

/// Without any currents given, the check fills them in and says where each comes from.
#[test]
fn currents_are_estimated() {
    let c = new_core();
    let named = |name: &str, value: &str, at: [f64; 2], pads: &str| part(name, at, &format!(r#"(property "Value" "{value}" (at 0 0 0)) {pads}"#));
    let two = |a: &str, b: &str| pad("1", 0.0, 0.0, "F.Cu", a, "passive") + &pad("2", 2.0, 0.0, "F.Cu", b, "passive");
    let chip = |net: &str| pad("1", 0.0, 0.0, "F.Cu", net, "power_in") + &pad("2", 0.0, 0.0, "B.Cu", "GND", "power_in");
    let mut v = vec![track([5.0, 10.0], [75.0, 10.0], 1.0, "F.Cu", "+5V"), track([5.0, 10.0], [75.0, 10.0], 1.0, "B.Cu", "GND")];
    v.push(named("J1", "IN", [5.0, 10.0], &chip("+5V")));
    v.push(named("U1", "SN65HVD230", [15.0, 10.0], &chip("+5V")));
    // half of its supply pins are on another rail, and one signal pin is tied to this one
    v.push(named("U2", "W5500", [25.0, 10.0], &(chip("+5V") + &pad("3", 0.0, 4.0, "F.Cu", "+3V3", "power_in") + &pad("4", 1.0, 0.0, "F.Cu", "+5V", "input"))));
    v.push(named("U3", "WHATSIT", [35.0, 10.0], &chip("+5V")));
    v.push(named("R1", "1k", [45.0, 10.0], &two("+5V", "LED1")));
    v.push(named("D1", "LED", [47.0, 10.0], &(pad("1", 0.0, 0.0, "F.Cu", "LED1", "passive") + &pad("2", 0.0, 5.0, "F.Cu", "GND", "passive"))));
    v.push(named("R2", "500", [55.0, 10.0], &two("+5V", "GND")));
    v.push(named("R3", "10k", [60.0, 10.0], &two("+5V", "RESET")));
    v.push(named("J2", "MOTOR", [75.0, 10.0], &chip("+5V")));
    let path = board("estimated", [80.0, 20.0], &v);
    let r = call(&c, "pcb_rails", json!({"path": path}));
    let loads = r["rails"].as_array().unwrap().iter().find(|r| r["net"] == "+5V").unwrap()["loads"].as_array().unwrap().clone();
    let one = |p: &str| loads.iter().find(|l| l["part"] == p).cloned().unwrap_or_default();
    for (p, amps, from) in [("U1", 0.017, "datasheet"), ("U2", 0.066, "datasheet"), ("U3", 0.005, "guess"), ("R1", 0.003, "circuit"), ("R2", 0.01, "circuit")] {
        near(p, f(&one(p)["amps"]), amps, 1e-6);
        assert_eq!(one(p)["from"], from, "{p}");
    }
    assert_eq!((&one("J2")["from"], &one("J2")["amps"], &one("R3")), (&json!("unknown"), &Value::Null, &Value::Null));
    // the whole check on its own
    let r = call(&c, "pcb_power", json!({"path": path}));
    near("all together", f(&r["rails"][0]["amps"]), 0.101, 1e-6);
    assert!(load(&r, 0, "U3")["estimate"].as_str().unwrap().starts_with("guess"));
    let w = r["warnings"].to_string();
    assert!(w.contains("5 of 5 currents are estimates") && w.contains("U3") && w.contains("J2"), "{w}");
    // a current that is left out is filled in, one that cannot be told is asked for
    let rail = |loads: Value| json!({"path": path, "rails": [{"net": "+5V", "source": "J1", "loads": loads}]});
    near("one filled in", f(&load(&call(&c, "pcb_power", rail(json!([{"part": "U1"}]))), 0, "U1")["amps"]), 0.017, 1e-6);
    assert!(fails(&c, rail(json!([{"part": "J2"}]))).contains("amps"));
}

/// Connector, shunt, supply, chip: the shunt is found as what feeds the rail, turns no power into heat, and the ground is
/// measured from the connector.
#[test]
fn a_shunt_joins_two_rails() {
    let c = new_core();
    let both = |net: &str| pad("1", 0.0, 0.0, "F.Cu", net, "passive") + &pad("2", 0.0, 0.0, "B.Cu", "GND", "passive");
    let shunt = r#"(property "Value" "R_0R001_0805" (at 0 0 0))"#.to_string() + &pad("1", 0.0, 0.0, "F.Cu", "+5V_IN", "passive") + &pad("2", 3.0, 0.0, "F.Cu", "+5V", "passive");
    let v = [track([5.0, 10.0], [20.0, 10.0], 1.0, "F.Cu", "+5V_IN"), track([23.0, 10.0], [45.0, 10.0], 1.0, "F.Cu", "+5V"), track([5.0, 10.0], [45.0, 10.0], 1.0, "B.Cu", "GND"), part("J1", [5.0, 10.0], &both("+5V_IN")), part("R9", [20.0, 10.0], &shunt), part("U1", [45.0, 10.0], &both("+5V"))];
    let path = board("shunt", [50.0, 20.0], &v);
    let r = call(&c, "pcb_rails", json!({"path": path}));
    let rail = r["rails"].as_array().unwrap().iter().find(|x| x["net"] == "+5V").unwrap();
    assert_eq!((rail["source"].as_str(), &rail["regulator"]), (Some("R9"), &Value::Null));
    let r = call(&c, "pcb_power", json!({"path": path, "copper_c": 20, "rails": [{"net": "+5V", "source": "R9", "loads": [{"part": "U1", "amps": 1.0}]}, {"net": "+5V_IN", "source": "J1", "loads": [{"part": "R9"}]}]}));
    near("through the shunt", f(&load(&r, 1, "R9")["amps"]), 1.0, 1e-9);
    near("ground rise [mV]", f(&load(&r, 0, "U1")["ground_rise_mv"]), 1e3 * track_ohm(39.0, 1.0), 0.01);
    let warm = r["temperature"]["parts"].as_array().unwrap();
    assert_eq!((warm.len(), &warm[0]["part"]), (1, &json!("U1")), "{warm:?}");
    assert!(!r["warnings"].to_string().contains("no pad on"), "{}", r["warnings"]);
}
