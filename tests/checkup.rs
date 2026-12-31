//! All checks of a board in one go: one list, worst first, and no check that stops the others.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap()
}
fn fails(c: &Shared, a: Value) -> String {
    format!("{:#}", c.call("pcb_check", &a).err().expect("should fail"))
}
fn list(r: &Value) -> &Vec<Value> {
    r["problems"].as_array().unwrap()
}
fn check<'a>(r: &'a Value, name: &str) -> &'a Value {
    r["checks"].as_array().unwrap().iter().find(|c| c["check"] == name).unwrap()
}

fn track(net: &str, w: f64, a: [f64; 2], b: [f64; 2]) -> String {
    format!(r#"(segment (start {} {}) (end {} {}) (width {w}) (layer "F.Cu") (net_name "{net}"))"#, a[0], a[1], b[0], b[1])
}
/// Pads: net, place, kind of pin.
fn part(name: &str, value: &str, pads: &[(&str, [f64; 2], &str)]) -> String {
    let p: String = pads.iter().enumerate().map(|(i, (n, q, kind))| format!(r#"(pad "{}" smd rect (at {} {}) (size 0.4 0.4) (layers "F.Cu") (net "{n}") (pintype "{kind}"))"#, i + 1, q[0], q[1])).collect();
    format!(r#"(footprint "X" (layer "F.Cu") (at 0 0) (property "Reference" "{name}") (property "Value" "{value}") {p})"#)
}
/// Ground on the back, 0.2 mm below the tracks.
fn save(name: &str, items: &[String]) -> String {
    let text = format!(
        r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness 0.27)) (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "d" (type "core") (thickness 0.2) (epsilon_r 4.3) (loss_tangent 0.02)) (layer "B.Cu" (type "copper") (thickness 0.035))))
  (gr_rect (start 0 0) (end 80 40) (layer "Edge.Cuts") (width 0.1))
  (zone (net_name "GND") (layer "B.Cu") (filled_polygon (layer "B.Cu") (pts (xy 0 0) (xy 80 0) (xy 80 40) (xy 0 40)))) {})"#,
        items.join("\n")
    );
    let dir = std::env::temp_dir().join(format!("simcraft-checkup-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join(format!("{name}.kicad_pcb"));
    std::fs::write(&p, text).unwrap();
    p.to_string_lossy().to_string()
}
fn ground(at: [f64; 2]) -> String {
    format!(r#"(via (at {} {}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net_name "GND"))"#, at[0], at[1])
}
/// Two signals close together over 60 mm.
fn neighbours() -> Vec<String> {
    vec![
        part("U1", "74HC04", &[("/A", [10.0, 10.0], "output"), ("/B", [10.0, 10.4], "output")]),
        part("U2", "74HC04", &[("/A", [70.0, 10.0], "input"), ("/B", [70.0, 10.4], "input")]),
        track("/A", 0.3, [10.0, 10.0], [70.0, 10.0]),
        track("/B", 0.3, [10.0, 10.4], [70.0, 10.4]),
    ]
}
/// The same, and a thin supply track from J1 to U3.
fn all() -> Vec<String> {
    let mut v = neighbours();
    v.extend([
        part("J1", "Conn", &[("+5V", [10.0, 30.0], "passive"), ("GND", [10.0, 32.0], "passive")]),
        part("U3", "ESP32-WROOM", &[("+5V", [60.0, 30.0], "power_in"), ("GND", [60.0, 32.0], "power_in")]),
        track("+5V", 0.2, [10.0, 30.0], [60.0, 30.0]),
        ground([10.0, 32.0]),
        ground([60.0, 32.0]),
    ]);
    v
}
fn rails(amps: f64) -> Value {
    json!({"rails": [{"net": "+5V", "source": "J1", "loads": [{"part": "U3", "amps": amps}]}]})
}

#[test]
fn all_problems_stand_in_one_list_worst_first() {
    let c = new_core();
    let p = save("all", &all());
    let r = call(&c, "pcb_check", json!({"path": p, "power": rails(2.0)}));
    println!("{r:#}");
    for k in ["Power", "Supply noise", "Signals", "EMI", "Eyes"] {
        assert_eq!(check(&r, k)["ran"], true, "{k}");
    }
    let l = list(&r);
    // 2 A through 50 mm of 0.2 mm: typed, and far too much
    let hot = l.iter().find(|q| q["check"] == "Power").unwrap();
    assert_eq!((&hot["severity"], &hot["rests_on_a_guess"], &r["ok"]), (&json!("fix"), &json!(false), &json!(false)));
    assert!(l.iter().any(|q| q["check"] == "Signals" && q["what"].as_str().unwrap().contains("/A")), "{l:#?}");
    let rank = |q: &Value| (q["severity"] == "fix", q["rests_on_a_guess"] == false, q["times_the_limit"].as_f64().unwrap());
    assert!(l.windows(2).all(|w| rank(&w[0]) >= rank(&w[1])), "{l:#?}");
    // each is the one of that number in its own check
    for q in l {
        let own = call(&c, q["tool"].as_str().unwrap(), if q["check"] == "Power" { json!({"path": p, "rails": rails(2.0)["rails"]}) } else { json!({"path": p}) });
        assert_eq!(own["weak_spots"][q["nr_there"].as_u64().unwrap() as usize - 1]["what"], q["what"]);
    }
    let pic = c.call("pcb_check_map", &json!({"layer": "B.Cu", "width": 500, "height": 300})).unwrap();
    assert!(pic.image_png.is_some_and(|p| p.len() > 1000) && pic.text.contains("B.Cu"));
}

/// The same drop is a thing to fix when its current was typed, and one to look at when it is a guess.
#[test]
fn a_guess_alone_is_nothing_to_fix() {
    let c = new_core();
    let p = save("guess", &all());
    let first = |r: &Value| list(r).iter().find(|q| q["check"] == "Power").cloned().unwrap();
    let mut asked = rails(2.0);
    asked["rails"][0]["loads"][0]["estimate"] = json!("guess: from its pins");
    let guess = first(&call(&c, "pcb_check", json!({"path": p, "power": asked})));
    let typed = first(&call(&c, "pcb_check", json!({"path": p, "power": rails(2.0)})));
    assert_eq!((&guess["severity"], &guess["rests_on_a_guess"]), (&json!("look"), &json!(true)));
    assert_eq!((&typed["severity"], &typed["rests_on_a_guess"]), (&json!("fix"), &json!(false)));
    assert_eq!(guess["times_the_limit"], typed["times_the_limit"]);
}

#[test]
fn a_part_without_copper_to_its_supply_comes_first() {
    let c = new_core();
    let mut v = all();
    v.push(part("U4", "ESP32-WROOM", &[("+5V", [60.0, 36.0], "power_in")]));
    let mut ask = rails(0.1);
    ask["rails"][0]["loads"].as_array_mut().unwrap().push(json!({"part": "U4", "amps": 0.1}));
    let r = call(&c, "pcb_check", json!({"path": save("apart", &v), "power": ask}));
    let q = &list(&r)[0];
    assert!(q["severity"] == "fix" && q["what"].as_str().unwrap().contains("U4 on +5V: no copper joins it to J1"), "{q}");
}

#[test]
fn a_check_that_cannot_run_does_not_stop_the_others() {
    let c = new_core();
    // no supply on this board
    let r = call(&c, "pcb_check", json!({"path": save("signals", &neighbours())}));
    for k in ["Power", "Supply noise"] {
        assert!(check(&r, k)["ran"] == false && check(&r, k)["why"].as_str().is_some_and(|w| !w.is_empty()), "{r:#}");
    }
    assert_eq!((&check(&r, "Signals")["ran"], &check(&r, "EMI")["ran"]), (&json!(true), &json!(true)));
    // a file that is not there, and names that no check has
    assert!(!fails(&c, json!({"path": "/nowhere.kicad_pcb"})).is_empty());
    assert!(fails(&c, json!({"path": save("x", &all()), "emi": {}})).contains("emi"));
    assert!(fails(&c, json!({"path": save("x", &all()), "eyes": 3})).contains("eyes"));
}

/// What is typed is kept in the project, and holds in the next run and in the single checks.
#[test]
fn what_was_typed_is_kept() {
    let c = new_core();
    let p = save("kept", &all());
    call(&c, "import_kicad", json!({"path": p}));
    let slow = json!({"nets": {"/A": {"rise_ns": 50.0}, "/B": {"rise_ns": 50.0}}});
    let quick = call(&c, "pcb_check", json!({}));
    let calm = call(&c, "pcb_check", json!({"signals": slow}));
    let again = call(&c, "pcb_check", json!({}));
    let noisy = |r: &Value| list(r).iter().filter(|q| q["check"] == "Signals").count();
    assert!(noisy(&quick) > noisy(&calm), "{} {}", noisy(&quick), noisy(&calm));
    assert_eq!(calm["problems"], again["problems"]);
}

/// The fields that are kept from the last check belong to its stack-up alone.
#[test]
fn kept_fields_are_those_of_the_same_board() {
    let c = new_core();
    let p = save("stack", &neighbours());
    let z = |gap: Value| call(&c, "pcb_signals", json!({"path": p, "outer_gap_mm": gap}))["nets"][0]["impedance_ohm"]["usual"].as_f64().unwrap();
    let (file, thin, back) = (z(Value::Null), z(json!(0.1)), z(Value::Null));
    assert!(thin < 0.8 * file, "{thin} {file}");
    assert_eq!(file, back);
}
