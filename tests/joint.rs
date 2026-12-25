//! Joint designer: offers keep what was asked, by a solve of their own; steppers follow their datasheet; the housing solves.

use serde_json::{Value, json};
use simcraft::joint::{Bought, pull_out};
use simcraft::session::{Shared, new_core};
use std::f64::consts::PI;

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(Value::Null)
}
fn q(v: &Value, name: &str) -> f64 {
    v["quantities"].as_array().unwrap().iter().find(|x| x["name"] == name).unwrap_or_else(|| panic!("no {name}: {v:#}"))["value"].as_f64().unwrap()
}
fn near(got: f64, want: f64, tol: f64) {
    assert!((got / want - 1.0).abs() <= tol, "{got} instead of {want}");
}
fn stepper() -> Value {
    // the turning head of robot-studio's sound-turner
    json!({"name": "17HS3401", "type": "stepper", "mass_kg": 0.23, "diameter": 42.3, "length": 34, "rated_current": 1.3, "resistance": 2.4, "inductance_mh": 2.8, "holding_torque": 0.28, "run_current": 0.3})
}

#[test]
fn offers_keep_what_was_asked() {
    let c = new_core();
    let v = call(&c, "design_joint", json!({"cycle": [{"seconds": 1, "torque": 6, "speed_rpm": 20}, {"seconds": 3, "torque": 2, "speed_rpm": 60}], "voltage": 24, "max_diameter": 80, "max_length": 80, "offers": 2, "quality": "coarse", "radial_n": 100}));
    eprintln!("{}", v["summary"]);
    let offers = v["offers"].as_array().unwrap();
    assert!(!offers.is_empty());
    for (i, o) in offers.iter().enumerate() {
        assert!(q(o, "Joint diameter") <= 80.0 && q(o, "Joint length") <= 80.0 && q(o, "Hottest winding spot") <= 120.0 && q(o, "Voltage needed") <= 24.2, "{o:#}");
        assert!(q(o, "Lowest bending safety") > 1.49 || o["gears"].is_null());
        // the offer's motor, solved alone, makes the torque
        let s = new_core();
        let spec = &o["motor"]["spec"];
        assert_eq!(spec["mesh_quality"], "coarse");
        call(&s, "set_motor", spec.clone());
        let r = call(&s, "solve", json!({}));
        near(q(&r, "Hottest winding spot"), q(o, "Hottest winding spot"), 1e-3);
        assert!(q(&r, "Average torque") >= 0.99 * q(o, "Motor torque"), "{r:#}");
        // torque and speed go through the gears
        let ratio = q(o, "Gear ratio");
        near(q(o, "Motor speed"), 60.0 * ratio, 1e-3);
        assert!(q(o, "Motor torque") >= 6.0 / ratio * 0.999 && q(o, "Motor torque") <= 6.0 / ratio * 1.1);
        // nothing is worse than another in everything
        for p in &offers[i + 1..] {
            assert!(q(p, "Joint mass") >= q(o, "Joint mass"));
            assert!(q(p, "Hottest winding spot") < q(o, "Hottest winding spot") || q(p, "Joint efficiency") > q(o, "Joint efficiency"));
        }
    }
    // a bearing for 100 N, 50 rpm on average and 10 000 h
    near(q(&offers[0], "Bearing rating needed"), 0.1 * 30f64.cbrt(), 1e-3);
    // the warmest housing, plain: as warm as the designer expects, and strong enough
    call(&c, "joint_housing", json!({"offer": 1, "element_size_mm": 2.5}));
    let r = call(&c, "solve", json!({}));
    let (got, want) = (r["fields"]["temperature"]["min"].as_f64().unwrap() - 25.0, q(&offers[0], "Housing surface temperature") - 25.0);
    eprintln!("housing {got:.1} K above the air, expected {want:.1}; safety {}", r["fields"]["safety_factor"]["min"]);
    near(got, want, 0.2);
    assert!(r["fields"]["safety_factor"]["min"].as_f64().unwrap() > 2.0);
}

#[test]
fn a_bought_stepper_follows_its_datasheet() {
    let b: Bought = serde_json::from_value(stepper()).unwrap();
    // at rest: torque in proportion to the current
    near(pull_out(&b, 9.0, 0.3, 0.0), 0.28 * 0.3 / 1.3, 1e-9);
    // fast: the voltage no longer drives the current through the inductance
    let (rpm, k) = (1500.0, 0.28 / (1.3 * 2f64.sqrt()));
    let w = rpm * PI / 30.0;
    let z = 2.4f64.hypot(w * 50.0 * 2.8e-3);
    near(pull_out(&b, 9.0, 1.3, rpm), k * 9.0 / z - k * k * w * 2.4 / (z * z), 1e-9);
    let c = new_core();
    let v = call(&c, "design_joint", json!({"cycle": [{"seconds": 1, "torque": 0.03, "speed_rpm": 60}, {"seconds": 9, "torque": 0, "speed_rpm": 0}], "voltage": 9, "max_diameter": 60, "max_length": 70, "gears": ["none"], "motors": [stepper()]}));
    let o = &v["offers"][0];
    // two phases carry the set current all the time, also at rest
    let warm = 1.0 + 0.00393 * (q(o, "Hottest winding spot") - 20.0);
    near(q(o, "Heat"), 2.0 * 0.09 * 2.4 * warm, 1e-3);
    near(q(o, "Stepper torque reserve"), 0.28 * 0.3 / 1.3 / 0.03, 1e-3);
    let e = format!("{:#}", c.call("design_joint", &json!({"torque": 0.06, "speed_rpm": 60, "voltage": 9, "max_diameter": 60, "max_length": 70, "gears": ["none"], "motors": [stepper()]})).err().unwrap());
    assert!(e.contains("lose steps"), "{e}");
}

#[test]
fn what_cannot_be_built_is_said_plainly() {
    let c = new_core();
    let no = |a: Value| format!("{:#}", c.call("design_joint", &a).err().unwrap_or_else(|| panic!("accepted {a}")));
    let e = no(json!({"torque": 500, "speed_rpm": 10, "voltage": 24, "max_diameter": 40, "max_length": 40, "gears": ["spur"]}));
    assert!(e.contains("no gears") && e.contains("max_diameter"), "{e}");
    let e = no(json!({"torque": 1, "speed_rpm": 10, "voltage": 24, "max_diameter": 60, "max_length": 60, "motors": [{"name": "X", "type": "stepper", "mass_kg": 1, "diameter": 40, "length": 40, "rated_current": 1, "resistance": 1}]}));
    assert!(e.contains("holding_torque"), "{e}");
    assert!(no(json!({"voltage": 24, "max_diameter": 60, "max_length": 60})).contains("cycle"));
    assert!(format!("{:#}", c.call("joint_housing", &json!({})).err().unwrap()).contains("design_joint"));
}

#[test]
fn the_housing_solves_and_gets_lighter() {
    let c = new_core();
    call(&c, "design_joint", json!({"torque": 0.03, "speed_rpm": 60, "voltage": 9, "max_diameter": 60, "max_length": 70, "gears": ["none"], "motors": [stepper()], "radial_n": 20}));
    let h = call(&c, "joint_housing", json!({"wall_mm": 6, "element_size_mm": 3}));
    let r = call(&c, "solve", json!({}));
    // the motor's heat leaves through the outer side
    let warmest = r["fields"]["temperature"]["max"].as_f64().unwrap_or_else(|| panic!("{r:#}"));
    assert!(warmest > 25.5 && warmest < 60.0, "{warmest}");
    assert!(r["fields"]["safety_factor"]["min"].as_f64().unwrap() > 5.0, "{:#}", r["fields"]["safety_factor"]);
    let t = call(&c, "topology_optimize", h["optimise"].clone());
    assert!(t["limits"].as_array().unwrap().iter().all(|l| l["met"] == true), "{t:#}");
    eprintln!("{}", serde_json::to_string(&t).unwrap().chars().take(900).collect::<String>());
}
