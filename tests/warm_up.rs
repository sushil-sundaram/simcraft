//! Motors warming up over time, in repeated work cycles, and what they stand for good.

use serde_json::{Value, json};
use simcraft::fem::Progress;
use simcraft::material::library;
use simcraft::motor::run::run;
use simcraft::motor::spec::Stage;
use simcraft::motor::{MotorResult, MotorSpec, Quality, Rotor};
use simcraft::session::new_core;

const GROWTH: f64 = 0.00393;

fn motor() -> MotorSpec {
    MotorSpec {
        rotor: Rotor::Outer, slots: 12, poles: 14, bore_diameter: 50.0, air_gap: 0.5, magnet_thickness: 2.5, stator_yoke_diameter: 20.0, rotor_yoke_diameter: 62.0, yoke_thickness: 3.0, tooth_width: 4.5, slot_opening: 1.5, tip_height: 0.8,
        housing_resistance: 1.5, ambient_temperature: 25.0, current: 12.0, speed_rpm: 0.0, mesh_quality: Quality::Coarse, steps: 12, ..Default::default()
    }
}
fn solve(s: &MotorSpec) -> MotorResult {
    run(s, &library(), Progress::noop()).unwrap()
}
fn get(r: &MotorResult, n: &str) -> f64 {
    r.get(n).unwrap_or_else(|| panic!("no '{n}'; warnings {:?}", r.warnings))
}
fn curve<'a>(r: &'a MotorResult, n: &str) -> &'a [[f64; 2]] {
    &r.curves.iter().find(|c| c.name == n).unwrap_or_else(|| panic!("no curve '{n}'")).points
}
fn at(c: &[[f64; 2]], x: f64) -> f64 {
    let i = c.iter().position(|p| p[0] >= x).unwrap().max(1);
    let (a, b) = (c[i - 1], c[i]);
    a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])
}
fn stage(seconds: f64, current: f64) -> Stage {
    Stage { seconds, current: Some(current), torque: None, speed_rpm: None }
}

/// 20 kg of housing swallow all other masses: C dT/dt = P₂₀ (1 + α (T − 20)) − (T − Tₐ) / R.
#[test]
fn one_heavy_mass_warms_like_the_formula() {
    let s = MotorSpec { housing_mass: 20.0, housing_heat_capacity: 900.0, ..motor() };
    let r = solve(&s);
    let own = get(&r, "Stored heat per kelvin") - 18_000.0;
    assert!(own > 50.0 && own < 1000.0, "{own}");
    // the copper runs hotter than the housing by a fixed step for the same heat, so its own temperature sets the loss
    let (loss, tw, ts) = (get(&r, "Copper loss"), get(&r, "Winding temperature"), get(&r, "Stator surface temperature"));
    let cold = loss / (1.0 + GROWTH * (tw - 20.0));
    let step = (tw - ts) / loss;
    // P = cold (1 + α (Ts + step·P − 20))
    let slope = cold * GROWTH / (1.0 - cold * GROWTH * step);
    let tau = (18_000.0 + own) / (1.0 / 1.5 - slope);
    let c = curve(&r, "Warm-up, stator surface");
    for part in [0.3, 1.0, 2.0] {
        let (got, want) = (at(c, part * tau / 60.0) - 25.0, (ts - 25.0) * (1.0 - f64::exp(-part)));
        assert!((got / want - 1.0).abs() < 0.01, "after {part} τ ({tau:.0} s): {got} instead of {want}");
    }
    // the step between copper and housing is there at once: only the rest of the rise is slow
    let hot = get(&r, "Hottest winding spot") - 25.0;
    let slow = tau * (20.0 * (1.0 + step * slope) * (ts - 25.0) / hot).ln();
    let t95 = get(&r, "Warm-up time") * 60.0;
    assert!((t95 / slow - 1.0).abs() < 0.05, "{t95} and {slow}");
}

/// Before heat has time to leave, only the copper takes it: dT/dt = P / (m c).
#[test]
fn a_short_burst_heats_only_the_copper() {
    let r = solve(&MotorSpec { current: 60.0, ..motor() });
    let c = curve(&r, "Warm-up, winding");
    let t = 0.2;
    let rate = (at(c, t / 60.0) - 25.0) / t;
    let copper = get(&r, "Copper mass");
    let loss = 1.5 * 3600.0 * get(&r, "Phase resistance") / (1.0 + GROWTH * (155.0 - 20.0)) * (1.0 + GROWTH * 5.0);
    let want = loss / (copper * 385.0);
    assert!(rate < want * 1.01 && rate > want * 0.9, "{rate} K/s instead of {want}");
}

#[test]
fn warming_up_ends_at_the_steady_temperatures() {
    let r = solve(&MotorSpec { speed_rpm: 3000.0, ..motor() });
    for (c, q) in [("Warm-up, hottest winding", "Hottest winding spot"), ("Warm-up, winding", "Winding temperature"), ("Warm-up, magnets", "Magnet temperature"), ("Warm-up, stator surface", "Stator surface temperature")] {
        let v = curve(&r, c);
        assert_eq!(v[0], [0.0, 25.0]);
        assert!(v.windows(2).all(|w| w[1][0] > w[0][0] && w[1][1] > w[0][1] - 0.02), "{c}");
        assert!((v.last().unwrap()[1] - get(&r, q)).abs() < 0.02 * (get(&r, q) - 25.0), "{c}: {:?} and {}", v.last(), get(&r, q));
    }
    // iron and copper losses leave through the housing
    let all = get(&r, "Copper loss") + get(&r, "Stator iron loss");
    assert!((get(&r, "Stator surface temperature") - 25.0 - 1.5 * all).abs() < 0.015 * all);
}

#[test]
fn too_much_current_gives_the_time_it_can_last() {
    let hot = MotorSpec { current: 60.0, housing_resistance: 20.0, ..motor() };
    let r = solve(&hot);
    let t = get(&r, "Time to winding limit") * 60.0;
    assert!(r.warnings.iter().any(|w| w.contains("housing_resistance") && w.contains("never settles")), "{:?}", r.warnings);
    assert!(r.get("Winding temperature").is_none());
    assert!((at(curve(&r, "Warm-up, hottest winding"), t / 60.0) - 155.0).abs() < 1.0);
    // half the copper loss lasts more than twice as long, as heat also reaches the iron
    let half = get(&solve(&MotorSpec { current: 60.0 / 2f64.sqrt(), ..hot }), "Time to winding limit") * 60.0;
    assert!(half > 2.0 * t && half < 12.0 * t, "{t} s and {half} s");
    // one that stays cool has no such time
    assert!(solve(&MotorSpec { current: 5.0, ..motor() }).get("Time to winding limit").is_none());
}

#[test]
fn the_continuous_current_reaches_the_limit() {
    let s = MotorSpec { speed_rpm: 2000.0, ..motor() };
    let r = solve(&s);
    let i = get(&r, "Continuous current");
    let again = solve(&MotorSpec { current: i, ..s });
    // the iron loss changes a little with the current
    assert!((get(&again, "Hottest winding spot") - 155.0).abs() < 4.0, "{i} A: {} °C", get(&again, "Hottest winding spot"));
    assert!((get(&r, "Continuous torque") / (i * get(&r, "Torque constant")) - 1.0).abs() < 0.12);
}

#[test]
fn quick_cycles_count_by_their_mean_and_slow_ones_by_their_peaks() {
    let steady = solve(&MotorSpec { current: 7.0, ..motor() });
    let (peak, mean) = (7.0 * 2f64.sqrt(), get(&steady, "Hottest winding spot"));
    let cycle = |on: f64| {
        let r = solve(&MotorSpec { current: peak, cycle: vec![stage(on, peak), stage(on, 0.0)], ..motor() });
        (get(&r, "Hottest winding spot"), get(&r, "Winding temperature"))
    };
    let quick = cycle(0.05);
    assert!((quick.0 - mean).abs() < 0.02 * (mean - 25.0), "{} and {mean}", quick.0);
    assert!((quick.1 - get(&steady, "Winding temperature")).abs() < 0.02 * (mean - 25.0));
    let slow = cycle(60.0);
    let whole = get(&solve(&MotorSpec { current: peak, ..motor() }), "Hottest winding spot");
    assert!(slow.0 > mean + 3.0 && slow.0 < whole, "{} between {mean} and {whole}", slow.0);
    // stages so long that each settles
    let long = cycle(40_000.0).0;
    assert!((long - whole).abs() < 0.02 * (whole - 25.0), "{long} and {whole}");
    // one stage for ever is the steady motor
    let same = solve(&MotorSpec { current: 7.0, cycle: vec![stage(10.0, 7.0)], ..motor() });
    assert!((get(&same, "Hottest winding spot") - mean).abs() < 0.01 * (mean - 25.0));
}

#[test]
fn a_cycle_may_give_torque_and_speed() {
    let s = motor();
    let b = solve(&MotorSpec { cycle: vec![Stage { speed_rpm: Some(3000.0), ..stage(5.0, 12.0) }, stage(5.0, 0.0)], ..s.clone() });
    let k = get(&b, "Torque constant");
    let by_torque = Stage { seconds: 5.0, current: None, torque: Some(k * 12.0), speed_rpm: Some(3000.0) };
    let a = solve(&MotorSpec { cycle: vec![by_torque, stage(5.0, 0.0)], ..s.clone() });
    let rise = |r: &MotorResult| get(r, "Hottest winding spot") - 25.0;
    assert!((rise(&a) / rise(&b) - 1.0).abs() < 0.03, "{} and {}", rise(&a), rise(&b));
    // turning costs iron loss
    assert!(rise(&b) > rise(&solve(&MotorSpec { cycle: vec![stage(5.0, 12.0), stage(5.0, 0.0)], ..s.clone() })) + 0.1);
    // more than the current the field was solved for: saturation is not covered
    let r = solve(&MotorSpec { cycle: vec![stage(1.0, 30.0), stage(30.0, 0.0)], ..s });
    assert!(r.warnings.iter().any(|w| w.contains("30") && w.contains("current")), "{:?}", r.warnings);
}

#[test]
fn wrong_cycles_are_refused_and_projects_keep_them() {
    let c = new_core();
    let call = |t: &str, a: Value| c.call(t, &a);
    let base = json!({"housing_resistance": 1.5, "housing_mass": 0.3, "mesh_quality": "coarse", "steps": 12, "current": 5, "cycle": [{"seconds": 2, "current": 5}, {"seconds": 8, "torque": 0.1, "speed_rpm": 100}]});
    call("set_motor", base).unwrap();
    for (bad, word) in [
        (json!([{"seconds": 0, "current": 5}]), "seconds"),
        (json!([{"seconds": 1}]), "current or torque"),
        (json!([{"seconds": 1, "current": 5, "torque": 1}]), "current or torque"),
        (json!([{"seconds": 1, "amps": 5}]), "amps"),
    ] {
        let e = format!("{:#}", call("set_motor", json!({"cycle": bad})).err().unwrap());
        assert!(e.contains(word), "{e}");
    }
    let e = format!("{:#}", call("set_motor", json!({"housing_resistance": 0})).err().unwrap());
    assert!(e.contains("housing_resistance") && e.contains("cycle"), "{e}");
    let p = std::env::temp_dir().join(format!("simcraft-cycle-{}.simcraft", std::process::id()));
    call("save_project", json!({"path": p})).unwrap();
    call("new_model", json!({})).unwrap();
    call("open_project", json!({"path": p})).unwrap();
    let _ = std::fs::remove_file(&p);
    let m: Value = serde_json::from_str(&call("get_model", json!({})).unwrap().text).unwrap();
    assert!(m.to_string().contains("\"cycle\":[{"), "{m}");
    let r: Value = serde_json::from_str(&call("solve", json!({})).unwrap().text).unwrap();
    assert!(r["curves"]["series"].as_object().unwrap().keys().any(|k| k.starts_with("Cycle, hottest winding") && k.contains("seconds")), "{}", r["curves"]);
}
