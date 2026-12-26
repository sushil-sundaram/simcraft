//! Drop tests: a part hits a hard floor. Ranges were set before the first run.

use serde_json::{Value, json};
use simcraft::session::{Shared, new_core};

fn call(c: &Shared, tool: &str, a: Value) -> Value {
    let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
    serde_json::from_str(&o.text).unwrap_or(json!(o.text))
}
fn refused(c: &Shared, tool: &str, a: Value) -> String {
    format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should be refused: {a}")))
}
fn quantity(r: &Value, name: &str) -> f64 {
    r["quantities"].as_array().unwrap().iter().find(|q| q["name"] == json!(name)).unwrap_or_else(|| panic!("no {name}: {}", r["quantities"]))["value"].as_f64().unwrap()
}
fn close(what: &str, got: f64, want: f64, share: f64) {
    println!("{what}: {got:.4}, expected {want:.4} ({:+.1} %)", 100.0 * (got / want - 1.0));
    assert!((got / want - 1.0).abs() < share, "{what}: {got} not {want}");
}
fn material(c: &Shared, e: f64, nu: f64, rho: f64, sy: f64, et: f64) {
    call(c, "define_material", json!({"name": "M", "youngs_modulus_gpa": e, "poisson_ratio": nu, "density": rho, "yield_strength_mpa": sy, "ultimate_strength_mpa": 1.2 * sy, "tangent_modulus_gpa": et}));
}

/// A long bar that lands on its end: the stress behind the wave is ρcv, and it leaves the floor when the wave comes back.
#[test]
fn a_wave_runs_through_a_bar() {
    let c = new_core();
    material(&c, 70.0, 0.0, 2700.0, 0.0, 0.0);
    call(&c, "add_box", json!({"name": "Bar", "size": [5, 5, 100], "material": "M"}));
    call(&c, "set_mesh", json!({"element_size_mm": 1.25}));
    call(&c, "set_analysis", json!({"type": "drop_test", "impact_speed": 2.0, "drop_direction": [0, 0, -1]}));
    let r = call(&c, "solve", json!({}));
    println!("{}", r["quantities"]);
    let wave = (70e9f64 / 2700.0).sqrt();
    close("average force [N]", quantity(&r, "Average force on the floor"), 2700.0 * wave * 2.0 * 25e-6, 0.03);
    close("contact time [ms]", quantity(&r, "Contact time"), 0.2 / wave * 1e3, 0.04);
    close("rebound [m/s]", quantity(&r, "Rebound speed"), 2.0, 0.03);
    assert!(quantity(&r, "Energy balance error") < 2.0);
    assert_eq!(quantity(&r, "Permanent bending"), 0.0);
}

/// A ball against Hertz's formulas for force and contact time.
#[test]
fn a_ball_bounces_like_hertz_says() {
    let c = new_core();
    material(&c, 1.0, 0.3, 1000.0, 0.0, 0.0);
    call(&c, "add_sphere", json!({"name": "Ball", "center": [0, 0, 0], "radius": 10, "material": "M"}));
    call(&c, "set_mesh", json!({"element_size_mm": 0.8}));
    let v = 5.0f64; // at 20 m/s the contact patch is over a quarter of the radius, too wide for Hertz's formulas
    call(&c, "set_analysis", json!({"type": "drop_test", "impact_speed": v, "floor_friction": 0}));
    let r = call(&c, "solve", json!({}));
    println!("{}", r["quantities"]);
    let (es, m, rad) = (1e9 / (1.0 - 0.09), 1000.0 * 4.0 / 3.0 * std::f64::consts::PI * 1e-6, 0.01f64);
    let k = 4.0 / 3.0 * es * rad.sqrt();
    let squeeze = (1.25 * m * v * v / k).powf(0.4);
    close("contact time [ms]", quantity(&r, "Contact time"), 2.943 * squeeze / v * 1e3, 0.05);
    close("highest force [N]", quantity(&r, "Highest force on the floor"), k * squeeze.powf(1.5), 0.05);
    assert!(quantity(&r, "Energy balance error") < 2.0);
}

/// 6061-T6 cylinders shot at a wall by Wilkins and Guinan (1973): lengths from Banerjee's collection (report
/// C-SAFE-CD-IR-05-001, Figures 37 and 41), strength from the same report's Johnson-Cook values.
fn cylinder(length: f64, speed: f64) -> (f64, f64, Value) {
    let (e, h) = (68.9, 0.170);
    shot(3.81, length, speed, 0.8, |c| material(c, e, 0.33, 2703.0, 324.0, e * h / (e + h)))
}

fn shot(radius: f64, length: f64, speed: f64, size: f64, metal: impl Fn(&Shared)) -> (f64, f64, Value) {
    let c = new_core();
    metal(&c);
    call(&c, "add_cylinder", json!({"name": "Rod", "base": [0, 0, 0], "axis": "z", "radius": radius, "height": length, "material": "M"}));
    call(&c, "set_mesh", json!({"element_size_mm": size}));
    call(&c, "set_analysis", json!({"type": "drop_test", "impact_speed": speed, "floor_friction": 0}));
    let r = call(&c, "solve", json!({}));
    let s = c.session.lock().unwrap();
    let (mesh, d) = (s.mesh.as_ref().unwrap(), s.results.as_ref().unwrap().disp.as_ref().unwrap());
    let p: Vec<[f64; 3]> = mesh.nodes.iter().zip(d).map(|(x, u)| std::array::from_fn(|i| x[i] + u[i])).collect();
    let z = |f: fn(f64, f64) -> f64, s: f64| p.iter().map(|q| q[2]).fold(s, f);
    let foot = 2.0 * p.iter().map(|q| q[0].hypot(q[1])).fold(0.0, f64::max);
    (z(f64::max, f64::NEG_INFINITY) - z(f64::min, f64::INFINITY), foot, r)
}

#[test]
fn a_rod_shot_at_a_wall_ends_as_long_as_measured() {
    let (long, foot, r) = cylinder(46.94, 275.0);
    println!("{}", r["quantities"]);
    close("275 m/s: length [mm]", long, 38.6, 0.05);
    close("275 m/s: foot [mm]", foot, 12.7, 0.10);
    assert!(quantity(&r, "Energy balance error") < 2.0);
    let (short, foot, r) = cylinder(23.47, 373.0);
    close("373 m/s: length [mm]", short, 16.5, 0.05);
    println!("373 m/s: foot {foot:.1} mm, measured 16.6; the measured edge has cracks or lips");
    assert!(quantity(&r, "Energy balance error") < 2.0);
}

/// The copper bar other impact programs are compared with: 32.4 mm long, 227 m/s. They give a length of 21.4 to 21.5 mm and a
/// foot 7.0 to 7.2 mm in radius.
#[test]
fn the_usual_copper_bar_ends_like_in_other_programs() {
    let (length, foot, r) = shot(3.2, 32.4, 227.0, 0.8, |c| material(c, 117.0, 0.35, 8930.0, 400.0, 117.0 * 0.1 / 117.1));
    println!("{}", r["quantities"]);
    close("length [mm]", length, 21.45, 0.02);
    close("foot radius [mm]", 0.5 * foot, 7.1, 0.05);
    assert!(quantity(&r, "Energy balance error") < 2.0);
}

/// A flat bar dropped on two feet bends; the direction of the fall must not matter, only which side hits.
#[test]
fn turning_the_part_and_the_floor_changes_nothing() {
    let run = |turn: bool| {
        let c = new_core();
        material(&c, 70.0, 0.33, 2700.0, 60.0, 0.7);
        let v = |a: [f64; 3]| if turn { json!([a[2], a[0], a[1]]) } else { json!(a) };
        call(&c, "add_box", json!({"name": "Bar", "min": v([0.0, 0.0, 3.0]), "size": v([60.0, 6.0, 3.0]), "material": "M"}));
        call(&c, "add_box", json!({"name": "A", "min": v([0.0, 0.0, 0.0]), "size": v([4.0, 6.0, 3.0]), "material": "M"}));
        call(&c, "add_box", json!({"name": "B", "min": v([56.0, 0.0, 0.0]), "size": v([4.0, 6.0, 3.0]), "material": "M"}));
        call(&c, "set_mesh", json!({"element_size_mm": 1.0}));
        call(&c, "set_analysis", json!({"type": "drop_test", "drop_height_mm": 5000, "drop_direction": v([0.0, 0.0, -1.0])}));
        let r = call(&c, "solve", json!({}));
        println!("{}", r["quantities"]);
        r
    };
    let (a, b) = (run(false), run(true));
    close("speed from height", quantity(&a, "Impact speed"), (2.0f64 * 9.80665 * 5.0).sqrt(), 1e-3);
    assert!(quantity(&a, "Highest plastic strain") > 1e-3 && quantity(&a, "Permanent bending") > 0.05);
    assert!(quantity(&a, "Energy balance error") < 2.0);
    for q in ["Highest force on the floor", "Permanent bending", "Highest stress", "Rebound speed"] {
        close(q, quantity(&b, q), quantity(&a, q), 0.01);
    }
}

#[test]
fn wrong_drops_are_refused() {
    let c = new_core();
    call(&c, "add_box", json!({"name": "B", "size": [10, 10, 10]}));
    for (a, word) in [
        (json!({"type": "drop_test", "drop_height_mm": -1}), "drop_height_mm"),
        (json!({"type": "drop_test", "drop_direction": [0, 0, 0]}), "drop_direction"),
        (json!({"type": "drop_test", "floor_friction": -1}), "floor_friction"),
        (json!({"type": "drop_test", "impact_speed": 5000}), "impact_speed"),
    ] {
        let e = refused(&c, "set_analysis", a);
        assert!(e.contains(word), "{word}: {e}");
    }
    call(&c, "set_analysis", json!({"type": "drop_test"}));
    // no support or load is needed
    assert_eq!(call(&c, "preflight", json!({}))["ready"], json!(true));
}

/// The slope after yield can be set; it used to be steel's for every new material.
#[test]
fn a_material_has_its_own_slope_after_yield() {
    let c = new_core();
    let slope = |a: Value| call(&c, "define_material", a)["defined"]["tangent_modulus_gpa"].as_f64().unwrap();
    assert_eq!(slope(json!({"name": "A", "youngs_modulus_gpa": 70, "tangent_modulus_gpa": 0.2})), 0.2);
    assert_eq!(slope(json!({"name": "B", "youngs_modulus_gpa": 2.3})), 0.0);
    assert_eq!(slope(json!({"name": "C", "yield_strength_mpa": 300})), 1.45);
    assert!(refused(&c, "define_material", json!({"name": "D", "youngs_modulus_gpa": 2, "tangent_modulus_gpa": 3})).contains("tangent_modulus_gpa"));
}

/// A bar that lands on one end turns and then slaps the floor with the other end. Rigid motion says how long it is in the air:
/// after the first hit the centre keeps falling and the bar keeps its spin. The flight is jumped over, not stepped through.
#[test]
fn a_tilted_bar_slaps_the_floor_with_its_other_end() {
    let c = new_core();
    material(&c, 70.0, 0.3, 2700.0, 0.0, 0.0);
    call(&c, "add_box", json!({"name": "Bar", "size": [60, 6, 6], "material": "M"}));
    call(&c, "set_mesh", json!({"element_size_mm": 2.0}));
    call(&c, "set_analysis", json!({"type": "drop_test", "impact_speed": 4, "drop_direction": [-0.2, 0, -1], "floor_friction": 0}));
    let r = call(&c, "solve", json!({}));
    println!("{}", r["quantities"]);
    assert!(quantity(&r, "Hits on the floor") >= 2.0);
    assert!(quantity(&r, "Energy balance error") < 2.0);
    let s = c.session.lock().unwrap();
    let res = s.results.as_ref().unwrap();
    // second hit: the first time the force comes back after a pause of more than 1 ms
    let hit: Vec<f64> = res.history.iter().filter(|p| p.1 > 20.0).map(|p| p.0).collect();
    let second = hit.windows(2).find(|w| w[1] - w[0] > 1e-3).expect("no second hit")[1];
    // the push of the first hit on the lower edge gives the speed and the spin; then free flight until the other edge comes down
    let tilt = 0.2f64.atan();
    let (l, h) = (0.060f64, 0.006f64);
    let arm = |x: f64, a: f64| x * a.cos() + 0.5 * h * a.sin(); // level distance from the centre to the lower edge
    let turning = (l * l + h * h) / 12.0;
    let q = arm(l / 2.0, tilt) - h * tilt.sin();
    let push = res.history.windows(2).filter(|w| w[1].0 < second - 2e-5).map(|w| 0.5 * (w[0].1 + w[1].1) * (w[1].0 - w[0].0)).sum::<f64>() / quantity(&r, "Mass");
    let (rise, spin) = (push - 4.0, push * q / turning);
    let height = |a: f64, side: f64| -(side * l / 2.0) * a.sin() - h / 2.0 * a.cos();
    let start = -height(tilt, 1.0);
    let mut t = 0.0;
    while start + rise * t - 0.5 * 9.81 * t * t + height(tilt - spin * t, -1.0) > 0.0 {
        t += 1e-6;
        assert!(t < 0.1);
    }
    close("time of the second hit [ms]", second * 1e3, t * 1e3, 0.03);
    // frames show how the bar bends, not where it flies; the last one is the highest stress on the shape that stays
    let far = res.frames.iter().flat_map(|f| f.disp.as_ref().unwrap()).map(|d| d[0].hypot(d[1]).hypot(d[2])).fold(0.0, f64::max);
    assert!(far < 0.5, "{far} mm");
    assert_eq!(res.frames.last().unwrap().fields.values().next().unwrap(), res.vm.as_ref().unwrap());
    assert!(res.info.iterations < 40_000, "{} steps", res.info.iterations);
}
