use simcraft::motor::winding::{layout, sector};
use simcraft::motor::{MotorSpec, Rotor};

/// Machine A of Ishak, Zhu & Howe (2005). Tip shape, steel and recoil permeability are not published.
fn ishak() -> MotorSpec {
    MotorSpec {
        length: 50.0,
        bore_diameter: 57.0,
        air_gap: 1.0,
        magnet_thickness: 3.0,
        magnet_arc: 1.0,
        remanence: 1.2,
        stator_yoke_diameter: 100.0,
        rotor_yoke_diameter: 34.0,
        yoke_thickness: 3.7,
        tooth_width: 7.1,
        turns_per_coil: 33,
        slot_fill: 0.38,
        speed_rpm: 400.0,
        ..Default::default()
    }
}

fn outrunner() -> MotorSpec {
    MotorSpec { rotor: Rotor::Outer, slots: 12, poles: 14, bore_diameter: 50.0, air_gap: 0.5, magnet_thickness: 2.5, stator_yoke_diameter: 20.0, rotor_yoke_diameter: 62.0, yoke_thickness: 3.0, tooth_width: 4.5, slot_opening: 1.5, tip_height: 0.8, ..Default::default() }
}

#[test]
fn winding_factors_and_repeats() {
    for (s, p, l, f, rep) in [(12, 10, 2, 0.933, (2, true)), (12, 10, 1, 0.966, (2, true)), (9, 8, 2, 0.945, (1, false)), (12, 8, 2, 0.866, (4, false)), (12, 14, 2, 0.933, (2, true)), (36, 42, 2, 0.933, (6, true))] {
        let w = layout(s, p, 1, l).unwrap();
        assert!((w.factor - f).abs() < 1e-3, "{s}/{p}: {}", w.factor);
        assert_eq!(sector(&w, s, p), rep, "{s}/{p}");
        // every phase has as many sides out as in
        for ph in 0..3 {
            let v: Vec<i32> = w.sides.iter().flatten().filter(|c| c.phase == ph).map(|c| c.sign as i32).collect();
            assert_eq!((v.len(), v.iter().sum::<i32>()), (2 * s as usize / 3, 0));
        }
    }
    // full-pitch distributed winding, one slot per pole and phase
    assert!((layout(24, 8, 3, 1).unwrap().factor - 1.0).abs() < 1e-9);
    let e = layout(10, 8, 1, 2).unwrap_err().to_string();
    assert!(e.contains("9 or 12"), "{e}");
}

#[test]
fn impossible_motors_name_the_field() {
    ishak().check().unwrap();
    outrunner().check().unwrap();
    MotorSpec::default().check().unwrap();
    // the paper gives 192 mm² for a slot
    let a = ishak().coil_space().unwrap();
    assert!((a - 192.0).abs() < 12.0, "{a}");
    let cases: Vec<(MotorSpec, &str)> = vec![
        (MotorSpec { tooth_width: 14.0, ..ishak() }, "tooth_width"),
        (MotorSpec { slot_opening: 15.0, ..ishak() }, "slot_opening"),
        (MotorSpec { yoke_thickness: 21.0, ..ishak() }, "yoke_thickness"),
        (MotorSpec { rotor_yoke_diameter: 50.0, ..ishak() }, "rotor_yoke_diameter"),
        (MotorSpec { magnet_arc: 1.2, ..ishak() }, "magnet_arc"),
        (MotorSpec { air_gap: 0.0, ..ishak() }, "air_gap"),
        (MotorSpec { length: f64::NAN, ..ishak() }, "length"),
        (MotorSpec { parallel_paths: 3, ..ishak() }, "parallel_paths"),
        (MotorSpec { tip_height: 17.5, ..ishak() }, "tip_height"),
    ];
    for (m, field) in cases {
        let e = m.check().unwrap_err().to_string();
        assert!(e.contains(field), "{field}: {e}");
    }
    let m: MotorSpec = serde_json::from_str(r#"{"slots": 12.0}"#).unwrap();
    assert_eq!(m.slots, 12);
    assert!(serde_json::from_str::<MotorSpec>(r#"{"slots": 12.5}"#).is_err());
    assert!(serde_json::from_str::<MotorSpec>(r#"{"tooth_widht": 5}"#).is_err());
}
