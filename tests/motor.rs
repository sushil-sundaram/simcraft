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

fn thin_arc() -> MotorSpec {
    MotorSpec { magnet_arc: 0.3, ..ishak() }
}

#[test]
fn mesh_covers_the_shape() {
    use simcraft::motor::mesh::{Region, build, build_part};
    use std::f64::consts::PI;
    for (name, s) in [("ishak", ishak()), ("outrunner", outrunner()), ("thin arc", thin_arc()), ("small gap between magnets", MotorSpec { magnet_arc: 0.97, ..ishak() }), ("9/8", MotorSpec { slots: 9, poles: 8, ..Default::default() })] {
        let m = build(&s).unwrap_or_else(|e| panic!("{name}: {e:#}"));
        println!("{name}: {} nodes, {} triangles, {} divisions, {} steps, repeats {}, smallest angle {:.1}", m.nodes.len(), m.tris.len(), m.divisions, m.steps, m.repeats, m.smallest_angle());
        assert!(m.smallest_angle() > 12.0, "{name}: {}", m.smallest_angle());
        let area = |f: &dyn Fn(&Region) -> bool| (0..m.tris.len()).filter(|&t| f(&m.region[t])).map(|t| m.area(t)).sum::<f64>() * 1e6 * m.repeats as f64;
        let [_, rm, rr, rso, rsh] = s.radii();
        let ry = s.slot().unwrap().r_yoke;
        let same = |what: &str, a: f64, b: f64| assert!((a / b - 1.0).abs() < 1e-3, "{name} {what}: {a} instead of {b}");
        same("magnets", area(&|r| matches!(r, Region::Magnet { .. })), PI * (rm * rm - rr * rr).abs() * s.magnet_arc);
        same("rotor iron", area(&|r| *r == Region::RotorSteel), PI * (rr * rr - rsh * rsh).abs());
        same("coils", area(&|r| matches!(r, Region::Coil { .. })), s.coil_space().unwrap() * s.slots as f64);
        same("one half slot", area(&|r| *r == Region::Coil { slot: 0, h: 1 }), s.coil_space().unwrap() / 2.0 * m.repeats as f64);
        assert!(area(&|r| *r == Region::StatorSteel) > PI * (rso * rso - ry * ry).abs());
        let ring = PI * (m.ring_radii[0].powi(2) - m.ring_radii[1].powi(2)).abs() * 1e6;
        let far = [rso, rsh].map(|r| r * r);
        same("everything", area(&|_| true), PI * (far[0] - far[1]).abs() - ring);
        assert!(m.divisions.is_multiple_of(s.poles as usize * m.steps));
        assert_eq!((m.pairs.is_empty(), m.ring_stator.len()), (m.repeats == 1, 2 * m.part_divisions));
        let whole = build_part(&s, true).unwrap();
        assert_eq!(whole.tris.len(), m.tris.len() * m.repeats as usize);
    }
}

mod field {
    use super::*;
    use simcraft::fem::Progress;
    use simcraft::fields::MU0;
    use simcraft::material::{M19_BH, Material, library};
    use simcraft::motor::mesh::{MotorMesh, Region, build, build_part};
    use simcraft::motor::solve::{FieldProblem, Material2d};
    use simcraft::motor::steel::Steel;
    use std::f64::consts::PI;

    fn m19() -> Material {
        library().into_iter().find(|m| m.name.contains("M19")).unwrap()
    }
    fn iron(mu: f64) -> Material {
        Material { bh_curve: vec![], relative_permeability: mu, ..m19() }
    }
    fn plain(m: &MotorMesh, steel: bool) -> Vec<Material2d> {
        m.region.iter().map(|r| Material2d { steel: (steel && matches!(r, Region::StatorSteel | Region::RotorSteel)).then_some(0), nu: 1.0 / MU0, remanence: [0.0; 2] }).collect()
    }

    /// Everything inside the magnets' radius is magnetised one way, μ = μ0 everywhere, in a uniform field:
    /// the torque on it is M × B per volume.
    #[test]
    fn magnet_in_a_uniform_field() {
        let s = MotorSpec { slots: 6, poles: 2, magnet_arc: 1.0, coil_span: 1, ..Default::default() };
        let m = build_part(&s, true).unwrap();
        let [_, rm, rr, ro, _] = s.radii().map(|r| r * 1e-3);
        let (br, b0) = (1.2, 0.5);
        let mut mat = plain(&m, false);
        for (t, r) in m.region.iter().enumerate() {
            if matches!(r, Region::Magnet { .. }) {
                mat[t].remanence = [br, 0.0];
            }
        }
        let area = PI * (rm * rm - rr * rr);
        for quarter in 0..4 {
            let shift = m.divisions / 8 + quarter * m.divisions / 4;
            let turn = 2.0 * PI * shift as f64 / m.divisions as f64;
            let mut p = FieldProblem::new(&m, vec![], plain(&m, false));
            p.mat = m.region.iter().zip(&mat).map(|(_, x)| Material2d { steel: None, nu: x.nu, remanence: x.remanence }).collect();
            // uniform field along y plus the magnet's own dipole field at the outer edge; zero at the shaft side
            // is replaced by the field inside a uniformly magnetised ring
            let (s1, c1) = turn.sin_cos();
            let edge = move |q: [f64; 2]| {
                let r = q[0].hypot(q[1]);
                if r > 0.9 * ro {
                    // A = −B0·x for a field along y; dipole moment per length m = Br/μ0 · area
                    -b0 * q[0] + br * area / (2.0 * PI) * (c1 * q[1] - s1 * q[0]) / (r * r)
                } else {
                    // in the rotor's frame: the outer field turned back; a ring magnetised one way has no field in its hole
                    -b0 * (q[0] * c1 - q[1] * s1)
                }
            };
            p.edge_value = Some(Box::new(edge));
            let f = p.solve(shift, &vec![0.0; m.tris.len()], true, None, Progress::noop()).unwrap();
            let exact = br / MU0 * area * b0 * c1;
            let t = p.torque(&f);
            println!("turn {:.0}°: {t:.3} of {exact:.3}", turn.to_degrees());
            assert!((t / exact - 1.0).abs() < 1e-3, "{t} instead of {exact}");
        }
    }

    /// Field of magnets in a gap without slots, iron of infinite permeability (Zhu & Howe 1993), radial
    /// magnetisation: potential of each harmonic solved from its boundary conditions.
    #[test]
    fn gap_field_without_slots() {
        for s in [ishak(), outrunner(), thin_arc()] {
            let s = MotorSpec { magnetization: simcraft::motor::Magnetization::Radial, recoil_permeability: 1.05, ..s };
            let m = build(&s).unwrap();
            let pp = s.poles as f64 / 2.0;
            let mut mat = plain(&m, true);
            for (t, r) in m.region.iter().enumerate() {
                if let Region::Coil { .. } = r {
                    mat[t].steel = Some(0);
                }
                if let Region::Magnet { pole } = r {
                    mat[t].nu = 1.0 / (MU0 * s.recoil_permeability);
                    let _ = pole;
                }
                // fill the slot openings
                let p = m.corners(t);
                let c = (p[0][0] + p[1][0] + p[2][0]).hypot(p[0][1] + p[1][1] + p[2][1]) / 3.0 * 1e3;
                if t < m.stator_tris && s.outward() * (c - s.radii()[0]) > 0.0 {
                    mat[t].steel = Some(0);
                }
            }
            simcraft::motor::run::magnetise(&m, &s, &mut mat);
            let p = FieldProblem::new(&m, vec![Steel::new(&iron(1e7), 1.0).unwrap()], mat);
            let f = p.solve(0, &vec![0.0; m.tris.len()], true, None, Progress::noop()).unwrap();
            // first harmonic of B_r at the stator side of the ring, from A on that circle
            let r = m.ring_radii[1];
            let l = m.ring_stator.len();
            let (mut c, mut d) = (0.0, 0.0);
            for (k, i) in m.ring_stator.iter().enumerate() {
                let t = pp * PI * k as f64 / m.divisions as f64;
                c += f.a[*i as usize] * t.cos() * 2.0 / l as f64;
                d += f.a[*i as usize] * t.sin() * 2.0 / l as f64;
            }
            let got = c.hypot(d) * pp / r;
            // exact: scalar potential in magnet (μr) and air between iron at Rr and Rs, source M_n = first harmonic of Br
            let [rs, rm, rr, ..] = s.radii().map(|x| x * 1e-3);
            let bn = 4.0 / PI * s.remanence * (s.magnet_arc * PI / 2.0).sin();
            let exact = radial_harmonic(pp, bn, s.recoil_permeability, rs, rm, rr, r);
            println!("{}/{}: {got:.5} T, exact {exact:.5} T", s.slots, s.poles);
            assert!((got / exact - 1.0).abs() < 0.01, "{got} instead of {exact}");
        }
    }

    /// φ = particular + homogeneous in the magnet, homogeneous in the air, zero at both irons. Solved as a
    /// 4 × 4 system, so that it shares nothing with the code under test.
    fn radial_harmonic(p: f64, bn: f64, mu: f64, rs: f64, rm: f64, rr: f64, r: f64) -> f64 {
        // ∇·(μr ∇φ) = ∇·(Br)/μ0 with Br = bn r̂ cos pθ: φ_part = bn r / (μr (1 − p²)) (φ in T·m)
        let c = bn / (mu * (1.0 - p * p));
        let part = |x: f64| c * x;
        // unknowns: magnet a (r/rm)^p + b (r/rm)^-p; air d, e
        let g = |x: f64, s: f64| (x / rm).powf(s * p);
        let mut m = [
            [g(rr, 1.0), g(rr, -1.0), 0.0, 0.0, -part(rr)],
            [0.0, 0.0, g(rs, 1.0), g(rs, -1.0), 0.0],
            [1.0, 1.0, -1.0, -1.0, -part(rm)],
            // B_r continuous: −μr φ' + bn (magnet) = −φ' (air)
            [-mu * p / rm, mu * p / rm, p / rm, -p / rm, mu * c - bn],
        ];
        for i in 0..4 {
            let k = (i..4).max_by(|&a, &b| m[a][i].abs().total_cmp(&m[b][i].abs())).unwrap();
            m.swap(i, k);
            for j in 0..4 {
                if j != i {
                    let q = m[j][i] / m[i][i];
                    for l in 0..5 {
                        m[j][l] -= q * m[i][l];
                    }
                }
            }
        }
        let (d, e) = (m[2][4] / m[2][2], m[3][4] / m[3][3]);
        (p / r * (d * g(r, 1.0) - e * g(r, -1.0))).abs()
    }

    /// A given flux around a steel ring: H·r is the same at every radius, and B follows from the curve.
    #[test]
    fn saturated_ring() {
        let s = MotorSpec { rotor_yoke_diameter: 10.0, ..Default::default() };
        let m = build_part(&s, true).unwrap();
        // everything becomes steel except the ring in the gap; potential 0 at the shaft side and Φ at the outer edge
        let steel = Steel::new(&m19(), 1.0).unwrap();
        let mat = m.region.iter().map(|_| Material2d { steel: Some(0), nu: 1.0 / MU0, remanence: [0.0; 2] }).collect();
        let mut p = FieldProblem::new(&m, vec![steel.clone()], mat);
        let phi = 0.055; // Wb/m, about 1.5 T mean
        let ro = s.radii()[3] * 1e-3;
        p.edge_value = Some(Box::new(move |q| if q[0].hypot(q[1]) > 0.9 * ro { phi } else { 0.0 }));
        let f = p.solve(0, &vec![0.0; m.tris.len()], false, None, Progress::noop()).unwrap();
        // B(r) from H·r = c with c chosen to carry the flux
        let [r1, r2] = m.ring_radii;
        let rsh = s.radii()[4] * 1e-3;
        let b_of = |h: f64| { let (mut lo, mut hi) = (0.0, 5.0); for _ in 0..80 { let x = 0.5 * (lo + hi); if steel.h(x).0 < h { lo = x } else { hi = x } } lo };
        let flux = |c: f64| { let n = 4000; (0..n).map(|i| { let r = rsh + (ro - rsh) * (i as f64 + 0.5) / n as f64; (if r > r1 && r < r2 { MU0 * c / r } else { b_of(c / r) }) * (ro - rsh) / n as f64 }).sum::<f64>() };
        let (mut lo, mut hi) = (0.0, 1e5);
        for _ in 0..60 { let c = 0.5 * (lo + hi); if flux(c) < phi { lo = c } else { hi = c } }
        let mut worst: f64 = 0.0;
        for t in (0..m.tris.len()).step_by(37) {
            let c = m.corners(t);
            let r = (0..3).map(|k| c[k][0]).sum::<f64>().hypot((0..3).map(|k| c[k][1]).sum::<f64>()) / 3.0;
            let b = p.flux(&f, t).iter().map(|b| b[0].hypot(b[1])).sum::<f64>() / 3.0;
            worst = worst.max((b / b_of(lo / r) - 1.0).abs());
        }
        println!("H·r = {lo:.1} A, {} Newton steps, largest difference {:.3} %", f.newton, worst * 100.0);
        assert!(worst < 0.005, "{worst}");
    }

    /// The motor's own sparse solver against the general one.
    #[test]
    fn sparse_solver_agrees() {
        use simcraft::motor::sparse2d::Pattern;
        use simcraft::sparse::{Factor, NodeSparse};
        let n = 40;
        let id = |i: usize, j: usize| (i * n + j) as u32;
        let mut edges = vec![(id(0, 3), id(n - 1, 5))];
        for i in 0..n {
            for j in 0..n {
                if i + 1 < n { edges.push((id(i, j), id(i + 1, j))); }
                if j + 1 < n { edges.push((id(i, j), id(i, j + 1))); }
            }
        }
        let at: Vec<[f64; 2]> = (0..n * n).map(|k| [(k / n) as f64, (k % n) as f64]).collect();
        let p = Pattern::new(n * n, &edges, &at);
        let (mut v, mut k) = (p.zeros(), NodeSparse::new_with_edges(n * n, &[], &edges, 1));
        for (q, &(a, b)) in edges.iter().enumerate() {
            let w = 1.0 + (q * 7919 % 13) as f64;
            for (r, c, s) in [(a, a, w), (b, b, w), (a, b, -w)] {
                v[p.place(r, c)] += s;
                k.add_block(r as usize, c as usize, &[s]);
                if r != c { k.add_block(c as usize, r as usize, &[s]); }
            }
        }
        v[p.place(7, 7)] += 1.0;
        k.add_block(7, 7, &[1.0]);
        let f: Vec<f64> = (0..n * n).map(|i| ((i * 31) % 17) as f64 - 8.0).collect();
        let (x, y) = (p.factor(&v).unwrap().solve(&f), Factor::new(&k, usize::MAX, f64::MAX).unwrap().unwrap().solve(&f));
        let big = y.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        assert!(x.iter().zip(&y).all(|(a, b)| (a - b).abs() < 1e-9 * big));
        let mut back = vec![0.0; n * n];
        p.product(&v, &x, &mut back);
        assert!(back.iter().zip(&f).all(|(a, b)| (a - b).abs() < 1e-7));
        assert!(p.factor_entries() < 40_000, "{}", p.factor_entries());
    }

    #[test]
    fn steel_curve_passes_its_points() {
        let s = Steel::new(&m19(), 1.0).unwrap();
        for [h, b] in M19_BH {
            assert!((s.h(b).0 / h - 1.0).abs() < 0.02, "{b} T: {} instead of {h}", s.h(b).0);
        }
        let mut last = 0.0;
        for i in 1..3000 {
            let (h, d) = s.h(i as f64 * 1e-3);
            assert!(h > last && d > 0.0);
            last = h;
        }
        let bad = Material { bh_curve: vec![[10.0, 1.0], [5.0, 1.2]], ..m19() };
        assert!(Steel::new(&bad, 1.0).is_err());
    }
}
