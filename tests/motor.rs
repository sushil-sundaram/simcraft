use simcraft::motor::winding::{layout, sector};
use simcraft::motor::mesh::{Region, build};
use simcraft::motor::run::{Harmonics, Machine, run};
use simcraft::motor::spec::{DiscLayout, Flux, MagnetLayout};
use simcraft::motor::{MotorSpec, Quality, Rotor};

/// Machine A of Ishak, Zhu & Howe (2005). The tooth tips are measured from its Fig. 1(a), which is to scale; steel
/// and recoil permeability are not published.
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
        tip_height: 2.6,
        tip_angle: 0.0,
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
        (MotorSpec { tooth_width: 15.0, ..ishak() }, "tooth_width"),
        (MotorSpec { slot_opening: 15.0, ..ishak() }, "slot_opening"),
        (MotorSpec { yoke_thickness: 21.0, ..ishak() }, "yoke_thickness"),
        (MotorSpec { rotor_yoke_diameter: 50.0, ..ishak() }, "rotor_yoke_diameter"),
        (MotorSpec { magnet_arc: 1.2, ..ishak() }, "magnet_arc"),
        (MotorSpec { air_gap: 0.0, ..ishak() }, "air_gap"),
        (MotorSpec { length: f64::NAN, ..ishak() }, "length"),
        (MotorSpec { parallel_paths: 3, ..ishak() }, "parallel_paths"),
        (MotorSpec { tip_height: 17.5, tip_angle: 20.0, ..ishak() }, "tip_height"),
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
        assert!(m.smallest_angle() > 10.0, "{name}: {}", m.smallest_angle());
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
            let f = p.solve(shift, &vec![0.0; m.tris.len()], true, None, None, Progress::noop()).unwrap();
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
            let f = p.solve(0, &vec![0.0; m.tris.len()], true, None, None, Progress::noop()).unwrap();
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
        let f = p.solve(0, &vec![0.0; m.tris.len()], false, None, None, Progress::noop()).unwrap();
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
        // stored places, with the zeros in the blocks; a band would need 64 000
        assert!(p.factor_entries() < 50_000, "{}", p.factor_entries());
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

mod runs {
    use super::*;
    use simcraft::fem::{Cancelled, Progress};
    use simcraft::material::{Material, library};
    use simcraft::motor::Quality;
    use simcraft::motor::run::{MotorResult, run};
    use std::sync::atomic::{AtomicBool, Ordering};

    fn solve(s: &MotorSpec) -> MotorResult {
        run(s, &library(), Progress::noop()).unwrap()
    }
    fn coarse(s: MotorSpec) -> MotorSpec {
        MotorSpec { mesh_quality: Quality::Coarse, steps: 12, ..s }
    }
    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol * b.abs(), "{a} and {b} differ by {:.3} %", 100.0 * (a / b - 1.0));
    }

    /// Work done by the current equals the work of the torque.
    #[test]
    fn energy_balances() {
        let mut linear: Vec<Material> = library();
        linear.iter_mut().for_each(|m| m.bh_curve.clear());
        for s in [ishak(), outrunner(), MotorSpec { slots: 9, poles: 8, ..coarse(ishak()) }, MotorSpec { layers: 1, advance_angle: 20.0, ..ishak() }] {
            for (lib, tol) in [(&linear, 0.005), (&library(), 0.01)] {
                let r = run(&s, lib, Progress::noop()).unwrap();
                let (a, b) = (r.get("Average torque").unwrap(), r.get("Torque from EMF and current").unwrap());
                println!("{}/{}: {a:.4} N·m, {b:.4} N·m, {:.1} s, {:?}", s.slots, s.poles, r.seconds, r.warnings);
                assert!(a > 0.0);
                close(a, b, tol);
            }
        }
    }

    #[test]
    fn cogging_averages_zero_and_scales() {
        let s = coarse(ishak());
        let r = solve(&s);
        assert!(r.get("Average cogging torque").unwrap().abs() < 0.01 * r.get("Cogging torque").unwrap(), "{}", r.get("Average cogging torque").unwrap());
        // steel stays the same, so EMF follows speed and torque follows length
        let fast = solve(&MotorSpec { speed_rpm: 2.0 * s.speed_rpm, ..s.clone() });
        close(fast.get("Back-EMF, first harmonic").unwrap(), 2.0 * r.get("Back-EMF, first harmonic").unwrap(), 1e-9);
        assert!(fast.get("Stator iron loss").unwrap() > 2.0 * r.get("Stator iron loss").unwrap());
        let long = solve(&MotorSpec { length: 2.0 * s.length, ..s.clone() });
        close(long.get("Average torque").unwrap(), 2.0 * r.get("Average torque").unwrap(), 1e-9);
        // torque per amp and volts per speed are the same constant, but for saturation
        let (kt, l) = (r.get("Torque constant").unwrap(), r.get("Magnet flux linkage").unwrap());
        close(kt, 1.5 * 5.0 * l, 0.03);
        // two layers of parallel wire: half the volts, a quarter of the ohms
        let par = solve(&MotorSpec { parallel_paths: 2, current: 2.0 * s.current, ..s.clone() });
        close(par.get("Average torque").unwrap(), r.get("Average torque").unwrap(), 1e-6);
        close(par.get("Phase resistance").unwrap(), r.get("Phase resistance").unwrap() / 4.0, 1e-9);
    }

    /// The folded curve must equal the torque solved directly 60° later.
    #[test]
    fn torque_repeats_every_60_degrees() {
        use simcraft::motor::{mesh::build, run::Machine};
        let s = coarse(ishak());
        let m = build(&s).unwrap();
        let lib = library();
        let k = Machine::new(&s, &m, lib.iter().find(|x| x.name == s.steel).unwrap()).unwrap();
        // 60 electrical degrees are a sixth of a pole pair
        let sixth = m.divisions / (s.poles as usize / 2) / 6;
        assert_eq!(m.divisions % (3 * s.poles as usize), 0);
        for at in [7, 31] {
            let t = |i| k.torque(&k.solve(i, [0.0; 3], None, Progress::noop()).unwrap());
            let (a, b) = (t(at), t(at + sixth));
            assert!((a - b).abs() < 1e-3, "{a} {b}");
        }
        let i = |a: f64| [0.0, 120.0, 240.0].map(|p: f64| 10.0 * (a - p).to_radians().cos());
        // the winding's order decides whether the field turns with the rotor for +60° or -60° of current
        let t = |shift, a| k.torque(&k.solve(shift, i(a), None, Progress::noop()).unwrap());
        let a = t(7, 25.0);
        let (b, c) = (t(7 + sixth, 85.0), t(7 + sixth, -35.0));
        assert!((a - b).abs().min((a - c).abs()) < 2e-3 * a.abs(), "{a} {b} {c}");
    }

    #[test]
    fn no_current_cancel_and_threads() {
        let s = coarse(ishak());
        let r = solve(&MotorSpec { current: 0.0, ..s.clone() });
        assert!(r.get("Torque constant").is_none() && r.get("Average torque").is_none() && r.get("Cogging torque").is_some());
        let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().unwrap().install(|| solve(&s));
        let many = solve(&s);
        for (a, b) in one.quantities.iter().zip(&many.quantities) {
            assert_eq!((a.name, a.value), (b.name, b.value));
        }
        let stop = AtomicBool::new(false);
        let cb = |f: f64, _: &str| if f > 0.2 { stop.store(true, Ordering::Relaxed) };
        let e = run(&s, &library(), Progress::new(&stop, &cb)).err().unwrap();
        assert!(e.is::<Cancelled>(), "{e:#}");
        let e = run(&MotorSpec { steel: "Cheese".into(), ..s }, &library(), Progress::noop()).err().unwrap().to_string();
        assert!(e.contains("M19"), "{e}");
    }
}

/// Machine A of Ishak, Zhu & Howe (2005) against its published numbers. The ranges were fixed before the first run,
/// except that EMF was then compared with the formula's 15.39 V; see the design for that correction.
mod measured {
    use super::*;
    use rayon::prelude::*;
    use simcraft::fem::Progress;
    use simcraft::material::library;
    use simcraft::motor::Quality;
    use simcraft::motor::mesh::build;
    use simcraft::motor::run::{Machine, run};

    #[test]
    fn matches_the_published_motor() {
        let s = ishak();
        let lib = library();
        let r = run(&s, &lib, Progress::noop()).unwrap();
        let get = |n: &str| r.get(n).unwrap();
        let mut perfect = library();
        perfect.iter_mut().for_each(|m| (m.bh_curve, m.relative_permeability) = (vec![], 1e5));
        let ideal = run(&MotorSpec { current: 0.0, mesh_quality: Quality::Coarse, ..s.clone() }, &perfect, Progress::noop()).unwrap();
        // highest torque with 10 A through two phases in series
        let m = build(&s).unwrap();
        let k = Machine::new(&s, &m, lib.iter().find(|x| x.name == s.steel).unwrap()).unwrap();
        let t: Vec<f64> = (0..m.steps).into_par_iter().map(|i| k.torque(&k.solve(i * k.stride(), [10.0, -10.0, 0.0], None, Progress::noop()).unwrap()).abs()).collect();
        let highest = t.iter().fold(0.0f64, |a, b| a.max(*b));
        println!("EMF {:.2?} V, resistance {:.3} Ω, mutual {:.3} mH, {:.1} s", &r.emf_harmonics[..4], get("Phase resistance"), 1e3 * get("Mutual inductance"), r.seconds);
        let mut bad = vec![];
        for (what, v, lo, hi) in [
            ("EMF first harmonic [V]", get("Back-EMF, first harmonic"), 14.53 * 0.95, 14.53 * 1.05),
            ("EMF with ideal steel [V]", ideal.get("Back-EMF, first harmonic").unwrap(), 15.39 * 0.99, 15.39 * 1.01),
            ("torque, two phases at 10 A [N·m]", highest, 5.8, 6.6),
            ("cogging peak [N·m]", 0.5 * get("Cogging torque"), 0.07, 0.15),
            ("self inductance [mH]", 1e3 * get("Self inductance"), 2.8, 3.6),
        ] {
            println!("{what}: {v:.4}, accepted {lo:.3} to {hi:.3}");
            if !(v >= lo && v <= hi) {
                bad.push(what);
            }
        }
        assert!(bad.is_empty(), "outside the accepted range: {bad:?}");
    }

    #[test]
    fn normal_mesh_is_fine_enough() {
        for s in [ishak(), outrunner()] {
            let r = [Quality::Normal, Quality::Fine].map(|q| run(&MotorSpec { mesh_quality: q, steps: 12, ..s.clone() }, &library(), Progress::noop()).unwrap());
            for r in &r {
                println!("{} nodes, {:.1} s: torque {:.4}, cogging {:.4}", r.mesh.nodes.len(), r.seconds, r.get("Average torque").unwrap(), r.get("Cogging torque").unwrap());
            }
            let d = |n: &str| (r[0].get(n).unwrap() / r[1].get(n).unwrap() - 1.0).abs();
            assert!(d("Average torque") < 0.01 && d("Cogging torque") < 0.1);
        }
    }
}

/// Temperatures from losses, and what they do to winding and magnets.
mod heat {
    use super::*;
    use simcraft::fem::Progress;
    use simcraft::material::library;
    use simcraft::motor::heat::{Conduct, spread};
    use simcraft::motor::mesh::{Region, build};
    use simcraft::motor::run::run;
    use simcraft::motor::{MotorResult, Quality};

    fn quick(s: MotorSpec) -> MotorSpec {
        MotorSpec { mesh_quality: Quality::Coarse, steps: 12, ..s }
    }
    fn solve(s: &MotorSpec) -> MotorResult {
        run(s, &library(), Progress::noop()).unwrap()
    }

    /// Copper that conducts like the iron and the same heat everywhere: a plain ring with a known answer.
    #[test]
    fn a_heated_ring_matches_the_formula() {
        for s in [quick(MotorSpec { slot_opening: 1.0, tip_height: 0.3, tip_angle: 5.0, ..ishak() }), quick(MotorSpec { slot_opening: 0.8, tip_height: 0.3, tip_angle: 5.0, ..outrunner() })] {
            let m = build(&s).unwrap();
            let (k, l) = (25.0, s.length * 1e-3);
            let warm: Vec<f64> = m.region[..m.stator_tris].iter().map(|r| matches!(r, Region::StatorSteel | Region::Coil { .. }) as u8 as f64).collect();
            let t = spread(&m, &Conduct { iron: k, coil: k, length: l, to_ambient: 2.0 }, &warm).unwrap();
            // 1 W in all, through 2 K/W
            assert!((t.surface - 2.0).abs() < 1e-6, "{}", t.surface);
            let (a, b) = (s.bore_diameter / 2e3, s.stator_yoke_diameter / 2e3);
            let q = 1.0 / (std::f64::consts::PI * (b * b - a * a).abs() * l);
            // no heat leaves at the bore a, all of it at b
            let want = q / (4.0 * k) * (b * b - a * a) - q * a * a / (2.0 * k) * (b / a).ln();
            assert!(((t.bore - t.surface) / want - 1.0).abs() < 0.04, "{} and {want}", t.bore - t.surface);
        }
    }

    #[test]
    fn temperatures_fit_the_losses_they_cause() {
        let s = quick(MotorSpec { housing_resistance: 1.5, ambient_temperature: 30.0, current: 12.0, speed_rpm: 2000.0, ..outrunner() });
        let r = solve(&s);
        let get = |n: &str| r.get(n).unwrap_or_else(|| panic!("no {n}"));
        let (cu, fe) = (get("Copper loss"), get("Stator iron loss"));
        assert!((get("Stator surface temperature") - 30.0 - 1.5 * (cu + fe)).abs() < 0.01 * 1.5 * (cu + fe));
        let (w, hot, m) = (get("Winding temperature"), get("Hottest winding spot"), get("Magnet temperature"));
        assert!(hot > w && w > m && m > get("Stator surface temperature"), "{hot} {w} {m}");
        // the same motor with these temperatures given behaves the same
        let g = solve(&MotorSpec { housing_resistance: 0.0, winding_temperature: w, magnet_temperature: m, ..s.clone() });
        for n in ["Average torque", "Copper loss", "Phase resistance", "Demagnetisation reserve"] {
            // the magnets settle to within 1 K, and their coercivity changes by 0.7 % for each
            let tol = if n == "Demagnetisation reserve" { 0.03 } else { 2e-3 };
            assert!((g.get(n).unwrap() / get(n) - 1.0).abs() < tol, "{n}: {} and {}", g.get(n).unwrap(), get(n));
        }
        assert!(g.get("Winding temperature").is_none());
        // hot magnets are weaker
        assert!(get("Average torque") < solve(&MotorSpec { housing_resistance: 0.0, ..s }).get("Average torque").unwrap());
        assert!(!r.stale(Some(&r.spec), &library()));
    }

    #[test]
    fn too_hot_and_demagnetised_are_said() {
        let says = |s: MotorSpec, word: &str| solve(&quick(s)).warnings.iter().any(|w| w.contains(word));
        let cool = MotorSpec { housing_resistance: 0.3, current: 5.0, ..outrunner() };
        assert!(!says(cool.clone(), "insulation") && !says(cool.clone(), "magnetisation"));
        assert!(says(MotorSpec { winding_limit: 30.0, ..cool.clone() }, "insulation"));
        // plain N42 far above its 80 °C, and a grade made for heat
        let hot = MotorSpec { magnet_temperature: 140.0, current: 40.0, magnet_thickness: 1.2, ..outrunner() };
        assert!(says(hot.clone(), "magnetisation"));
        assert!(!says(MotorSpec { coercivity: 2400.0, coercivity_temp_coeff: -0.45, ..hot }, "magnetisation"));
        assert!(says(MotorSpec { winding_temperature: 200.0, ..outrunner() }, "insulation"));
        assert!(says(MotorSpec { housing_resistance: 20.0, current: 60.0, ..outrunner() }, "housing_resistance"));
        // a steel without heat conductivity has no way to pass the heat on
        let mut lib = library();
        lib.iter_mut().for_each(|m| m.thermal_conductivity = 0.0);
        let e = run(&quick(cool), &lib, Progress::noop()).err().unwrap().to_string();
        assert!(e.contains("thermal_conductivity"), "{e}");
    }
}

/// Through the tools that the window, MCP and `simcraft run` share.
mod app {
    use super::*;
    use serde_json::{Value, json};
    use simcraft::batch::{self, Options};
    use simcraft::session::{Shared, new_core};

    fn call(c: &Shared, tool: &str, a: Value) -> Value {
        let o = c.call(tool, &a).unwrap_or_else(|e| panic!("{tool}: {e:#}"));
        serde_json::from_str(&o.text).unwrap_or(json!(o.text))
    }
    fn refused(c: &Shared, tool: &str, a: Value) -> String {
        format!("{:#}", c.call(tool, &a).err().unwrap_or_else(|| panic!("{tool} should refuse")))
    }
    fn quantity(v: &Value, name: &str) -> f64 {
        v["quantities"].as_array().unwrap().iter().find(|q| q["name"] == json!(name)).unwrap_or_else(|| panic!("{name}"))["value"].as_f64().unwrap()
    }
    /// Fast settings for tests of everything around the solver.
    fn quick() -> Value {
        json!({"mesh_quality": "coarse", "steps": 8})
    }

    #[test]
    fn set_solve_read_undo_and_projects() {
        let c = new_core();
        // a motor without any 3D body is work worth saving and handing over
        assert!(!c.session.lock().unwrap().model.has_parts());
        let r = call(&c, "set_motor", quick());
        assert!(c.session.lock().unwrap().model.has_parts());
        assert!(refused(&c, "render_image", json!({"field": "cheese"})).contains("unknown field"));
        assert!((r["winding_factor"].as_f64().unwrap() - 0.933).abs() < 1e-3, "{r}");
        assert!(refused(&c, "get_results", json!({})).contains("solve"));
        assert!(c.call("render_image", &json!({})).unwrap().image_png.is_some()); // the shape, before solving
        let first = call(&c, "solve", json!({}));
        let t = quantity(&first, "Average torque");
        assert!(t > 0.5, "{t}");
        let got = call(&c, "get_results", json!({}));
        assert_eq!(quantity(&got, "Average torque"), t);
        assert!(got["stale"].is_null() && got["curves"]["series"].as_object().unwrap().len() == 4, "{}", got["curves"]);
        let img = c.call("render_image", &json!({"position": 3, "width": 500, "height": 500})).unwrap();
        assert!(img.text.contains("position 3 of") && img.image_png.unwrap().len() > 5000);
        assert!(refused(&c, "render_image", json!({"position": 99})).contains("position"));
        assert!(refused(&c, "render_image", json!({"field": "von_mises"})).contains("magnetic_flux_density"));
        for tool in ["probe", "compare_build_directions", "plot_path", "export_vtk", "fatigue_life", "topology_optimize", "mesh_convergence"] {
            let e = refused(&c, tool, json!({"point": [0, 0, 0]}));
            assert!(e.contains("3D"), "{tool}: {e}");
        }
        // a wrong value changes nothing
        for (bad, word) in [(json!({"tooth_width": 40}), "tooth_width"), (json!({"slots": 10}), "slots"), (json!({"tooth_widht": 5}), "tooth_widht"), (json!({"steel": "Cheese"}), "Cheese")] {
            assert!(refused(&c, "set_motor", bad).contains(word));
        }
        assert!(call(&c, "get_results", json!({}))["stale"].is_null());
        call(&c, "set_motor", json!({"air_gap": 1.0}));
        assert!(call(&c, "get_results", json!({}))["stale"].is_string());
        call(&c, "undo", json!({}));
        let m = call(&c, "get_model", json!({}));
        assert_eq!((m["motor"]["air_gap"].as_f64(), m["motor_results"].as_str()), (Some(0.8), Some("available")));
        // another steel under the same name also makes the result old
        call(&c, "define_material", json!({"name": "Electrical Steel (M19)", "based_on": "Electrical Steel (M19)", "bh_curve": [[100, 0.8], [1000, 1.3], [10000, 1.7]]}));
        assert!(call(&c, "get_results", json!({}))["stale"].is_string());
        assert!(refused(&c, "define_material", json!({"name": "X", "bh_curve": [[100, 1.0], [50, 1.2]]})).contains("rise"));

        let d = tempfile::tempdir().unwrap();
        let p = d.path().join("m.simcraft").to_string_lossy().to_string();
        call(&c, "save_project", json!({"path": p}));
        let c2 = new_core();
        call(&c2, "open_project", json!({"path": p}));
        assert_eq!(call(&c2, "get_model", json!({}))["motor"], call(&c, "get_model", json!({}))["motor"]);
        assert!(refused(&c2, "get_results", json!({})).contains("solve"));
        // files from before the motor existed
        std::fs::write(&p, json!({"simcraft": 1, "model": {"bodies": [], "loads": []}}).to_string()).unwrap();
        call(&c2, "open_project", json!({"path": p}));
        assert!(call(&c2, "get_model", json!({}))["motor"].is_null());
        call(&c2, "set_analysis", json!({"type": "motor"}));
        assert!(refused(&c2, "solve", json!({})).contains("set_motor"));
        assert_eq!(call(&c2, "preflight", json!({}))["ready"], json!(false));
        let html = d.path().join("r.html").to_string_lossy().to_string();
        call(&c, "make_report", json!({"path": html, "checks": [{"response": "quantity:Cogging torque", "op": "<=", "value": 100}]}));
        let h = std::fs::read_to_string(&html).unwrap();
        assert!(h.contains("PASS") && h.contains("Average torque") && h.contains("Back-EMF") && h.contains("tooth_width"));
        // the 3D model is still there and separate
        call(&c, "add_box", json!({"name": "B", "size": [10, 10, 10]}));
        call(&c, "set_analysis", json!({"type": "modal"}));
        assert!(refused(&c, "get_results", json!({})).contains("solve"));
    }

    #[test]
    fn heat_goes_through_the_tools() {
        let c = new_core();
        // every number of the motor is an argument that agents can see
        let defs = simcraft::session::tool_defs();
        let known = &defs.iter().find(|d| d["name"] == "set_motor").unwrap()["inputSchema"]["properties"];
        for f in simcraft::motor::spec::NUMERIC {
            assert!(known[f].is_object(), "{f}");
        }
        let mut a = quick();
        a["housing_resistance"] = json!(1.0);
        call(&c, "set_motor", a);
        let r = call(&c, "solve", json!({}));
        assert!(quantity(&r, "Winding temperature") > quantity(&r, "Magnet temperature"));
        assert!(quantity(&r, "Demagnetisation reserve") > 1.0);
        assert!(refused(&c, "set_motor", json!({"housing_resistance": -1})).contains("housing_resistance"));
    }

    /// Flat and buried motors through the tools: described by an agent, drawn, solved, and drawn with the field.
    #[test]
    fn flat_and_buried_motors_go_through_the_tools() {
        let c = new_core();
        let defs = simcraft::session::tool_defs();
        let known = &defs.iter().find(|d| d["name"] == "set_motor").unwrap()["inputSchema"]["properties"];
        for (f, kind) in [("flux", "string"), ("disc_layout", "string"), ("magnet_layout", "string"), ("best_angle", "boolean"), ("slices", "integer")] {
            assert_eq!(known[f]["type"], json!(kind), "{f}");
        }
        for layout in ["single", "double_rotor", "double_stator"] {
            let mut a = quick();
            a["flux"] = json!("axial");
            a["disc_layout"] = json!(layout);
            a["slices"] = json!(2);
            let r = call(&c, "set_motor", a);
            assert!(r["slot_area_mm2"].as_f64().unwrap() > 10.0, "{r}");
            assert!(c.call("render_image", &json!({})).unwrap().image_png.is_some());
        }
        let r = call(&c, "solve", json!({}));
        assert!(quantity(&r, "Pull between rotor and stator") > 0.0);
        assert!(r["note"].as_str().unwrap().contains("rings"), "{r}");
        let img = c.call("render_image", &json!({"position": 2, "width": 500, "height": 400})).unwrap();
        assert!(img.image_png.unwrap().len() > 5000);
        let mut a = quick();
        a["flux"] = json!("radial");
        a["magnet_layout"] = json!("flat");
        a["best_angle"] = json!(true);
        call(&c, "set_motor", a);
        let r = call(&c, "solve", json!({}));
        assert!(quantity(&r, "Highest torque at this current") > 0.0);
    }

    /// The strip shows every part of both halves of a double motor, and fills the picture's width.
    #[test]
    fn a_flat_motor_is_drawn_as_a_strip() {
        for layout in [DiscLayout::Single, DiscLayout::DoubleRotor, DiscLayout::DoubleStator] {
            let s = quick_flat(layout);
            let p = simcraft::motor::picture::draw(&s, &build(&s).unwrap(), None, false, 400, 400, false);
            let has = |c: [u8; 3], rows: std::ops::Range<usize>| rows.flat_map(|y| (0..400).map(move |x| (y * 400 + x) * 4)).filter(|&i| p.rgba[i..i + 3] == c).count();
            let (red, blue, steel, coil) = ([196, 72, 72], [70, 98, 178], [150, 158, 170], [90, 160, 90]);
            for c in [red, blue, steel, coil] {
                assert!(has(c, 0..400) > 200, "{layout:?} {c:?}");
            }
            if layout != DiscLayout::Single {
                assert!(has(red, 0..200) > 100 && has(red, 200..400) > 100 && has(coil, 0..200) > 100 && has(coil, 200..400) > 100, "{layout:?}");
            }
        }
    }

    fn quick_flat(disc_layout: DiscLayout) -> MotorSpec {
        MotorSpec { flux: Flux::Axial, disc_layout, mesh_quality: Quality::Coarse, steps: 12, ..Default::default() }
    }

    /// Choosing buried magnets in the window starts from sizes that can be built.
    #[test]
    fn buried_magnets_get_sizes_that_fit() {
        for (slots, poles, bore, shaft) in [(12, 10, 50.0, 20.0), (48, 8, 162.0, 111.0), (9, 8, 30.0, 10.0), (36, 4, 100.0, 30.0)] {
            for layout in [MagnetLayout::Flat, MagnetLayout::V] {
                let mut s = MotorSpec { slots, poles, bore_diameter: bore, stator_yoke_diameter: bore * 1.7, rotor_yoke_diameter: shaft, tooth_width: 0.5 * std::f64::consts::PI * bore / slots as f64, slot_opening: 1.0, tip_height: 0.5, yoke_thickness: 0.08 * bore, ..Default::default() };
                s.bury(layout);
                s.check().and_then(|()| build(&s).map(|_| ())).unwrap_or_else(|e| panic!("{slots}/{poles} {layout:?}: {e}"));
                assert_eq!(s.magnet_layout, layout);
            }
        }
    }

    #[test]
    fn studies_vary_the_motor() {
        let c = new_core();
        call(&c, "set_motor", quick());
        let t = call(&c, "list_parameter_targets", json!({})).to_string();
        assert!(t.contains("motor.tooth_width") && t.contains("motor.housing_resistance") && t.contains("quantity:Cogging torque"));
        // 10 slots cannot be wound, 9 and 12 can; the study goes on
        let s = call(&c, "run_parameter_study", json!({"parameters": [{"target": "motor.slots", "min": 9, "max": 12, "steps": 4}], "responses": ["quantity:Average torque", "mass"]}));
        let runs = s["runs"].as_array().unwrap();
        assert_eq!(runs.iter().map(|r| r["error"].is_null()).collect::<Vec<_>>(), [true, false, false, true], "{s}");
        assert!(runs[1].to_string().contains("equal phases"), "{}", runs[1]);
        let o = call(&c, "optimize_design", json!({"parameters": [{"target": "motor.slot_opening", "min": 1.0, "max": 5.0}, {"target": "motor.tooth_width", "min": 4.0, "max": 9.0}],
            "objective": {"response": "quantity:Average torque", "goal": "maximize"}, "constraints": [{"response": "quantity:Cogging torque", "op": "<=", "value": 0.05}], "max_evaluations": 12}));
        let best = o["runs"].as_array().unwrap().iter().filter(|r| r["feasible"] == json!(true)).count();
        assert!(best > 0, "{o}");
        call(&c, "apply_design", json!({}));
        let r = call(&c, "solve", json!({}));
        assert!(quantity(&r, "Cogging torque") <= 0.05 + 1e-9);
        assert!(refused(&c, "run_parameter_study", json!({"parameters": [{"target": "motor.colour", "min": 1, "max": 2}], "responses": ["mass"]})).contains("tooth_width"));
    }

    #[test]
    fn batch_checks_a_motor() {
        let d = tempfile::tempdir().unwrap();
        let run = |limit: f64| {
            let case = json!({"id": "m", "steps": [{"op": "set_motor", "mesh_quality": "coarse", "steps": 8}], "render": ["magnetic_flux_density"],
                "checks": [{"name": "cogging", "quantity": "Cogging torque", "op": "<=", "value": limit}]});
            std::fs::write(d.path().join("c.json"), case.to_string()).unwrap();
            batch::run(&Options { case: d.path().join("c.json"), out: d.path().join("out"), root: d.path().to_path_buf(), gpu: false, scripts: false })
        };
        let good = run(10.0);
        assert_eq!(good.exit_code, 0, "{}", good.result);
        assert!(good.result["curves"]["series"].is_object() && d.path().join("out/m_magnetic_flux_density.png").exists());
        assert_eq!(run(1e-6).exit_code, 1);
    }
}

/// The 2004 Prius traction motor, dimensions from Oak Ridge's drawings (ORNL/TM-2004/247, TM-2005/33). The magnets'
/// strength is not theirs: see the test.
fn prius() -> MotorSpec {
    MotorSpec {
        slots: 48,
        poles: 8,
        length: 83.6,
        stacking_factor: 0.97,
        bore_diameter: 161.93,
        air_gap: 0.73,
        magnet_layout: MagnetLayout::V,
        magnet_width: 18.9,
        magnet_thickness: 6.5,
        magnet_depth: 10.96,
        magnet_v_angle: 145.3,
        magnet_bridge: 1.43,
        magnet_spacing: 14.0,
        remanence: 1.24,
        stator_yoke_diameter: 269.24,
        rotor_yoke_diameter: 110.64,
        yoke_thickness: 20.13,
        tooth_width: 7.62,
        slot_opening: 1.93,
        tip_height: 1.02,
        turns_per_coil: 9,
        coil_span: 5,
        layers: 1,
        current: 250.0,
        speed_rpm: 3501.0,
        ..Default::default()
    }
}

#[test]
fn buried_magnets_fill_their_pockets() {
    let flat = MotorSpec { magnet_layout: MagnetLayout::Flat, ..Default::default() };
    let ribbed = MotorSpec { magnet_rib: 3.0, magnet_width: 17.0, ..prius() };
    for (name, s, each) in [("flat", &flat, 1.0), ("V", &prius(), 2.0), ("V with rib", &ribbed, 2.0)] {
        let m = build(s).unwrap();
        let area = |f: fn(&Region) -> bool| (0..m.tris.len()).filter(|&t| f(&m.region[t])).map(|t| m.area(t)).sum::<f64>() * m.repeats as f64 * 1e6;
        let magnets = area(|r| matches!(r, Region::Magnet { .. }));
        let want = each * s.poles as f64 * s.magnet_width * s.magnet_thickness;
        assert!((magnets / want - 1.0).abs() < 1e-3, "{name}: {magnets} not {want}");
        let thin = (m.stator_tris..m.tris.len()).flat_map(|t| {
            let p = m.corners(t);
            (0..3).map(move |k| {
                let (a, b, c) = (p[k], p[(k + 1) % 3], p[(k + 2) % 3]);
                let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
                (u[0] * v[1] - u[1] * v[0]).atan2(u[0] * v[0] + u[1] * v[1]).to_degrees()
            })
        }).fold(180.0, f64::min);
        assert!(thin > 14.0, "{name}: {thin}");
        // the iron reaches the surface all around
        let rm = s.bore_diameter / 2.0 - s.air_gap;
        let near = m.region.iter().enumerate().filter(|(t, r)| {
            let p = m.corners(*t);
            *t >= m.stator_tris && **r != Region::RotorSteel && (0..3).all(|k| p[k][0].hypot(p[k][1]) * 1e3 < rm - 1e-3) && (0..3).any(|k| p[k][0].hypot(p[k][1]) * 1e3 > rm - 0.9 * s.magnet_bridge)
        }).count();
        assert_eq!(near, 0, "{name}");
    }
    for (s, field) in [
        (MotorSpec { magnet_width: 30.0, ..prius() }, "magnet_width"),
        (MotorSpec { magnet_depth: 1.0, ..prius() }, "magnet_depth"),
        (MotorSpec { rotor_yoke_diameter: 130.0, ..prius() }, "rotor_yoke_diameter"),
        (MotorSpec { magnet_v_angle: 20.0, ..prius() }, "magnet_v_angle"),
        (MotorSpec { rotor: Rotor::Outer, ..flat.clone() }, "rotor"),
    ] {
        let e = s.check().unwrap_err().to_string();
        assert!(e.contains(field), "{field}: {e}");
    }
}

/// Against Oak Ridge's tests of the motor. With the magnets as strong as their published 1.24 T every 2D model gives
/// 17 to 25 % too much voltage, so the strength is fitted to one measured voltage (315.7 V RMS between wires at
/// 3501 rpm); the torques are then predicted. The 10 % was set before the first run.
#[test]
fn prius_motor_makes_the_measured_torque() {
    let quiet = simcraft::fem::Progress::noop();
    let materials = simcraft::material::library();
    let steel = materials.iter().find(|m| m.name == prius().steel).unwrap();
    let volts = |s: &MotorSpec| {
        let mesh = build(s).unwrap();
        let m = Machine::new(s, &mesh, steel).unwrap();
        let link: Vec<[f64; 3]> = (0..mesh.steps).map(|k| m.linkage(&m.solve(k * m.stride(), [0.0; 3], None, quiet).unwrap())).collect();
        let line = Harmonics::new(&link.iter().map(|l| l[0] - l[1]).collect::<Vec<_>>()).derivative();
        let w = s.poles as f64 / 2.0 * s.speed_rpm * std::f64::consts::PI / 30.0;
        w * ((0..line.c.len()).map(|i| line.amplitude(i).powi(2)).sum::<f64>() / 2.0).sqrt()
    };
    let published = volts(&prius());
    println!("{published:.1} V with 1.24 T, measured 315.7 V");
    assert!((1.10..1.30).contains(&(published / 315.7)), "{published}");
    let (mut lo, mut hi) = (0.9, 1.24);
    for _ in 0..6 {
        let mid = 0.5 * (lo + hi);
        if volts(&MotorSpec { remanence: mid, ..prius() }) > 315.7 { hi = mid } else { lo = mid }
    }
    let s = MotorSpec { remanence: 0.5 * (lo + hi), ..prius() };
    println!("magnets of {:.3} T give the measured voltage", s.remanence);
    let mesh = build(&s).unwrap();
    let m = Machine::new(&s, &mesh, steel).unwrap();
    // as measured: direct current through one phase and back through the other two, the rotor turned in 2° steps
    let positions: Vec<usize> = (0..45).map(|k| (k as f64 * 2.0 / 360.0 * mesh.divisions as f64).round() as usize).collect();
    let mut off = vec![];
    for (i, measured) in [(50.0, 74.0), (75.0, 117.7), (100.0, 158.0), (125.0, 199.0), (150.0, 229.0), (200.0, 286.6), (250.0, 339.0)] {
        let peak = positions.iter().map(|&k| m.torque(&m.solve(k, [i, -i / 2.0, -i / 2.0], None, quiet).unwrap())).fold(0.0, f64::max);
        println!("{i} A: {peak:.1} N·m, measured {measured}: {:+.1} %", 100.0 * (peak / measured - 1.0));
        off.push((i, peak / measured - 1.0));
    }
    assert!(off.iter().all(|o| o.1.abs() < 0.10), "{off:?}");
}

#[test]
fn the_best_current_angle_is_found() {
    let quiet = simcraft::fem::Progress::noop();
    let materials = simcraft::material::library();
    let base = MotorSpec { mesh_quality: Quality::Coarse, steps: 12, ..prius() };
    let at = |a: f64, best: bool| run(&MotorSpec { advance_angle: a, best_angle: best, ..base.clone() }, &materials, quiet).unwrap();
    let plain = at(0.0, false);
    let best = plain.get("Best current angle").unwrap();
    // reluctance torque moves it well away from zero; published calculations of this motor find 48 to 50°
    assert!((40.0..56.0).contains(&best), "{best}");
    let chosen = at(0.0, true);
    let top = chosen.get("Average torque").unwrap();
    assert!((top / plain.get("Highest torque at this current").unwrap() - 1.0).abs() < 0.02);
    for a in [best - 12.0, best + 12.0] {
        let t = at(a, false).get("Average torque").unwrap();
        assert!(t < top, "{a}: {t} not below {top}");
    }
    let (d, q) = (plain.get("Direct inductance").unwrap(), plain.get("Quadrature inductance").unwrap());
    assert!(q > 1.3 * d, "{q} {d}");
    assert!(plain.curves.iter().any(|c| c.name == "Torque over current angle"));
    // magnets on the surface: the current belongs in line with the voltage
    let round = run(&MotorSpec { best_angle: true, mesh_quality: Quality::Coarse, steps: 12, ..Default::default() }, &materials, quiet).unwrap();
    assert!(round.get("Best current angle").unwrap() < 8.0);
}

/// The 24-slot, 28-pole motor of Mirimani & Vahedi (2010), all sizes from its Table 1. Magnets touch and slots are open
/// in its figures; the steel is not published.
fn disc() -> MotorSpec {
    MotorSpec {
        flux: Flux::Axial,
        disc_layout: DiscLayout::Single,
        slots: 24,
        poles: 28,
        outer_diameter: 200.0,
        inner_diameter: 116.0,
        air_gap: 1.2,
        magnet_thickness: 3.0,
        magnet_arc: 1.0,
        remanence: 1.24,
        slot_width: 13.6,
        slot_opening: 13.6,
        stator_thickness: 50.5,
        yoke_thickness: 10.5,
        rotor_thickness: 10.0,
        turns_per_coil: 130,
        layers: 1,
        current: 3.5,
        speed_rpm: 1285.0,
        ..Default::default()
    }
}

/// A target that is missed: the paper's 3D solution gives 210 V RMS per phase and a pull of 2152 N, and 5 and 10 % were
/// asked for before the first run. SimCraft gives 22 and 18 % more. The paper does not name its steel, and at the inner
/// edge its teeth are 1.6 mm wide, so they saturate, which rings that know nothing of each other cannot share out.
/// The test keeps the miss from growing.
#[test]
fn flat_motor_with_thin_inner_teeth_misses_the_3d_solution() {
    let r = run(&MotorSpec { current: 0.0, steps: 12, ..disc() }, &simcraft::material::library(), simcraft::fem::Progress::noop()).unwrap();
    let volts = r.get("Back-EMF, first harmonic").unwrap() / 2f64.sqrt();
    let pull = r.get("Pull between rotor and stator").unwrap();
    println!("{volts:.1} V, 3D 210; {pull:.0} N, 3D 2152; cogging {:.3} N·m", r.get("Cogging torque").unwrap());
    assert!((1.0..1.25).contains(&(volts / 210.0)), "{volts}");
    assert!((1.0..1.21).contains(&(pull / 2152.0)), "{pull}");
}

/// The motor C. Corey built and measured (University of Wisconsin-Madison thesis, 2019): magnets in a steel-free rotor
/// between two stators. Sizes from its Table II; magnet thickness and yoke are measured from its scaled Figure 29.
fn corey() -> MotorSpec {
    MotorSpec {
        flux: Flux::Axial,
        disc_layout: DiscLayout::DoubleStator,
        slots: 60,
        poles: 10,
        outer_diameter: 191.7,
        inner_diameter: 75.5,
        air_gap: 3.8,
        magnet_thickness: 13.7,
        magnet_arc: 0.66,
        remanence: 1.375,
        recoil_permeability: 1.011,
        rotor_thickness: 0.0,
        slot_width: 2.67,
        slot_opening: 2.67,
        stator_thickness: 25.4 + 19.1,
        yoke_thickness: 19.1,
        turns_per_coil: 8,
        coil_span: 5,
        layers: 2,
        current: 6.58,
        speed_rpm: 1800.0,
        slices: 16,
        ..Default::default()
    }
}

/// Per stator the thesis measured 125.1 V RMS; its own 16 flat slices gave 135.2 V, its 3D solution 128.4 V.
/// The range was set before the first run, with 16 rings: 135.6 V. Fewer rings and no current keep the test short.
#[test]
fn flat_motor_like_the_published_slices() {
    let r = run(&MotorSpec { slices: 5, current: 0.0, steps: 12, ..corey() }, &simcraft::material::library(), simcraft::fem::Progress::noop()).unwrap();
    let volts = r.get("Back-EMF, first harmonic").unwrap() / 2f64.sqrt() / 2.0;
    println!("{volts:.1} V per stator, slices 135.2, 3D 128.4, measured 125.1");
    assert!((volts / 135.2 - 1.0).abs() < 0.03, "{volts}");
    // with one ampere the thesis' slice gave 1.517 mH without end windings, measured 1.62 mH with them
    let own = r.get("Self inductance").unwrap() / 2.0 * 1e3;
    println!("{own:.3} mH per stator");
    assert!((1.4..1.7).contains(&own), "{own}");
}

#[test]
fn flat_motors_agree_with_themselves() {
    let quiet = simcraft::fem::Progress::noop();
    let materials = simcraft::material::library();
    let small = MotorSpec { flux: Flux::Axial, mesh_quality: Quality::Coarse, steps: 12, ..Default::default() };
    let go = |s: &MotorSpec| run(s, &materials, quiet).unwrap();
    for s in [
        MotorSpec { disc_layout: DiscLayout::Single, ..small.clone() },
        // coils around loose teeth between two rotors, and a stator with a yoke between them
        MotorSpec { disc_layout: DiscLayout::DoubleRotor, yoke_thickness: 0.0, ..small.clone() },
        MotorSpec { disc_layout: DiscLayout::DoubleRotor, stator_thickness: 40.0, yoke_thickness: 8.0, ..small.clone() },
        // a rotor without iron between two stators
        MotorSpec { disc_layout: DiscLayout::DoubleStator, rotor_thickness: 0.0, magnet_thickness: 6.0, ..small.clone() },
    ] {
        let r = go(&s);
        // force in the air gap against voltage times current
        let (a, b) = (r.get("Average torque").unwrap(), r.get("Torque from EMF and current").unwrap());
        assert!(a > 0.0 && (a / b - 1.0).abs() < 0.02, "{:?}: {a} {b}", s.disc_layout);
        assert!(r.get("Phase resistance").unwrap() > 0.0 && r.get("Active mass").unwrap() > 0.1);
    }
    // two of the same back to back: twice the torque and voltage
    let one = go(&small);
    let two = go(&MotorSpec { disc_layout: DiscLayout::DoubleRotor, stator_thickness: 2.0 * small.stator_thickness, yoke_thickness: 2.0 * small.yoke_thickness, ..small.clone() });
    for q in ["Average torque", "Magnet flux linkage", "Phase resistance", "Active mass", "Stator iron loss"] {
        assert!((two.get(q).unwrap() / one.get(q).unwrap() / 2.0 - 1.0).abs() < 1e-3, "{q}");
    }
    // the number of rings hardly matters
    let more = go(&MotorSpec { slices: 9, ..small.clone() });
    assert!((more.get("Average torque").unwrap() / one.get("Average torque").unwrap() - 1.0).abs() < 0.01);
    for (s, field) in [
        (MotorSpec { inner_diameter: 100.0, ..small.clone() }, "inner_diameter"),
        (MotorSpec { slot_width: 16.0, ..small.clone() }, "slot_width"),
        (MotorSpec { yoke_thickness: 0.0, ..small.clone() }, "yoke_thickness"),
        (MotorSpec { rotor_thickness: 0.0, ..small.clone() }, "rotor_thickness"),
        (MotorSpec { yoke_thickness: 30.0, ..small.clone() }, "stator_thickness"),
        (MotorSpec { magnet_layout: MagnetLayout::V, ..small.clone() }, "magnet_layout"),
        (MotorSpec { housing_resistance: 1.0, ..small.clone() }, "housing_resistance"),
    ] {
        let e = s.check().unwrap_err().to_string();
        assert!(e.contains(field), "{field}: {e}");
    }
}
