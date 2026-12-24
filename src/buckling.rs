//! Linear buckling: the geometric stiffness of a stressed part and the load multipliers λ at which it
//! gives way, from K φ = λ B φ with B = −K_geo.

use crate::fem::{self, ElemUnit, Prog};
use crate::mesh::Mesh;
use crate::sparse::{NodeSparse, Solver, sym_eigen};
use anyhow::Result;
use rayon::prelude::*;

/// Shape-function gradients at the Gauss points of the unit cube.
pub fn grads() -> Vec<[[f64; 3]; 8]> {
    fem::gauss_points().iter().map(|x| std::array::from_fn(|i| fem::dn_dxi(i, *x).map(|v| 2.0 * v))).collect()
}

fn tensor(s: &[f64; 6]) -> [[f64; 3]; 3] {
    [[s[0], s[3], s[5]], [s[3], s[1], s[4]], [s[5], s[4], s[2]]]
}

/// Strain times size at the Gauss points for the displacements of one element.
pub fn strains(bt: &[Vec<[f64; 6]>], ue: &[f64; 24]) -> [[f64; 6]; 8] {
    std::array::from_fn(|g| {
        let mut eps = [0.0; 6];
        for (col, u) in bt[g].iter().zip(ue) {
            for (e, c) in eps.iter_mut().zip(col) {
                *e += c * u;
            }
        }
        eps
    })
}

pub fn times(d: &[[f64; 6]; 6], v: &[f64; 6]) -> [f64; 6] {
    std::array::from_fn(|r| (0..6).map(|c| d[r][c] * v[c]).sum())
}

/// Geometric stiffness of an element of size `h` with these stresses at its Gauss points.
pub fn geometric(gr: &[[[f64; 3]; 8]], sig: &[[f64; 6]; 8], h: f64) -> Vec<f64> {
    let mut kg = vec![0.0; 576];
    for (g, s) in gr.iter().zip(sig) {
        let s = tensor(s);
        for a in 0..8 {
            let t: [f64; 3] = std::array::from_fn(|q| (0..3).map(|p| g[a][p] * s[p][q]).sum());
            for b in 0..8 {
                let v = (0..3).map(|q| t[q] * g[b][q]).sum::<f64>() * h * 0.125;
                for c in 0..3 {
                    kg[(a * 3 + c) * 24 + b * 3 + c] += v;
                }
            }
        }
    }
    kg
}

/// Q at each Gauss point, so that φᵀ K_geo φ = h/8 · Σ σ·Q (shear terms doubled in Q).
pub fn slopes(gr: &[[[f64; 3]; 8]], p: &[f64; 24]) -> [[f64; 6]; 8] {
    std::array::from_fn(|g| {
        // m[c][k]: slope of component c along k
        let m: [[f64; 3]; 3] = std::array::from_fn(|c| std::array::from_fn(|k| (0..8).map(|a| gr[g][a][k] * p[a * 3 + c]).sum()));
        let q = |i: usize, j: usize| (0..3).map(|c| m[c][i] * m[c][j]).sum::<f64>();
        [q(0, 0), q(1, 1), q(2, 2), 2.0 * q(0, 1), 2.0 * q(1, 2), 2.0 * q(0, 2)]
    })
}

/// B = −K_geo of the whole mesh from displacements [m] and node temperatures, with the pattern of `k`.
/// `fixed` rows are emptied.
pub fn load_matrix(mesh: &Mesh, k: &NodeSparse, units: &[ElemUnit], u: &[f64], temps: Option<(&[f64], f64)>, fixed: &[Option<f64>], prog: Prog) -> Result<NodeSparse> {
    let bts: Vec<_> = units.iter().map(crate::dynamics::btilde).collect();
    let ds: Vec<_> = mesh.materials.iter().map(|m| fem::dmat(m.poisson_ratio)).collect();
    let gr = grads();
    let parts: Vec<Vec<f64>> = mesh
        .elems
        .par_iter()
        .enumerate()
        .map(|(e, en)| {
            if e % 512 == 0 {
                prog.check()?;
            }
            let mi = mesh.elem_mat[e] as usize;
            let m = &mesh.materials[mi];
            let h = mesh.elem_h_m(e);
            let ue = std::array::from_fn(|i| u[en[i / 3] as usize * 3 + i % 3]);
            let ath = temps.map_or(0.0, |(t, tref)| m.thermal_expansion * (en.iter().map(|&n| t[n as usize]).sum::<f64>() / 8.0 - tref));
            let sig = strains(&bts[mi], &ue).map(|eps| {
                let eps = std::array::from_fn(|r| eps[r] / h - if r < 3 { ath } else { 0.0 });
                times(&ds[mi], &eps).map(|s| s * m.youngs_modulus_gpa * 1e9)
            });
            Ok(geometric(&gr, &sig, h))
        })
        .collect::<Result<_>>()?;
    let mut b = k.empty_like();
    for (en, kg) in mesh.elems.iter().zip(&parts) {
        b.add_element(en, kg, -1.0);
    }
    empty_rows(&mut b, fixed);
    Ok(b)
}

/// Rows and columns of held degrees of freedom to nothing at all, also on the diagonal.
pub fn empty_rows(b: &mut NodeSparse, fixed: &[Option<f64>]) {
    let zero: Vec<Option<f64>> = fixed.iter().map(|g| g.map(|_| 0.0)).collect();
    b.apply_dirichlet(&zero, &mut vec![0.0; fixed.len()]);
    for i in (0..zero.len()).filter(|&i| zero[i].is_some()) {
        b.add_diag(i, -1.0);
    }
}

/// Below this, sharing a vector between threads costs more than it saves.
const LONG: usize = 1 << 15;

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.par_iter().with_min_len(LONG).zip(b).map(|(a, b)| a * b).sum()
}

/// The `m` largest μ = 1/λ of B φ = μ K φ, highest first, with φᵀKφ = 1; and a few vectors more for a
/// later start (`x`). Block Lanczos: unlike plain iteration it finds the compressed modes however many
/// strongly pulled ones (μ far below zero) there are.
#[allow(clippy::too_many_arguments)]
pub fn modes(k: &NodeSparse, solver: &Solver, b: &NodeSparse, fixed: &[Option<f64>], m: usize, x: Vec<Vec<f64>>, tol: f64, iterations: &mut usize, prog: Prog) -> Result<(Vec<f64>, Vec<Vec<f64>>)> {
    let n = fixed.len();
    let free = fixed.iter().filter(|g| g.is_none()).count();
    let block = (m + 2).min(free);
    let room = (10 * block).max(40).min(free);
    let mut seed = 0x9E3779B97F4A7C15u64;
    let mut random = || -> Vec<f64> {
        (0..n)
            .map(|i| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                if fixed[i].is_some() { 0.0 } else { (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5 }
            })
            .collect()
    };
    // a basis with vᵢᵀKvⱼ = δᵢⱼ, and its products with K and B
    struct Basis(Vec<[Vec<f64>; 3]>);
    impl Basis {
        fn add(&mut self, mut w: Vec<f64>, k: &NodeSparse, b: &NodeSparse) -> bool {
            let mut kw = vec![0.0; w.len()];
            k.matvec(&w, &mut kw);
            let before = dot(&w, &kw).max(0.0).sqrt();
            for _ in 0..2 {
                for v in &self.0 {
                    let c = dot(&v[1], &w);
                    w.par_iter_mut().with_min_len(LONG).zip(&v[0]).for_each(|(w, v)| *w -= c * v);
                }
            }
            k.matvec(&w, &mut kw);
            let size = dot(&w, &kw).max(0.0).sqrt();
            if !(size > 1e-9 * before) || size == 0.0 {
                return false;
            }
            for v in [&mut w, &mut kw] {
                v.iter_mut().for_each(|v| *v /= size);
            }
            let mut bw = vec![0.0; w.len()];
            b.matvec(&w, &mut bw);
            self.0.push([w, kw, bw]);
            true
        }
        fn mix(&self, q: &[f64]) -> [Vec<f64>; 3] {
            std::array::from_fn(|i| {
                let mut o = vec![0.0; self.0[0][0].len()];
                for (v, c) in self.0.iter().zip(q) {
                    o.par_iter_mut().with_min_len(LONG).zip(&v[i]).for_each(|(o, v)| *o += c * v);
                }
                o
            })
        }
    }
    let mut basis = Basis(vec![]);
    for v in x.into_iter().filter(|v| v.len() == n).take(block) {
        let held = v.iter().zip(fixed).map(|(v, g)| if g.is_some() { 0.0 } else { *v }).collect();
        basis.add(held, k, b);
    }
    // always something new, in case the modes changed places
    for _ in basis.0.len()..block + 1 {
        basis.add(random(), k, b);
    }
    let mut last = 0; // first vector of the newest block
    let mut old = vec![f64::INFINITY; m];
    let mut calm = 0;
    // products already known, and of how many vectors
    let mut known: (Vec<f64>, usize) = (vec![], 0);
    for turn in 0..60 {
        prog.report(0.35 + 0.01 * turn as f64, &format!("buckling iteration {}", turn + 1))?;
        let end = basis.0.len();
        let one = |i: usize| -> Result<(Vec<f64>, usize)> {
            let mut y = vec![0.0; n];
            let its = solver.solve(k, &basis.0[i][2], &mut y, 1e-9, &prog.check_scalar())?;
            Ok((y, its))
        };
        // a finished factorisation serves several right-hand sides at once
        let new = if matches!(solver, Solver::Direct(_)) { (last..end).into_par_iter().map(one).collect::<Result<Vec<_>>>()? } else { (last..end).map(one).collect::<Result<Vec<_>>>()? };
        for (y, its) in new {
            *iterations += its;
            basis.add(y, k, b);
        }
        let p = basis.0.len();
        let mut a = vec![0.0; p * p];
        for i in 0..p {
            for j in i..p {
                let v = if j < known.1 { known.0[i * known.1 + j] } else { 0.5 * (dot(&basis.0[i][0], &basis.0[j][2]) + dot(&basis.0[j][0], &basis.0[i][2])) };
                (a[i * p + j], a[j * p + i]) = (v, v);
            }
        }
        let (ev, vecs) = sym_eigen(&a, p);
        let mut order: Vec<usize> = (0..p).collect();
        order.sort_by(|&i, &j| ev[j].total_cmp(&ev[i]));
        let scale = ev.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let mu: Vec<f64> = order.iter().map(|&i| ev[i]).collect();
        let same = (0..m.min(p)).all(|i| (mu[i] - old[i]).abs() <= tol * mu[i].abs().max(1e-3 * scale));
        calm = if same { calm + 1 } else { 0 };
        (0..m.min(p)).for_each(|i| old[i] = mu[i]);
        let grown = p > end;
        if calm >= 2 || !grown || turn == 59 || scale == 0.0 {
            let keep = block.min(p);
            let x = order[..keep].iter().map(|&o| basis.mix(&(0..p).map(|r| vecs[r * p + o]).collect::<Vec<_>>())[0].clone()).collect();
            return Ok((mu[..m.min(p)].to_vec(), x));
        }
        last = end;
        known = (a, p);
        if p + block > room {
            // go on from the best so far
            basis = Basis(order[..(2 * block).min(p)].iter().map(|&o| basis.mix(&(0..p).map(|r| vecs[r * p + o]).collect::<Vec<_>>())).collect());
            last = 0;
            known = (vec![], 0);
        }
    }
    unreachable!("the last turn returns")
}

/// Lowest load multiplier of a solved part: all its loads times this make it buckle. `disp` in mm.
/// None: nothing is compressed.
pub fn multiplier(model: &crate::model::Model, mesh: &Mesh, disp: &[crate::geometry::V3], temps: Option<&[f64]>, prog: Prog) -> Result<Option<f64>> {
    let (asm, units) = fem::assemble_structural(model, mesh, prog)?;
    let fem::Assembled { mut k, fixed, couplings, .. } = asm;
    couplings.apply_linear_interface_ties(mesh, &mut k);
    let u: Vec<f64> = disp.iter().flatten().map(|v| v * 1e-3).collect();
    let b = load_matrix(mesh, &k, &units, &u, temps.map(|t| (t, model.analysis.reference_temperature)), &fixed, prog)?;
    k.apply_dirichlet(&fixed.iter().map(|g| g.map(|_| 0.0)).collect::<Vec<_>>(), &mut vec![0.0; fixed.len()]);
    let solver = Solver::for_many(&k)?;
    let (mu, _) = modes(&k, &solver, &b, &fixed, 1, vec![], 1e-7, &mut 0, prog)?;
    Ok(mu.first().filter(|m| **m > 1e-12).map(|m| 1.0 / m))
}
