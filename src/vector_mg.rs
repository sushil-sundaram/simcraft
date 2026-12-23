//! Geometric multigrid for an assembled node-block SPD matrix on the voxel / octree mesh.
//!
//! Generic over the block size (any number of dofs per node), so it serves systems the
//! matrix-free elasticity multigrid cannot, such as the 4-dof A,v eddy-current preconditioner.
//!
//! * Coarse levels are lattices of spacing 2h, 4h, … (h = finest element size) anchored at the
//!   mesh origin; fine nodes (including octree hanging and coarse-element nodes) interpolate
//!   trilinearly from the level-1 lattice, lattice levels by the 1-2-1 rule.
//! * Coarse operators are Galerkin products Pᵀ A P, block by block. Masked fine dofs (Dirichlet
//!   rows, hanging nodes) are excluded from interpolation, so coarse corrections never move them.
//! * Smoother: Chebyshev on the Jacobi-scaled operator; coarsest level: direct Cholesky.
//! * Used as the preconditioner of conjugate gradients ([`VectorMg::pcg`]).

use crate::sparse::{Factor, NodeSparse, dotp};
use anyhow::{Result, bail};
use rayon::prelude::*;
use std::collections::HashMap;

const CHEB_FINE: usize = 3;
const CHEB_COARSE: usize = 2;
const COARSEST_NODES: usize = 2500;

/// Node-based interpolation from a coarse level (columns) to a fine level (rows).
struct Interp {
    rows: Vec<Vec<(u32, f64)>>,
    cols: Vec<Vec<(u32, f64)>>,
}

impl Interp {
    fn new(rows: Vec<Vec<(u32, f64)>>, nc: usize) -> Interp {
        let mut cols: Vec<Vec<(u32, f64)>> = vec![Vec::new(); nc];
        for (i, r) in rows.iter().enumerate() {
            for &(c, w) in r {
                cols[c as usize].push((i as u32, w));
            }
        }
        Interp { rows, cols }
    }
}

struct Level {
    a: NodeSparse,
    dinv: Vec<f64>,
    lmax: f64,
}

impl Level {
    fn new(a: NodeSparse) -> Level {
        let dinv: Vec<f64> = a.diag().iter().map(|d| if *d > 0.0 { 1.0 / d } else { 1.0 }).collect();
        let mut l = Level { a, dinv, lmax: 1.0 };
        l.lmax = l.estimate_lmax();
        l
    }
    fn n(&self) -> usize {
        self.a.n()
    }
    fn estimate_lmax(&self) -> f64 {
        let n = self.n();
        let mut seed = 0x9E37_79B9_7F4A_7C15u64;
        let mut v: Vec<f64> = (0..n)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 11) as f64 / (1u64 << 53) as f64 + 0.1
            })
            .collect();
        let mut w = vec![0.0; n];
        let mut lam = 1.0;
        for _ in 0..15 {
            let nv = dotp(&v, &v).sqrt().max(1e-300);
            v.par_iter_mut().for_each(|x| *x /= nv);
            self.a.matvec(&v, &mut w);
            w.par_iter_mut().zip(&self.dinv).for_each(|(x, d)| *x *= d);
            lam = dotp(&w, &v);
            std::mem::swap(&mut v, &mut w);
        }
        lam.max(1e-12) * 1.1
    }
    /// Chebyshev smoothing of A x = b on [λmax/20, λmax] (Jacobi-scaled); `zero` = x starts at 0.
    fn smooth(&self, b: &[f64], x: &mut [f64], zero: bool, degree: usize) {
        let n = self.n();
        let hi = self.lmax;
        let lo = hi / 20.0;
        let (theta, delta) = (0.5 * (hi + lo), 0.5 * (hi - lo));
        let mut r = b.to_vec();
        let mut t = vec![0.0; n];
        if !zero {
            self.a.matvec(x, &mut t);
            r.par_iter_mut().zip(&t).for_each(|(r, t)| *r -= t);
        }
        let sigma = theta / delta;
        let mut rho = 1.0 / sigma;
        let mut d: Vec<f64> = r.par_iter().zip(&self.dinv).map(|(r, di)| r * di / theta).collect();
        for k in 0..degree {
            x.par_iter_mut().zip(&d).for_each(|(x, d)| *x += d);
            if k + 1 == degree {
                break;
            }
            self.a.matvec(&d, &mut t);
            r.par_iter_mut().zip(&t).for_each(|(r, t)| *r -= t);
            let rho1 = 1.0 / (2.0 * sigma - rho);
            let (c1, c2) = (rho1 * rho, 2.0 * rho1 / delta);
            d.par_iter_mut().zip(&r).zip(&self.dinv).for_each(|((d, r), di)| *d = c1 * *d + c2 * r * di);
            rho = rho1;
        }
    }
}

pub struct VectorMg {
    bs: usize,
    levels: Vec<Level>,
    /// interpolation from level k+1 to level k
    interp: Vec<Interp>,
    /// fine dofs excluded from interpolation
    mask: Vec<bool>,
    coarse: Factor,
}

/// Galerkin product Pᵀ A P for node-block matrices (masked fine dofs dropped).
fn galerkin(a: &NodeSparse, p: &Interp, mask: Option<&[bool]>) -> NodeSparse {
    let bs = a.bs;
    let nc = p.cols.len();
    let bb = bs * bs;
    let rows: Vec<Vec<(u32, Vec<f64>)>> = (0..nc)
        .into_par_iter()
        .map(|ci| {
            let mut acc: HashMap<u32, Vec<f64>> = HashMap::new();
            for &(i, wi) in &p.cols[ci] {
                let i = i as usize;
                let nb = &a.adj[a.ptr[i]..a.ptr[i + 1]];
                let deg = nb.len();
                let base = a.ptr[i] * bb;
                for (k, &j) in nb.iter().enumerate() {
                    for &(cj, wj) in &p.rows[j as usize] {
                        let w = wi * wj;
                        let blk = acc.entry(cj).or_insert_with(|| vec![0.0; bb]);
                        for c in 0..bs {
                            if mask.is_some_and(|m| m[i * bs + c]) {
                                continue;
                            }
                            for d in 0..bs {
                                if mask.is_some_and(|m| m[j as usize * bs + d]) {
                                    continue;
                                }
                                blk[c * bs + d] += w * a.vals[base + c * deg * bs + k * bs + d];
                            }
                        }
                    }
                }
            }
            acc.entry(ci as u32).or_insert_with(|| vec![0.0; bb]);
            let mut v: Vec<(u32, Vec<f64>)> = acc.into_iter().collect();
            v.sort_unstable_by_key(|t| t.0);
            v
        })
        .collect();
    let mut ptr = vec![0usize];
    let mut adj = Vec::new();
    for r in &rows {
        adj.extend(r.iter().map(|t| t.0));
        ptr.push(adj.len());
    }
    let mut vals = vec![0.0; adj.len() * bb];
    for (ci, r) in rows.iter().enumerate() {
        let deg = r.len();
        let base = ptr[ci] * bb;
        for (k, (_, blk)) in r.iter().enumerate() {
            for c in 0..bs {
                for d in 0..bs {
                    vals[base + c * deg * bs + k * bs + d] = blk[c * bs + d];
                }
            }
        }
    }
    let mut out = NodeSparse { bs, ptr, adj, vals, hang: None, condensed: false };
    // dofs no fine dof reaches: a small diagonal keeps the level non-singular
    let d = out.diag();
    let scale = d.iter().cloned().fold(0.0f64, f64::max).max(1e-300);
    for (dof, v) in d.iter().enumerate() {
        if *v <= 1e-12 * scale {
            let (n, c) = (dof / bs, dof % bs);
            let nb = &out.adj[out.ptr[n]..out.ptr[n + 1]];
            let k = nb.binary_search(&(n as u32)).unwrap();
            let deg = nb.len();
            out.vals[out.ptr[n] * bb + c * deg * bs + k * bs + c] = scale * 1e-3;
        }
    }
    out
}

/// Trilinear interpolation weights of point `x` (in lattice units) from lattice nodes, returning
/// (lattice coordinate, weight) pairs.
fn trilinear(x: [f64; 3], ncell: [usize; 3]) -> Vec<([usize; 3], f64)> {
    let mut cell = [0usize; 3];
    let mut t = [0.0; 3];
    for k in 0..3 {
        let c = (x[k].floor().max(0.0) as usize).min(ncell[k] - 1);
        cell[k] = c;
        t[k] = (x[k] - c as f64).clamp(0.0, 1.0);
    }
    let mut out = Vec::with_capacity(8);
    for corner in 0..8 {
        let o = [corner & 1, (corner >> 1) & 1, (corner >> 2) & 1];
        let w: f64 = (0..3).map(|k| if o[k] == 1 { t[k] } else { 1.0 - t[k] }).product();
        if w > 1e-12 {
            out.push(([cell[0] + o[0], cell[1] + o[1], cell[2] + o[2]], w));
        }
    }
    out
}

impl VectorMg {
    /// `nodes` [mm], `origin` and finest spacing `h` [mm]: the lattice the levels live on.
    /// `mask[dof]` marks Dirichlet / hanging dofs of `a` (rows already decoupled).
    pub fn new(a: &NodeSparse, nodes: &[[f64; 3]], origin: [f64; 3], h: f64, mask: Vec<bool>) -> Result<VectorMg> {
        let bs = a.bs;
        if a.hang.is_some() && !a.condensed {
            bail!("multigrid needs the condensed operator");
        }
        let mut levels = vec![Level::new(a.clone())];
        let mut interp: Vec<Interp> = Vec::new();
        // level 1 from the fine nodes
        let mut span = [0.0f64; 3];
        for p in nodes {
            for k in 0..3 {
                span[k] = span[k].max(p[k] - origin[k]);
            }
        }
        let spacing = 2.0 * h;
        let mut ncell = span.map(|s| ((s / spacing).ceil() as usize).max(1));
        let mut map: HashMap<[usize; 3], u32> = HashMap::new();
        let mut lat: Vec<[usize; 3]> = Vec::new();
        let rows: Vec<Vec<(u32, f64)>> = nodes
            .iter()
            .map(|p| {
                let x = [0, 1, 2].map(|k| (p[k] - origin[k]) / spacing);
                trilinear(x, ncell)
                    .into_iter()
                    .map(|(c, w)| {
                        let id = *map.entry(c).or_insert_with(|| {
                            lat.push(c);
                            (lat.len() - 1) as u32
                        });
                        (id, w)
                    })
                    .collect()
            })
            .collect();
        interp.push(Interp::new(rows, lat.len()));
        let a1 = galerkin(a, &interp[0], Some(&mask));
        levels.push(Level::new(a1));
        // further lattice levels
        while lat.len() > COARSEST_NODES && ncell.iter().any(|&c| c > 1) {
            let nc2 = ncell.map(|c| c.div_ceil(2).max(1));
            let mut map2: HashMap<[usize; 3], u32> = HashMap::new();
            let mut lat2: Vec<[usize; 3]> = Vec::new();
            let rows: Vec<Vec<(u32, f64)>> = lat
                .iter()
                .map(|c| {
                    let mut r: Vec<(u32, f64)> = Vec::with_capacity(8);
                    let opts = |v: usize, n2: usize| -> Vec<(usize, f64)> {
                        if v.is_multiple_of(2) || v / 2 + 1 > n2 { vec![((v / 2).min(n2), 1.0)] } else { vec![(v / 2, 0.5), (v / 2 + 1, 0.5)] }
                    };
                    for (x, wx) in opts(c[0], nc2[0]) {
                        for (y, wy) in opts(c[1], nc2[1]) {
                            for (z, wz) in opts(c[2], nc2[2]) {
                                let key = [x, y, z];
                                let id = *map2.entry(key).or_insert_with(|| {
                                    lat2.push(key);
                                    (lat2.len() - 1) as u32
                                });
                                r.push((id, wx * wy * wz));
                            }
                        }
                    }
                    r
                })
                .collect();
            let p = Interp::new(rows, lat2.len());
            let ac = galerkin(&levels.last().unwrap().a, &p, None);
            interp.push(p);
            levels.push(Level::new(ac));
            lat = lat2;
            ncell = nc2;
        }
        let last = levels.pop().unwrap();
        let coarse = match Factor::new(&last.a, crate::sparse::DIRECT_MAX, crate::sparse::DIRECT_MAX_FLOPS) {
            Some(f) => f?,
            None => bail!("multigrid: coarsest level too large for the direct solver"),
        };
        // keep the coarsest operator's interpolation; the level itself is solved directly
        Ok(VectorMg { bs, levels, interp, mask, coarse })
    }

    pub fn num_levels(&self) -> usize {
        self.levels.len() + 1
    }

    fn vcycle(&self, l: usize, b: &[f64]) -> Vec<f64> {
        if l == self.levels.len() {
            return self.coarse.solve(b);
        }
        let lev = &self.levels[l];
        let bs = self.bs;
        let deg = if l == 0 { CHEB_FINE } else { CHEB_COARSE };
        let mut x = vec![0.0; b.len()];
        lev.smooth(b, &mut x, true, deg);
        let mut r = vec![0.0; b.len()];
        lev.a.matvec(&x, &mut r);
        r.par_iter_mut().zip(b).for_each(|(r, b)| *r = b - *r);
        let p = &self.interp[l];
        let mask = if l == 0 { Some(&self.mask[..]) } else { None };
        let nc = p.cols.len();
        let mut rc = vec![0.0; nc * bs];
        rc.par_chunks_mut(bs).enumerate().for_each(|(ci, rk)| {
            for &(i, w) in &p.cols[ci] {
                for c in 0..bs {
                    let d = i as usize * bs + c;
                    if !mask.is_some_and(|m| m[d]) {
                        rk[c] += w * r[d];
                    }
                }
            }
        });
        let xc = self.vcycle(l + 1, &rc);
        x.par_chunks_mut(bs).enumerate().for_each(|(i, xi)| {
            for c in 0..bs {
                if mask.is_some_and(|m| m[i * bs + c]) {
                    continue;
                }
                xi[c] += p.rows[i].iter().map(|&(k, w)| w * xc[k as usize * bs + c]).sum::<f64>();
            }
        });
        lev.smooth(b, &mut x, false, deg);
        x
    }

    /// Multigrid-preconditioned CG on the fine operator; `x` holds the initial guess.
    /// Converges on the preconditioned residual relative to its initial value.
    pub fn pcg(&self, b: &[f64], x: &mut [f64], tol: f64, max_iter: usize) -> Result<usize> {
        let a = &self.levels[0].a;
        let n = b.len();
        let mut r = vec![0.0; n];
        a.matvec(x, &mut r);
        r.par_iter_mut().zip(b).for_each(|(r, b)| *r = b - *r);
        let mut z = self.vcycle(0, &r);
        let mut rz = dotp(&r, &z);
        if rz <= 0.0 {
            return Ok(0);
        }
        let rz0 = rz;
        let mut p = z.clone();
        let mut ap = vec![0.0; n];
        for it in 1..=max_iter {
            a.matvec(&p, &mut ap);
            let pap = dotp(&p, &ap);
            if !(pap > 0.0) {
                bail!("multigrid CG broke down (operator not positive definite)");
            }
            let alpha = rz / pap;
            x.par_iter_mut().zip(&p).for_each(|(x, p)| *x += alpha * p);
            r.par_iter_mut().zip(&ap).for_each(|(r, ap)| *r -= alpha * ap);
            z = self.vcycle(0, &r);
            let rz_new = dotp(&r, &z);
            if rz_new.abs() <= tol * tol * rz0 {
                return Ok(it);
            }
            let beta = rz_new / rz;
            rz = rz_new;
            p.par_iter_mut().zip(&z).for_each(|(p, z)| *p = z + beta * *p);
        }
        Ok(max_iter)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 3-D Poisson (bs = 1) and a 2-dof block version on a lattice: MG-CG converges in few
    /// iterations and matches a direct solve.
    #[test]
    fn poisson_converges_fast() {
        let n = 17;
        let id = |i: usize, j: usize, k: usize| (i + n * (j + n * k)) as u32;
        let mut elems = Vec::new();
        for k in 0..n - 1 {
            for j in 0..n - 1 {
                for i in 0..n - 1 {
                    elems.push([id(i, j, k), id(i + 1, j, k), id(i + 1, j + 1, k), id(i, j + 1, k), id(i, j, k + 1), id(i + 1, j, k + 1), id(i + 1, j + 1, k + 1), id(i, j + 1, k + 1)]);
                }
            }
        }
        let nodes: Vec<[f64; 3]> = (0..n * n * n).map(|p| [(p % n) as f64, ((p / n) % n) as f64, (p / (n * n)) as f64]).collect();
        let ku = crate::fem::hex_conduction_unit();
        for bs in [1usize, 2] {
            let mut a = NodeSparse::new(nodes.len(), &elems, bs);
            let mut ke = vec![0.0; 64 * bs * bs];
            for p in 0..8 {
                for q in 0..8 {
                    for c in 0..bs {
                        ke[(p * bs + c) * 8 * bs + q * bs + c] = ku[p * 8 + q] * (1.0 + c as f64);
                    }
                }
            }
            for e in &elems {
                a.add_element(e, &ke, 1.0);
            }
            let mut fixed = vec![None; nodes.len() * bs];
            for (i, p) in nodes.iter().enumerate() {
                if p[0] == 0.0 || p[0] == (n - 1) as f64 {
                    for c in 0..bs {
                        fixed[i * bs + c] = Some(0.0);
                    }
                }
            }
            let mut b: Vec<f64> = (0..nodes.len() * bs).map(|i| ((i * 7919) % 13) as f64 - 6.0).collect();
            a.apply_dirichlet(&fixed, &mut b);
            let mask: Vec<bool> = fixed.iter().map(|f| f.is_some()).collect();
            let mg = VectorMg::new(&a, &nodes, [0.0; 3], 1.0, mask).unwrap();
            let mut x = vec![0.0; b.len()];
            let its = mg.pcg(&b, &mut x, 1e-10, 200).unwrap();
            let exact = Factor::new(&a, usize::MAX, crate::sparse::DIRECT_MAX_FLOPS).unwrap().unwrap().solve(&b);
            let err = x.iter().zip(&exact).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            let scale = exact.iter().map(|v| v.abs()).fold(0.0, f64::max);
            println!("bs {bs}: {} levels, {its} iterations, max error {:.2e}", mg.num_levels(), err / scale);
            assert!(its < 30, "{its} iterations");
            assert!(err < 1e-7 * scale);
        }
    }
}
