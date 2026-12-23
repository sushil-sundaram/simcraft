//! Eddy currents (time-harmonic magnetic fields with induced currents) and induction heating.
//!
//! Formulation: the nodal A,v–A potential formulation (Bíró & Preis, IEEE Trans. Magn. 1989).
//! The magnetic vector potential A lives on every node, Coulomb-gauged with the same
//! curl-curl + div-div operator as the magnetostatic solver; a modified electric scalar
//! potential v lives only on the nodes of solid conductors, so E = −jω(A + ∇v) and the induced
//! current J = −jωσ(A + ∇v) stays divergence-free and cannot leave the conductor:
//!
//! ```text
//!   ∫ ν curl w·curl A + ν div w div A + jωσ w·(A + ∇v) = ∫ w·Jₛ
//!   ∫ jωσ ∇q·(A + ∇v)                                    = 0
//! ```
//!
//! The complex symmetric system (K + jωM) x = f is solved by flexible GMRES, right-
//! preconditioned with the real SPD matrix P = K + ωM (eigenvalues of P⁻¹(K + jωM) lie on the
//! segment from 1 to j, so convergence is fast and independent of frequency and mesh size).
//! Coil windings are stranded (Jₛ prescribed, no eddy currents inside them); every other solid
//! with σ > 0 is a conductor. Phasors are peak values; losses are time averages.

use crate::fem::{Prog, dn_dxi, gauss_points, inv3, jacobian, map_grad, sgn};
use crate::fields::{MU0, coil_source, to_nodes};
use crate::geometry::*;
use crate::mesh::{Mesh, REGION_SOLID};
use crate::model::*;
use crate::results::*;
use crate::sparse::*;
use anyhow::{Result, bail};
use rayon::prelude::*;
use std::f64::consts::PI;

const BS: usize = 4;

/// Relative tolerance of the inner multigrid-CG solves (flexible GMRES absorbs the inexactness).
const INNER_TOL: f64 = 0.1;

fn shape(a: usize, xi: V3) -> f64 {
    let s = sgn(a);
    (1.0 + s[0] * xi[0]) * (1.0 + s[1] * xi[1]) * (1.0 + s[2] * xi[2]) / 8.0
}

/// Shape values, physical gradients [1/m] and weights (det J) at the 8 Gauss points of a hex
/// with corners `x` [m].
struct Quad {
    n: [[f64; 8]; 8],
    g: [[V3; 8]; 8],
    w: [f64; 8],
}

fn quad(x: &[V3; 8]) -> Quad {
    let mut q = Quad { n: [[0.0; 8]; 8], g: [[[0.0; 3]; 8]; 8], w: [0.0; 8] };
    for (p, xi) in gauss_points().into_iter().enumerate() {
        let (jinv, det) = inv3(&jacobian(x, xi));
        q.w[p] = det.abs();
        for a in 0..8 {
            q.n[p][a] = shape(a, xi);
            q.g[p][a] = map_grad(&jinv, dn_dxi(a, xi));
        }
    }
    q
}

/// Element matrices (32×32, dof = node·4 + comp, comp 3 = v scaled by `href`):
/// curl-div stiffness per unit ν and the conductivity "mass" per unit σ.
fn element(q: &Quad, href: f64) -> (Vec<f64>, Vec<f64>) {
    let n = 8 * BS;
    let mut k = vec![0.0; n * n];
    let mut m = vec![0.0; n * n];
    for p in 0..8 {
        let (g, nn, w) = (&q.g[p], &q.n[p], q.w[p]);
        for a in 0..8 {
            for b in 0..8 {
                let gab = dot(g[a], g[b]);
                for i in 0..3 {
                    for j in 0..3 {
                        let curl = if i == j { gab } else { 0.0 } - g[a][j] * g[b][i];
                        let div = g[a][i] * g[b][j];
                        k[(a * BS + i) * n + b * BS + j] += (curl + div) * w;
                    }
                    m[(a * BS + i) * n + b * BS + i] += nn[a] * nn[b] * w;
                    m[(a * BS + i) * n + b * BS + 3] += nn[a] * g[b][i] * href * w;
                    m[(a * BS + 3) * n + b * BS + i] += g[a][i] * nn[b] * href * w;
                }
                m[(a * BS + 3) * n + b * BS + 3] += gab * href * href * w;
            }
        }
    }
    (k, m)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct C {
    re: f64,
    im: f64,
}

impl C {
    fn new(re: f64, im: f64) -> C {
        C { re, im }
    }
    fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
    fn conj(self) -> C {
        C::new(self.re, -self.im)
    }
    fn mul(self, o: C) -> C {
        C::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
    fn div(self, o: C) -> C {
        let d = o.re * o.re + o.im * o.im;
        C::new((self.re * o.re + self.im * o.im) / d, (self.im * o.re - self.re * o.im) / d)
    }
    fn add(self, o: C) -> C {
        C::new(self.re + o.re, self.im + o.im)
    }
    fn sub(self, o: C) -> C {
        C::new(self.re - o.re, self.im - o.im)
    }
    fn scale(self, s: f64) -> C {
        C::new(self.re * s, self.im * s)
    }
}

/// Complex vector as separate real / imaginary parts.
#[derive(Clone)]
struct Cv {
    re: Vec<f64>,
    im: Vec<f64>,
}

impl Cv {
    fn zeros(n: usize) -> Cv {
        Cv { re: vec![0.0; n], im: vec![0.0; n] }
    }
    /// Hermitian inner product Σ conj(self)·o.
    fn dot(&self, o: &Cv) -> C {
        let (rr, ii) = (dotp(&self.re, &o.re), dotp(&self.im, &o.im));
        let (ri, ir) = (dotp(&self.re, &o.im), dotp(&self.im, &o.re));
        C::new(rr + ii, ri - ir)
    }
    fn norm(&self) -> f64 {
        (dotp(&self.re, &self.re) + dotp(&self.im, &self.im)).sqrt()
    }
    /// self += a·o
    fn axpy(&mut self, a: C, o: &Cv) {
        let (ar, ai) = (a.re, a.im);
        self.re.par_iter_mut().zip(self.im.par_iter_mut()).zip(o.re.par_iter().zip(o.im.par_iter())).with_min_len(4096).for_each(|((r, i), (or, oi))| {
            let (nr, ni) = (ar * or - ai * oi, ar * oi + ai * or);
            *r += nr;
            *i += ni;
        });
    }
    fn scaled(&self, s: f64) -> Cv {
        Cv { re: self.re.iter().map(|v| v * s).collect(), im: self.im.iter().map(|v| v * s).collect() }
    }
}

/// The complex operator S = K + jωM and its real preconditioner P = K + ωM.
struct System {
    k: NodeSparse,
    m: NodeSparse,
    omega: f64,
    pre: Pre,
}

/// Approximate inverse of P: a direct factor when it fits, else multigrid-preconditioned CG.
enum Pre {
    Direct(Factor),
    Mg(crate::vector_mg::VectorMg),
}

impl System {
    fn apply(&self, x: &Cv) -> Cv {
        let n = x.re.len();
        let (mut kr, mut ki, mut mr, mut mi) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        self.k.matvec(&x.re, &mut kr);
        self.k.matvec(&x.im, &mut ki);
        self.m.matvec(&x.re, &mut mr);
        self.m.matvec(&x.im, &mut mi);
        let w = self.omega;
        Cv { re: kr.iter().zip(&mi).map(|(a, b)| a - w * b).collect(), im: ki.iter().zip(&mr).map(|(a, b)| a + w * b).collect() }
    }
    fn precond(&self, x: &Cv, inner: &mut usize) -> Result<Cv> {
        match &self.pre {
            Pre::Direct(f) => Ok(Cv { re: f.solve(&x.re), im: f.solve(&x.im) }),
            Pre::Mg(mg) => {
                let n = x.re.len();
                let mut out = Cv::zeros(n);
                let tol = INNER_TOL;
                let (a, b) = rayon::join(|| mg.pcg(&x.re, &mut out.re, tol, 100), || {
                    let mut im = vec![0.0; n];
                    mg.pcg(&x.im, &mut im, tol, 100).map(|k| (k, im))
                });
                let (kb, im) = b?;
                out.im = im;
                *inner += a? + kb;
                Ok(out)
            }
        }
    }
}

/// Flexible GMRES(m) for S x = b. Returns (outer iterations, inner PCG iterations).
fn fgmres(sys: &System, b: &Cv, x: &mut Cv, tol: f64, prog: &dyn Fn(f64) -> Result<()>) -> Result<(usize, usize)> {
    const RESTART: usize = 25;
    const MAX_IT: usize = 600;
    let bn = b.norm();
    if bn == 0.0 {
        return Ok((0, 0));
    }
    let (mut its, mut inner) = (0, 0);
    loop {
        let ax = sys.apply(x);
        let mut r = b.clone();
        r.axpy(C::new(-1.0, 0.0), &ax);
        let beta = r.norm();
        if beta <= tol * bn {
            return Ok((its, inner));
        }
        let mut v: Vec<Cv> = vec![r.scaled(1.0 / beta)];
        let mut z: Vec<Cv> = Vec::new();
        let mut h = vec![vec![C::default(); RESTART]; RESTART + 1];
        let (mut cs, mut sn) = (vec![0.0; RESTART], vec![C::default(); RESTART]);
        let mut g = vec![C::default(); RESTART + 1];
        g[0] = C::new(beta, 0.0);
        let mut k_used = 0;
        let mut res = beta;
        for j in 0..RESTART {
            let zj = sys.precond(&v[j], &mut inner)?;
            let mut w = sys.apply(&zj);
            z.push(zj);
            // modified Gram–Schmidt
            for (i, vi) in v.iter().enumerate() {
                let hij = vi.dot(&w);
                h[i][j] = hij;
                w.axpy(C::new(-hij.re, -hij.im), vi);
            }
            let hn = w.norm();
            h[j + 1][j] = C::new(hn, 0.0);
            // previous rotations
            for i in 0..j {
                let (a, bb) = (h[i][j], h[i + 1][j]);
                h[i][j] = a.scale(cs[i]).add(sn[i].mul(bb));
                h[i + 1][j] = bb.scale(cs[i]).sub(sn[i].conj().mul(a));
            }
            // new rotation zeroing h[j+1][j]
            let (a, bb) = (h[j][j], h[j + 1][j]);
            let rr = a.abs().hypot(bb.abs());
            if a.abs() == 0.0 {
                cs[j] = 0.0;
                sn[j] = C::new(1.0, 0.0);
            } else {
                cs[j] = a.abs() / rr;
                sn[j] = a.div(C::new(a.abs(), 0.0)).mul(bb.conj()).scale(1.0 / rr);
            }
            h[j][j] = a.div(C::new(a.abs().max(1e-300), 0.0)).scale(rr);
            h[j + 1][j] = C::default();
            g[j + 1] = sn[j].conj().mul(g[j]).scale(-1.0);
            g[j] = g[j].scale(cs[j]);
            res = g[j + 1].abs();
            its += 1;
            k_used = j + 1;
            prog(((bn / res.max(1e-300)).log10() / (1.0 / tol).log10()).clamp(0.0, 1.0))?;
            if res <= tol * bn || hn == 0.0 {
                break;
            }
            v.push(w.scaled(1.0 / hn));
        }
        // back substitution
        let mut y = vec![C::default(); k_used];
        for i in (0..k_used).rev() {
            let mut s = g[i];
            for (l, yl) in y.iter().enumerate().skip(i + 1) {
                s = s.sub(h[i][l].mul(*yl));
            }
            y[i] = s.div(h[i][i]);
        }
        for (i, yi) in y.iter().enumerate() {
            x.axpy(*yi, &z[i]);
        }
        if res <= tol * bn {
            return Ok((its, inner));
        }
        if its >= MAX_IT {
            bail!("the eddy-current solve did not converge in {MAX_IT} GMRES iterations (relative residual {:.1e})", res / bn);
        }
    }
}

/// Union-find root.
fn find(p: &mut [u32], mut a: u32) -> u32 {
    while p[a as usize] != a {
        p[a as usize] = p[p[a as usize] as usize];
        a = p[a as usize];
    }
    a
}

pub struct EddyOut {
    /// Time-averaged loss density per element [W/m³].
    pub loss: Vec<f64>,
}

pub fn solve(model: &Model, mesh: &Mesh, prog: Prog, res: &mut Results) -> Result<EddyOut> {
    let f_hz = model.analysis.ac_frequency_hz;
    if !(f_hz > 0.0) {
        bail!("eddy-current analysis needs a positive frequency (ac_frequency_hz)");
    }
    let omega = 2.0 * PI * f_hz;
    let nn = mesh.nodes.len();
    let ne = mesh.elems.len();
    prog.report(0.0, "assembling eddy-current system")?;

    let coils: Vec<(u32, crate::fields::CoilSource)> =
        model.loads.iter().filter(|l| matches!(l.load, Load::Coil { .. })).map(|l| Ok((l.id, coil_source(mesh, &l.load)?))).collect::<Result<_>>()?;
    if coils.is_empty() {
        bail!("eddy-current analysis needs a Coil current: add_coil on the winding body (its current density is the peak AC value)");
    }
    if model.loads.iter().any(|l| matches!(l.load, Load::Magnet { .. })) {
        res.warnings.push("permanent magnets are static fields and are ignored in an eddy-current (AC) analysis".into());
    }
    let mut coil_elem = vec![false; ne];
    let mut js = vec![[0.0; 3]; ne];
    for (_, c) in &coils {
        for &(e, j) in &c.elems {
            coil_elem[e] = true;
            js[e] = add(js[e], j);
        }
    }
    let nu: Vec<f64> = mesh.elem_mat.iter().map(|&m| 1.0 / (MU0 * mesh.materials[m as usize].relative_permeability.max(1e-6))).collect();
    let sigma: Vec<f64> = (0..ne)
        .map(|e| if mesh.elem_region[e] == REGION_SOLID && !coil_elem[e] { mesh.materials[mesh.elem_mat[e] as usize].electrical_conductivity.max(0.0) } else { 0.0 })
        .collect();
    if !sigma.iter().any(|s| *s > 0.0) {
        res.warnings.push("no solid conductor (σ > 0) outside the coil: there are no eddy currents, only the coil's AC field".into());
    }
    let href = mesh.h * 1e-3;

    // element matrices: cubes share one per size; boundary-fitted elements get their own
    let geom = |e: usize| -> [V3; 8] { mesh.elems[e].map(|n| scale(mesh.nodes[n as usize], 1e-3)) };
    let mut cube_cache: std::collections::HashMap<u64, std::sync::Arc<(Quad, Vec<f64>, Vec<f64>)>> = Default::default();
    let mut elem_data: Vec<std::sync::Arc<(Quad, Vec<f64>, Vec<f64>)>> = Vec::with_capacity(ne);
    for e in 0..ne {
        if mesh.is_fitted(e) {
            let q = quad(&geom(e));
            let (k, m) = element(&q, href);
            elem_data.push(std::sync::Arc::new((q, k, m)));
        } else {
            let key = mesh.elem_h_mm(e).to_bits();
            let d = cube_cache
                .entry(key)
                .or_insert_with(|| {
                    let q = quad(&geom(e));
                    let (k, m) = element(&q, href);
                    std::sync::Arc::new((q, k, m))
                })
                .clone();
            elem_data.push(d);
        }
    }

    let ties = mesh.interface_ties();
    let mut k = NodeSparse::new_with_edges(nn, &mesh.elems, &ties, BS);
    k.hang = mesh.hang_ctx();
    let mut m = k.clone();
    for e in 0..ne {
        let (_, ke, me) = &*elem_data[e];
        k.add_element(&mesh.elems[e], ke, nu[e]);
        if sigma[e] > 0.0 {
            m.add_element(&mesh.elems[e], me, sigma[e]);
        }
    }
    if !ties.is_empty() {
        let nu_avg = nu.iter().sum::<f64>() / ne.max(1) as f64;
        let pa = nu_avg * href * 1e4;
        let smax = sigma.iter().cloned().fold(0.0, f64::max);
        let pv = smax * href.powi(3) * 1e4;
        for &(a, b) in &ties {
            k.add_symmetric_pair(a as usize, b as usize, &[pa, 0., 0., 0., 0., pa, 0., 0., 0., 0., pa, 0., 0., 0., 0., 0.]);
            m.add_symmetric_pair(a as usize, b as usize, &[0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., pv]);
        }
    }

    // source ∫ N_a Jₛ dV
    let mut f = vec![0.0; nn * BS];
    for e in 0..ne {
        if !coil_elem[e] {
            continue;
        }
        let q = &elem_data[e].0;
        for p in 0..8 {
            for a in 0..8 {
                let n = mesh.elems[e][a] as usize;
                for c in 0..3 {
                    f[n * BS + c] += q.n[p][a] * js[e][c] * q.w[p];
                }
            }
        }
    }

    // Constraints. Enclosure walls are flux-parallel: A = 0. Symmetry faces are flux-normal
    // planes (B ⟂ plane, currents parallel to it): only A·n = 0, v free; a selected face marks
    // its whole boundary plane, so naming the enclosure wall is enough. v lives only on
    // conductor nodes, with one reference node per connected conductor.
    let mut planes: Vec<(u8, f64)> = Vec::new();
    for it in &model.loads {
        if let Load::Symmetry { faces } = &it.load {
            for f in mesh.resolve_faces(faces)? {
                let bf = &mesh.faces[f as usize];
                let pl = (bf.dir / 2 * 2, bf.center[bf.dir as usize / 2]);
                if !planes.iter().any(|p| p.0 == pl.0 && (p.1 - pl.1).abs() < 1e-6 * (1.0 + pl.1.abs())) {
                    planes.push(pl);
                }
            }
        }
    }
    let tol = mesh.min_h_mm() * 0.25;
    let sym_face: Vec<bool> = mesh.faces.iter().map(|f| f.outer && planes.iter().any(|p| p.0 == f.dir / 2 * 2 && (f.center[f.dir as usize / 2] - p.1).abs() < tol)).collect();
    let mut fixed: Vec<Option<f64>> = vec![None; nn * BS];
    for (i, face) in mesh.faces.iter().enumerate().filter(|(_, f)| f.outer) {
        // flux-normal plane: A·n = 0 (A, like the currents, lies in the plane); wall: A = 0
        let comps: &[usize] = if sym_face[i] { &[face.dir as usize / 2] } else { &[0, 1, 2] };
        for &n in &face.nodes {
            for &c in comps {
                fixed[n as usize * BS + c] = Some(0.0);
            }
        }
    }
    let mut cond_node = vec![false; nn];
    let mut parent: Vec<u32> = (0..nn as u32).collect();
    for e in 0..ne {
        if sigma[e] > 0.0 {
            let en = mesh.elems[e];
            for &n in &en {
                cond_node[n as usize] = true;
            }
            for w in en.windows(2) {
                let (ra, rb) = (find(&mut parent, w[0]), find(&mut parent, w[1]));
                parent[ra as usize] = rb;
            }
        }
    }
    for &(a, b) in &ties {
        if cond_node[a as usize] && cond_node[b as usize] {
            let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
            parent[ra as usize] = rb;
        }
    }
    let hang = mesh.hang_ctx();
    let is_hanging = |n: usize| hang.as_ref().is_some_and(|h| h.is_hanging(n as u32));
    let mut has_ref = std::collections::HashSet::new();
    for n in 0..nn {
        // no v off the conductors; one reference potential per connected conductor
        if !cond_node[n] || (!is_hanging(n) && has_ref.insert(find(&mut parent, n as u32))) {
            fixed[n * BS + 3] = Some(0.0);
        }
    }

    // condense hanging nodes and eliminate the constraints in both matrices
    let mut kc = k.condensed_copy();
    let mut mc = m.condensed_copy();
    drop((k, m));
    kc.apply_dirichlet(&fixed, &mut f);
    let mut dummy = vec![0.0; nn * BS];
    mc.apply_dirichlet(&fixed, &mut dummy);
    let mut p = kc.clone();
    for (pv, mv) in p.vals.iter_mut().zip(&mc.vals) {
        *pv += omega * mv;
    }
    p.hang = None;
    p.condensed = false;
    let prof = std::env::var_os("SIMCRAFT_PROFILE").is_some();
    let t0 = std::time::Instant::now();
    let tick = |w: &str| {
        if prof {
            eprintln!("[eddy] {w}: {:.2} s", t0.elapsed().as_secs_f64());
        }
    };
    tick("assembled");
    prog.report(0.1, "building preconditioner")?;
    let pre = match Factor::new(&p, DIRECT_MAX / 4, crate::sparse::DIRECT_MAX_FLOPS) {
        Some(f) => {
            res.info.solver = "A,v–A nodal eddy currents: FGMRES preconditioned by direct sparse Cholesky".into();
            Pre::Direct(f?)
        }
        None => {
            let mut mask: Vec<bool> = fixed.iter().map(|g| g.is_some()).collect();
            if let Some(h) = &hang {
                for (n, _) in &h.nodes {
                    for c in 0..BS {
                        mask[*n as usize * BS + c] = true;
                    }
                }
            }
            let mg = crate::vector_mg::VectorMg::new(&p, &mesh.nodes, mesh.origin, mesh.min_h_mm(), mask)?;
            res.info.solver = format!("A,v–A nodal eddy currents: FGMRES preconditioned by {}-level geometric multigrid CG", mg.num_levels());
            Pre::Mg(mg)
        }
    };
    drop(p);
    tick("preconditioner");
    let sys = System { k: kc, m: mc, omega, pre };
    let b = Cv { re: f, im: vec![0.0; nn * BS] };
    let mut x = Cv::zeros(nn * BS);
    let sub = prog.slice(0.15, 0.7);
    let (its, inner) = fgmres(&sys, &b, &mut x, 1e-8, &|fr| sub.report(fr, "solving (complex FGMRES)"))?;
    tick("solved");
    res.info.iterations += its;
    res.info.dofs = nn * BS;
    res.quantity("GMRES iterations", its as f64, "");
    if inner > 0 {
        res.quantity("Inner PCG iterations", inner as f64, "");
    }
    drop(sys);
    if let Some(h) = &hang {
        h.expand(&mut x.re, BS);
        h.expand(&mut x.im, BS);
    }
    // back to the physical v
    for n in 0..nn {
        x.re[n * BS + 3] *= href;
        x.im[n * BS + 3] *= href;
    }
    prog.report(0.9, "post-processing")?;

    // fields per element: loss (Gauss-integrated), |J|, |B| at the centre, ∫A·Jₛ for the coils
    struct Ep {
        loss: f64,
        jmag: f64,
        bmag: f64,
        aj: C,
    }
    let cg: Vec<V3> = (0..8).map(|a| dn_dxi(a, [0.0; 3])).collect();
    let post: Vec<Ep> = (0..ne)
        .into_par_iter()
        .map(|e| {
            let en = mesh.elems[e];
            let q = &elem_data[e].0;
            let av = |a: usize, c: usize| C::new(x.re[en[a] as usize * BS + c], x.im[en[a] as usize * BS + c]);
            // B = curl A at the centre
            let (jinv, _) = inv3(&jacobian(&geom(e), [0.0; 3]));
            let gc: Vec<V3> = cg.iter().map(|g| map_grad(&jinv, *g)).collect();
            let mut br = [0.0; 3];
            let mut bi = [0.0; 3];
            for a in 0..8 {
                br = add(br, cross(gc[a], [av(a, 0).re, av(a, 1).re, av(a, 2).re]));
                bi = add(bi, cross(gc[a], [av(a, 0).im, av(a, 1).im, av(a, 2).im]));
            }
            let bmag = (dot(br, br) + dot(bi, bi)).sqrt();
            let (mut loss, mut jmag, mut aj) = (0.0, 0.0, C::default());
            let s = sigma[e];
            for p in 0..8 {
                let mut u = [C::default(); 3];
                let mut a_only = [C::default(); 3];
                for a in 0..8 {
                    for c in 0..3 {
                        let ac = av(a, c).scale(q.n[p][a]);
                        a_only[c] = C::new(a_only[c].re + ac.re, a_only[c].im + ac.im);
                        let gv = av(a, 3).scale(q.g[p][a][c]);
                        u[c] = C::new(u[c].re + ac.re + gv.re, u[c].im + ac.im + gv.im);
                    }
                }
                let u2: f64 = u.iter().map(|z| z.re * z.re + z.im * z.im).sum();
                if s > 0.0 {
                    loss += 0.5 * s * omega * omega * u2 * q.w[p];
                    jmag += s * omega * u2.sqrt() / 8.0;
                }
                if coil_elem[e] {
                    for c in 0..3 {
                        aj = C::new(aj.re + a_only[c].re * js[e][c] * q.w[p], aj.im + a_only[c].im * js[e][c] * q.w[p]);
                    }
                }
            }
            let vol: f64 = q.w.iter().sum();
            Ep { loss: loss / vol, jmag, bmag, aj }
        })
        .collect();
    let vol_e = |e: usize| -> f64 { elem_data[e].0.w.iter().sum() };

    let total_loss: f64 = (0..ne).map(|e| post[e].loss * vol_e(e)).sum();
    res.quantity("Frequency", f_hz, "Hz");
    res.quantity("Eddy-current loss", total_loss, "W");
    for (bi, name) in mesh.body_names.iter().enumerate() {
        let l: f64 = (0..ne).filter(|&e| mesh.elem_body[e] as usize == bi && sigma[e] > 0.0).map(|e| post[e].loss * vol_e(e)).sum();
        if l > 0.0 {
            res.quantity(&format!("Loss in {name}"), l, "W");
        }
    }
    let mut seen = std::collections::HashSet::new();
    let h_min = (0..ne).filter(|&e| sigma[e] > 0.0).map(|e| mesh.elem_h_mm(e)).fold(f64::INFINITY, f64::min);
    for e in 0..ne {
        if sigma[e] > 0.0 {
            let mat = &mesh.materials[mesh.elem_mat[e] as usize];
            if seen.insert(mat.name.clone()) {
                let d = (2.0 / (omega * MU0 * mat.relative_permeability.max(1e-6) * sigma[e])).sqrt() * 1e3;
                res.quantity(&format!("Skin depth in {}", mat.name), d, "mm");
                if h_min > d / 2.0 {
                    res.warnings.push(format!(
                        "skin depth in {} is {d:.2} mm but the smallest conductor element is {h_min:.2} mm: the induced currents crowd into a layer the mesh does not resolve, so losses are underestimated — use at least 2 elements per skin depth near the surface (finer mesh or local refinement)",
                        mat.name
                    ));
                }
            }
        }
    }
    let jpk = (0..ne).filter(|&e| sigma[e] > 0.0).map(|e| post[e].jmag).fold(0.0, f64::max);
    res.quantity("Peak induced current density", jpk * 1e-6, "A/mm²");
    res.quantity("Peak |B|", (0..ne).map(|e| post[e].bmag).fold(0.0, f64::max), "T");
    if coils.len() == 1 {
        let ni = coils[0].1.ampere_turns;
        if ni > 0.0 {
            let aj = post.iter().fold(C::default(), |s, p| C::new(s.re + p.aj.re, s.im + p.aj.im));
            // Z/N² = jω ∫A·Jₛ dV / (N·I)²
            let z = C::new(-omega * aj.im, omega * aj.re).scale(1.0 / (ni * ni));
            res.quantity("Coil ampere-turns (peak)", ni, "A");
            res.quantity("Coil inductance factor A_L", z.im / omega * 1e9, "nH/turn²");
            res.quantity("Coil AC resistance factor", z.re * 1e3, "mΩ/turn²");
            res.quantity("Coil power factor", z.re / z.abs().max(1e-300), "");
        }
    } else {
        res.warnings.push("several coils: the coil impedance is reported only for a single coil".into());
    }

    let loss: Vec<f64> = post.iter().map(|p| p.loss).collect();
    res.extra.insert(Field::JouleHeat, to_nodes(mesh, &loss, Some(REGION_SOLID)));
    res.extra.insert(Field::CurrentDensity, to_nodes(mesh, &post.iter().map(|p| p.jmag * 1e-6).collect::<Vec<_>>(), Some(REGION_SOLID)));
    res.extra.insert(Field::MagneticFluxDensity, to_nodes(mesh, &post.iter().map(|p| p.bmag).collect::<Vec<_>>(), None));
    res.note = format!("Eddy currents at {} Hz — peak amplitudes, time-averaged loss", crate::results::float(f_hz));
    prog.report(1.0, "done")?;
    Ok(EddyOut { loss })
}

/// Eddy currents, then transient heating of the solids by the time-averaged loss.
pub fn induction_heating(model: &Model, mesh: &Mesh, prog: Prog, res: &mut Results) -> Result<()> {
    let out = solve(model, mesh, prog.slice(0.0, 0.6), res)?;
    let solver = res.info.solver.clone();
    let its = res.info.iterations;
    let note = res.note.clone();
    let sel: Vec<bool> = mesh.elem_region.iter().map(|r| *r == REGION_SOLID).collect();
    let q: Vec<f64> = out.loss.iter().zip(&sel).map(|(v, s)| if *s { *v } else { 0.0 }).collect();
    let heat: f64 = (0..mesh.elems.len()).map(|e| q[e] * mesh.elem_volume(e) * 1e-9).sum();
    if heat <= 0.0 {
        res.warnings.push("no power is induced in the solids: check that the workpiece has an electrical conductivity".into());
    }
    crate::dynamics::transient_thermal_sel(model, mesh, Some(&q), Some(&sel), prog.slice(0.6, 0.4), res)?;
    res.info.solver = format!("{solver} + {}", res.info.solver);
    res.info.iterations = its;
    res.quantity("Heating power", heat, "W");
    res.quantity("Energy induced", heat * model.analysis.end_time / 1000.0, "kJ");
    if let Some(t) = res.temp.clone() {
        let heated: Vec<bool> = (0..mesh.elems.len()).map(|e| q[e] > 0.0).collect();
        let mut nodes = vec![false; mesh.nodes.len()];
        for (e, en) in mesh.elems.iter().enumerate() {
            if heated[e] {
                for &n in en {
                    nodes[n as usize] = true;
                }
            }
        }
        let vals: Vec<f64> = t.iter().zip(&nodes).filter(|(_, h)| **h).map(|(v, _)| *v).collect();
        if !vals.is_empty() {
            let lo = vals.iter().cloned().fold(f64::INFINITY, f64::min);
            let hi = vals.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
            res.quantity("Mean workpiece temperature", vals.iter().sum::<f64>() / vals.len() as f64, "°C");
            res.quantity("Temperature spread", hi - lo, "K");
        }
    }
    res.note = format!("{note}; temperatures after {} s of heating", crate::results::float(model.analysis.end_time));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn complex_gmres_solves_small_system() {
        // K = tridiag(-1, 2.5, -1), M = I on 4 nodes × 4 dofs, ω = 3
        let nn = 4;
        let elems: Vec<[u32; 8]> = vec![];
        let edges: Vec<(u32, u32)> = (0..nn as u32 - 1).map(|i| (i, i + 1)).collect();
        let mut k = NodeSparse::new_with_edges(nn, &elems, &edges, BS);
        let mut m = k.clone();
        let id: Vec<f64> = (0..16).map(|i| if i % 5 == 0 { 1.0 } else { 0.0 }).collect();
        for i in 0..nn {
            k.add_block(i, i, &id.iter().map(|v| v * 0.5).collect::<Vec<_>>());
            m.add_block(i, i, &id);
        }
        for &(a, b) in &edges {
            k.add_symmetric_pair(a as usize, b as usize, &id);
        }
        let omega = 3.0;
        let mut p = k.clone();
        for (pv, mv) in p.vals.iter_mut().zip(&m.vals) {
            *pv += omega * mv;
        }
        let sys = System { k, m, omega, pre: Pre::Direct(Factor::new(&p, usize::MAX, crate::sparse::DIRECT_MAX_FLOPS).unwrap().unwrap()) };
        let b = Cv { re: (0..16).map(|i| (i as f64).sin()).collect(), im: (0..16).map(|i| (i as f64 * 0.7).cos()).collect() };
        let mut x = Cv::zeros(16);
        fgmres(&sys, &b, &mut x, 1e-12, &|_| Ok(())).unwrap();
        let r = sys.apply(&x);
        let mut d = r.clone();
        d.axpy(C::new(-1.0, 0.0), &b);
        assert!(d.norm() < 1e-9 * b.norm(), "residual {}", d.norm());
    }
}
