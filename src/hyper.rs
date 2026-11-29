//! Large-deflection static structural analysis (P2.9): Total-Lagrangian hex8 elements with
//! incompatible modes (Simo–Armero enhanced displacement gradient, Taylor-corrected), isotropic
//! hyperelastic materials (neo-Hooke, Mooney–Rivlin, Yeoh in the deviatoric invariants plus a
//! quadratic volumetric term), follower pressure that turns with the deforming surface, and a
//! Newton–Raphson solver with load increments, automatic cut-back and a backtracking line search.
//!
//! Materials without hyperelastic constants are compressible neo-Hookean with the shear and bulk
//! moduli of their E and ν: identical to linear elasticity at small strain, but exact under large
//! rotations (cantilevers, buckled columns, thin metal springs).

use crate::fem::*;
use crate::material::Material;
use crate::model::*;
use crate::results::*;
use crate::sparse::*;
use anyhow::{Result, bail};
use rayon::prelude::*;

type M3 = [[f64; 3]; 3];
/// Voigt index pairs: 11, 22, 33, 12, 23, 13 (strain vector uses engineering shears).
const VP: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2)];

/// Strain-energy constants [Pa]: W = Σ cᵢ₀ (Ī₁ − 3)ⁱ + c01 (Ī₂ − 3) + κ/2 (J − 1)².
#[derive(Clone, Copy, Debug)]
pub struct Law {
    pub c10: f64,
    pub c01: f64,
    pub c20: f64,
    pub c30: f64,
    pub kappa: f64,
}

impl Law {
    pub fn of(m: &Material) -> Law {
        let nu = m.poisson_ratio.clamp(-0.9, 0.4995);
        match &m.hyperelastic {
            Some(h) => {
                let mu = h.mu0() * 1e6;
                Law { c10: h.c10_mpa * 1e6, c01: h.c01_mpa * 1e6, c20: h.c20_mpa * 1e6, c30: h.c30_mpa * 1e6, kappa: 2.0 * mu * (1.0 + nu) / (3.0 * (1.0 - 2.0 * nu)) }
            }
            None => {
                let e = m.youngs_modulus_gpa * 1e9;
                let mu = e / (2.0 * (1.0 + nu));
                Law { c10: mu / 2.0, c01: 0.0, c20: 0.0, c30: 0.0, kappa: e / (3.0 * (1.0 - 2.0 * nu)) }
            }
        }
    }
    /// Initial shear modulus [Pa].
    pub fn mu0(&self) -> f64 {
        2.0 * (self.c10 + self.c01)
    }

    /// Second Piola–Kirchhoff stress S (Voigt) and material tangent ℂ = ∂S/∂E (Voigt, engineering
    /// shear strains) for the right Cauchy–Green tensor C.
    pub fn stress_tangent(&self, c: &M3) -> ([f64; 6], [[f64; 6]; 6]) {
        let i1 = c[0][0] + c[1][1] + c[2][2];
        let mut trc2 = 0.0;
        for a in 0..3 {
            for b in 0..3 {
                trc2 += c[a][b] * c[b][a];
            }
        }
        let i2 = 0.5 * (i1 * i1 - trc2);
        let (ci, i3) = inv(c);
        let j = i3.sqrt();
        let x = i1 * i3.powf(-1.0 / 3.0) - 3.0;
        let fp = self.c10 + 2.0 * self.c20 * x + 3.0 * self.c30 * x * x;
        let fpp = 2.0 * self.c20 + 6.0 * self.c30 * x;
        let c01 = self.c01;
        let k = self.kappa;
        let w1 = fp * i3.powf(-1.0 / 3.0);
        let w2 = c01 * i3.powf(-2.0 / 3.0);
        let w3 = -fp * i1 * i3.powf(-4.0 / 3.0) / 3.0 - 2.0 / 3.0 * c01 * i2 * i3.powf(-5.0 / 3.0) + 0.5 * k * (j - 1.0) / j;
        let w11 = fpp * i3.powf(-2.0 / 3.0);
        let w13 = -fpp * i1 * i3.powf(-5.0 / 3.0) / 3.0 - fp * i3.powf(-4.0 / 3.0) / 3.0;
        let w23 = -2.0 / 3.0 * c01 * i3.powf(-5.0 / 3.0);
        let w33 = fpp * i1 * i1 * i3.powf(-8.0 / 3.0) / 9.0 + 4.0 / 9.0 * fp * i1 * i3.powf(-7.0 / 3.0) + 10.0 / 9.0 * c01 * i2 * i3.powf(-8.0 / 3.0) + k * (0.25 / i3 - 0.25 * (j - 1.0) * i3.powf(-1.5));
        let d = |a: usize, b: usize| if a == b { 1.0 } else { 0.0 };
        let d2 = |a: usize, b: usize| i1 * d(a, b) - c[a][b];
        let mut s = [0.0; 6];
        for (v, &(a, b)) in VP.iter().enumerate() {
            s[v] = 2.0 * (w1 + i1 * w2) * d(a, b) - 2.0 * w2 * c[a][b] + 2.0 * i3 * w3 * ci[a][b];
        }
        let mut t = [[0.0; 6]; 6];
        for (p, &(a, b)) in VP.iter().enumerate() {
            for (q, &(e, f)) in VP.iter().enumerate() {
                let sym_i = 0.5 * (d(a, e) * d(b, f) + d(a, f) * d(b, e));
                let sym_ci = 0.5 * (ci[a][e] * ci[b][f] + ci[a][f] * ci[b][e]);
                t[p][q] = 4.0
                    * (w11 * d(a, b) * d(e, f)
                        + w13 * i3 * (d(a, b) * ci[e][f] + ci[a][b] * d(e, f))
                        + w33 * i3 * i3 * ci[a][b] * ci[e][f]
                        + w23 * i3 * (d2(a, b) * ci[e][f] + ci[a][b] * d2(e, f))
                        + w2 * (d(a, b) * d(e, f) - sym_i)
                        + w3 * i3 * (ci[a][b] * ci[e][f] - sym_ci));
            }
        }
        (s, t)
    }
}

fn inv(c: &M3) -> (M3, f64) {
    crate::fem::inv3(c)
}

fn matmul(a: &M3, b: &M3) -> M3 {
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    r
}

fn det3(a: &M3) -> f64 {
    a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
}

fn voigt_to_m(s: &[f64; 6]) -> M3 {
    [[s[0], s[3], s[5]], [s[3], s[1], s[4]], [s[5], s[4], s[2]]]
}

/// One element at the current state: condensed internal force and tangent on the 24 nodal dofs,
/// the incompatible-mode recovery (Δα = −(la + L Δu)), Cauchy stress and largest stretch.
pub struct ElemState {
    pub fc: [f64; 24],
    pub kc: Vec<f64>,
    pub l: Vec<f64>,
    pub la: [f64; 9],
    pub cauchy: [f64; 6],
    pub stretch: f64,
}

/// Evaluate a Total-Lagrangian hex8 with 9 incompatible modes. `x` = reference corners [m],
/// `ue` = nodal displacements, `alpha` = incompatible-mode amplitudes. None if the element
/// inverts (det F ≤ 0) at a Gauss point.
pub fn element(x: &[[f64; 3]; 8], ue: &[f64; 24], alpha: &[f64; 9], law: &Law, want_k: bool) -> Option<ElemState> {
    const ND: usize = 33;
    let (j0inv, det0) = inv3(&jacobian(x, [0.0; 3]));
    let mut f = [0.0; ND];
    let mut k = if want_k { vec![0.0; ND * ND] } else { Vec::new() };
    let mut cauchy = [0.0; 6];
    let mut stretch: f64 = 1.0;
    let d_of = |a: usize, i: usize| if a < 8 { ue[a * 3 + i] } else { alpha[(a - 8) * 3 + i] };
    for xi in gauss_points() {
        let (jinv, det) = inv3(&jacobian(x, xi));
        if !(det > 0.0) {
            return None;
        }
        let mut g = [[0.0; 3]; 11];
        for (a, ga) in g.iter_mut().enumerate().take(8) {
            *ga = map_grad(&jinv, dn_dxi(a, xi));
        }
        for kx in 0..3 {
            let mut e = [0.0; 3];
            e[kx] = -2.0 * xi[kx];
            g[8 + kx] = map_grad(&j0inv, e).map(|v| v * det0 / det);
        }
        // deformation gradient F = I + Σ d_a ⊗ g_a
        let mut fm = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for (a, ga) in g.iter().enumerate() {
            for i in 0..3 {
                let di = d_of(a, i);
                for l in 0..3 {
                    fm[i][l] += di * ga[l];
                }
            }
        }
        let jf = det3(&fm);
        if !(jf > 1e-6) {
            return None;
        }
        let mut c = [[0.0; 3]; 3];
        for p in 0..3 {
            for q in 0..3 {
                c[p][q] = (0..3).map(|i| fm[i][p] * fm[i][q]).sum();
            }
        }
        let (sv, dm) = law.stress_tangent(&c);
        let sm = voigt_to_m(&sv);
        let pm = matmul(&fm, &sm);
        let dv = det;
        for (a, ga) in g.iter().enumerate() {
            for i in 0..3 {
                f[a * 3 + i] += (0..3).map(|l| pm[i][l] * ga[l]).sum::<f64>() * dv;
            }
        }
        // Cauchy stress σ = F S Fᵀ / J and the largest principal stretch
        let sig = matmul(&pm, &[[fm[0][0], fm[1][0], fm[2][0]], [fm[0][1], fm[1][1], fm[2][1]], [fm[0][2], fm[1][2], fm[2][2]]]);
        for (v, &(p, q)) in VP.iter().enumerate() {
            cauchy[v] += sig[p][q] / jf / 8.0;
        }
        let cflat = [c[0][0], c[0][1], c[0][2], c[1][0], c[1][1], c[1][2], c[2][0], c[2][1], c[2][2]];
        let (ev, _) = sym_eigen(&cflat, 3);
        stretch = stretch.max(ev.iter().cloned().fold(0.0, f64::max).sqrt());
        if !want_k {
            continue;
        }
        // nonlinear strain-displacement B_a (6 × 3) and D·B_a
        let mut bm = [[[0.0; 3]; 6]; 11];
        for (a, ga) in g.iter().enumerate() {
            for i in 0..3 {
                bm[a][0][i] = fm[i][0] * ga[0];
                bm[a][1][i] = fm[i][1] * ga[1];
                bm[a][2][i] = fm[i][2] * ga[2];
                bm[a][3][i] = fm[i][0] * ga[1] + fm[i][1] * ga[0];
                bm[a][4][i] = fm[i][1] * ga[2] + fm[i][2] * ga[1];
                bm[a][5][i] = fm[i][0] * ga[2] + fm[i][2] * ga[0];
            }
        }
        let mut db = [[[0.0; 3]; 6]; 11];
        for b in 0..11 {
            for p in 0..6 {
                for j in 0..3 {
                    db[b][p][j] = (0..6).map(|q| dm[p][q] * bm[b][q][j]).sum();
                }
            }
        }
        for a in 0..11 {
            let sga = [0, 1, 2].map(|l| (0..3).map(|m| sm[l][m] * g[a][m]).sum::<f64>());
            for b in 0..11 {
                let geo = (0..3).map(|l| sga[l] * g[b][l]).sum::<f64>() * dv;
                for i in 0..3 {
                    let row = (a * 3 + i) * ND + b * 3;
                    for j in 0..3 {
                        let mat: f64 = (0..6).map(|p| bm[a][p][i] * db[b][p][j]).sum();
                        k[row + j] += mat * dv + if i == j { geo } else { 0.0 };
                    }
                }
            }
        }
    }
    let mut fc = [0.0; 24];
    let mut la = [0.0; 9];
    let mut kc = Vec::new();
    let mut l = Vec::new();
    if want_k {
        // static condensation of the incompatible modes
        let mut kaa = vec![0.0; 81];
        for p in 0..9 {
            for q in 0..9 {
                kaa[p * 9 + q] = k[(24 + p) * ND + 24 + q];
            }
        }
        let kinv = dense_inverse(&kaa, 9);
        if kinv.iter().any(|v| !v.is_finite()) {
            return None;
        }
        l = vec![0.0; 9 * 24];
        for p in 0..9 {
            for c in 0..24 {
                l[p * 24 + c] = (0..9).map(|q| kinv[p * 9 + q] * k[(24 + q) * ND + c]).sum();
            }
            la[p] = (0..9).map(|q| kinv[p * 9 + q] * f[24 + q]).sum();
        }
        kc = vec![0.0; 576];
        for r in 0..24 {
            fc[r] = f[r] - (0..9).map(|p| k[r * ND + 24 + p] * la[p]).sum::<f64>();
            for c in 0..24 {
                kc[r * 24 + c] = k[r * ND + c] - (0..9).map(|p| k[r * ND + 24 + p] * l[p * 24 + c]).sum::<f64>();
            }
        }
    } else {
        fc.copy_from_slice(&f[..24]);
    }
    Some(ElemState { fc, kc, l, la, cauchy, stretch })
}

/// A pressurised face: mesh face index, pressure [Pa] (positive pushes into the surface) and
/// the sign that makes the node order's normal point outward.
struct PFace {
    face: usize,
    p: f64,
    sign: f64,
}

fn skew(v: [f64; 3]) -> M3 {
    [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
}

/// Follower-pressure nodal forces on a quad with current corners `q` and, if asked, the
/// symmetric part of their derivative ∂f/∂x (12 × 12, row-major by node-major dofs).
fn follower(q: &[[f64; 3]; 4], p: f64, want_k: bool) -> ([f64; 12], Option<[f64; 144]>) {
    let mut f = [0.0; 12];
    let mut k = [0.0; 144];
    for (a, b) in [(-GP, -GP), (GP, -GP), (GP, GP), (-GP, GP)] {
        let nn = [(1.0 - a) * (1.0 - b) / 4.0, (1.0 + a) * (1.0 - b) / 4.0, (1.0 + a) * (1.0 + b) / 4.0, (1.0 - a) * (1.0 + b) / 4.0];
        let da = [-(1.0 - b) / 4.0, (1.0 - b) / 4.0, (1.0 + b) / 4.0, -(1.0 + b) / 4.0];
        let db = [-(1.0 - a) / 4.0, -(1.0 + a) / 4.0, (1.0 + a) / 4.0, (1.0 - a) / 4.0];
        let mut ta = [0.0; 3];
        let mut tb = [0.0; 3];
        for c in 0..4 {
            for i in 0..3 {
                ta[i] += q[c][i] * da[c];
                tb[i] += q[c][i] * db[c];
            }
        }
        let n = [ta[1] * tb[2] - ta[2] * tb[1], ta[2] * tb[0] - ta[0] * tb[2], ta[0] * tb[1] - ta[1] * tb[0]];
        for c in 0..4 {
            for i in 0..3 {
                f[c * 3 + i] -= p * nn[c] * n[i];
            }
        }
        if want_k {
            let (sa, sb) = (skew(ta), skew(tb));
            for c in 0..4 {
                for e in 0..4 {
                    for i in 0..3 {
                        for j in 0..3 {
                            k[(c * 3 + i) * 12 + e * 3 + j] -= p * nn[c] * (-da[e] * sb[i][j] + db[e] * sa[i][j]);
                        }
                    }
                }
            }
        }
    }
    if !want_k {
        return (f, None);
    }
    let mut ks = [0.0; 144];
    for r in 0..12 {
        for c in 0..12 {
            ks[r * 12 + c] = 0.5 * (k[r * 12 + c] + k[c * 12 + r]);
        }
    }
    (f, Some(ks))
}

pub fn solve(model: &Model, mesh: &crate::mesh::Mesh, prog: Prog, res: &mut Results) -> Result<()> {
    let nn = mesh.nodes.len();
    let ne = mesh.elems.len();
    if model.contacts.iter().any(|c| c.kind != ContactKind::Bonded) {
        bail!("large deflection supports bonded contact only for now: set the other contacts to bonded or turn large deflection off");
    }
    if model.loads.iter().any(|l| matches!(l.load, Load::BoltPretension { .. })) {
        bail!("bolt pretension is not supported with large deflection yet: turn large deflection off");
    }
    let (asm, _units) = assemble_structural(model, mesh, prog.slice(0.0, 0.03))?;
    let Assembled { k: k_base, fixed, support_nodes, contact, owner, couplings } = asm;
    let n = k_base.n();
    if support_nodes.is_empty() {
        bail!("no supports defined: add a Fixed Support");
    }
    if !contact.is_empty() {
        res.warnings.push("compression-only supports are treated as fixed in large-deflection analyses".into());
    }
    if couplings.has_nonlocal(mesh) {
        res.warnings.push("springs and remote points act in their undeformed directions (small rotations) in large-deflection analyses".into());
    }
    // dead loads (forces, gravity, remote forces) and follower pressures
    let mut dead_model = model.clone();
    dead_model.loads.retain(|l| !matches!(l.load, Load::Pressure { .. }));
    let mut f_dead = external_forces(&dead_model, mesh, None)?;
    f_dead.resize(n, 0.0);
    let mut pfaces: Vec<PFace> = Vec::new();
    for it in &model.loads {
        if let Load::Pressure { faces, value_mpa } = &it.load {
            if !value_mpa.is_finite() {
                bail!("pressure #{}: value must be finite", it.id);
            }
            for fi in mesh.resolve_faces(faces)? {
                let fi = fi as usize;
                let face = &mesh.faces[fi];
                let q = face.nodes.map(|v| mesh.nodes[v as usize].map(|c| c * 1e-3));
                let (here, _) = crate::mesh::quad_shares(&q);
                let (want, _) = face_shares(mesh, fi);
                let d: f64 = (0..4).map(|c| (0..3).map(|i| here[c][i] * want[c][i]).sum::<f64>()).sum();
                pfaces.push(PFace { face: fi, p: value_mpa * 1e6, sign: if d >= 0.0 { 1.0 } else { -1.0 } });
            }
        }
    }
    let laws: Vec<Law> = mesh.materials.iter().map(Law::of).collect();
    let xref: Vec<[[f64; 3]; 8]> = (0..ne).map(|e| elem_xyz_m(mesh, e)).collect();
    let zero_fixed: Vec<Option<f64>> = fixed.iter().map(|g| g.map(|_| 0.0)).collect();
    res.info.dofs = n;
    res.info.solver = "Newton–Raphson, Total-Lagrangian hex8 + incompatible modes".into();

    let evaluate = |u: &[f64], alpha: &[[f64; 9]], want_k: bool| -> Option<Vec<ElemState>> {
        mesh.elems
            .par_iter()
            .enumerate()
            .map(|(e, en)| {
                let mut ue = [0.0; 24];
                for a in 0..8 {
                    for c in 0..3 {
                        ue[a * 3 + c] = u[en[a] as usize * 3 + c];
                    }
                }
                element(&xref[e], &ue, &alpha[e], &laws[mesh.elem_mat[e] as usize], want_k)
            })
            .collect()
    };
    let pressure = |u: &[f64], want_k: bool| -> (Vec<f64>, Vec<(usize, [f64; 144])>) {
        let mut f = vec![0.0; n];
        let mut ks = Vec::new();
        for pf in &pfaces {
            let face = &mesh.faces[pf.face];
            let q = face.nodes.map(|v| {
                let x = mesh.nodes[v as usize];
                [0, 1, 2].map(|c| x[c] * 1e-3 + u[v as usize * 3 + c])
            });
            let (fe, ke) = follower(&q, pf.p * pf.sign, want_k);
            for (a, &nd) in face.nodes.iter().enumerate() {
                for c in 0..3 {
                    f[nd as usize * 3 + c] += fe[a * 3 + c];
                }
            }
            if let Some(ke) = ke {
                ks.push((pf.face, ke));
            }
        }
        (f, ks)
    };
    let gather = |outs: &[ElemState], u: &[f64]| -> Vec<f64> {
        let mut fint = vec![0.0; n];
        for (e, o) in outs.iter().enumerate() {
            for (a, &nd) in mesh.elems[e].iter().enumerate() {
                for c in 0..3 {
                    fint[nd as usize * 3 + c] += o.fc[a * 3 + c];
                }
            }
        }
        couplings.add_internal_forces(u, &mut fint);
        fint
    };
    // residual r = λ f_ext(u) − f_int (zero on constrained and hanging dofs), its norm and scale
    let residual = |outs: &[ElemState], u: &[f64], lam: f64| -> (Vec<f64>, f64, f64) {
        let fint = gather(outs, u);
        let (fp, _) = pressure(u, false);
        let mut r: Vec<f64> = (0..n).map(|i| if fixed[i].is_some() { 0.0 } else { lam * (f_dead[i] + fp[i]) - fint[i] }).collect();
        mesh.condense_rhs(&mut r, 3);
        for (ri, g) in r.iter_mut().zip(&fixed) {
            if g.is_some() {
                *ri = 0.0;
            }
        }
        let rn = r.iter().map(|v| v * v).sum::<f64>().sqrt();
        let fext = (0..n).map(|i| (lam * (f_dead[i] + fp[i])).powi(2)).sum::<f64>().sqrt();
        let react = fint.iter().zip(&fixed).filter(|(_, g)| g.is_some()).map(|(f, _)| f * f).sum::<f64>().sqrt();
        (r, rn, fext.max(react).max(1e-12))
    };

    let nsteps = model.analysis.load_steps.clamp(1, 200);
    let dlam_nom = 1.0 / nsteps as f64;
    let mut dlam = dlam_nom;
    let mut lam = 0.0;
    let mut u = vec![0.0; n];
    let mut alpha = vec![[0.0; 9]; ne];
    let mut last: Option<Vec<ElemState>> = None;
    let mut increments = 0;
    let mut cutbacks = 0;
    let mut newton_total = 0;
    res.history.push((0.0, 0.0));
    let umax_mm = |u: &[f64]| (0..nn).map(|q| (u[q * 3].powi(2) + u[q * 3 + 1].powi(2) + u[q * 3 + 2].powi(2)).sqrt()).fold(0.0, f64::max) * 1e3;
    let mut frames: Vec<TimeFrame> = Vec::new();
    let mut stopped = None;
    let mut prev: Option<(Vec<f64>, Vec<[f64; 9]>, f64)> = None;
    let mut cached: Option<Solver> = None;
    let mut factorisations = 0;

    while lam < 1.0 - 1e-12 {
        prog.check()?;
        let target = (lam + dlam).min(1.0);
        let delta: Vec<Option<f64>> = (0..n).map(|i| fixed[i].map(|g| target * g - u[i])).collect();
        let has_delta = delta.iter().any(|d| d.is_some_and(|v| v != 0.0));
        // secant predictor from the last converged increment (fewer iterations, fewer
        // inverted trial states); fall back to the last state if it inverts an element
        let mut ut = u.clone();
        let mut at = alpha.clone();
        let mut outs = None;
        if let Some((up, ap, dl)) = &prev
            && !has_delta {
                let w = (target - lam) / dl;
                let upr: Vec<f64> = (0..n).map(|i| u[i] + w * (u[i] - up[i])).collect();
                let apr: Vec<[f64; 9]> = alpha.iter().zip(ap).map(|(a, b)| std::array::from_fn(|p| a[p] + w * (a[p] - b[p]))).collect();
                if let Some(o) = evaluate(&upr, &apr, true) {
                    ut = upr;
                    at = apr;
                    outs = Some(o);
                }
            }
        if outs.is_none() {
            outs = evaluate(&ut, &at, true);
        }
        let mut ok = false;
        let mut its = 0;
        if let Some(o) = &outs {
            let (mut r, mut rn, mut scale) = residual(o, &ut, target);
            for it in 0..30 {
                let first = it == 0 && has_delta;
                if !first && it > 0 && rn <= 1e-6 * scale {
                    ok = true;
                    break;
                }
                let o = outs.as_ref().unwrap();
                // tangent: element + follower-pressure (symmetric part) + linear couplings
                let mut kt = k_base.empty_like();
                for (e, s) in o.iter().enumerate() {
                    kt.add_element(&mesh.elems[e], &s.kc, 1.0);
                }
                for (fi, ke) in pressure(&ut, true).1 {
                    let fnodes = mesh.faces[fi].nodes;
                    for (a, &na) in fnodes.iter().enumerate() {
                        for (b, &nb) in fnodes.iter().enumerate() {
                            let mut blk = [0.0; 9];
                            for i in 0..3 {
                                for j in 0..3 {
                                    blk[i * 3 + j] = -target * ke[(a * 3 + i) * 12 + b * 3 + j];
                                }
                            }
                            kt.add_block(na as usize, nb as usize, &blk);
                        }
                    }
                }
                couplings.apply_elastic_couplings(&mut kt);
                couplings.apply_linear_interface_ties(mesh, &mut kt);
                kt.apply_dirichlet(if first { &delta } else { &zero_fixed }, &mut r);
                // linear solve: CG preconditioned by an earlier factorisation of the tangent while
                // it converges fast (the tangent changes slowly), else refactorise
                let mut du = None;
                if let Some(Solver::Direct(fac)) = &cached {
                    let t = std::time::Instant::now();
                    let got = pcg_factor(&kt, fac, &r, 1e-9, 60);
                    SOLVE_NANOS.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
                    if let Some((x, k)) = got {
                        if k > 30 {
                            cached = None;
                        }
                        du = Some(x);
                    }
                }
                let du = match du {
                    Some(x) => x,
                    None => {
                        let Ok(solver) = Solver::new(&kt) else { break };
                        factorisations += 1;
                        let mut x = vec![0.0; n];
                        solver.solve(&kt, &r, &mut x, 1e-10, &prog.check_scalar())?;
                        cached = if matches!(solver, Solver::Direct(_)) { Some(solver) } else { None };
                        x
                    }
                };
                its += 1;
                // incompatible-mode increments Δα = −(la + L Δu)
                let dalpha: Vec<[f64; 9]> = o
                    .par_iter()
                    .enumerate()
                    .map(|(e, s)| {
                        let en = &mesh.elems[e];
                        let mut d = [0.0; 9];
                        for p in 0..9 {
                            let mut v = s.la[p];
                            for a in 0..8 {
                                for c in 0..3 {
                                    v += s.l[p * 24 + a * 3 + c] * du[en[a] as usize * 3 + c];
                                }
                            }
                            d[p] = -v;
                        }
                        d
                    })
                    .collect();
                // line search: full Newton steps; on element inversion or a diverging residual
                // shorten the step towards the zero of the out-of-balance work s(η) = Δu·r(η)
                // (Crisfield). The first step of a displacement increment is taken in full.
                let s0: f64 = du.iter().zip(&r).map(|(a, b)| a * b).sum();
                let mut eta = 1.0;
                let mut accepted = false;
                for tri in 0..6 {
                    let un: Vec<f64> = ut.iter().zip(&du).map(|(a, b)| a + eta * b).collect();
                    let an: Vec<[f64; 9]> = at.iter().zip(&dalpha).map(|(a, d)| std::array::from_fn(|p| a[p] + eta * d[p])).collect();
                    if let Some(on) = evaluate(&un, &an, true) {
                        let (rn2, rnn, sc) = residual(&on, &un, target);
                        let s1: f64 = du.iter().zip(&rn2).map(|(a, b)| a * b).sum();
                        // full Newton steps converge best for large rotations even when the
                        // residual rises for an iteration; back off only on a blow-up
                        let good = first || tri == 5 || rnn <= 1e-6 * sc || (rnn.is_finite() && rnn < 1e6 * rn.max(1e-30) * (1.0 + eta));
                        if good {
                            ut = un;
                            at = an;
                            outs = Some(on);
                            r = rn2;
                            rn = rnn;
                            scale = sc;
                            accepted = true;
                            break;
                        }
                        // secant estimate of the zero of s(η), kept within [0.1, 0.9] η
                        let e2 = if (s0 - s1).abs() > 1e-300 { eta * s0 / (s0 - s1) } else { 0.5 * eta };
                        eta = e2.clamp(0.1 * eta, 0.9 * eta);
                    } else {
                        if first {
                            break;
                        }
                        eta *= 0.5;
                    }
                }
                if !accepted {
                    break;
                }
                prog.report(0.05 + 0.9 * lam + 0.9 * dlam * (it as f64 + 1.0) / 30.0, &format!("load {:.0}% (increment {}), Newton iteration {}", target * 100.0, increments + 1, it + 1))?;
            }
            if !ok && rn <= 1e-6 * scale && its > 0 {
                ok = true;
            }
        }
        newton_total += its;
        if !ok {
            cutbacks += 1;
            dlam *= 0.5;
            if dlam < dlam_nom / 256.0 {
                stopped = Some(target);
                break;
            }
            continue;
        }
        prev = Some((std::mem::replace(&mut u, ut), std::mem::replace(&mut alpha, at), target - lam));
        lam = target;
        increments += 1;
        let o = outs.unwrap();
        // frame for the load slider: deformed shape and von Mises stress at this load
        let (stress, _) = nodal_stress(mesh, &o);
        let vm: Vec<f64> = stress.iter().map(crate::dynamics::von_mises).collect();
        let disp: Vec<[f64; 3]> = (0..nn).map(|q| [u[q * 3] * 1e3, u[q * 3 + 1] * 1e3, u[q * 3 + 2] * 1e3]).collect();
        let mut fields = std::collections::BTreeMap::new();
        fields.insert(Field::VonMises, vm);
        frames.push(TimeFrame { time: lam, disp: Some(disp), temp: None, fields });
        // keep at most ~60 frames (memory on large models): drop every other older one
        if frames.len() > 60 {
            let last = frames.pop();
            let mut k = 0;
            frames.retain(|_| {
                k += 1;
                k % 2 == 0
            });
            frames.extend(last);
        }
        res.history.push((lam, umax_mm(&u)));
        last = Some(o);
        if its <= 6 && dlam < dlam_nom {
            dlam = (dlam * 2.0).min(dlam_nom);
        }
    }
    if let Some(t) = stopped {
        res.warnings.push(format!(
            "the load increment to {:.1}% did not converge even after cutting it back: the structure has buckled, snapped through or an element has turned inside out; results are shown at {:.1}% of the load (try a finer mesh, more load steps, or a displacement load)",
            t * 100.0,
            lam * 100.0
        ));
    }
    let o = match last {
        Some(o) => o,
        None => evaluate(&u, &alpha, false).ok_or_else(|| anyhow::anyhow!("the undeformed model has inverted elements"))?,
    };
    res.history_label = "max displacement [mm] vs load factor".into();
    res.history_x = "load factor".into();
    res.quantity("Load factor reached", lam, "×");
    res.quantity("Load increments", increments as f64, "");
    res.quantity("Load cut-backs", cutbacks as f64, "");
    res.quantity("Newton iterations", newton_total as f64, "");
    res.quantity("Stiffness factorisations", factorisations as f64, "");
    res.info.iterations = newton_total;
    let stretch = o.iter().map(|s| s.stretch).fold(1.0, f64::max);
    res.quantity("Max principal stretch", stretch, "×");
    if !pfaces.is_empty() && closed_surface(mesh, &pfaces) {
        let v0 = enclosed_volume(mesh, &pfaces, &vec![0.0; n]);
        let v1 = enclosed_volume(mesh, &pfaces, &u);
        res.quantity("Chamber volume", v1 * 1e9, "mm³");
        res.quantity("Chamber volume change", (v1 - v0) * 1e9, "mm³");
    }

    let (stress, _) = nodal_stress(mesh, &o);
    let vm: Vec<f64> = stress.iter().map(crate::dynamics::von_mises).collect();
    let pr: Vec<(f64, f64)> = stress.par_iter().map(crate::dynamics::principal).collect();
    let mut lim = vec![f64::INFINITY; nn];
    for (e, en) in mesh.elems.iter().enumerate() {
        let m = &mesh.materials[mesh.elem_mat[e] as usize];
        let ys = if m.hyperelastic.is_some() { m.ultimate_strength_mpa } else { m.yield_strength_mpa };
        for &nd in en {
            lim[nd as usize] = lim[nd as usize].min(ys);
        }
    }
    res.safety = Some(vm.iter().zip(&lim).map(|(v, y)| if *v > 1e-12 { (y / v).min(15.0) } else { 15.0 }).collect());
    res.s1 = Some(pr.iter().map(|p| p.0).collect());
    res.s3 = Some(pr.iter().map(|p| p.1).collect());
    res.vm = Some(vm);
    res.stress = Some(stress);
    let fint = gather(&o, &u);
    let (fp, _) = pressure(&u, false);
    for (id, label, _) in &support_nodes {
        let mut r = [0.0; 3];
        for dof in 0..n {
            if owner[dof] == *id && fixed[dof].is_some() {
                r[dof % 3] += fint[dof] - lam * (f_dead[dof] + fp[dof]);
            }
        }
        res.reactions.push(Reaction { load_id: *id, label: label.clone(), value: r.map(float) });
    }
    res.disp = Some((0..nn).map(|q| [u[q * 3] * 1e3, u[q * 3 + 1] * 1e3, u[q * 3 + 2] * 1e3]).collect());
    if frames.len() > 1 {
        res.frames = frames;
        res.frame_label = "Load ×".into();
    }
    res.true_scale = true;
    res.note = format!("large deflection, true scale, at {:.0}% load", lam * 100.0);
    prog.report(1.0, "done")?;
    Ok(())
}

/// Conjugate gradients on `a x = b` preconditioned by a Cholesky factor of a nearby matrix.
/// None if it does not converge in `maxit` iterations (or meets a non-positive curvature).
fn pcg_factor(a: &NodeSparse, f: &Factor, b: &[f64], tol: f64, maxit: usize) -> Option<(Vec<f64>, usize)> {
    let n = b.len();
    let bn = dotp(b, b).sqrt();
    if bn == 0.0 {
        return Some((vec![0.0; n], 0));
    }
    let mut x = f.solve(b);
    let mut q = vec![0.0; n];
    a.matvec(&x, &mut q);
    let mut r: Vec<f64> = b.iter().zip(&q).map(|(b, q)| b - q).collect();
    if dotp(&r, &r).sqrt() <= tol * bn {
        return Some((x, 0));
    }
    let mut z = f.solve(&r);
    let mut p = z.clone();
    let mut rz = dotp(&r, &z);
    for k in 1..=maxit {
        a.matvec(&p, &mut q);
        let pq = dotp(&p, &q);
        if !(pq > 0.0) {
            return None;
        }
        let al = rz / pq;
        for i in 0..n {
            x[i] += al * p[i];
            r[i] -= al * q[i];
        }
        if dotp(&r, &r).sqrt() <= tol * bn {
            return Some((x, k));
        }
        z = f.solve(&r);
        let rz2 = dotp(&r, &z);
        let beta = rz2 / rz;
        rz = rz2;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
    }
    None
}

/// Nodal Cauchy stress [MPa] (element averages, averaged at the nodes) and node counts.
fn nodal_stress(mesh: &crate::mesh::Mesh, o: &[ElemState]) -> (Vec<[f64; 6]>, Vec<u32>) {
    let nn = mesh.nodes.len();
    let mut acc = vec![[0.0f64; 6]; nn];
    let mut cnt = vec![0u32; nn];
    for (e, en) in mesh.elems.iter().enumerate() {
        for &nd in en {
            for q in 0..6 {
                acc[nd as usize][q] += o[e].cauchy[q] * 1e-6;
            }
            cnt[nd as usize] += 1;
        }
    }
    (acc.iter().zip(&cnt).map(|(s, &c)| s.map(|v| v / c.max(1) as f64)).collect(), cnt)
}

/// Whether the pressurised faces form a closed surface (every edge shared by two of them).
fn closed_surface(mesh: &crate::mesh::Mesh, pf: &[PFace]) -> bool {
    let mut edges: std::collections::HashMap<(u32, u32), u32> = std::collections::HashMap::new();
    for f in pf {
        let nd = mesh.faces[f.face].nodes;
        for k in 0..4 {
            let (a, b) = (nd[k], nd[(k + 1) % 4]);
            *edges.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    edges.values().all(|&c| c == 2)
}

/// Volume enclosed by a closed pressurised surface (divergence theorem, ⅓ ∮ x·n dA) [m³].
fn enclosed_volume(mesh: &crate::mesh::Mesh, pf: &[PFace], u: &[f64]) -> f64 {
    let mut v = 0.0;
    for f in pf {
        let face = &mesh.faces[f.face];
        let q = face.nodes.map(|nd| {
            let x = mesh.nodes[nd as usize];
            [0, 1, 2].map(|c| x[c] * 1e-3 + u[nd as usize * 3 + c])
        });
        let (sh, _) = crate::mesh::quad_shares(&q);
        for c in 0..4 {
            v += f.sign * (0..3).map(|i| q[c][i] * sh[c][i]).sum::<f64>() / 3.0;
        }
    }
    // the chamber is on the side the pressure pushes into: inward of the pressurised surface
    -v
}

#[cfg(test)]
mod tests {
    use super::*;

    fn green_to_c(e: &[f64; 6]) -> M3 {
        // engineering shears in the strain vector
        [[1.0 + 2.0 * e[0], e[3], e[5]], [e[3], 1.0 + 2.0 * e[1], e[4]], [e[5], e[4], 1.0 + 2.0 * e[2]]]
    }

    #[test]
    fn tangent_matches_finite_difference() {
        let law = Law { c10: 0.3e6, c01: 0.05e6, c20: 0.02e6, c30: 0.004e6, kappa: 40e6 };
        let e0 = [0.12, -0.05, 0.08, 0.06, -0.03, 0.04];
        let (_, t) = law.stress_tangent(&green_to_c(&e0));
        for q in 0..6 {
            let h = 1e-6;
            let mut ep = e0;
            let mut em = e0;
            ep[q] += h;
            em[q] -= h;
            let (sp, _) = law.stress_tangent(&green_to_c(&ep));
            let (sm, _) = law.stress_tangent(&green_to_c(&em));
            for p in 0..6 {
                let fd = (sp[p] - sm[p]) / (2.0 * h);
                assert!((fd - t[p][q]).abs() <= 1e-5 * t[0][0].abs(), "dS{p}/dE{q}: fd {fd} vs {}", t[p][q]);
            }
        }
    }

    #[test]
    fn small_strain_is_linear_elastic() {
        let mut m = crate::material::library()[0].clone();
        m.poisson_ratio = 0.3;
        let law = Law::of(&m);
        let (_, t) = law.stress_tangent(&green_to_c(&[0.0; 6]));
        let e = m.youngs_modulus_gpa * 1e9;
        let lam = e * 0.3 / (1.3 * 0.4);
        let mu = e / 2.6;
        assert!((t[0][0] - (lam + 2.0 * mu)).abs() < 1e-9 * e);
        assert!((t[0][1] - lam).abs() < 1e-9 * e);
        assert!((t[3][3] - mu).abs() < 1e-9 * e);
    }

    #[test]
    fn element_force_is_gradient_of_tangent() {
        let law = Law { c10: 0.4e6, c01: 0.1e6, c20: 0.0, c30: 0.0, kappa: 20e6 };
        let x: [[f64; 3]; 8] = std::array::from_fn(|i| {
            let s = sgn(i);
            [s[0] * 0.5e-3 + 0.05e-3 * s[1] * s[2], s[1] * 0.6e-3, s[2] * 0.45e-3 + 0.03e-3 * s[0]]
        });
        let ue: [f64; 24] = std::array::from_fn(|i| 1e-4 * ((i * 7 % 11) as f64 - 5.0) / 5.0);
        let alpha = [0.0; 9];
        let s0 = element(&x, &ue, &alpha, &law, true).unwrap();
        // condensed tangent vs finite differences of the condensed force, with α re-equilibrated
        let relax = |u: &[f64; 24]| {
            let mut a = [0.0; 9];
            for _ in 0..30 {
                let s = element(&x, u, &a, &law, true).unwrap();
                for p in 0..9 {
                    a[p] -= s.la[p];
                }
            }
            element(&x, u, &a, &law, true).unwrap()
        };
        let _ = s0;
        let base = relax(&ue);
        for c in [0, 5, 13, 22] {
            let h = 1e-9;
            let mut up = ue;
            let mut um = ue;
            up[c] += h;
            um[c] -= h;
            let fp = relax(&up).fc;
            let fm = relax(&um).fc;
            let kmax = base.kc.iter().map(|v| v.abs()).fold(0.0, f64::max);
            for r in 0..24 {
                let fd = (fp[r] - fm[r]) / (2.0 * h);
                assert!((fd - base.kc[r * 24 + c]).abs() <= 1e-4 * kmax, "K[{r}][{c}]: fd {fd} vs {}", base.kc[r * 24 + c]);
            }
        }
    }

    #[test]
    fn follower_tangent_matches_finite_difference() {
        let q = [[0.0, 0.0, 0.0], [1.1, 0.1, 0.05], [1.0, 0.9, 0.2], [-0.1, 1.0, -0.1]];
        let p = 2.0;
        // full (unsymmetrised) derivative via finite differences; compare the symmetric part
        let (_, ks) = follower(&q, p, true);
        let ks = ks.unwrap();
        let mut kfd = [0.0; 144];
        for e in 0..4 {
            for j in 0..3 {
                let h = 1e-6;
                let mut qp = q;
                let mut qm = q;
                qp[e][j] += h;
                qm[e][j] -= h;
                let (fp, _) = follower(&qp, p, false);
                let (fm, _) = follower(&qm, p, false);
                for r in 0..12 {
                    kfd[r * 12 + e * 3 + j] = (fp[r] - fm[r]) / (2.0 * h);
                }
            }
        }
        for r in 0..12 {
            for c in 0..12 {
                let sym = 0.5 * (kfd[r * 12 + c] + kfd[c * 12 + r]);
                assert!((sym - ks[r * 12 + c]).abs() < 1e-6, "Kp[{r}][{c}] {sym} vs {}", ks[r * 12 + c]);
            }
        }
    }
}
