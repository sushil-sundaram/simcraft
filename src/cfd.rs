//! Steady incompressible flow (Navier–Stokes) on the voxel grid, with optional conjugate heat
//! transfer, Boussinesq buoyancy and the LVEL turbulence model.
//!
//! Flow, default: SIMPLE (Patankar) — implicit under-relaxed momentum, Rhie–Chow face velocities, pressure
//! correction (preconditioned by a periodically refreshed factor / multigrid); no time-step limit. Fallback (and `cfd_scheme = projection`) for flows that do not
//! settle: cell-centred velocities with face normal velocities, pseudo-time projection (Chorin):
//! explicit advection (conservative, hybrid central/upwind by cell Péclet number) and diffusion
//! with a variable effective viscosity, interpolation to faces, pressure Poisson (direct or
//! warm-started PCG), face correction; marched until the velocity stops changing.
//!
//! Energy (conjugate_heat_transfer): steady advection–diffusion of temperature over every cell —
//! fluid and solid — with harmonic-mean conductances at every face (so solid/fluid interfaces are
//! coupled), Patankar's hybrid scheme for advection, heat sources in solids and thermal loads on
//! boundary faces; solved implicitly (BiCGSTAB) every few flow iterations so buoyancy
//! (ρ ≈ ρ₀[1 − β(T − T₀)]) and the flow stay coupled.
//!
//! Turbulence (LVEL, Agonafer et al. 1996): ν_eff/ν = dy⁺/du⁺ from Spalding's law of the wall,
//! with the local speed and the distance to the nearest wall; k_eff = k + ρc_p ν_t / Pr_t.
//!
//! Boundaries: no-slip walls (default on solids and enclosure walls), moving walls, free-slip
//! (Symmetry), velocity inlets (with temperature), pressure outlets.

use crate::fem::Prog;
use crate::mesh::{Mesh, REGION_ENCLOSURE};
use crate::model::*;
use crate::results::*;
use crate::sparse::*;
use anyhow::{Result, bail};
use rayon::prelude::*;
use std::collections::HashMap;

const KAPPA: f64 = 0.41;
const E_WALL: f64 = 8.6;
const PR_T: f64 = 0.9;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Bc {
    Fluid(usize),
    Wall,
    Moving([f64; 3]),
    Slip,
    /// inflow speed [m/s], inflow temperature [°C]
    Inlet(f64, f64),
    Outlet(f64),
}

// ---------------------------------------------------------------- k-ω SST (Menter 2003)

const SST_BSTAR: f64 = 0.09;
const SST_A1: f64 = 0.31;
// inner (k-ω) and outer (k-ε) constant sets: σk, σω, β, γ
const SST_1: (f64, f64, f64, f64) = (0.85, 0.5, 0.075, 5.0 / 9.0);
const SST_2: (f64, f64, f64, f64) = (1.0, 0.856, 0.0828, 0.44);

/// k-ω SST state on the fluid cells.
struct Sst {
    k: Vec<f64>,
    w: Vec<f64>,
    k_old: Vec<f64>,
    w_old: Vec<f64>,
    k_in: f64,
    w_in: f64,
}

/// One relaxed update of k and ω (Menter SST with automatic wall treatment: ω in wall cells from
/// the viscous / log-layer blend, wall shear from Spalding's law), then ν_eff = ν + ν_t.
#[allow(clippy::too_many_arguments)]
fn sst_update(
    sst: &mut Sst,
    nb: &[[Bc; 6]],
    uc: &[[f64; 3]],
    uf: &[[f64; 6]],
    wall_dist: &[f64],
    nu: f64,
    h: f64,
    dt: Option<f64>,
    ptr: &[usize],
    adj: &[u32],
    nu_eff: &mut [f64],
    nu_wall: &mut [f64],
) -> Result<usize> {
    let nf = uc.len();
    let (af, vol) = (h * h, h * h * h);
    // velocity gradient ∂u_c/∂x_a from face values
    let face_u = |i: usize, d: usize, c: usize| -> f64 {
        let a = d / 2;
        match nb[i][d] {
            Bc::Fluid(j) => 0.5 * (uc[i][c] + uc[j][c]),
            Bc::Wall => 0.0,
            Bc::Moving(v) => if c == a { 0.0 } else { v[c] },
            Bc::Slip => if c == a { 0.0 } else { uc[i][c] },
            Bc::Inlet(v, _) => if c == a { if d % 2 == 1 { -v } else { v } } else { 0.0 },
            Bc::Outlet(_) => uc[i][c],
        }
    };
    let s2: Vec<f64> = (0..nf)
        .into_par_iter()
        .map(|i| {
            let mut g = [[0.0; 3]; 3];
            for c in 0..3 {
                for a in 0..3 {
                    g[c][a] = (face_u(i, 2 * a + 1, c) - face_u(i, 2 * a, c)) / h;
                }
            }
            let mut ss = 0.0;
            for c in 0..3 {
                for a in 0..3 {
                    let sij = 0.5 * (g[c][a] + g[a][c]);
                    ss += 2.0 * sij * sij;
                }
            }
            ss
        })
        .collect();
    let grad = |phi: &[f64], inlet: f64| -> Vec<[f64; 3]> {
        (0..nf)
            .map(|i| {
                let fv = |d: usize| match nb[i][d] {
                    Bc::Fluid(j) => 0.5 * (phi[i] + phi[j]),
                    Bc::Inlet(..) => inlet,
                    _ => phi[i],
                };
                [(fv(1) - fv(0)) / h, (fv(3) - fv(2)) / h, (fv(5) - fv(4)) / h]
            })
            .collect()
    };
    let gk = grad(&sst.k, sst.k_in);
    let gw = grad(&sst.w, sst.w_in);
    // blending functions and eddy viscosity
    let mut f1 = vec![0.0; nf];
    let mut nut = vec![0.0; nf];
    for i in 0..nf {
        let (k, w, y) = (sst.k[i].max(1e-14), sst.w[i].max(1e-12), wall_dist[i].max(1e-9));
        let kw = gk[i][0] * gw[i][0] + gk[i][1] * gw[i][1] + gk[i][2] * gw[i][2];
        let cd = (2.0 * SST_2.1 / w * kw).max(1e-10);
        let a = (k.sqrt() / (SST_BSTAR * w * y)).max(500.0 * nu / (y * y * w));
        let arg1 = a.min(4.0 * SST_2.1 * k / (cd * y * y));
        f1[i] = (arg1.powi(4)).tanh();
        let arg2 = (2.0 * k.sqrt() / (SST_BSTAR * w * y)).max(500.0 * nu / (y * y * w));
        let f2 = (arg2 * arg2).tanh();
        nut[i] = SST_A1 * k / (SST_A1 * w).max(s2[i].sqrt() * f2);
    }
    // wall cells: ω from the viscous / log-law blend at the first cell centre (y = h/2); wall
    // shear from Spalding's law (the same secant viscosity LVEL uses)
    let mut w_fix: Vec<Option<f64>> = vec![None; nf];
    let mut pk_wall: Vec<Option<f64>> = vec![None; nf];
    for i in 0..nf {
        if !(0..6).any(|d| matches!(nb[i][d], Bc::Wall | Bc::Moving(_))) {
            continue;
        }
        let sp = (uc[i][0].powi(2) + uc[i][1].powi(2) + uc[i][2].powi(2)).sqrt();
        let y = 0.5 * h;
        let re = sp * y / nu;
        let (_, secant) = lvel_law(re);
        nu_wall[i] = nu * secant;
        let up = (re / secant).max(1e-12).sqrt();
        let utau = if re > 1e-9 { sp / up } else { 0.0 };
        let w_vis = 6.0 * nu / (SST_1.2 * y * y);
        let w_log = utau / (SST_BSTAR.sqrt() * KAPPA * y);
        w_fix[i] = Some((w_vis * w_vis + w_log * w_log).sqrt());
        // wall-function production u_τ³/(κy) (the half-cell velocity difference to the wall
        // badly overestimates the log-layer shear)
        pk_wall[i] = Some(utau.powi(3) / (KAPPA * y));
    }
    let blend = |f: f64, a: f64, b: f64| f * a + (1.0 - f) * b;
    let alpha = 0.7;
    let mut its = 0;
    for eq in 0..2 {
        let mut val = vec![0.0f64; adj.len()];
        let mut b = vec![0.0f64; nf];
        let phi = if eq == 0 { sst.k.clone() } else { sst.w.clone() };
        let inlet = if eq == 0 { sst.k_in } else { sst.w_in };
        for i in 0..nf {
            let row = &adj[ptr[i]..ptr[i + 1]];
            let di = ptr[i] + row.binary_search(&(i as u32)).unwrap();
            let sig_i = if eq == 0 { blend(f1[i], SST_1.0, SST_2.0) } else { blend(f1[i], SST_1.1, SST_2.1) };
            for d in 0..6 {
                let out = if d % 2 == 1 { 1.0 } else { -1.0 };
                let fl = uf[i][d] * out * af;
                match nb[i][d] {
                    Bc::Fluid(j) => {
                        let sig_j = if eq == 0 { blend(f1[j], SST_1.0, SST_2.0) } else { blend(f1[j], SST_1.1, SST_2.1) };
                        let gam = nu + 0.5 * (sig_i * nut[i] + sig_j * nut[j]);
                        let dd = gam * af / h;
                        // upwind convection plus the full diffusion (bounded k, ω)
                        let anb = (-fl).max(0.0) + dd;
                        val[di] += anb + fl;
                        val[ptr[i] + row.binary_search(&(j as u32)).unwrap()] -= anb;
                    }
                    Bc::Inlet(..) => {
                        let dd = (nu + sig_i * nut[i]) * af / (h / 2.0);
                        let anb = (-fl).max(dd - fl / 2.0).max(0.0);
                        val[di] += anb + fl;
                        b[i] += anb * inlet;
                    }
                    Bc::Outlet(_) => val[di] += fl.max(0.0),
                    _ => {}
                }
            }
            let (k, w) = (sst.k[i].max(1e-14), sst.w[i].max(1e-12));
            let pk = pk_wall[i].unwrap_or_else(|| (nut[i] * s2[i]).min(10.0 * SST_BSTAR * k * w));
            if eq == 0 {
                b[i] += pk * vol;
                val[di] += SST_BSTAR * w * vol;
            } else {
                let gam = blend(f1[i], SST_1.3, SST_2.3);
                let beta = blend(f1[i], SST_1.2, SST_2.2);
                b[i] += gam * pk / nut[i].max(1e-14) * vol;
                val[di] += beta * w * vol;
                let cd = 2.0 * (1.0 - f1[i]) * SST_2.1 / w * (gk[i][0] * gw[i][0] + gk[i][1] * gw[i][1] + gk[i][2] * gw[i][2]);
                if cd > 0.0 {
                    b[i] += cd * vol;
                } else {
                    val[di] += -cd / w * vol;
                }
            }
            if let Some(dt) = dt {
                let old = if eq == 0 { sst.k_old[i] } else { sst.w_old[i] };
                val[di] += vol / dt;
                b[i] += vol / dt * old;
            }
            let ap = val[di].max(1e-300) / alpha;
            b[i] += (1.0 - alpha) * ap * phi[i];
            val[di] = ap;
            if eq == 1
                && let Some(wf) = w_fix[i] {
                    val[di] += 1e30;
                    b[i] += 1e30 * wf;
                }
        }
        let mut x = phi.clone();
        its += bicgstab_reduce(ptr, adj, &val, &b, &mut x, 0.1, 50)?;
        for v in x.iter_mut() {
            *v = if v.is_finite() { *v } else { 0.0 };
        }
        if eq == 0 {
            sst.k = x.into_iter().map(|v| v.max(1e-14)).collect();
        } else {
            let wmin = 1e-6 * sst.w_in.max(1e-6);
            sst.w = x.into_iter().map(|v| v.max(wmin)).collect();
        }
    }
    for i in 0..nf {
        let (k, w) = (sst.k[i], sst.w[i]);
        let y = wall_dist[i].max(1e-9);
        let arg2 = (2.0 * k.sqrt() / (SST_BSTAR * w * y)).max(500.0 * nu / (y * y * w));
        let f2 = (arg2 * arg2).tanh();
        let nt = SST_A1 * k / (SST_A1 * w).max(s2[i].sqrt() * f2);
        nu_eff[i] = nu + nt.clamp(0.0, 1e5 * nu);
    }
    Ok(its)
}

/// Fan curve: static pressure [Pa] against flow [m³/h], falling.
#[derive(Clone, Debug)]
pub struct FanCurve {
    pts: Vec<[f64; 2]>,
}

impl FanCurve {
    pub fn new(curve: &[[f64; 2]]) -> Result<FanCurve> {
        let mut pts: Vec<[f64; 2]> = curve.to_vec();
        if pts.len() < 2 || pts.iter().any(|p| !p[0].is_finite() || !p[1].is_finite() || p[0] < 0.0) {
            bail!("a fan curve needs at least two points [flow m³/h, pressure Pa] with flow ≥ 0");
        }
        pts.sort_by(|a, b| a[0].total_cmp(&b[0]));
        if pts.windows(2).any(|w| w[1][1] > w[0][1] + 1e-9 || w[1][0] <= w[0][0]) {
            bail!("the fan curve must fall: pressure decreasing as the flow rises");
        }
        Ok(FanCurve { pts })
    }
    /// Pressure rise [Pa] at `q` [m³/h] (linear, extrapolated past free delivery).
    pub fn pressure(&self, q: f64) -> f64 {
        let p = &self.pts;
        let seg = p.windows(2).find(|w| q <= w[1][0]).unwrap_or(&p[p.len() - 2..]);
        let (a, b) = (seg[0], seg[1]);
        if q <= p[0][0] {
            return p[0][1];
        }
        a[1] + (b[1] - a[1]) * (q - a[0]) / (b[0] - a[0])
    }
    /// Flow [m³/h] the fan delivers against `dp` [Pa] (0 above shut-off).
    pub fn flow(&self, dp: f64) -> f64 {
        let p = &self.pts;
        if dp >= p[0][1] {
            return p[0][0];
        }
        let seg = p.windows(2).find(|w| dp >= w[1][1]).unwrap_or(&p[p.len() - 2..]);
        let (a, b) = (seg[0], seg[1]);
        if (a[1] - b[1]).abs() < 1e-12 {
            return b[0];
        }
        (a[0] + (b[0] - a[0]) * (a[1] - dp) / (a[1] - b[1])).max(0.0)
    }
    pub fn free_delivery(&self) -> f64 {
        self.flow(0.0)
    }
    pub fn points(&self) -> &[[f64; 2]] {
        &self.pts
    }
}

/// Loss coefficient ζ of a thin perforated plate with open-area ratio `f` (Idelchik, diagram 8-1:
/// ζ = (0.707 (1 − f)^0.375 + 1 − f)² / f², referred to the approach velocity).
pub fn grille_zeta(f: f64) -> f64 {
    (0.707 * (1.0 - f).powf(0.375) + 1.0 - f).powi(2) / (f * f)
}

/// A flow component made of cells: porous medium, grille or internal fan.
struct FlowPart {
    id: u32,
    label: String,
    name: String,
    elems: Vec<usize>,
    /// Darcy ν/K [1/s] and Forchheimer C₂ [1/m].
    nuk: f64,
    c2: f64,
    /// Main axis (thinnest dimension for grilles and fans) and the thickness along it [m].
    axis: usize,
    thick: f64,
    fan: Option<(FanCurve, [f64; 3])>,
    zeta: Option<f64>,
}

/// LVEL: effective-to-molecular viscosity ratio from Spalding's law, given Re_L = |u| L / ν.
pub fn lvel_ratio(re_l: f64) -> f64 {
    lvel_law(re_l).0
}

/// Spalding's law at Re_L = |u| L / ν: (local ratio dy⁺/du⁺ for the bulk, wall-function secant
/// ratio y⁺/u⁺ for the shear between a wall and the first cell centre).
pub fn lvel_law(re_l: f64) -> (f64, f64) {
    if re_l <= 1e-9 {
        return (1.0, 1.0);
    }
    let spalding = |up: f64| {
        let k = KAPPA * up;
        up + ((k).exp() - 1.0 - k - k * k / 2.0 - k * k * k / 6.0) / E_WALL
    };
    let dyp = |up: f64| {
        let k = KAPPA * up;
        1.0 + KAPPA * ((k).exp() - 1.0 - k - k * k / 2.0) / E_WALL
    };
    // solve u⁺·y⁺(u⁺) = Re_L (monotonic) by Newton from a laminar/log guess
    let mut up = re_l.sqrt().min((re_l.max(1.0)).ln() / KAPPA + 5.0).max(1e-6);
    for _ in 0..60 {
        let f = up * spalding(up) - re_l;
        let df = spalding(up) + up * dyp(up);
        let step = f / df;
        up = (up - step).max(up * 0.2);
        if step.abs() < 1e-10 * up {
            break;
        }
    }
    (dyp(up), (re_l / (up * up)).max(1.0))
}

/// Jacobi-preconditioned BiCGSTAB on a CSR matrix, restarted on breakdown. Returns iterations.
fn bicgstab(ptr: &[usize], col: &[u32], val: &[f64], b: &[f64], x: &mut [f64], tol: f64, max_it: usize) -> Result<usize> {
    let mut total = 0;
    for _ in 0..8 {
        match bicgstab_once(ptr, col, val, b, x, tol, max_it, false) {
            Ok((it, true)) => return Ok(total + it),
            Ok((it, false)) => total += it, // breakdown: restart from the current iterate
            Err(e) => return Err(e),
        }
    }
    bail!("energy equation did not converge (BiCGSTAB kept breaking down)")
}

/// One BiCGSTAB cycle: (iterations, converged). `false` = breakdown, x holds the best iterate.
fn bicgstab_once(ptr: &[usize], col: &[u32], val: &[f64], b: &[f64], x: &mut [f64], tol: f64, max_it: usize, loose: bool) -> Result<(usize, bool)> {
    let n = b.len();
    let dinv: Vec<f64> = (0..n)
        .map(|i| {
            let d = (ptr[i]..ptr[i + 1]).find(|&k| col[k] as usize == i).map(|k| val[k]).unwrap_or(1.0);
            if d.abs() > 0.0 { 1.0 / d } else { 1.0 }
        })
        .collect();
    let mv = |v: &[f64], out: &mut [f64]| {
        out.par_iter_mut().enumerate().for_each(|(i, o)| {
            let mut s = 0.0;
            for k in ptr[i]..ptr[i + 1] {
                s += val[k] * v[col[k] as usize];
            }
            *o = s;
        });
    };
    let dot = |a: &[f64], b: &[f64]| a.par_iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let bn = dot(b, b).sqrt().max(1e-300);
    let mut r = vec![0.0; n];
    mv(x, &mut r);
    r.par_iter_mut().zip(b).for_each(|(r, b)| *r = b - *r);
    if dot(&r, &r).sqrt() / bn < tol {
        return Ok((0, true));
    }
    let r0 = r.clone();
    let (mut rho, mut alpha, mut omega) = (1.0f64, 1.0f64, 1.0f64);
    let mut v = vec![0.0; n];
    let mut p = vec![0.0; n];
    let mut y = vec![0.0; n];
    let mut s = vec![0.0; n];
    let mut z = vec![0.0; n];
    let mut t = vec![0.0; n];
    for it in 1..=max_it {
        let rho1 = dot(&r0, &r);
        if rho1.abs() < 1e-30 * dot(&r0, &r0) {
            return Ok((it, false));
        }
        let beta = (rho1 / rho) * (alpha / omega);
        rho = rho1;
        p.par_iter_mut().enumerate().for_each(|(i, pi)| *pi = r[i] + beta * (*pi - omega * v[i]));
        y.par_iter_mut().enumerate().for_each(|(i, yi)| *yi = p[i] * dinv[i]);
        mv(&y, &mut v);
        let r0v = dot(&r0, &v);
        if r0v.abs() < 1e-300 {
            return Ok((it, false));
        }
        alpha = rho / r0v;
        s.par_iter_mut().enumerate().for_each(|(i, si)| *si = r[i] - alpha * v[i]);
        if dot(&s, &s).sqrt() / bn < tol {
            x.par_iter_mut().enumerate().for_each(|(i, xi)| *xi += alpha * y[i]);
            return Ok((it, true));
        }
        z.par_iter_mut().enumerate().for_each(|(i, zi)| *zi = s[i] * dinv[i]);
        mv(&z, &mut t);
        let tt = dot(&t, &t);
        omega = if tt > 0.0 { dot(&t, &s) / tt } else { 0.0 };
        x.par_iter_mut().enumerate().for_each(|(i, xi)| *xi += alpha * y[i] + omega * z[i]);
        r.par_iter_mut().enumerate().for_each(|(i, ri)| *ri = s[i] - omega * t[i]);
        let rn = dot(&r, &r).sqrt() / bn;
        if !rn.is_finite() {
            bail!("BiCGSTAB diverged");
        }
        if rn < tol {
            return Ok((it, true));
        }
        if omega == 0.0 {
            return Ok((it, false));
        }
    }
    if loose {
        return Ok((max_it, true));
    }
    bail!("energy equation did not converge")
}

/// Inexact BiCGSTAB for the momentum equations of SIMPLE: reduce the residual of the current
/// iterate by `reduce` (at most `max_it` iterations; outer iterations fix the rest).
fn bicgstab_reduce(ptr: &[usize], col: &[u32], val: &[f64], b: &[f64], x: &mut [f64], reduce: f64, max_it: usize) -> Result<usize> {
    let r0: f64 = (0..b.len())
        .into_par_iter()
        .map(|i| {
            let mut s = b[i];
            for k in ptr[i]..ptr[i + 1] {
                s -= val[k] * x[col[k] as usize];
            }
            s * s
        })
        .sum::<f64>()
        .sqrt();
    let bn = b.par_iter().map(|v| v * v).sum::<f64>().sqrt();
    if r0 == 0.0 || bn == 0.0 {
        return Ok(0);
    }
    let mut total = 0;
    for _ in 0..3 {
        let (it, ok) = bicgstab_once(ptr, col, val, b, x, reduce * r0 / bn, max_it, true)?;
        total += it;
        if ok {
            break;
        }
    }
    Ok(total)
}

/// Preconditioned CG to `tol` relative to the initial residual (best effort after `max_it`).
fn pcg_prec(a: &NodeSparse, b: &[f64], x: &mut [f64], tol: f64, max_it: usize, prec: &dyn Fn(&[f64]) -> Vec<f64>) -> Result<usize> {
    let n = b.len();
    let mut r = vec![0.0; n];
    a.matvec(x, &mut r);
    r.par_iter_mut().zip(b).for_each(|(r, b)| *r = b - *r);
    let dot = |u: &[f64], v: &[f64]| u.par_iter().zip(v).map(|(p, q)| p * q).sum::<f64>();
    let r0 = dot(&r, &r).sqrt();
    if r0 == 0.0 {
        return Ok(0);
    }
    let mut z = prec(&r);
    let mut p = z.clone();
    let mut rz = dot(&r, &z);
    let mut ap = vec![0.0; n];
    for it in 1..=max_it {
        a.matvec(&p, &mut ap);
        let pap = dot(&p, &ap);
        if !(pap > 0.0) {
            return Ok(it);
        }
        let al = rz / pap;
        x.par_iter_mut().zip(&p).for_each(|(x, p)| *x += al * p);
        r.par_iter_mut().zip(&ap).for_each(|(r, q)| *r -= al * q);
        let rn = dot(&r, &r).sqrt();
        if !rn.is_finite() {
            bail!("pressure-correction solve diverged");
        }
        if rn < tol * r0 {
            return Ok(it);
        }
        z = prec(&r);
        let rz2 = dot(&r, &z);
        let beta = rz2 / rz;
        rz = rz2;
        p.par_iter_mut().zip(&z).for_each(|(p, z)| *p = z + beta * *p);
    }
    Ok(max_it)
}

/// Thermal boundary condition on an outer face of a cell.
#[derive(Clone, Copy)]
enum Tbc {
    Fixed(f64, usize),
    Flux(f64),
    Conv(f64, f64, usize),
    /// radiation to ambient: emissivity, ambient °C, load index
    Rad(f64, f64, usize),
}

/// Secant radiation coefficient εσ(T² + T∞²)(T + T∞) [W/(m²·K)] for temperatures in °C.
fn h_rad(eps: f64, t: f64, ta: f64) -> f64 {
    let (a, b) = ((t + crate::radiation::KELVIN).max(1.0), ta + crate::radiation::KELVIN);
    eps * crate::radiation::SIGMA * (a * a + b * b) * (a + b)
}

pub fn solve(model: &Model, mesh: &Mesh, prog: Prog, res: &mut Results) -> Result<()> {
    let st = &model.analysis;
    let energy = st.kind == AnalysisType::ConjugateHeatTransfer;
    let (lvel, sst_on) = match st.turbulence.as_str() {
        "laminar" => (false, false),
        "lvel" => (true, false),
        "sst" => (false, true),
        t => bail!("turbulence must be laminar, lvel or sst, not '{t}'"),
    };
    if sst_on && st.cfd_scheme == "projection" {
        bail!("k-ω SST runs with the SIMPLE scheme: set cfd_scheme to auto or simple");
    }
    let turbulent = lvel || sst_on;
    let transient = st.flow_time == "transient";
    let nsteps = st.time_steps.max(1);
    let dt = if transient { st.end_time / nsteps as f64 } else { f64::INFINITY };
    if transient && !(st.end_time > 0.0) {
        bail!("transient CFD needs an end time > 0 s");
    }
    if transient && st.cfd_scheme == "projection" {
        bail!("transient CFD uses implicit SIMPLE time stepping: set cfd_scheme to auto or simple");
    }
    let h = mesh.h * 1e-3;
    let [nx, ny, nz] = mesh.dims;
    let ncell = nx * ny * nz;
    let cid = |c: [u32; 3]| c[0] as usize + nx * (c[1] as usize + ny * c[2] as usize);
    let mut elem_of = vec![u32::MAX; ncell];
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        elem_of[cid(*c)] = e as u32;
    }
    // neighbouring element of e across direction d (None at the domain boundary)
    let neighbour = |e: usize, d: usize| -> Option<usize> {
        let c = mesh.elem_cell[e];
        let a = d / 2;
        let mut q = [c[0] as i64, c[1] as i64, c[2] as i64];
        q[a] += if d % 2 == 1 { 1 } else { -1 };
        if q[a] < 0 || q[a] as usize >= mesh.dims[a] {
            return None;
        }
        let ne = elem_of[cid([q[0] as u32, q[1] as u32, q[2] as u32])];
        (ne != u32::MAX).then_some(ne as usize)
    };
    // flow components: their (solid-body) cells carry the flow
    let mut parts: Vec<FlowPart> = Vec::new();
    for it in &model.loads {
        let (name, nuk_k, c2, zeta, fan) = match &it.load {
            Load::PorousMedium { body, permeability_m2, inertial_coeff } => {
                if permeability_m2.is_some_and(|k| !(k > 0.0)) || !(*inertial_coeff >= 0.0) {
                    bail!("porous medium #{}: permeability must be > 0 and the inertial coefficient ≥ 0", it.id);
                }
                (body.clone(), *permeability_m2, *inertial_coeff, None, None)
            }
            Load::Grille { body, open_area } => {
                if !(*open_area > 0.0 && *open_area < 1.0) {
                    bail!("grille #{}: open area must be between 0 and 1 (e.g. 0.5 for 50 %)", it.id);
                }
                (body.clone(), None, 0.0, Some(grille_zeta(*open_area)), None)
            }
            Load::Fan { body: Some(body), curve, direction, .. } => (body.clone(), None, 0.0, None, Some((FanCurve::new(curve)?, direction.unwrap_or([0.0; 3])))),
            _ => continue,
        };
        let elems = mesh.body_elems(&name)?;
        let (mut lo, mut hi) = ([usize::MAX; 3], [0usize; 3]);
        for &e in &elems {
            let c = mesh.elem_cell[e];
            for a in 0..3 {
                lo[a] = lo[a].min(c[a] as usize);
                hi[a] = hi[a].max(c[a] as usize + 1);
            }
        }
        let ext = [0, 1, 2].map(|a| (hi[a] - lo[a]) as f64 * h);
        let thin = (0..3).min_by(|&a, &b| ext[a].total_cmp(&ext[b])).unwrap();
        let (mut axis, mut fan) = (thin, fan);
        if let Some((_, d)) = &mut fan {
            let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if n > 1e-12 {
                *d = d.map(|v| v / n);
                axis = (0..3).max_by(|&a, &b| d[a].abs().total_cmp(&d[b].abs())).unwrap();
            } else {
                d[thin] = 1.0;
            }
        }
        let thick = ext[axis];
        let c2 = match zeta {
            Some(z) => z / thick, // ζ·½ρu² over the plate thickness
            None => c2,
        };
        parts.push(FlowPart { id: it.id, label: it.load.label().to_string(), name, elems, nuk: nuk_k.map(|k| 1.0 / k).unwrap_or(0.0), c2, axis, thick, fan, zeta });
    }
    let mut in_part = vec![usize::MAX; mesh.elems.len()];
    for (k, pt) in parts.iter().enumerate() {
        for &e in &pt.elems {
            in_part[e] = k;
        }
    }
    let fluid_elems: Vec<usize> = (0..mesh.elems.len()).filter(|&e| mesh.elem_region[e] == REGION_ENCLOSURE || in_part[e] != usize::MAX).collect();
    if fluid_elems.is_empty() {
        bail!("no fluid region: add an enclosure (GEOMETRY ▸ Enclosure) filled with Air or Water");
    }
    let Some(&e_fluid) = fluid_elems.iter().find(|&&e| mesh.elem_region[e] == REGION_ENCLOSURE) else {
        bail!("no fluid region: add an enclosure (GEOMETRY ▸ Enclosure) filled with Air or Water");
    };
    let fmat = mesh.materials[mesh.elem_mat[e_fluid] as usize].clone();
    if !fmat.is_fluid || fmat.dynamic_viscosity <= 0.0 {
        bail!("the enclosure material '{}' is not a fluid: use Air, Water or Engine Oil", fmat.name);
    }
    let (rho, mu) = (fmat.density, fmat.dynamic_viscosity);
    let nu = mu / rho;
    for pt in &mut parts {
        pt.nuk *= nu; // ν/K
    }
    let cp = fmat.specific_heat;
    let t_ref = st.reference_temperature;
    let nf = fluid_elems.len();
    let mut fidx = vec![usize::MAX; mesh.elems.len()];
    for (i, &e) in fluid_elems.iter().enumerate() {
        fidx[e] = i;
    }

    // ---------------------------------------------------------------- boundary conditions
    let mut face_bc: HashMap<(u32, u8), Bc> = HashMap::new();
    let mut load_faces: Vec<(u32, String, Vec<(u32, u8)>)> = Vec::new();
    let mut uref: f64 = 0.0;
    let mut has_inlet = false;
    let mut has_outlet = false;
    // fans on enclosure faces: (load id, faces, curve); their flow lives in `fan_x`
    let mut inlet_fans: Vec<(u32, Vec<(u32, u8)>, FanCurve)> = Vec::new();
    for it in &model.loads {
        let bc = match &it.load {
            Load::Fan { faces, body: None, curve, temperature, .. } => {
                if faces.is_empty() {
                    bail!("fan #{}: give the enclosure faces it blows through, or a thin body inside the fluid", it.id);
                }
                let fc = FanCurve::new(curve)?;
                let fs = mesh.resolve_faces(faces)?;
                let area = fs.len() as f64 * h * h;
                let v0 = 0.5 * fc.free_delivery() / 3600.0 / area.max(1e-30);
                uref = uref.max(2.0 * v0);
                inlet_fans.push((it.id, fs.iter().map(|&f| (mesh.faces[f as usize].elem, mesh.faces[f as usize].dir)).collect(), fc));
                has_inlet = true;
                Bc::Inlet(v0, temperature.unwrap_or(t_ref))
            }
            Load::Inlet { velocity, temperature, .. } => {
                uref = uref.max(velocity.abs());
                has_inlet = true;
                Bc::Inlet(*velocity, temperature.unwrap_or(t_ref))
            }
            Load::Outlet { pressure, .. } => {
                has_outlet = true;
                Bc::Outlet(*pressure)
            }
            Load::Symmetry { .. } => Bc::Slip,
            Load::MovingWall { velocity, .. } => {
                uref = uref.max((velocity[0].powi(2) + velocity[1].powi(2) + velocity[2].powi(2)).sqrt());
                Bc::Moving(*velocity)
            }
            _ => continue,
        };
        let fs = mesh.resolve_faces(it.load.faces())?;
        let keys: Vec<(u32, u8)> = fs.iter().map(|&f| (mesh.faces[f as usize].elem, mesh.faces[f as usize].dir)).collect();
        for k in &keys {
            face_bc.insert(*k, bc);
        }
        if matches!(bc, Bc::Inlet(..) | Bc::Outlet(_)) {
            load_faces.push((it.id, it.load.label().to_string(), keys));
        }
    }
    // internal fans drive the flow too
    for pt in &parts {
        if let Some((c, _)) = &pt.fan {
            let area = pt.elems.len() as f64 * h * h * h / pt.thick;
            uref = uref.max(c.free_delivery() / 3600.0 / area.max(1e-30));
        }
    }
    // gravity / buoyancy
    let gravity = model.loads.iter().find_map(|l| match &l.load {
        Load::Gravity { acceleration } => Some(*acceleration),
        _ => None,
    });
    let beta = fmat.thermal_expansion;
    let buoyant = energy && gravity.is_some();
    let has_pbc = has_outlet;
    if !has_inlet && uref == 0.0 && !buoyant {
        bail!("fluid analysis needs something to drive the flow: a Velocity Inlet (+ Pressure Outlet), a Moving Wall, or — in conjugate heat transfer — gravity for natural convection");
    }
    if has_inlet && !has_outlet {
        bail!("a Velocity Inlet needs a Pressure Outlet (e.g. 0 Pa on Enclosure.xmax)");
    }

    let mut nb = vec![[Bc::Wall; 6]; nf];
    for (i, &e) in fluid_elems.iter().enumerate() {
        for d in 0..6usize {
            nb[i][d] = match neighbour(e, d) {
                None => *face_bc.get(&(e as u32, d as u8)).unwrap_or(&Bc::Wall),
                Some(ne) if fidx[ne] != usize::MAX => Bc::Fluid(fidx[ne]),
                // solid neighbour: its face points back at us
                Some(ne) => *face_bc.get(&(ne as u32, (d ^ 1) as u8)).unwrap_or(&Bc::Wall),
            };
        }
    }

    // per fluid cell: flow part index (porous / grille / fan) or MAX
    let part_of: Vec<usize> = fluid_elems.iter().map(|&e| in_part[e]).collect();
    let has_fans = !inlet_fans.is_empty() || parts.iter().any(|p| p.fan.is_some());
    // volume flow [m³/s] through a part along its axis (fan: along its direction), from the
    // conservative face fluxes on its upstream boundary
    let part_flow = |k: usize, uf: &[[f64; 6]]| -> f64 {
        let a = parts[k].axis;
        let sgn = parts[k].fan.as_ref().map(|(_, d)| d[a].signum()).unwrap_or(1.0);
        let mut q = 0.0;
        for i in 0..nf {
            if part_of[i] != k {
                continue;
            }
            let outside = match nb[i][2 * a] {
                Bc::Fluid(j) => part_of[j] != k,
                _ => true,
            };
            if outside {
                q += uf[i][2 * a] * h * h;
            }
        }
        q * sgn
    };
    // speed of a cell from its face velocities (exact mass flux, unlike the cell-centred value)
    let face_speed = |i: usize, uf: &[[f64; 6]]| -> f64 { (0..3).map(|a| (0.5 * (uf[i][2 * a] + uf[i][2 * a + 1])).powi(2)).sum::<f64>().sqrt() };
    if has_fans && st.cfd_scheme == "projection" {
        bail!("fans need the SIMPLE scheme: set cfd_scheme to auto or simple");
    }
    // fan state: pressure rise [Pa] of internal fans, flow [m³/s] of inlet fans
    let mut fan_dp: Vec<f64> = parts.iter().map(|p| p.fan.as_ref().map(|(c, _)| 0.5 * c.pressure(0.0)).unwrap_or(0.0)).collect();
    // fluid-side (cell, face) of each intake fan's faces
    let mut fan_cells: Vec<Vec<(usize, usize)>> = vec![Vec::new(); inlet_fans.len()];
    for (k, f) in inlet_fans.iter().enumerate() {
        for &(e, d) in &f.1 {
            let e = e as usize;
            if fidx[e] != usize::MAX && matches!(nb[fidx[e]][d as usize], Bc::Inlet(..)) {
                fan_cells[k].push((fidx[e], d as usize));
            } else if let Some(n2) = neighbour(e, d as usize)
                && fidx[n2] != usize::MAX
                && matches!(nb[fidx[n2]][(d ^ 1) as usize], Bc::Inlet(..))
            {
                fan_cells[k].push((fidx[n2], (d ^ 1) as usize));
            }
        }
    }
    for (k, f) in inlet_fans.iter().enumerate() {
        if fan_cells[k].is_empty() {
            bail!("fan #{}: its faces do not border the fluid", f.0);
        }
    }
    // inward volume flow [m³/s] through intake fan k
    let fan_flow = |k: usize, uf: &[[f64; 6]]| -> f64 { fan_cells[k].iter().map(|&(i, d)| uf[i][d] * if d % 2 == 1 { -1.0 } else { 1.0 } * h * h).sum() };
    // outer secant iteration state: intake-fan flow [m³/s] and internal-fan pressure rise [Pa]
    let mut fan_x: Vec<f64> = inlet_fans.iter().map(|f| 0.5 * f.2.free_delivery() / 3600.0).collect();
    let mut fan_prev: Vec<Option<(f64, f64)>> = vec![None; inlet_fans.len()];
    let mut fan_prevp: Vec<Option<(f64, f64)>> = vec![None; parts.len()];
    let mut outer_steps = 0usize;

    // ---------------------------------------------------------------- wall distance (LVEL)
    let centre = |e: usize| {
        let c = mesh.elem_cell[e];
        [(c[0] as f64 + 0.5) * h, (c[1] as f64 + 0.5) * h, (c[2] as f64 + 0.5) * h]
    };
    let wall_dist: Vec<f64> = if turbulent {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        let mut best = vec![f64::INFINITY; nf];
        let mut wp = vec![[0.0f64; 3]; nf];
        let mut heap = BinaryHeap::new();
        for i in 0..nf {
            for d in 0..6 {
                if matches!(nb[i][d], Bc::Wall | Bc::Moving(_)) && 0.5 * h < best[i] {
                    let mut p = centre(fluid_elems[i]);
                    p[d / 2] += if d % 2 == 1 { 0.5 * h } else { -0.5 * h };
                    best[i] = 0.5 * h;
                    wp[i] = p;
                }
            }
            if best[i].is_finite() {
                heap.push(Reverse(((best[i] * 1e12) as u64, i)));
            }
        }
        while let Some(Reverse((dq, i))) = heap.pop() {
            if (dq as f64) > best[i] * 1e12 + 1.0 {
                continue;
            }
            for d in 0..6 {
                if let Bc::Fluid(j) = nb[i][d] {
                    let c = centre(fluid_elems[j]);
                    let dist = ((c[0] - wp[i][0]).powi(2) + (c[1] - wp[i][1]).powi(2) + (c[2] - wp[i][2]).powi(2)).sqrt();
                    if dist < best[j] * (1.0 - 1e-9) {
                        best[j] = dist;
                        wp[j] = wp[i];
                        heap.push(Reverse(((dist * 1e12) as u64, j)));
                    }
                }
            }
        }
        // no wall at all (e.g. all slip/inlet): use the domain size
        let dmax = (nx.max(ny).max(nz)) as f64 * h;
        best.into_iter().map(|b| if b.is_finite() { b } else { dmax }).collect()
    } else {
        vec![]
    };
    let mut nu_eff = vec![nu; nf];
    // wall-function viscosity for faces between a fluid cell and a wall (secant of the log law)
    let mut nu_wall = vec![nu; nf];

    // ---------------------------------------------------------------- pressure matrix
    let mut ptr = vec![0usize];
    let mut adj: Vec<u32> = Vec::new();
    for i in 0..nf {
        let mut row: Vec<u32> = vec![i as u32];
        for d in 0..6 {
            if let Bc::Fluid(j) = nb[i][d] {
                row.push(j as u32);
            }
        }
        row.sort_unstable();
        adj.extend_from_slice(&row);
        ptr.push(adj.len());
    }
    let mut a = NodeSparse { bs: 1, ptr: ptr.clone(), adj: adj.clone(), vals: vec![0.0; adj.len()], hang: None, condensed: false };
    let mut outlet_rhs = vec![0.0; nf];
    for i in 0..nf {
        let row = &adj[ptr[i]..ptr[i + 1]];
        let di = row.binary_search(&(i as u32)).unwrap();
        for d in 0..6 {
            match nb[i][d] {
                Bc::Fluid(j) => {
                    let dj = row.binary_search(&(j as u32)).unwrap();
                    a.vals[ptr[i] + di] += 1.0;
                    a.vals[ptr[i] + dj] -= 1.0;
                }
                Bc::Outlet(po) => {
                    a.vals[ptr[i] + di] += 2.0;
                    outlet_rhs[i] += 2.0 * po;
                }
                _ => {}
            }
        }
    }
    if !has_pbc {
        // closed domain: pressure is defined up to a constant — pin one cell
        let di = adj[ptr[0]..ptr[1]].binary_search(&0).unwrap();
        a.vals[ptr[0] + di] += 1.0;
    }
    // pressure solver: direct / PCG for small grids, multigrid-preconditioned CG for large ones
    let (psolver, mg) = if nf > 20_000 {
        let coords: Vec<[u32; 3]> = fluid_elems.iter().map(|&e| mesh.elem_cell[e]).collect();
        (None, Some(crate::multigrid::Multigrid::new(&a, &coords)?))
    } else {
        (Some(Solver::new(&a)?), None)
    };

    // ---------------------------------------------------------------- energy system layout
    let ne = mesh.elems.len();
    let fluid_k = fmat.thermal_conductivity;
    let elem_k: Vec<[f64; 3]> = (0..ne).map(|e| {
        let m = &mesh.materials[mesh.elem_mat[e] as usize];
        [m.k_axis(0), m.k_axis(1), m.k_axis(2)]
    }).collect();
    let mut tbc: HashMap<(u32, u8), Tbc> = HashMap::new();
    let mut q_elem = vec![0.0f64; ne];
    let mut thermal_loads: Vec<(u32, String)> = Vec::new();
    let mut has_sink = false;
    if energy {
        for (li, it) in model.loads.iter().enumerate() {
            match &it.load {
                Load::Temperature { faces, value } => {
                    has_sink = true;
                    thermal_loads.push((it.id, it.load.label().to_string()));
                    for f in mesh.resolve_faces(faces)? {
                        let bf = &mesh.faces[f as usize];
                        tbc.insert((bf.elem, bf.dir), Tbc::Fixed(*value, li));
                    }
                }
                Load::Convection { faces, coefficient, ambient } => {
                    has_sink = true;
                    thermal_loads.push((it.id, it.load.label().to_string()));
                    for f in mesh.resolve_faces(faces)? {
                        let bf = &mesh.faces[f as usize];
                        tbc.insert((bf.elem, bf.dir), Tbc::Conv(*coefficient, *ambient, li));
                    }
                }
                Load::Radiation { faces, emissivity, ambient, enclosure } => {
                    has_sink = true;
                    thermal_loads.push((it.id, it.load.label().to_string()));
                    if *enclosure {
                        res.warnings.push(format!("radiation #{}: surface-to-surface radiation is not modelled in conjugate heat transfer (the fluid region is between the faces); treated as radiation to the ambient", it.id));
                    }
                    for f in mesh.resolve_faces(faces)? {
                        let bf = &mesh.faces[f as usize];
                        tbc.insert((bf.elem, bf.dir), Tbc::Rad(*emissivity, *ambient, li));
                    }
                }
                Load::HeatFlux { faces, value } => {
                    for f in mesh.resolve_faces(faces)? {
                        let bf = &mesh.faces[f as usize];
                        tbc.insert((bf.elem, bf.dir), Tbc::Flux(*value));
                    }
                }
                Load::HeatGeneration { .. } => {
                    let (els, q) = crate::fem::heat_source(model, mesh, &it.load)?;
                    for e in els {
                        q_elem[e] += q;
                    }
                }
                _ => {}
            }
        }
        if !has_sink && !has_inlet {
            bail!("conjugate heat transfer needs a way for heat to leave: a Velocity Inlet/Outlet, a Temperature or a Convection boundary");
        }
        let interior = tbc.keys().filter(|(e, d)| neighbour(*e as usize, *d as usize).is_some()).count();
        if interior > 0 {
            res.warnings.push(format!("{interior} thermal-load faces lie between a solid and the fluid; the solid–fluid heat exchange there is computed, so those loads are ignored. Put heat sources in the parts with Heat Generation."));
            tbc.retain(|(e, d), _| neighbour(*e as usize, *d as usize).is_none());
        }
    }
    // compact packages: the body's cells are the (isothermal) junction carrying the power; each
    // top / board face connects to the outside through its area share of θJC / θJB, sides adiabatic
    let mut pkg_of = vec![usize::MAX; ne];
    let mut pkgs: Vec<(u32, String, usize, usize, f64, f64)> = Vec::new(); // id, body, top dir, board dir, G top / face, G board / face
    if energy {
        for it in &model.loads {
            let Load::CompactPackage { body, power, theta_jc, theta_jb, board_side } = &it.load else { continue };
            if !(*theta_jc > 0.0 && *theta_jb > 0.0) {
                bail!("compact package #{}: θJC and θJB must be > 0 K/W", it.id);
            }
            let bd = ["xmin", "xmax", "ymin", "ymax", "zmin", "zmax"].iter().position(|x| *x == board_side.as_str()).unwrap_or(4);
            let els = mesh.body_elems(body)?;
            let k = pkgs.len();
            for &e in &els {
                pkg_of[e] = k;
                q_elem[e] += power / (els.len() as f64 * h * h * h);
            }
            let count = |d: usize| els.iter().filter(|&&e| neighbour(e, d).is_none_or(|n2| pkg_of[n2] != k)).count().max(1) as f64;
            let (nt, nbd) = (count(bd ^ 1), count(bd));
            pkgs.push((it.id, body.clone(), bd ^ 1, bd, 1.0 / theta_jc / nt, 1.0 / theta_jb / nbd));
        }
    }
    if energy {
        let (heat, info) = crate::fem::pcb_joule(model, mesh)?;
        for (e, w) in heat {
            q_elem[e] += w / (h * h * h);
        }
        for (id, w, r) in info {
            res.quantity(&format!("Copper loss #{id}"), w, "W");
            res.quantity(&format!("Net resistance #{id}"), r, "mΩ");
        }
    }
    let pkg_share = |k: usize, d: usize| -> f64 {
        let p = &pkgs[k];
        if d == p.2 {
            p.4
        } else if d == p.3 {
            p.5
        } else {
            0.0
        }
    };
    let mut temp = vec![t_ref; ne];
    // transient state: previous-step cell / face velocities and temperatures
    let mut t_old = temp.clone();
    // CSR pattern for the energy matrix (all cells)
    let (eptr, ecol) = {
        let mut eptr = vec![0usize];
        let mut ecol: Vec<u32> = Vec::new();
        if energy {
            for e in 0..ne {
                let mut row = vec![e as u32];
                for d in 0..6 {
                    if let Some(n2) = neighbour(e, d) {
                        row.push(n2 as u32);
                    }
                }
                row.sort_unstable();
                ecol.extend_from_slice(&row);
                eptr.push(ecol.len());
            }
        }
        (eptr, ecol)
    };
    let rcp = rho * cp;
    let a2 = h * h;
    // conductivity of a cell (fluid: + turbulent part)
    let k_of = |e: usize, nu_eff: &[f64]| -> [f64; 3] {
        let i = fidx[e];
        if i != usize::MAX { [fluid_k + if turbulent { rcp * (nu_eff[i] - nu).max(0.0) / PR_T } else { 0.0 }; 3] } else { elem_k[e] }
    };

    // ---------------------------------------------------------------- iteration state
    let mut uf = vec![[0.0f64; 6]; nf];
    let mut u_old = vec![[0.0f64; 3]; nf];
    let mut u_old2 = vec![[0.0f64; 3]; nf];
    let mut uf_n = vec![[0.0f64; 6]; nf];
    let mut uf_n2 = vec![[0.0f64; 6]; nf];
    let (mut step, mut inner) = (0usize, 0usize);
    let (mut tavg_uc, mut tavg_p, mut tavg_t, mut tavg_n) = (vec![[0.0f64; 3]; nf], vec![0.0f64; nf], vec![0.0f64; ne], 0usize);
    let mut force_hist: Vec<(f64, [f64; 3])> = Vec::new();
    let frame_stride = (nsteps / 50).max(1);
    let mut inner_total = 0usize;
    // net force on the solid parts [N]: pressure + wall shear
    let solid_force = |p: &[f64], uc: &[[f64; 3]], nu_wall: &[f64]| -> [f64; 3] {
        let mut force = [0.0f64; 3];
        for i in 0..nf {
            for d in 0..6 {
                if !matches!(nb[i][d], Bc::Wall | Bc::Moving(_)) {
                    continue;
                }
                if neighbour(fluid_elems[i], d).is_none() {
                    continue; // enclosure wall, not a part
                }
                let ax = d / 2;
                let sgn = if d % 2 == 1 { 1.0 } else { -1.0 };
                force[ax] += p[i] * h * h * sgn;
                for comp in 0..3 {
                    if comp != ax {
                        force[comp] += rho * nu_wall[i] * h * h * uc[i][comp] / (h / 2.0);
                    }
                }
            }
        }
        force
    };
    // fluid-cell values averaged to the mesh nodes
    let fluid_nodes = |vals: &dyn Fn(usize) -> f64| -> Vec<f64> {
        let nn = mesh.nodes.len();
        let (mut acc, mut cnt) = (vec![0.0; nn], vec![0u32; nn]);
        for (i, &e) in fluid_elems.iter().enumerate() {
            let v = vals(i);
            for &n in &mesh.elems[e] {
                acc[n as usize] += v;
                cnt[n as usize] += 1;
            }
        }
        acc.iter().zip(&cnt).map(|(a, &c)| if c > 0 { a / c as f64 } else { 0.0 }).collect()
    };
    // cell temperatures to nodes (solid cells win at interfaces)
    let temp_nodes = |temp: &[f64]| -> Vec<f64> {
        let nn = mesh.nodes.len();
        let (mut ts, mut cs, mut tf, mut cf) = (vec![0.0; nn], vec![0u32; nn], vec![0.0; nn], vec![0u32; nn]);
        for (e, en) in mesh.elems.iter().enumerate() {
            for &n in en {
                let n = n as usize;
                if fidx[e] == usize::MAX {
                    ts[n] += temp[e];
                    cs[n] += 1;
                } else {
                    tf[n] += temp[e];
                    cf[n] += 1;
                }
            }
        }
        (0..nn).map(|n| if cs[n] > 0 { ts[n] / cs[n] as f64 } else if cf[n] > 0 { tf[n] / cf[n] as f64 } else { t_ref }).collect()
    };
    let mut uc = vec![[0.0f64; 3]; nf];
    let mut p = vec![0.0f64; nf];
    let mut ustar = vec![[0.0f64; 3]; nf];
    let mut rhs = vec![0.0; nf];
    let max_it = st.max_iterations.clamp(50, 200_000);
    let mut iters = 0usize;
    let mut change = f64::INFINITY;
    let mut t_change = f64::INFINITY;
    let mut cg_total = 0usize;
    let mut bicg_total = 0usize;
    let energy_every = 10usize;
    let g = gravity.unwrap_or([0.0, 0.0, -9.80665]);
    let lchar = {
        let (lo, hi) = crate::mesh::additive_bounds(&model.bodies);
        let l = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(hi[2] - lo[2]);
        if l > 0.0 { l * 1e-3 } else { (nx.max(ny).max(nz)) as f64 * h }
    };

    let ldomain = (nx.max(ny).max(nz)) as f64 * h;
    const TOL: f64 = 1e-4;
    // ghost value of velocity component `comp` across face d of fluid cell i
    let ghost = |i: usize, d: usize, comp: usize, uc: &[[f64; 3]]| -> f64 {
        let a = d / 2;
        match nb[i][d] {
            Bc::Fluid(j) => uc[j][comp],
            Bc::Wall => -uc[i][comp],
            Bc::Moving(v) => {
                if comp == a {
                    -uc[i][comp]
                } else {
                    2.0 * v[comp] - uc[i][comp]
                }
            }
            Bc::Slip => {
                if comp == a {
                    -uc[i][comp]
                } else {
                    uc[i][comp]
                }
            }
            Bc::Inlet(v, _) => {
                let vin = if comp == a { if d % 2 == 1 { -v } else { v } } else { 0.0 };
                2.0 * vin - uc[i][comp]
            }
            Bc::Outlet(_) => uc[i][comp],
        }
    };

    // energy assembly + solve with the current face velocities
    // heat capacity per cell divided by the time step [W/K] (transient energy)
    let cap_dt: Vec<f64> = if transient {
        (0..ne)
            .map(|e| {
                let rc = if fidx[e] != usize::MAX { rcp } else {
                    let m = &mesh.materials[mesh.elem_mat[e] as usize];
                    m.density * m.specific_heat
                };
                rc * h * h * h / dt
            })
            .collect()
    } else {
        Vec::new()
    };
    let solve_energy = |uf: &[[f64; 6]], nu_eff: &[f64], nu_wall: &[f64], temp: &mut Vec<f64>, reduce: Option<f64>, t_old: Option<&[f64]>| -> Result<usize> {
        let mut val = vec![0.0f64; ecol.len()];
        let mut b = vec![0.0f64; ne];
        if let Some(to) = t_old {
            for e in 0..ne {
                val[eptr[e] + ecol[eptr[e]..eptr[e + 1]].binary_search(&(e as u32)).unwrap()] += cap_dt[e];
                b[e] += cap_dt[e] * to[e];
            }
        }
        let kc: Vec<[f64; 3]> = (0..ne).map(|e| k_of(e, nu_eff)).collect();
        let kw: Vec<[f64; 3]> = (0..ne).map(|e| k_of(e, nu_wall)).collect();
        for e in 0..ne {
            let row = &ecol[eptr[e]..eptr[e + 1]];
            let di = eptr[e] + row.binary_search(&(e as u32)).unwrap();
            let fi = fidx[e];
            b[e] += q_elem[e] * h * h * h;
            for d in 0..6 {
                let out = if d % 2 == 1 { 1.0 } else { -1.0 };
                match neighbour(e, d) {
                    Some(n2) => {
                        // fluid–solid faces use the wall-function conductivity on the fluid side
                        let (k1, k2) = if (fi != usize::MAX) != (fidx[n2] != usize::MAX) { (kw[e][d / 2], kw[n2][d / 2]) } else { (kc[e][d / 2], kc[n2][d / 2]) };
                        let kh = 2.0 * k1 * k2 / (k1 + k2).max(1e-300);
                        let mut dcond = kh * h;
                        let (pe, pn) = (pkg_of[e], pkg_of[n2]);
                        if pe != usize::MAX || pn != usize::MAX {
                            dcond = if pe == pn {
                                1e3 * (pkgs[pe].4 + pkgs[pe].5) * ne as f64 // junction: isothermal
                            } else {
                                let (pk, dd, other) = if pe != usize::MAX { (pe, d, n2) } else { (pn, d ^ 1, e) };
                                let g = pkg_share(pk, dd);
                                let ko = if fidx[other] != usize::MAX { kw[other][d / 2] } else { kc[other][d / 2] };
                                if g > 0.0 { 1.0 / (1.0 / g + 1.0 / (2.0 * ko * h).max(1e-300)) } else { 0.0 }
                            };
                        }
                        let f = if fi != usize::MAX && fidx[n2] != usize::MAX { rcp * uf[fi][d] * out * a2 } else { 0.0 };
                        let anb = (-f).max(dcond - f / 2.0).max(0.0);
                        let dj = eptr[e] + row.binary_search(&(n2 as u32)).unwrap();
                        val[dj] -= anb;
                        val[di] += anb + f;
                    }
                    None => {
                        let key = (e as u32, d as u8);
                        if fi != usize::MAX {
                            match nb[fi][d] {
                                Bc::Inlet(_, tin) => {
                                    let f = rcp * uf[fi][d] * out * a2;
                                    let anb = (-f).max(2.0 * kc[e][d / 2] * h - f / 2.0).max(0.0);
                                    val[di] += anb + f;
                                    b[e] += anb * tin;
                                    continue;
                                }
                                Bc::Outlet(_) => {
                                    let f = rcp * uf[fi][d] * out * a2;
                                    let anb = (-f).max(0.0); // backflow enters at the reference temperature
                                    val[di] += anb + f;
                                    b[e] += anb * t_ref;
                                    continue;
                                }
                                _ => {}
                            }
                        }
                        // a package face on the domain boundary: its θ share replaces the half cell
                        let half = |e: usize, d: usize| if pkg_of[e] != usize::MAX { pkg_share(pkg_of[e], d) } else { 2.0 * kw[e][d / 2] * h };
                        match tbc.get(&key) {
                            Some(Tbc::Fixed(tw, _)) => {
                                let c = half(e, d);
                                val[di] += c;
                                b[e] += c * tw;
                            }
                            Some(Tbc::Conv(hc, tamb, _)) => {
                                let c = 1.0 / (1.0 / half(e, d).max(1e-300) + 1.0 / (hc * a2));
                                val[di] += c;
                                b[e] += c * tamb;
                            }
                            Some(Tbc::Rad(eps, ta, _)) => {
                                let c = 1.0 / (1.0 / half(e, d).max(1e-300) + 1.0 / (h_rad(*eps, temp[e], *ta) * a2));
                                val[di] += c;
                                b[e] += c * ta;
                            }
                            Some(Tbc::Flux(q)) => b[e] += q * a2,
                            None => {}
                        }
                    }
                }
            }
        }
        match reduce {
            Some(r) => bicgstab_reduce(&eptr, &ecol, &val, &b, temp, r, 25),
            None => bicgstab(&eptr, &ecol, &val, &b, temp, 1e-9, 5000),
        }
    };

    let mut last_energy_t: Vec<f64> = temp.clone();
    let mut t_pressure = 0.0f64;
    let (mut avg_uf, mut avg_uc, mut avg_p, mut avg_t) = (vec![[0.0f64; 6]; nf], vec![[0.0f64; 3]; nf], vec![0.0f64; nf], vec![0.0f64; ne]);
    let (mut avg_n, mut sim_time, mut avg_start_time) = (0usize, 0.0f64, 0.0f64);
    let t_loop = std::time::Instant::now();
    let profile = std::env::var_os("SIMCRAFT_PROFILE").is_some();

    // ---------------------------------------------------------------- SIMPLE (implicit, steady)
    // Momentum solved implicitly (hybrid advection, under-relaxed), face velocities by Rhie–Chow
    // interpolation with Majumdar's relaxation correction, SIMPLE pressure correction. No time-
    // step limit, so fine meshes and slow (diffusion-dominated) flows converge in a few hundred
    // outer iterations. Flows that do not settle (vortex shedding, plumes) fall back to the
    // projection method below, which time-averages them.
    let scheme = st.cfd_scheme.as_str();
    let mut simple_ok = false;
    let mut simple_iters = 0usize;
    let mut mom_total = 0usize;
    let mut fallback_note: Option<String> = None;
    // k-ω SST: inlet turbulence 1 % intensity, length scale 7 % of the middle domain extent (a
    // quasi-2D slab one cell thick must not set the eddy size)
    let mut turb_total = 0usize;
    let mut sst: Option<Sst> = sst_on.then(|| {
        let k_in = (1.5 * (0.01 * uref).powi(2)).max(1e-10);
        let mut ext = [nx, ny, nz];
        ext.sort_unstable();
        let l = 0.07 * ext[1] as f64 * h;
        let w_in = k_in.sqrt() / (SST_BSTAR.powf(0.25) * l.max(1e-6));
        Sst { k: vec![k_in; nf], w: vec![w_in; nf], k_old: vec![k_in; nf], w_old: vec![w_in; nf], k_in, w_in }
    });
    if let Some(s0) = &sst {
        for v in nu_eff.iter_mut() {
            *v = nu + (s0.k_in / s0.w_in).min(1e3 * nu);
        }
    }
    if scheme != "projection" {
        // classic SIMPLE relaxation (Patankar): robust for cavities, buoyancy and LVEL alike
        let (alpha, alpha_p) = (0.7f64, 0.3f64);
        let af = h * h;
        let vol = h * h * h;
        let inner_max = st.inner_iterations.clamp(3, 500);
        let budget = if transient { nsteps * inner_max + 10 } else if scheme == "simple" || has_fans { max_it } else { max_it.min(2500) };
        let mut stalled = false;
        let dpos: Vec<usize> = (0..nf).map(|i| ptr[i] + adj[ptr[i]..ptr[i + 1]].binary_search(&(i as u32)).unwrap()).collect();
        let npos: Vec<[usize; 6]> = (0..nf)
            .map(|i| {
                let mut q = [usize::MAX; 6];
                for d in 0..6 {
                    if let Bc::Fluid(j) = nb[i][d] {
                        q[d] = ptr[i] + adj[ptr[i]..ptr[i + 1]].binary_search(&(j as u32)).unwrap();
                    }
                }
                q
            })
            .collect();
        // cell pressure gradient; boundary faces: outlet value (or 0 for corrections), else p_i
        // static pressure on a pressure-boundary face: flow leaving sees p_b; flow entering comes
        // from the surroundings at rest ("opening"), so its static pressure is p_b − ½ρu_n²
        let pb_face = |po: f64, i: usize, d: usize, uf: &[[f64; 6]]| -> f64 {
            let un_in = -(uf[i][d] * if d % 2 == 1 { 1.0 } else { -1.0 });
            if un_in > 0.0 { po - 0.5 * rho * un_in * un_in } else { po }
        };
        let cell_grad = |p: &[f64], correction: bool, uf: &[[f64; 6]]| -> Vec<[f64; 3]> {
            (0..nf)
                .into_par_iter()
                .map(|i| {
                    let pf = |d: usize| match nb[i][d] {
                        Bc::Fluid(j) => 0.5 * (p[i] + p[j]),
                        Bc::Outlet(po) => {
                            if correction {
                                0.0
                            } else {
                                pb_face(po, i, d, uf)
                            }
                        }
                        _ => p[i],
                    };
                    [(pf(1) - pf(0)) / h, (pf(3) - pf(2)) / h, (pf(5) - pf(4)) / h]
                })
                .collect()
        };
        let mut val = vec![0.0f64; adj.len()];
        let mut mval = vec![0.0f64; adj.len()];
        let mut dcoef = vec![0.0f64; nf];
        let mut pc = vec![0.0f64; nf];
        let mut xb = vec![0.0f64; nf];
        let mut bb = vec![0.0f64; nf];
        let mut best = (f64::INFINITY, 0usize);
        let mut du = f64::INFINITY;
        let mut mres = f64::INFINITY;
        let mut t_change_s = f64::INFINITY;
        let coords: Vec<[u32; 3]> = fluid_elems.iter().map(|&e| mesh.elem_cell[e]).collect();
        // fixed boundary face velocities (axis components)
        for i in 0..nf {
            for d in 0..6 {
                if let Bc::Inlet(v, _) = nb[i][d] {
                    uf[i][d] = if d % 2 == 1 { -v } else { v };
                }
            }
        }
        // pressure-correction preconditioner, rebuilt every few iterations (d changes slowly)
        enum Pre {
            None,
            Direct(crate::sparse::Factor),
            Mg(crate::multigrid::Multigrid),
        }
        let mut pre = Pre::None;
        let mut last_pcg = 0usize;
        for it in 1..=budget {
            simple_iters = it;
            inner += 1;
            inner_total += 1;
            let umax = uc.par_iter().map(|u| u[0].abs().max(u[1].abs()).max(u[2].abs())).reduce(|| 0.0, f64::max);
            let uscale = umax.max(uref).max(1e-9);
            if lvel {
                nu_eff.par_iter_mut().zip(nu_wall.par_iter_mut()).enumerate().for_each(|(i, (v, w))| {
                    let sp = (uc[i][0].powi(2) + uc[i][1].powi(2) + uc[i][2].powi(2)).sqrt();
                    *v = nu * lvel_law(sp * wall_dist[i] / nu).0;
                    *w = nu * lvel_law(sp * 0.5 * h / nu).1;
                });
            }
            if let Some(st_) = sst.as_mut()
                && it > 1 {
                    turb_total += sst_update(st_, &nb, &uc, &uf, &wall_dist, nu, h, transient.then_some(dt), &ptr, &adj, &mut nu_eff, &mut nu_wall)?;
                }
            if buoyant {
                bicg_total += solve_energy(&uf, &nu_eff, &nu_wall, &mut temp, Some(0.1), transient.then_some(&t_old[..]))?;
                let tr = temp.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - temp.iter().cloned().fold(f64::INFINITY, f64::min);
                t_change_s = temp.iter().zip(&last_energy_t).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max) / tr.max(1e-6);
                last_energy_t.clone_from(&temp);
            }
            // ---- momentum coefficients (same off-diagonals for all three components)
            let gp = cell_grad(&p, false, &uf);
            val.iter_mut().for_each(|v| *v = 0.0);
            let mut extra = vec![[0.0f64; 3]; nf];
            let mut src = vec![[0.0f64; 3]; nf];
            for i in 0..nf {
                for d in 0..6 {
                    let out = if d % 2 == 1 { 1.0 } else { -1.0 };
                    let ax = d / 2;
                    let f = uf[i][d] * out * af; // outward volume flux
                    match nb[i][d] {
                        Bc::Fluid(j) => {
                            let dd = 0.5 * (nu_eff[i] + nu_eff[j]) * af / h;
                            // |Pe| ≤ 2: central (hybrid); above: upwind convection *with* the physical
                            // diffusion (Patankar's hybrid would drop it), corrected below to a
                            // bounded second-order face value
                            let anb = if f.abs() > 2.0 * dd { (-f).max(0.0) + dd } else { (-f).max(dd - f / 2.0).max(0.0) };
                            val[dpos[i]] += anb + f;
                            val[npos[i][d]] -= anb;
                            // deferred correction: van Leer-limited linear upwind
                            if f.abs() > 2.0 * dd {
                                let (up, dn, dir) = if f > 0.0 { (i, j, d ^ 1) } else { (j, i, d) };
                                let uu = match nb[up][dir] {
                                    Bc::Fluid(k) => Some(k),
                                    _ => None,
                                };
                                if let Some(uu) = uu {
                                    for comp in 0..3 {
                                        let (pu, pd, puu) = (uc[up][comp], uc[dn][comp], uc[uu][comp]);
                                        let den = pd - pu;
                                        if den.abs() > 1e-30 {
                                            let r = (pu - puu) / den;
                                            let psi = (r + r.abs()) / (1.0 + r.abs());
                                            src[i][comp] -= f * 0.5 * psi * den;
                                        }
                                    }
                                }
                            }
                        }
                        Bc::Wall | Bc::Moving(_) => {
                            let c = nu_wall[i] * af / (h / 2.0);
                            for comp in 0..3 {
                                extra[i][comp] += c;
                                if let Bc::Moving(v) = nb[i][d]
                                    && comp != ax {
                                        src[i][comp] += c * v[comp];
                                    }
                            }
                        }
                        Bc::Slip => extra[i][ax] += nu_eff[i] * af / (h / 2.0),
                        Bc::Inlet(..) => {
                            let dd = nu_eff[i] * af / (h / 2.0);
                            let anb = (-f).max(dd - f / 2.0).max(0.0);
                            val[dpos[i]] += anb + f;
                            src[i][ax] += anb * uf[i][d];
                        }
                        Bc::Outlet(_) => {
                            // inflow enters normal to the opening (no tangential momentum)
                            val[dpos[i]] += f.max(0.0);
                            src[i][ax] += (-f).max(0.0) * uc[i][ax];
                            if f < 0.0 {
                                for comp in 0..3 {
                                    if comp != ax {
                                        extra[i][comp] += -f;
                                    }
                                }
                            }
                        }
                    }
                }
                if part_of[i] != usize::MAX {
                    let pt = &parts[part_of[i]];
                    let c = vol * (pt.nuk + 0.5 * pt.c2 * face_speed(i, &uf));
                    // implicit on the cell velocity, deferred correction to the (mass-conserving)
                    // face velocity: at convergence the loss is exactly c·u_face
                    for comp in 0..3 {
                        extra[i][comp] += c;
                        src[i][comp] += c * (uc[i][comp] - 0.5 * (uf[i][2 * comp] + uf[i][2 * comp + 1]));
                    }
                    if let Some((_, dir)) = &pt.fan {
                        let f = vol / rho * fan_dp[part_of[i]] / pt.thick;
                        for comp in 0..3 {
                            src[i][comp] += f * dir[comp];
                        }
                    }
                }
                if transient {
                    // BDF2 (first step: implicit Euler): (3u − 4uⁿ + uⁿ⁻¹) / 2Δt
                    let tc = vol / dt;
                    for comp in 0..3 {
                        if step >= 1 {
                            extra[i][comp] += 1.5 * tc;
                            src[i][comp] += tc * (2.0 * u_old[i][comp] - 0.5 * u_old2[i][comp]);
                        } else {
                            extra[i][comp] += tc;
                            src[i][comp] += tc * u_old[i][comp];
                        }
                    }
                }
                for comp in 0..3 {
                    src[i][comp] -= vol / rho * gp[i][comp];
                    if buoyant {
                        src[i][comp] -= vol * beta * (temp[fluid_elems[i]] - t_ref) * g[comp];
                    }
                }
            }
            // ---- solve each component (under-relaxed)
            let base_diag: Vec<f64> = dpos.iter().map(|&k| val[k]).collect();
            let mut apr = vec![0.0f64; nf]; // mean relaxed diagonal
            for comp in 0..3 {
                for i in 0..nf {
                    let ac = (base_diag[i] + extra[i][comp]).max(1e-300) / alpha;
                    val[dpos[i]] = ac;
                    bb[i] = src[i][comp] + (1.0 - alpha) * ac * uc[i][comp];
                    xb[i] = uc[i][comp];
                    apr[i] += ac / 3.0;
                }
                mom_total += bicgstab_reduce(&ptr, &adj, &val, &bb, &mut xb, 0.05, 60)?;
                for i in 0..nf {
                    ustar[i][comp] = xb[i];
                }
            }
            // SIMPLE: d = V / (ρ a_P/α)
            for i in 0..nf {
                dcoef[i] = vol / (rho * apr[i].max(1e-300));
            }
            // ---- Rhie–Chow face velocities
            let uf_old = uf.clone();
            uf.par_iter_mut().enumerate().for_each(|(i, ufi)| {
                for d in 0..6 {
                    let ax = d / 2;
                    let up = d % 2 == 1;
                    match nb[i][d] {
                        Bc::Fluid(j) => {
                            let ub = 0.5 * (ustar[i][ax] + ustar[j][ax]);
                            let db = 0.5 * (dcoef[i] + dcoef[j]);
                            let gb = 0.5 * (gp[i][ax] + gp[j][ax]);
                            let gf = if up { (p[j] - p[i]) / h } else { (p[i] - p[j]) / h };
                            ufi[d] = ub - db * (gf - gb) + (1.0 - alpha) * (uf_old[i][d] - 0.5 * (uc[i][ax] + uc[j][ax]));
                            if transient {
                                // time-step-consistent Rhie–Chow (same time scheme as momentum):
                                // (V/Δt)/a_P · [(2u_fⁿ − ½u_fⁿ⁻¹) − (2ūⁿ − ½ūⁿ⁻¹)] for BDF2, (u_fⁿ − ūⁿ) for the first step
                                let ub_n = 0.5 * (u_old[i][ax] + u_old[j][ax]);
                                let corr = if step >= 1 {
                                    let ub_n2 = 0.5 * (u_old2[i][ax] + u_old2[j][ax]);
                                    (2.0 * uf_n[i][d] - 0.5 * uf_n2[i][d]) - (2.0 * ub_n - 0.5 * ub_n2)
                                } else {
                                    uf_n[i][d] - ub_n
                                };
                                ufi[d] += db * rho / dt * corr;
                            }
                        }
                        Bc::Outlet(po) => {
                            let po = pb_face(po, i, d, &uf_old);
                            let gf = if up { (po - p[i]) / (h / 2.0) } else { (p[i] - po) / (h / 2.0) };
                            ufi[d] = ustar[i][ax] - dcoef[i] * (gf - gp[i][ax]) + (1.0 - alpha) * (uf_old[i][d] - uc[i][ax]);
                        }
                        _ => {}
                    }
                }
            });
            // ---- pressure correction
            let imb: Vec<f64> = (0..nf).into_par_iter().map(|i| (0..6).map(|d| uf[i][d] * if d % 2 == 1 { af } else { -af }).sum()).collect();
            mval.iter_mut().for_each(|v| *v = 0.0);
            for i in 0..nf {
                for d in 0..6 {
                    match nb[i][d] {
                        Bc::Fluid(j) => {
                            let c = 0.5 * (dcoef[i] + dcoef[j]) * af / h;
                            mval[dpos[i]] += c;
                            mval[npos[i][d]] -= c;
                        }
                        Bc::Outlet(_) => mval[dpos[i]] += dcoef[i] * af / (h / 2.0),
                        _ => {}
                    }
                }
            }
            if !has_pbc {
                mval[dpos[0]] += mval[dpos[0]].max(1e-300);
            }
            let mm = NodeSparse { bs: 1, ptr: ptr.clone(), adj: adj.clone(), vals: mval.clone(), hang: None, condensed: false };
            let rhs_c: Vec<f64> = imb.iter().map(|v| -v).collect();
            pc.iter_mut().for_each(|v| *v = 0.0);
            let tp = std::time::Instant::now();
            if last_pcg > 8 || matches!(pre, Pre::None) {
                pre = match (nf <= 20_000).then(|| crate::sparse::Factor::new(&mm, crate::sparse::DIRECT_MAX, crate::sparse::DIRECT_MAX_FLOPS)).flatten() {
                    Some(f) => Pre::Direct(f?),
                    None => Pre::Mg(crate::multigrid::Multigrid::new(&mm, &coords)?),
                };
            }
            let prec = |r: &[f64]| -> Vec<f64> {
                match &pre {
                    Pre::Direct(f) => f.solve(r),
                    Pre::Mg(m) => m.precondition(r),
                    Pre::None => r.to_vec(),
                }
            };
            last_pcg = pcg_prec(&mm, &rhs_c, &mut pc, 1e-3, 200, &prec)?;
            cg_total += last_pcg;
            t_pressure += tp.elapsed().as_secs_f64();
            // ---- corrections
            for i in 0..nf {
                p[i] += alpha_p * pc[i];
            }
            let gpc = cell_grad(&pc, true, &uf);
            uf.par_iter_mut().enumerate().for_each(|(i, ufi)| {
                for d in 0..6 {
                    let up = d % 2 == 1;
                    match nb[i][d] {
                        Bc::Fluid(j) => {
                            let gf = if up { (pc[j] - pc[i]) / h } else { (pc[i] - pc[j]) / h };
                            ufi[d] -= 0.5 * (dcoef[i] + dcoef[j]) * gf;
                        }
                        Bc::Outlet(_) => {
                            let gf = if up { -pc[i] / (h / 2.0) } else { pc[i] / (h / 2.0) };
                            ufi[d] -= dcoef[i] * gf;
                        }
                        _ => {}
                    }
                }
            });
            du = uc
                .par_iter_mut()
                .enumerate()
                .map(|(i, u)| {
                    let mut c = 0.0f64;
                    for q in 0..3 {
                        let nv = ustar[i][q] - dcoef[i] * gpc[i][q];
                        c = c.max((nv - u[q]).abs());
                        u[q] = nv;
                    }
                    c
                })
                .reduce(|| 0.0, f64::max)
                / uscale;
            mres = imb.iter().fold(0.0f64, |m, v| m.max(v.abs())) / (uscale * af);
            if profile && it % 50 == 0 {
                eprintln!("[simple] it {it}: du {du:.2e}, mass {mres:.2e}, dT {t_change_s:.1e}, {:.1} ms/it ({:.1} ms pressure)", 1e3 * t_loop.elapsed().as_secs_f64() / it as f64, 1e3 * t_pressure / it as f64);
            }
            if transient {
                prog.check()?;
            } else if it % 10 == 0 {
                let conv = (-(du.max(1e-12)).log10()).clamp(0.0, 6.0) / 6.0;
                prog.report((0.97 * conv).max(0.97 * it as f64 / budget as f64).min(0.97), &format!("SIMPLE iteration {it}, change {du:.2e}, continuity {mres:.2e}"))?;
            } else {
                prog.check()?;
            }
            if !(du.is_finite() && mres.is_finite()) {
                stalled = true;
                break;
            }
            let steady_conv = !transient && du < 1e-5 && mres < 1e-4 && it > 10 && (!buoyant || t_change_s < 1e-6);
            let step_end = transient && ((du < 1e-5 && mres < 1e-4 && inner >= 3) || inner >= inner_max);
            if steady_conv || step_end {
                // fans: the flow is converged for the current fan state — check the operating point
                // and take a secant step on g = fan curve − system (an outer iteration)
                let mut settled = true;
                for (k, f) in inlet_fans.iter().enumerate() {
                    let pin = fan_cells[k].iter().map(|&(i, _)| p[i]).sum::<f64>() / fan_cells[k].len() as f64;
                    let x = fan_x[k];
                    let g = f.2.pressure(x * 3600.0) - pin;
                    if g.abs() > 1e-3 * f.2.pressure(0.0).abs().max(1e-9) {
                        settled = false;
                        let next = match fan_prev[k] {
                            Some((xp, gp)) if (g - gp).abs() > 1e-12 => x - g * (x - xp) / (g - gp),
                            _ => 0.5 * (x + f.2.flow(pin) / 3600.0),
                        };
                        fan_prev[k] = Some((x, g));
                        fan_x[k] = next.clamp(0.02 * x.max(1e-12), (1.5 * f.2.free_delivery() / 3600.0).max(2.0 * x));
                    }
                }
                for (k, pt) in parts.iter().enumerate() {
                    if let Some((curve, _)) = &pt.fan {
                        let x = fan_dp[k];
                        let g = curve.pressure(part_flow(k, &uf) * 3600.0) - x;
                        if g.abs() > 1e-3 * curve.pressure(0.0).abs().max(1e-9) {
                            settled = false;
                            let next = match fan_prevp[k] {
                                Some((xp, gp)) if (g - gp).abs() > 1e-12 => x - g * (x - xp) / (g - gp),
                                _ => x + g,
                            };
                            fan_prevp[k] = Some((x, g));
                            fan_dp[k] = next;
                        }
                    }
                }
                if steady_conv && settled {
                    simple_ok = true;
                    break;
                }
                outer_steps += usize::from(!settled);
                for (k, f) in inlet_fans.iter().enumerate() {
                    let v = fan_x[k] / (f.1.len() as f64 * h * h);
                    for &(i, d) in &fan_cells[k] {
                        uf[i][d] = if d % 2 == 1 { -v } else { v };
                    }
                }
                best = (f64::INFINITY, it);
                if step_end {
                    // ---- end of a time step
                    if energy && !buoyant {
                        bicg_total += solve_energy(&uf, &nu_eff, &nu_wall, &mut temp, None, Some(&t_old))?;
                    }
                    step += 1;
                    let time = step as f64 * dt;
                    force_hist.push((time, solid_force(&p, &uc, &nu_wall)));
                    if time >= st.average_from * st.end_time - 0.5 * dt {
                        for i in 0..nf {
                            for q in 0..3 {
                                tavg_uc[i][q] += uc[i][q];
                            }
                            tavg_p[i] += p[i];
                        }
                        for (a, t) in tavg_t.iter_mut().zip(&temp) {
                            *a += t;
                        }
                        tavg_n += 1;
                    }
                    if step % frame_stride == 0 || step == nsteps {
                        let mut fields = std::collections::BTreeMap::new();
                        fields.insert(Field::Velocity, fluid_nodes(&|i| (uc[i][0].powi(2) + uc[i][1].powi(2) + uc[i][2].powi(2)).sqrt()));
                        fields.insert(Field::VelocityX, fluid_nodes(&|i| uc[i][0]));
                        fields.insert(Field::VelocityY, fluid_nodes(&|i| uc[i][1]));
                        fields.insert(Field::VelocityZ, fluid_nodes(&|i| uc[i][2]));
                        fields.insert(Field::FluidPressure, fluid_nodes(&|i| p[i]));
                        res.frames.push(TimeFrame { time, disp: None, temp: energy.then(|| temp_nodes(&temp)), fields });
                    }
                    prog.report(0.02 + 0.95 * step as f64 / nsteps as f64, &format!("time step {step}/{nsteps} (t = {time:.4} s), {inner} iterations"))?;
                    if let Some(s0) = sst.as_mut() {
                        s0.k_old.clone_from(&s0.k);
                        s0.w_old.clone_from(&s0.w);
                    }
                    u_old2.clone_from(&u_old);
                    u_old.clone_from(&uc);
                    uf_n2.clone_from(&uf_n);
                    uf_n.clone_from(&uf);
                    t_old.clone_from(&temp);
                    inner = 0;
                    if step >= nsteps {
                        simple_ok = true;
                        break;
                    }
                }
            }
            let worst = du.max(mres * 0.1);
            if worst < 0.5 * best.0 {
                best = (worst, it);
            }
            // stalled (oscillating, unsteady flow): hand over to the projection method
            if scheme != "simple" && !has_fans && !transient && !sst_on && it > best.1 + 400 {
                stalled = true;
                break;
            }
        }
        if !simple_ok {
            let why = if du.is_finite() { format!("it did not settle (change {du:.1e}, continuity {mres:.1e} after {simple_iters} iterations)") } else { "it diverged".to_string() };
            if scheme == "simple" || has_fans || transient || sst_on || !stalled {
                if !du.is_finite() {
                    bail!("CFD (SIMPLE) diverged; try the projection scheme, a coarser mesh or a lower inlet velocity");
                }
                res.warnings.push(format!("SIMPLE is not fully converged: {why}. Raise max iterations or use the projection scheme for unsteady flows."));
                simple_ok = true; // keep the result
            } else {
                fallback_note = Some(format!("SIMPLE {why}; solved with the projection method instead"));
                uf.iter_mut().for_each(|v| *v = [0.0; 6]);
                uc.iter_mut().for_each(|v| *v = [0.0; 3]);
                p.iter_mut().for_each(|v| *v = 0.0);
                temp.iter_mut().for_each(|v| *v = t_ref);
                last_energy_t.clone_from(&temp);
                nu_eff.iter_mut().for_each(|v| *v = nu);
                nu_wall.iter_mut().for_each(|v| *v = nu);
            }
        }
    }
    while !simple_ok && iters < max_it {
        iters += 1;
        let umax = uc.par_iter().map(|u| u[0].abs().max(u[1].abs()).max(u[2].abs())).reduce(|| 0.0, f64::max);
        let uscale = umax.max(uref).max(1e-9);
        let numax = nu_eff.iter().cloned().fold(nu, f64::max);
        let dt = (0.35 * h / umax.max(uref).max(1e-12)).min(0.15 * h * h / numax);

        // LVEL viscosity update
        if lvel && (iters % 5 == 1) {
            nu_eff.par_iter_mut().zip(nu_wall.par_iter_mut()).enumerate().for_each(|(i, (v, w))| {
                let sp = (uc[i][0].powi(2) + uc[i][1].powi(2) + uc[i][2].powi(2)).sqrt();
                let (local, _) = lvel_law(sp * wall_dist[i] / nu);
                *v = nu * local;
                // wall faces are half a cell from the centre
                *w = nu * lvel_law(sp * 0.5 * h / nu).1;
            });
        }
        // energy (implicit, quasi-steady) every few iterations
        // two-way coupling only with buoyancy; forced convection solves energy once at the end
        if buoyant && (iters % energy_every == 1 || iters == 1) {
            let tb = std::time::Instant::now();
            let its = solve_energy(&uf, &nu_eff, &nu_wall, &mut temp, None, None)?;
            bicg_total += its;
            if std::env::var_os("SIMCRAFT_PROFILE").is_some() {
                eprintln!("[cht] it {iters}: energy {its} BiCGSTAB its, {:.3} s", tb.elapsed().as_secs_f64());
            }
            let tr = temp.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - temp.iter().cloned().fold(f64::INFINITY, f64::min);
            t_change = temp.iter().zip(&last_energy_t).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max) / tr.max(1e-6);
            last_energy_t.clone_from(&temp);
        }

        // 1. cell tendency
        let temp_ref = &temp;
        ustar.par_iter_mut().enumerate().for_each(|(i, us)| {
            for comp in 0..3 {
                let phi = uc[i][comp];
                let mut adv = 0.0;
                let mut dif = 0.0;
                for d in 0..6 {
                    let out = if d % 2 == 1 { 1.0 } else { -1.0 };
                    let un = uf[i][d] * out; // outward normal velocity
                    let gv = ghost(i, d, comp, &uc);
                    let nuf = match nb[i][d] {
                        Bc::Fluid(j) => 0.5 * (nu_eff[i] + nu_eff[j]),
                        Bc::Wall | Bc::Moving(_) => nu_wall[i],
                        _ => nu_eff[i],
                    };
                    let face_val = match nb[i][d] {
                        Bc::Fluid(_) => {
                            if un.abs() * h <= 2.0 * nuf {
                                0.5 * (phi + gv)
                            } else if un > 0.0 {
                                phi
                            } else {
                                gv
                            }
                        }
                        Bc::Inlet(..) => 0.5 * (phi + gv),
                        _ => phi,
                    };
                    adv += un * (face_val - phi) / h;
                    dif += nuf * (gv - phi) / (h * h);
                }
                let body = if buoyant { -beta * (temp_ref[fluid_elems[i]] - t_ref) * g[comp] } else { 0.0 };
                let sink = if part_of[i] != usize::MAX {
                    let pt = &parts[part_of[i]];
                    pt.nuk + 0.5 * pt.c2 * (uc[i][0].powi(2) + uc[i][1].powi(2) + uc[i][2].powi(2)).sqrt()
                } else {
                    0.0
                };
                us[comp] = (phi + dt * (-adv + dif + body)) / (1.0 + dt * sink);
            }
        });
        // 2. provisional face velocities
        uf.par_iter_mut().enumerate().for_each(|(i, ufi)| {
            for d in 0..6 {
                let ax = d / 2;
                ufi[d] = match nb[i][d] {
                    Bc::Fluid(j) => 0.5 * (ustar[i][ax] + ustar[j][ax]),
                    Bc::Wall | Bc::Slip | Bc::Moving(_) => 0.0,
                    Bc::Inlet(v, _) => {
                        if d % 2 == 1 {
                            -v
                        } else {
                            v
                        }
                    }
                    Bc::Outlet(_) => ustar[i][ax],
                };
            }
        });
        // 3. pressure Poisson
        rhs.par_iter_mut().enumerate().for_each(|(i, r)| {
            let div = (uf[i][1] - uf[i][0] + uf[i][3] - uf[i][2] + uf[i][5] - uf[i][4]) / h;
            *r = -(rho * h * h / dt) * div + outlet_rhs[i];
        });
        let tp = std::time::Instant::now();
        cg_total += match (&psolver, &mg) {
            (Some(s), _) => s.solve(&a, &rhs, &mut p, 1e-7, &prog.check_scalar())?,
            (None, Some(m)) => m.solve_cancellable(&rhs, &mut p, 1e-3, 500, prog.cancel)?,
            _ => unreachable!(),
        };
        t_pressure += tp.elapsed().as_secs_f64();
        let snapshot = if profile && iters.is_multiple_of(200) { Some(uc.clone()) } else { None };
        // 4. correct faces, recompute cell velocities
        let k = dt / rho;
        let pr = &p;
        change = uf
            .par_iter_mut()
            .zip(uc.par_iter_mut())
            .enumerate()
            .map(|(i, (ufi, uci))| {
                let mut corr = [0.0f64; 6];
                for d in 0..6 {
                    let sgn = if d % 2 == 1 { 1.0 } else { -1.0 };
                    corr[d] = match nb[i][d] {
                        Bc::Fluid(j) => -k * sgn * (pr[j] - pr[i]) / h,
                        Bc::Outlet(po) => -k * sgn * (po - pr[i]) / (h / 2.0),
                        _ => 0.0,
                    };
                    ufi[d] += corr[d];
                }
                // cell velocity: its own provisional value plus the mean face pressure correction
                // (re-averaging the face velocities would smooth the field like an extra viscosity h²/4Δt)
                let us = ustar[i];
                let new = [us[0] + 0.5 * (corr[0] + corr[1]), us[1] + 0.5 * (corr[2] + corr[3]), us[2] + 0.5 * (corr[4] + corr[5])];
                let mut c = 0.0f64;
                for q in 0..3 {
                    c = c.max((new[q] - uci[q]).abs());
                }
                *uci = new;
                c
            })
            .reduce(|| 0.0, f64::max);
        // relative velocity change per flow-through time of the domain: (Δu/Δt)·L / U²
        change = change / dt * ldomain / (uscale * uscale);
        if let Some(old) = &snapshot {
            let (mut bi, mut bv) = (0usize, 0.0f64);
            for i in 0..nf {
                for q in 0..3 {
                    let d = (uc[i][q] - old[i][q]).abs();
                    if d > bv {
                        bv = d;
                        bi = i;
                    }
                }
            }
            let c = mesh.elem_cell[fluid_elems[bi]];
            eprintln!("[cfd]   max change {bv:.3e} m/s at cell {:?} of {:?}, u = {:?}, ν_eff/ν = {:.1}, bc {:?}", c, mesh.dims, uc[bi], nu_eff[bi] / nu, nb[bi]);
        }
        if profile && iters.is_multiple_of(200) {
            eprintln!("[cfd] it {iters}: {:.1} ms/it ({:.1} ms pressure), dt {dt:.2e}, change {change:.2e}, cg {cg_total}", 1e3 * t_loop.elapsed().as_secs_f64() / iters as f64, 1e3 * t_pressure / iters as f64);
        }
        if iters.is_multiple_of(20) {
            let conv = (1.0f64.ln() - change.max(1e-12).ln()).max(0.0) / (1.0f64.ln() - TOL.ln()) * 10.0;
            let frac = (iters as f64 / max_it as f64).max(1.0 - conv / 10.0).min(0.97);
            let tmsg = if buoyant { format!(", ΔT {:.1e}", t_change) } else { String::new() };
            prog.report(frac, &format!("CFD iteration {iters}, change {change:.2e}{tmsg}"))?;
        } else {
            prog.check()?;
        }
        if !change.is_finite() {
            bail!("CFD diverged; try a coarser mesh or a lower inlet velocity");
        }
        if change < TOL && iters > 30 && (!buoyant || t_change < 1e-5) {
            break;
        }
        // not settling: average the (unsteady) flow over the rest of the run
        if iters * 10 >= max_it * 6 {
            if avg_n == 0 {
                avg_start_time = sim_time;
            }
            avg_n += 1;
            for i in 0..nf {
                for d in 0..6 {
                    avg_uf[i][d] += uf[i][d];
                }
                for q in 0..3 {
                    avg_uc[i][q] += uc[i][q];
                }
                avg_p[i] += p[i];
            }
            if buoyant {
                for (a, t) in avg_t.iter_mut().zip(&temp) {
                    *a += t;
                }
            }
        }
        sim_time += dt;
    }
    let converged = simple_ok || (change < TOL && (!buoyant || t_change < 1e-5));
    if !converged && avg_n > 0 {
        let k = 1.0 / avg_n as f64;
        for i in 0..nf {
            for d in 0..6 {
                uf[i][d] = avg_uf[i][d] * k;
            }
            for q in 0..3 {
                uc[i][q] = avg_uc[i][q] * k;
            }
            p[i] = avg_p[i] * k;
        }
        if buoyant {
            for (t, a) in temp.iter_mut().zip(&avg_t) {
                *t = a * k;
            }
        }
        let span = sim_time - avg_start_time;
        let through = span * uref.max(1e-12) / ldomain;
        res.warnings.push(format!(
            "the flow is unsteady (vortex shedding or plumes; change still {change:.1e} after {iters} iterations): velocities, pressures and temperatures are averaged over the last {avg_n} iterations ({span:.3} s{}). Raise max iterations for a longer average.",
            if uref > 0.0 { format!(", ≈ {through:.1} flow-through times") } else { String::new() }
        ));
        res.note = "time-averaged unsteady flow".into();
    }
    if energy && !transient {
        bicg_total += solve_energy(&uf, &nu_eff, &nu_wall, &mut temp, None, None)?;
        // radiation is non-linear in T: re-linearise until the temperatures settle
        if tbc.values().any(|b| matches!(b, Tbc::Rad(..))) {
            for _ in 0..60 {
                let old = temp.clone();
                bicg_total += solve_energy(&uf, &nu_eff, &nu_wall, &mut temp, None, None)?;
                if temp.iter().zip(&old).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max) < 1e-4 {
                    break;
                }
            }
        }
    }
    if let Some(n) = &fallback_note {
        res.warnings.push(n.clone());
    }
    res.info.iterations = if simple_ok { simple_iters } else { iters };
    res.info.dofs = nf * 4 + if energy { ne } else { 0 };
    res.info.solver = format!(
        "{} ({}{}), {}{}",
        if simple_ok { format!("SIMPLE, {mom_total} momentum BiCGSTAB iterations") } else { "projection method".into() },
        if lvel { "LVEL turbulence".to_string() } else if sst_on { format!("k-ω SST, {turb_total} turbulence BiCGSTAB iterations") } else { "laminar".to_string() },
        if buoyant { ", buoyancy" } else { "" },
        match (&psolver, &mg) {
            _ if simple_ok => format!("{cg_total} pressure-correction PCG iterations"),
            (_, Some(m)) => format!("{m_levels}-level multigrid CG, {cg_total} pressure iterations", m_levels = m.levels()),
            (Some(_), _) if cg_total > 0 => format!("{cg_total} pressure CG iterations"),
            (Some(s), _) => s.name(),
            _ => String::new(),
        },
        if energy { format!(", energy BiCGSTAB {bicg_total} iterations") } else { String::new() }
    );

    // ---------------------------------------------------------------- transient results
    if transient {
        if tavg_n > 0 {
            let k = 1.0 / tavg_n as f64;
            res.extra.insert(Field::VelocityMean, fluid_nodes(&|i| (tavg_uc[i][0].powi(2) + tavg_uc[i][1].powi(2) + tavg_uc[i][2].powi(2)).sqrt() * k));
            res.extra.insert(Field::FluidPressureMean, fluid_nodes(&|i| tavg_p[i] * k));
            if energy {
                let ta: Vec<f64> = tavg_t.iter().map(|v| v * k).collect();
                res.extra.insert(Field::TemperatureMean, temp_nodes(&ta));
            }
        }
        let from = st.average_from * st.end_time;
        let win: Vec<&(f64, [f64; 3])> = force_hist.iter().filter(|(t, _)| *t >= from - 0.5 * dt).collect();
        if !win.is_empty() {
            let n = win.len() as f64;
            let mean = [0, 1, 2].map(|c| win.iter().map(|w| w.1[c]).sum::<f64>() / n);
            let sd = [0, 1, 2].map(|c| (win.iter().map(|w| (w.1[c] - mean[c]).powi(2)).sum::<f64>() / n).sqrt());
            for (c, ax) in ["X", "Y", "Z"].iter().enumerate() {
                res.quantity(&format!("Mean force on solids {ax} (time-averaged)"), mean[c], "N");
                res.quantity(&format!("Force fluctuation on solids {ax} (rms)"), sd[c], "N");
            }
            // shedding frequency: zero crossings of the most oscillating force component
            let c = (0..3).max_by(|&a, &b| sd[a].total_cmp(&sd[b])).unwrap();
            if sd[c] > 1e-6 * mean.iter().map(|v| v.abs()).fold(sd[c], f64::max) && win.len() > 8 {
                let mut cross = Vec::new();
                for w in win.windows(2) {
                    let (a, b) = (w[0].1[c] - mean[c], w[1].1[c] - mean[c]);
                    if a < 0.0 && b >= 0.0 {
                        cross.push(w[0].0 + (w[1].0 - w[0].0) * (-a) / (b - a));
                    }
                }
                if cross.len() >= 3 {
                    let f = (cross.len() - 1) as f64 / (cross[cross.len() - 1] - cross[0]);
                    res.quantity(&format!("Shedding frequency (force {})", ["X", "Y", "Z"][c]), f, "Hz");
                }
            }
        }
        res.history = force_hist.iter().map(|(t, f)| (*t, f[0])).collect();
        res.history_label = "force on solids X [N]".into();
        res.history_x = "time [s]".into();
        res.series.push(("force on solids Y [N]".into(), force_hist.iter().map(|(t, f)| (*t, f[1])).collect(), true));
        res.series.push(("force on solids Z [N]".into(), force_hist.iter().map(|(t, f)| (*t, f[2])).collect(), true));
        res.quantity("Time steps", step as f64, "");
        res.quantity("Time step", dt, "s");
        res.quantity("SIMPLE iterations per time step (mean)", inner_total as f64 / step.max(1) as f64, "");
        res.note = format!("transient flow over {} s: the time slider shows instantaneous fields; time-averaged fields from t = {:.4} s", float(st.end_time), from);
    }

    // ---------------------------------------------------------------- forces and flows
    let mut force = [0.0f64; 3];
    for i in 0..nf {
        for d in 0..6 {
            if !matches!(nb[i][d], Bc::Wall | Bc::Moving(_)) {
                continue;
            }
            let e = fluid_elems[i];
            if neighbour(e, d).is_none() {
                continue; // enclosure wall, not a part
            }
            let ax = d / 2;
            let sgn = if d % 2 == 1 { 1.0 } else { -1.0 };
            force[ax] += p[i] * h * h * sgn;
            for comp in 0..3 {
                if comp != ax {
                    force[comp] += rho * nu_wall[i] * h * h * uc[i][comp] / (h / 2.0);
                }
            }
        }
    }
    res.quantity("Force on solids X (drag)", force[0], "N");
    res.quantity("Force on solids Y", force[1], "N");
    res.quantity("Force on solids Z (lift)", force[2], "N");
    let ure = if uref > 0.0 { uref } else { uc.iter().map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt()).fold(0.0, f64::max) };
    res.quantity("Reynolds number (reference velocity, part size)", ure * lchar / nu, "");
    let mut key_to_cell: HashMap<(u32, u8), (usize, usize)> = HashMap::new();
    for i in 0..nf {
        for d in 0..6 {
            if matches!(nb[i][d], Bc::Inlet(..) | Bc::Outlet(_)) {
                key_to_cell.insert((fluid_elems[i] as u32, d as u8), (i, d));
            }
        }
    }
    let mut carried = 0.0;
    for (id, label, keys) in &load_faces {
        let (mut q, mut pa, mut n) = (0.0f64, 0.0f64, 0.0f64);
        for k in keys {
            if let Some(&(i, d)) = key_to_cell.get(k) {
                let out = if d % 2 == 1 { 1.0 } else { -1.0 };
                let qf = uf[i][d] * out * h * h;
                q += qf;
                pa += p[i];
                n += 1.0;
                if energy {
                    let tf = match nb[i][d] {
                        Bc::Inlet(_, tin) => tin,
                        _ if qf < 0.0 => t_ref,
                        _ => temp[fluid_elems[i]],
                    };
                    carried += rcp * qf * tf;
                }
            }
        }
        res.reactions.push(Reaction { load_id: *id, label: label.clone(), value: [float(q), float(pa / n.max(1.0)), 0.0] });
        if label == "Velocity Inlet" {
            res.quantity("Inlet pressure", pa / n.max(1.0), "Pa");
        }
    }

    // ---------------------------------------------------------------- flow components
    for (k, pt) in parts.iter().enumerate() {
        let a = pt.axis;
        let in_body = |i: usize| part_of[i] == k;
        let q = part_flow(k, &uf); // m³/s along +axis (fans: along their direction)
        // static pressure 2–4 cells up- and downstream, over the part's cross-section (the
        // pressure jump is spread over a cell or two either side by the discretisation)
        let walk = |mut i: usize, d: usize, n: usize| -> Option<usize> {
            for _ in 0..n {
                match nb[i][d] {
                    Bc::Fluid(j) => i = j,
                    _ => return None,
                }
            }
            Some(i)
        };
        let (mut plo, mut nlo, mut phi, mut nhi) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..nf {
            if !in_body(i) {
                continue;
            }
            if matches!(nb[i][2 * a], Bc::Fluid(j) if !in_body(j)) {
                for n in 2..=4 {
                    if let Some(j) = walk(i, 2 * a, n) {
                        plo += p[j];
                        nlo += 1.0;
                    }
                }
            }
            if matches!(nb[i][2 * a + 1], Bc::Fluid(j) if !in_body(j)) {
                for n in 2..=4 {
                    if let Some(j) = walk(i, 2 * a + 1, n) {
                        phi += p[j];
                        nhi += 1.0;
                    }
                }
            }
        }
        let dp = if nlo > 0.0 && nhi > 0.0 { (plo / nlo - phi / nhi) * q.signum() } else { f64::NAN };
        let tag = format!("{} #{} ({})", pt.label, pt.id, pt.name);
        res.quantity(&format!("{tag}: flow"), q.abs() * 3600.0, "m³/h");
        if let Some((_, _)) = &pt.fan {
            res.quantity(&format!("{tag}: operating pressure rise"), fan_dp[k], "Pa");
        } else if dp.is_finite() {
            res.quantity(&format!("{tag}: pressure drop"), dp, "Pa");
        }
        if let Some(z) = pt.zeta {
            res.quantity(&format!("{tag}: loss coefficient ζ"), z, "");
        }
    }
    for (k, f) in inlet_fans.iter().enumerate() {
        let pin = fan_cells[k].iter().map(|&(i, _)| p[i]).sum::<f64>() / fan_cells[k].len() as f64;
        res.quantity(&format!("Fan #{}: operating flow", f.0), fan_flow(k, &uf) * 3600.0, "m³/h");
        res.quantity(&format!("Fan #{}: operating pressure rise", f.0), pin, "Pa");
    }
    if outer_steps > 0 {
        res.quantity("Fan operating-point iterations", outer_steps as f64, "");
    }
    if let Some((c, idx)) = inlet_fans.first().map(|f| (&f.2, 0usize)).or_else(|| parts.iter().find_map(|p| p.fan.as_ref().map(|(c, _)| (c, 1usize)))) {
        let _ = idx;
        res.history = c.points().iter().map(|p| (p[0], p[1])).collect();
        res.history_label = "fan curve: static pressure [Pa] vs flow [m³/h]".into();
        res.history_x = "flow [m³/h]".into();
    }

    // ---------------------------------------------------------------- energy results
    if energy {
        let generated: f64 = q_elem.iter().sum::<f64>() * h * h * h;
        let kc: Vec<[f64; 3]> = (0..ne).map(|e| k_of(e, &nu_wall)).collect();
        let mut through: Vec<f64> = vec![0.0; model.loads.len()];
        let mut flux_in = 0.0;
        for (&(e, d), bc) in &tbc {
            let e = e as usize;
            match *bc {
                Tbc::Fixed(tw, li) => through[li] += 2.0 * kc[e][d as usize / 2] * h * (tw - temp[e]),
                Tbc::Conv(hc, ta, li) => through[li] += (ta - temp[e]) / (1.0 / (2.0 * kc[e][d as usize / 2] * h) + 1.0 / (hc * a2)),
                Tbc::Rad(eps, ta, li) => through[li] += (ta - temp[e]) / (1.0 / (2.0 * kc[e][d as usize / 2] * h) + 1.0 / (h_rad(eps, temp[e], ta) * a2)),
                Tbc::Flux(q) => flux_in += q * a2,
            }
        }
        let mut boundary_in = flux_in;
        for (li, it) in model.loads.iter().enumerate() {
            if matches!(it.load, Load::Temperature { .. } | Load::Convection { .. } | Load::Radiation { .. }) {
                res.quantity(&format!("Heat flow through #{} ({})", it.id, it.load.label()), through[li], "W");
                boundary_in += through[li];
            }
        }
        if has_inlet {
            res.quantity("Heat carried away by the flow", carried, "W");
        }
        if generated > 0.0 {
            res.quantity("Heat generated", generated, "W");
        }
        let total_in = generated + boundary_in.max(0.0) + if carried < 0.0 { -carried } else { 0.0 };
        let total_out = (if carried > 0.0 { carried } else { 0.0 }) + (-boundary_in).max(0.0);
        if total_in > 0.0 {
            res.quantity("Energy balance (out / in)", 100.0 * total_out / total_in, "%");
        }
        // per-body temperatures
        let mut per: std::collections::BTreeMap<String, (f64, f64, f64)> = std::collections::BTreeMap::new();
        for e in 0..ne {
            if fidx[e] != usize::MAX {
                continue;
            }
            let name = mesh.body_names.get(mesh.elem_body[e] as usize).cloned().unwrap_or_default();
            let x = per.entry(name).or_insert((f64::NEG_INFINITY, 0.0, 0.0));
            x.0 = x.0.max(temp[e]);
            x.1 += temp[e];
            x.2 += 1.0;
        }
        for (b, (mx, s, n)) in per {
            res.quantity(&format!("Max temperature of {b}"), mx, "°C");
            res.quantity(&format!("Mean temperature of {b}"), s / n, "°C");
        }
        for (k, pk) in pkgs.iter().enumerate() {
            let cells: Vec<usize> = (0..ne).filter(|&e| pkg_of[e] == k).collect();
            let tj = cells.iter().map(|&e| temp[e]).sum::<f64>() / cells.len().max(1) as f64;
            res.quantity(&format!("Junction temperature of {}", pk.1), tj, "°C");
            // heat leaving through the board side (θJB path)
            let mut qb = 0.0;
            for &e in &cells {
                if let Some(n2) = neighbour(e, pk.3)
                    && pkg_of[n2] != k {
                        let ko = kc[n2][pk.3 / 2]; // wall-function conductivity on the fluid side (as assembled)
                        qb += (temp[e] - temp[n2]) / (1.0 / pk.5 + 1.0 / (2.0 * ko * h));
                    }
            }
            res.quantity(&format!("Heat to the board from {}", pk.1), qb, "W");
        }
        let tfl = fluid_elems.iter().map(|&e| temp[e]).fold(f64::NEG_INFINITY, f64::max);
        res.quantity("Max fluid temperature", tfl, "°C");
        // nodal temperature: solid cells win at interfaces so parts read their own temperature
        let nn = mesh.nodes.len();
        let (mut ts, mut cs, mut tf, mut cf) = (vec![0.0; nn], vec![0u32; nn], vec![0.0; nn], vec![0u32; nn]);
        for (e, en) in mesh.elems.iter().enumerate() {
            for &n in en {
                let n = n as usize;
                if fidx[e] == usize::MAX {
                    ts[n] += temp[e];
                    cs[n] += 1;
                } else {
                    tf[n] += temp[e];
                    cf[n] += 1;
                }
            }
        }
        res.temp = Some((0..nn).map(|n| if cs[n] > 0 { ts[n] / cs[n] as f64 } else if cf[n] > 0 { tf[n] / cf[n] as f64 } else { t_ref }).collect());
        if turbulent {
            let ratio = nu_eff.iter().cloned().fold(0.0, f64::max) / nu;
            res.quantity("Peak turbulent viscosity ratio ν_eff/ν", ratio, "");
        }
    } else if turbulent {
        res.quantity("Peak turbulent viscosity ratio ν_eff/ν", nu_eff.iter().cloned().fold(0.0, f64::max) / nu, "");
    }

    // ---------------------------------------------------------------- nodal flow fields
    let nn = mesh.nodes.len();
    let mut vs = vec![0.0; nn];
    let mut vc = [vec![0.0; nn], vec![0.0; nn], vec![0.0; nn]];
    let mut ps = vec![0.0; nn];
    let mut cnt = vec![0u32; nn];
    for (i, &e) in fluid_elems.iter().enumerate() {
        let v = (uc[i][0].powi(2) + uc[i][1].powi(2) + uc[i][2].powi(2)).sqrt();
        for &n in &mesh.elems[e] {
            let n = n as usize;
            vs[n] += v;
            for c in 0..3 {
                vc[c][n] += uc[i][c];
            }
            ps[n] += p[i];
            cnt[n] += 1;
        }
    }
    for n in 0..nn {
        if cnt[n] > 0 {
            let c = cnt[n] as f64;
            vs[n] /= c;
            ps[n] /= c;
            for v in vc.iter_mut() {
                v[n] /= c;
            }
        }
    }
    res.extra.insert(Field::Velocity, vs);
    let [vx, vy, vz] = vc;
    res.extra.insert(Field::VelocityX, vx);
    res.extra.insert(Field::VelocityY, vy);
    res.extra.insert(Field::VelocityZ, vz);
    res.extra.insert(Field::FluidPressure, ps);
    prog.report(1.0, "done")?;
    Ok(())
}
