//! Full-wave electromagnetics by FDTD (Yee scheme) on the voxel grid, with microwave heating.
//!
//! * Yee grid: E on cell edges, H on cell faces; the mesh's voxel cells give εr, σ and metal
//!   (PEC) per cell. Edge properties average the four cells around the edge; an edge touching a
//!   metal cell is PEC.
//! * Losses: σ_eff = σ + ωε₀εr·tanδ (loss tangent from the material) at the excitation frequency.
//! * Boundary: "pec" = the enclosure is a closed metal cavity (microwave oven); "open" = a
//!   10-cell graded absorbing layer (matched σ/ε = σ*/μ) around the enclosure, with materials
//!   extruded into it so waveguides and boards run into the absorber.
//! * Source: `Load::Port`, a current sheet on the port faces driving E along the polarization axis
//!   (half-sine "te10" profile across the face, or uniform), ramped over 8 periods.
//! * Steady state: running DFT over blocks of whole periods (the time step is chosen so a period
//!   is an integer number of steps) until the delivered and absorbed powers change < 0.5 %.
//! * Normalisation: the fields are scaled so the ports deliver their stated power
//!   (P = −½ Re ∫ E·J* dV), so absorbed power and fields are in W/m³ and V/m.
//! * Runs on the CPU (rayon) or the GPU (f32 WGSL, 8 storage buffers); same algorithm.
//! * Microwave heating: absorbed power per solid element → transient thermal on the solids.

use crate::fem::Prog;
use crate::mesh::{Mesh, REGION_SOLID};
use crate::model::{Load, Model};
use crate::results::*;
use anyhow::{Result, anyhow, bail};
use rayon::prelude::*;
use std::collections::BTreeMap;

const C0: f64 = 299_792_458.0;
const EPS0: f64 = 8.854_187_817e-12;
const MU0: f64 = 1.256_637_062_12e-6;
pub(crate) const NPML: usize = 10;
const RAMP_PERIODS: usize = 8;
const BLOCK_PERIODS: usize = 4;
const TOL: f64 = 0.005;

/// Discretised problem: grid, update coefficients and sources.
pub struct Setup {
    /// Cells per axis including the absorbing padding.
    pub n: [usize; 3],
    pub pad: usize,
    /// Cell size [m]; on a graded grid the reference length of the stored fields.
    pub h: f64,
    /// Grid lines per axis [m], absorbing padding included. Cells may differ in size: the stored fields are then
    /// E·l/h on an edge of length l and H·l'/h on a face whose cell centres are l' apart, which leaves plain
    /// differences in both curls. On cubes of size h they are E and H.
    pub lines: [Vec<f64>; 3],
    pub dt: f64,
    pub freq: f64,
    /// Time steps per RF period (exact).
    pub period: usize,
    /// Node-grid size (n+1)³ product: length of each field component array.
    pub nn: usize,
    /// ca (3·nn) then cb (3·nn) per E edge.
    pub ecoef: Vec<f32>,
    /// da (3·nn) then db (3·nn) per H face.
    pub hcoef: Vec<f32>,
    /// Per cell: εr, σ_eff [S/m], metal, inside the real (unpadded) domain.
    pub cell_eps: Vec<f64>,
    pub cell_sig: Vec<f64>,
    pub cell_pec: Vec<bool>,
    /// Flat field index (component·nn + node) of each source edge, its E decrement amplitude and
    /// current density amplitude [A/m²].
    pub src_idx: Vec<u32>,
    pub src_amp: Vec<f32>,
    pub src_j: Vec<f64>,
    pub power: f64,
    pub cells_per_wavelength: f64,
    pub warnings: Vec<String>,
}

impl Setup {
    pub(crate) fn n1(&self) -> [usize; 3] {
        [self.n[0] + 1, self.n[1] + 1, self.n[2] + 1]
    }
    pub(crate) fn node(&self, i: usize, j: usize, k: usize) -> usize {
        let n1 = self.n1();
        i + n1[0] * (j + n1[1] * k)
    }
    pub(crate) fn cell(&self, i: usize, j: usize, k: usize) -> usize {
        i + self.n[0] * (j + self.n[1] * k)
    }
    pub fn cells(&self) -> usize {
        self.n[0] * self.n[1] * self.n[2]
    }
    /// Width [m] of cell `i` along `a`.
    pub(crate) fn width(&self, a: usize, i: usize) -> f64 {
        self.lines[a][i + 1] - self.lines[a][i]
    }
    /// The grid line along `a` closest to `x` [m].
    pub(crate) fn nearest(&self, a: usize, x: f64) -> usize {
        let l = &self.lines[a];
        let i = l.partition_point(|v| *v < x).clamp(1, l.len() - 1);
        if x - l[i - 1] < l[i] - x { i - 1 } else { i }
    }
    /// The cell that holds the point [m].
    pub(crate) fn cell_at(&self, p: [f64; 3]) -> usize {
        let i: [usize; 3] = std::array::from_fn(|a| self.lines[a].partition_point(|v| *v <= p[a]).clamp(1, self.n[a]) - 1);
        self.cell(i[0], i[1], i[2])
    }
}

fn axis_of(d: u8) -> (usize, bool) {
    ((d / 2) as usize, d % 2 == 1)
}

/// Build the FDTD grid from the mesh (which includes the enclosure) and its RF ports.
pub fn setup(model: &Model, mesh: &Mesh) -> Result<Setup> {
    let freq = model.analysis.frequency_hz;
    let mut s = setup_grid(model, mesh, freq, freq)?;
    add_sheet_ports(model, mesh, &mut s)?;
    Ok(s)
}

/// The FDTD grid without sources: losses evaluated at `freq`, resolution checked at `freq_check`.
pub fn setup_grid(model: &Model, mesh: &Mesh, freq: f64, freq_check: f64) -> Result<Setup> {
    let st = &model.analysis;
    if !(freq > 0.0) || !(freq_check > 0.0) {
        bail!("frequency must be > 0");
    }
    let omega = std::f64::consts::TAU * freq;
    let open = match st.em_boundary.as_str() {
        "pec" => false,
        "open" => true,
        b => bail!("em_boundary must be pec or open, not '{b}'"),
    };
    let h = mesh.h * 1e-3;
    let pad = if open { NPML } else { 0 };
    let md = mesh.dims;
    let n = [md[0] + 2 * pad, md[1] + 2 * pad, md[2] + 2 * pad];
    let ncell = n[0] * n[1] * n[2];
    let n1 = [n[0] + 1, n[1] + 1, n[2] + 1];
    let nn = n1[0] * n1[1] * n1[2];
    if nn as u64 * 6 >= u32::MAX as u64 {
        bail!("grid too large ({} cells); use a larger element size", ncell);
    }
    let mut warnings = Vec::new();

    // ---- cell properties on the mesh grid, then extruded into the padding
    let mats = &mesh.materials;
    let mat_sig: Vec<f64> = mats.iter().map(|m| m.sigma_at(freq)).collect();
    let mat_pec: Vec<bool> = mats
        .iter()
        .zip(&mat_sig)
        .map(|(m, &s)| {
            let good = s > 10.0 * omega * EPS0 * m.relative_permittivity;
            let skin = (2.0 / (omega * MU0 * m.relative_permeability.max(1.0) * s.max(1e-30))).sqrt();
            good && skin < 0.5 * h
        })
        .collect();
    let mcells = md[0] * md[1] * md[2];
    let mut m_eps = vec![1.0f64; mcells];
    let mut m_sig = vec![0.0f64; mcells];
    let mut m_pec = vec![false; mcells];
    let mut lossy_conductor = Vec::new();
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        let mi = mesh.elem_mat[e] as usize;
        let id = c[0] as usize + md[0] * (c[1] as usize + md[1] * c[2] as usize);
        m_eps[id] = mats[mi].relative_permittivity.max(1.0);
        m_sig[id] = mat_sig[mi];
        m_pec[id] = mat_pec[mi];
        if !mat_pec[mi] && mat_sig[mi] > 1e3 && !lossy_conductor.contains(&mats[mi].name) {
            lossy_conductor.push(mats[mi].name.clone());
        }
    }
    if !lossy_conductor.is_empty() {
        warnings.push(format!("{}: conductive but thicker than the cells' skin-depth resolution allows — treated as a lossy medium; refine the mesh or expect approximate losses.", lossy_conductor.join(", ")));
    }
    let mut cell_eps = vec![1.0; ncell];
    let mut cell_sig = vec![0.0; ncell];
    let mut cell_pec = vec![false; ncell];
    for k in 0..n[2] {
        for j in 0..n[1] {
            for i in 0..n[0] {
                let cl = |v: usize, a: usize| v.saturating_sub(pad).min(md[a] - 1);
                let src = cl(i, 0) + md[0] * (cl(j, 1) + md[1] * cl(k, 2));
                let c = i + n[0] * (j + n[1] * k);
                cell_eps[c] = m_eps[src];
                cell_sig[c] = m_sig[src];
                cell_pec[c] = m_pec[src];
            }
        }
    }

    // ---- resolution check
    let max_eps = (0..mcells).filter(|&c| !m_pec[c]).map(|c| m_eps[c]).fold(1.0, f64::max);
    let lambda_min = C0 / (freq_check * max_eps.sqrt());
    let cpw = lambda_min / h;
    if cpw < 3.0 {
        bail!(
            "the mesh is far too coarse for {:.3} GHz: {:.1} cells per wavelength in the densest material (εr = {:.0}); use an element size ≤ {:.2} mm",
            freq_check / 1e9,
            cpw,
            max_eps,
            lambda_min * 1e3 / 10.0
        );
    }
    if cpw < 10.0 {
        warnings.push(format!("only {cpw:.1} cells per wavelength in the densest material (εr = {max_eps:.0}): use an element size ≤ {:.2} mm for accurate fields (≥ 10 cells per wavelength).", lambda_min * 1e3 / 10.0));
    }

    let lines = [0, 1, 2].map(|a| (0..=n[a]).map(|i| mesh.origin[a] * 1e-3 + (i as f64 - pad as f64) * h).collect());
    Ok(assemble(Cells { lines, pad, eps: cell_eps, sig: cell_sig, pec: cell_pec }, &[], freq, h, cpw, warnings))
}

/// Materials of a grid: its lines [m] and the values of each cell, padding included.
pub(crate) struct Cells {
    pub lines: [Vec<f64>; 3],
    pub pad: usize,
    pub eps: Vec<f64>,
    pub sig: Vec<f64>,
    pub pec: Vec<bool>,
}

/// Update coefficients of a grid. `metal` lists edges (component·nn + node) that are perfect conductors by themselves.
pub(crate) fn assemble(cells: Cells, metal: &[u32], freq: f64, h: f64, cpw: f64, warnings: Vec<String>) -> Setup {
    let Cells { lines, pad, eps: cell_eps, sig: cell_sig, pec: cell_pec } = cells;
    let n = [0, 1, 2].map(|a| lines[a].len() - 1);
    let n1 = n.map(|v| v + 1);
    let nn = n1[0] * n1[1] * n1[2];
    let width: [Vec<f64>; 3] = [0, 1, 2].map(|a| lines[a].windows(2).map(|w| w[1] - w[0]).collect());
    // ---- time step: an integer number of steps per period, below the vacuum Courant limit
    let inverse: f64 = width.iter().map(|w| w.iter().fold(f64::INFINITY, |m, v| m.min(*v)).powi(-2)).sum();
    let dt_max = 0.99 / (C0 * inverse.sqrt());
    let period = (1.0 / freq / dt_max).ceil() as usize;
    let dt = 1.0 / freq / period as f64;

    // ---- absorbing-layer profile κ [1/s] (σ_e = ε κ, σ_m = μ0 κ: matched in any medium)
    let kappa_along = |pos: f64, a: usize| -> f64 {
        if pad == 0 {
            return 0.0;
        }
        let lo = pad as f64;
        let hi = (n[a] - pad) as f64;
        let (d, w) = if pos < lo { ((lo - pos) / pad as f64, width[a][0]) } else if pos > hi { ((pos - hi) / pad as f64, width[a][n[a] - 1]) } else { (0.0, h) };
        3.2 * C0 / w * d.min(1.0).powi(3)
    };
    let kappa = |p: [f64; 3]| kappa_along(p[0], 0) + kappa_along(p[1], 1) + kappa_along(p[2], 2);

    // ---- E coefficients per edge
    let mut ecoef = vec![0.0f32; 6 * nn];
    let mut hcoef = vec![0.0f32; 6 * nn];
    let (ca, cb) = ecoef.split_at_mut(3 * nn);
    ca.par_chunks_mut(nn).zip(cb.par_chunks_mut(nn)).enumerate().for_each(|(a, (ca, cb))| {
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        for idx in 0..nn {
            let p = [idx % n1[0], (idx / n1[0]) % n1[1], idx / (n1[0] * n1[1])];
            if p[a] >= n[a] || p[b] == 0 || p[b] >= n[b] || p[c] == 0 || p[c] >= n[c] {
                continue; // not an edge, or tangential on the outer wall (PEC)
            }
            let (mut eps, mut sig, mut pec) = (0.0, 0.0, false);
            // face the edge pierces, halfway to the next edges on every side
            let face = 0.25 * (width[b][p[b] - 1] + width[b][p[b]]) * (width[c][p[c] - 1] + width[c][p[c]]);
            for (db, dc) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let mut q = p;
                q[b] -= db;
                q[c] -= dc;
                let cid = q[0] + n[0] * (q[1] + n[1] * q[2]);
                let share = 0.25 * width[b][q[b]] * width[c][q[c]] / face;
                eps += cell_eps[cid] * share;
                sig += cell_sig[cid] * share;
                pec |= cell_pec[cid];
            }
            if pec {
                continue;
            }
            let mut pos = [p[0] as f64, p[1] as f64, p[2] as f64];
            pos[a] += 0.5;
            let e = EPS0 * eps;
            let s = sig + e * kappa(pos);
            let x = s * dt / (2.0 * e);
            ca[idx] = ((1.0 - x) / (1.0 + x)) as f32;
            cb[idx] = (dt * width[a][p[a]] / (e * face) / (1.0 + x)) as f32;
        }
    });
    let (da, db) = hcoef.split_at_mut(3 * nn);
    da.par_chunks_mut(nn).zip(db.par_chunks_mut(nn)).enumerate().for_each(|(a, (da, db))| {
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        for idx in 0..nn {
            let p = [idx % n1[0], (idx / n1[0]) % n1[1], idx / (n1[0] * n1[1])];
            if p[b] >= n[b] || p[c] >= n[c] {
                continue;
            }
            let mut pos = [p[0] as f64, p[1] as f64, p[2] as f64];
            pos[b] += 0.5;
            pos[c] += 0.5;
            let x = kappa(pos) * dt / 2.0;
            da[idx] = ((1.0 - x) / (1.0 + x)) as f32;
            let across = match p[a] {
                0 => width[a][0],
                i if i == n[a] => width[a][n[a] - 1],
                i => 0.5 * (width[a][i - 1] + width[a][i]),
            };
            db[idx] = (dt * across / (MU0 * width[b][p[b]] * width[c][p[c]]) / (1.0 + x)) as f32;
        }
    });

    for &k in metal {
        (ecoef[k as usize], ecoef[3 * nn + k as usize]) = (0.0, 0.0);
    }

    Setup {
        n,
        pad,
        h,
        lines,
        dt,
        freq,
        period,
        nn,
        ecoef,
        hcoef,
        cell_eps,
        cell_sig,
        cell_pec,
        src_idx: vec![],
        src_amp: vec![],
        src_j: vec![],
        power: 0.0,
        cells_per_wavelength: cpw,
        warnings,
    }
}

/// RF ports (`Load::Port`): current sheets on their faces.
pub fn add_sheet_ports(model: &Model, mesh: &Mesh, s: &mut Setup) -> Result<()> {
    let nn = s.nn;
    let h = s.h;
    let pad = s.pad;
    // ---- ports
    let ports: Vec<(&Vec<String>, f64, usize, &String)> = model
        .loads
        .iter()
        .filter_map(|l| match &l.load {
            Load::Port { faces, power, polarization, profile } => Some((faces, *power, polarization.idx(), profile)),
            _ => None,
        })
        .collect();
    if ports.is_empty() {
        bail!("add an RF port (add_port): the faces where the microwave power enters, e.g. a waveguide opening on the cavity wall");
    }
    let total: f64 = ports.iter().map(|p| p.1.max(0.0)).sum();
    if !(total > 0.0) {
        bail!("port power must be > 0 W");
    }
    s.power = total;
    let mut src: BTreeMap<u32, f64> = BTreeMap::new();
    let mut skipped = 0usize;
    for (faces, power, pol, profile) in ports {
        let fids = mesh.resolve_faces(faces)?;
        let jp = (power.max(0.0) / total).sqrt();
        // tangential axes of the faces; u = across-face axis perpendicular to the polarization
        let mut u_rng = (usize::MAX, 0usize);
        let mut info = Vec::new();
        for &fi in &fids {
            let f = &mesh.faces[fi as usize];
            let (a, plus) = axis_of(f.dir);
            if a == pol {
                bail!("port polarization {} is normal to port face '{}': choose an axis lying in the face", ["x", "y", "z"][pol], faces.join(", "));
            }
            let q = 3 - a - pol;
            let c = mesh.elem_cell[f.elem as usize];
            let cell = [c[0] as usize + pad, c[1] as usize + pad, c[2] as usize + pad];
            u_rng = (u_rng.0.min(cell[q]), u_rng.1.max(cell[q] + 1));
            info.push((a, plus, q, cell));
        }
        for (a, plus, q, cell) in info {
            for dq in 0..2 {
                let mut p = cell;
                p[a] = cell[a] + plus as usize;
                p[q] = cell[q] + dq;
                let w = if profile == "uniform" {
                    1.0
                } else {
                    let span = (u_rng.1 - u_rng.0) as f64;
                    (std::f64::consts::PI * (p[q] - u_rng.0) as f64 / span).sin()
                };
                if w <= 1e-9 {
                    continue;
                }
                // a source on a metal/boundary edge does nothing: step off it, outward first
                let mut placed = None;
                for shift in [0i64, if plus { 1 } else { -1 }, if plus { -1 } else { 1 }] {
                    let pa = p[a] as i64 + shift;
                    if pa < 0 || pa as usize > s.n[a] {
                        continue;
                    }
                    let mut pp = p;
                    pp[a] = pa as usize;
                    let idx = pol * nn + s.node(pp[0], pp[1], pp[2]);
                    if s.ecoef[3 * nn + idx] != 0.0 {
                        placed = Some(idx as u32);
                        break;
                    }
                }
                match placed {
                    Some(idx) => *src.entry(idx).or_insert(0.0) = jp * w,
                    None => skipped += 1,
                }
            }
        }
    }
    if src.is_empty() {
        bail!("the port faces lie entirely on metal: put the port on a face that borders air or a dielectric");
    }
    if skipped > 0 {
        s.warnings.push(format!("{skipped} port edges touch metal and were left out"));
    }
    for (idx, j) in src {
        s.src_idx.push(idx);
        s.src_amp.push((s.ecoef[3 * nn + idx as usize] as f64 * h * j) as f32);
        s.src_j.push(j);
    }
    Ok(())
}

/// H^{n+1/2} from E^n (no sources).
fn step_h(s: &Setup, e: &[f32], h: &mut [f32]) {
    let nn = s.nn;
    let n1 = s.n1();
    let (sy, sz) = (n1[0], n1[0] * n1[1]);
    let (da, db) = s.hcoef.split_at(3 * nn);
    let e: [&[f32]; 3] = [&e[..nn], &e[nn..2 * nn], &e[2 * nn..]];
    h.par_chunks_mut(nn).enumerate().for_each(|(a, ha)| {
        // component a: the curl of the other two, each stepped along the other's axis
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        let step = [1, sy, sz];
        let last = |axis: usize, i: usize| axis != a && i + 1 >= n1[axis];
        ha.par_chunks_mut(sz).enumerate().for_each(|(k, plane)| {
            if last(2, k) {
                return;
            }
            for (j, row) in plane.chunks_mut(sy).enumerate() {
                if last(1, j) {
                    continue;
                }
                let at = k * sz + j * sy;
                let n = if a == 0 { sy } else { sy - 1 };
                let (da, db) = (&da[a * nn + at..][..n], &db[a * nn + at..][..n]);
                let (c0, c1) = (&e[c][at..][..n], &e[c][at + step[b]..][..n]);
                let (b0, b1) = (&e[b][at..][..n], &e[b][at + step[c]..][..n]);
                for (i, v) in row[..n].iter_mut().enumerate() {
                    *v = da[i] * *v - db[i] * ((c1[i] - c0[i]) - (b1[i] - b0[i]));
                }
            }
        });
    });
}

/// Loop integral ∮H·dl around E edge `k` (component·nn + node): the total current [A] through
/// the edge's dual face along +axis (conduction + source + displacement).
fn loop_current(s: &Setup, h: &[f32], k: usize) -> f64 {
    let nn = s.nn;
    let n1 = s.n1();
    let (sy, sz) = (n1[0], n1[0] * n1[1]);
    let (a, idx) = (k / nn, k % nn);
    let (hx, hy, hz) = (&h[..nn], &h[nn..2 * nn], &h[2 * nn..]);
    let curl = match a {
        0 => (hz[idx] - hz[idx - sy]) - (hy[idx] - hy[idx - sz]),
        1 => (hx[idx] - hx[idx - sz]) - (hz[idx] - hz[idx - 1]),
        _ => (hy[idx] - hy[idx - 1]) - (hx[idx] - hx[idx - sy]),
    };
    curl as f64
}

/// E^{n+1} from H^{n+1/2} (no sources).
fn step_e(s: &Setup, h: &[f32], e: &mut [f32]) {
    let nn = s.nn;
    let n1 = s.n1();
    let (sy, sz) = (n1[0], n1[0] * n1[1]);
    let (ca, cb) = s.ecoef.split_at(3 * nn);
    let h: [&[f32]; 3] = [&h[..nn], &h[nn..2 * nn], &h[2 * nn..]];
    e.par_chunks_mut(nn).enumerate().for_each(|(a, ea)| {
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        let step = [1, sy, sz];
        // the first plane, row or edge across the component is on the outer wall, where E is held (cb = 0)
        let first = |axis: usize, i: usize| axis != a && i == 0;
        ea.par_chunks_mut(sz).enumerate().for_each(|(k, plane)| {
            if first(2, k) {
                return;
            }
            for (j, row) in plane.chunks_mut(sy).enumerate() {
                if first(1, j) {
                    continue;
                }
                let from = if a == 0 { 0 } else { 1 };
                let (at, n) = (k * sz + j * sy + from, sy - from);
                let (ca, cb) = (&ca[a * nn + at..][..n], &cb[a * nn + at..][..n]);
                let (c1, c0) = (&h[c][at..][..n], &h[c][at - step[b]..][..n]);
                let (b1, b0) = (&h[b][at..][..n], &h[b][at - step[c]..][..n]);
                for (i, v) in row[from..].iter_mut().enumerate() {
                    let next = ca[i] * *v + cb[i] * ((c1[i] - c0[i]) - (b1[i] - b0[i]));
                    *v = if cb[i] == 0.0 { *v } else { next };
                }
            }
        });
    });
}

// ------------------------------------------------------------------ engines

/// Time-stepping backend: CPU or GPU.
trait Engine {
    /// Advance `steps` time steps; accumulate the DFT when `acc`.
    fn run(&mut self, s: &Setup, steps: usize, acc: bool) -> Result<()>;
    fn reset_dft(&mut self) -> Result<()>;
    /// (Σ E cos ωt, Σ E sin ωt) per edge (3·nn each).
    fn dft(&mut self, s: &Setup) -> Result<(Vec<f32>, Vec<f32>)>;
    fn name(&self) -> String;
}

struct Cpu {
    e: Vec<f32>,
    h: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    step: u64,
}

impl Cpu {
    fn new(s: &Setup) -> Cpu {
        let z = || vec![0.0f32; 3 * s.nn];
        Cpu { e: z(), h: z(), re: z(), im: z(), step: 0 }
    }
}

fn ramp(step: f64, s: &Setup) -> f64 {
    let x = (step / (RAMP_PERIODS * s.period) as f64).min(1.0);
    0.5 - 0.5 * (std::f64::consts::PI * x).cos()
}

impl Engine for Cpu {
    fn run(&mut self, s: &Setup, steps: usize, acc: bool) -> Result<()> {
        let nn = s.nn;
        let n1 = s.n1();
        let (sy, sz) = (n1[0], n1[0] * n1[1]);
        let coord = |idx: usize| (idx % n1[0], (idx / n1[0]) % n1[1], idx / sz);
        for _ in 0..steps {
            // H^{n+1/2}
            {
                let e = &self.e;
                let (da, db) = s.hcoef.split_at(3 * nn);
                let (hx, rest) = self.h.split_at_mut(nn);
                let (hy, hz) = rest.split_at_mut(nn);
                let (ex, ey, ez) = (&e[..nn], &e[nn..2 * nn], &e[2 * nn..]);
                hx.par_iter_mut().enumerate().for_each(|(idx, v)| {
                    let (_, j, k) = coord(idx);
                    if j + 1 < n1[1] && k + 1 < n1[2] {
                        *v = da[idx] * *v - db[idx] * ((ez[idx + sy] - ez[idx]) - (ey[idx + sz] - ey[idx]));
                    }
                });
                hy.par_iter_mut().enumerate().for_each(|(idx, v)| {
                    let (i, _, k) = coord(idx);
                    if i + 1 < n1[0] && k + 1 < n1[2] {
                        *v = da[nn + idx] * *v - db[nn + idx] * ((ex[idx + sz] - ex[idx]) - (ez[idx + 1] - ez[idx]));
                    }
                });
                hz.par_iter_mut().enumerate().for_each(|(idx, v)| {
                    let (i, j, _) = coord(idx);
                    if i + 1 < n1[0] && j + 1 < n1[1] {
                        *v = da[2 * nn + idx] * *v - db[2 * nn + idx] * ((ey[idx + 1] - ey[idx]) - (ex[idx + sy] - ex[idx]));
                    }
                });
            }
            // E^{n+1} (DFT of E^n)
            {
                let ph = std::f64::consts::TAU * (self.step % s.period as u64) as f64 / s.period as f64;
                let (c, sn) = (ph.cos() as f32, ph.sin() as f32);
                let h = &self.h;
                let (ca, cb) = s.ecoef.split_at(3 * nn);
                let (hx, hy, hz) = (&h[..nn], &h[nn..2 * nn], &h[2 * nn..]);
                self.e.par_chunks_mut(nn).zip(self.re.par_chunks_mut(nn)).zip(self.im.par_chunks_mut(nn)).enumerate().for_each(|(a, ((ea, ra), ia))| {
                    ea.par_iter_mut().zip(ra.par_iter_mut()).zip(ia.par_iter_mut()).enumerate().for_each(|(idx, ((v, r), im))| {
                        let k = a * nn + idx;
                        if cb[k] == 0.0 {
                            return;
                        }
                        let old = *v;
                        if acc {
                            *r += old * c;
                            *im += old * sn;
                        }
                        let curl = match a {
                            0 => (hz[idx] - hz[idx - sy]) - (hy[idx] - hy[idx - sz]),
                            1 => (hx[idx] - hx[idx - sz]) - (hz[idx] - hz[idx - 1]),
                            _ => (hy[idx] - hy[idx - 1]) - (hx[idx] - hx[idx - sy]),
                        };
                        *v = ca[k] * old + cb[k] * curl;
                    });
                });
            }
            // source J at t^{n+1/2}
            let t = self.step as f64 + 0.5;
            let ph = std::f64::consts::TAU * ((self.step % s.period as u64) as f64 + 0.5) / s.period as f64;
            let amp = (ramp(t, s) * ph.sin()) as f32;
            for (q, &idx) in s.src_idx.iter().enumerate() {
                self.e[idx as usize] -= s.src_amp[q] * amp;
            }
            self.step += 1;
        }
        Ok(())
    }
    fn reset_dft(&mut self) -> Result<()> {
        self.re.iter_mut().for_each(|v| *v = 0.0);
        self.im.iter_mut().for_each(|v| *v = 0.0);
        Ok(())
    }
    fn dft(&mut self, _s: &Setup) -> Result<(Vec<f32>, Vec<f32>)> {
        Ok((self.re.clone(), self.im.clone()))
    }
    fn name(&self) -> String {
        format!("FDTD on CPU ({} threads)", rayon::current_num_threads())
    }
}

const SHADER: &str = r#"
struct P { nx1: u32, ny1: u32, nz1: u32, n: u32, period: u32, ramp: u32, nsrc: u32, acc: u32, row: u32, p1: u32, p2: u32, p3: u32 };
@group(0) @binding(0) var<storage, read_write> E: array<f32>;
@group(0) @binding(1) var<storage, read_write> H: array<f32>;
@group(0) @binding(2) var<storage, read> EC: array<f32>;
@group(0) @binding(3) var<storage, read> HC: array<f32>;
@group(0) @binding(4) var<storage, read_write> D: array<f32>;
@group(0) @binding(5) var<storage, read> SI: array<u32>;
@group(0) @binding(6) var<storage, read> SA: array<f32>;
@group(0) @binding(7) var<storage, read_write> ST: array<u32>;
@group(0) @binding(8) var<uniform> p: P;
const TAU: f32 = 6.2831853;

@compute @workgroup_size(256)
fn update_h(@builtin(global_invocation_id) g: vec3<u32>) {
    let idx = g.x + g.y * p.row;
    if (idx >= p.n) { return; }
    let n = p.n;
    let sy = p.nx1;
    let sz = p.nx1 * p.ny1;
    let i = idx % p.nx1;
    let j = (idx / p.nx1) % p.ny1;
    let k = idx / sz;
    if (j + 1u < p.ny1 && k + 1u < p.nz1) {
        H[idx] = HC[idx] * H[idx] - HC[3u * n + idx] * ((E[2u * n + idx + sy] - E[2u * n + idx]) - (E[n + idx + sz] - E[n + idx]));
    }
    if (i + 1u < p.nx1 && k + 1u < p.nz1) {
        H[n + idx] = HC[n + idx] * H[n + idx] - HC[4u * n + idx] * ((E[idx + sz] - E[idx]) - (E[2u * n + idx + 1u] - E[2u * n + idx]));
    }
    if (i + 1u < p.nx1 && j + 1u < p.ny1) {
        H[2u * n + idx] = HC[2u * n + idx] * H[2u * n + idx] - HC[5u * n + idx] * ((E[n + idx + 1u] - E[n + idx]) - (E[idx + sy] - E[idx]));
    }
}

@compute @workgroup_size(256)
fn update_e(@builtin(global_invocation_id) g: vec3<u32>) {
    let idx = g.x + g.y * p.row;
    if (idx >= p.n) { return; }
    let n = p.n;
    let sy = p.nx1;
    let sz = p.nx1 * p.ny1;
    let i = idx % p.nx1;
    let j = (idx / p.nx1) % p.ny1;
    let k = idx / sz;
    let ph = TAU * f32(ST[0] % p.period) / f32(p.period);
    let c = cos(ph);
    let s = sin(ph);
    let acc = p.acc != 0u;
    if (i + 1u < p.nx1 && j >= 1u && j + 1u < p.ny1 && k >= 1u && k + 1u < p.nz1) {
        let cb = EC[3u * n + idx];
        if (cb != 0.0) {
            let e = E[idx];
            if (acc) { D[idx] += e * c; D[3u * n + idx] += e * s; }
            E[idx] = EC[idx] * e + cb * ((H[2u * n + idx] - H[2u * n + idx - sy]) - (H[n + idx] - H[n + idx - sz]));
        }
    }
    if (j + 1u < p.ny1 && i >= 1u && i + 1u < p.nx1 && k >= 1u && k + 1u < p.nz1) {
        let cb = EC[4u * n + idx];
        if (cb != 0.0) {
            let e = E[n + idx];
            if (acc) { D[n + idx] += e * c; D[4u * n + idx] += e * s; }
            E[n + idx] = EC[n + idx] * e + cb * ((H[idx] - H[idx - sz]) - (H[2u * n + idx] - H[2u * n + idx - 1u]));
        }
    }
    if (k + 1u < p.nz1 && i >= 1u && i + 1u < p.nx1 && j >= 1u && j + 1u < p.ny1) {
        let cb = EC[5u * n + idx];
        if (cb != 0.0) {
            let e = E[2u * n + idx];
            if (acc) { D[2u * n + idx] += e * c; D[5u * n + idx] += e * s; }
            E[2u * n + idx] = EC[2u * n + idx] * e + cb * ((H[n + idx] - H[n + idx - 1u]) - (H[idx] - H[idx - sy]));
        }
    }
}

@compute @workgroup_size(64)
fn inject(@builtin(global_invocation_id) g: vec3<u32>) {
    let t = g.x;
    if (t >= p.nsrc) { return; }
    let st = ST[0];
    let ph = TAU * (f32(st % p.period) + 0.5) / f32(p.period);
    let x = min(1.0, (f32(st) + 0.5) / f32(p.ramp));
    let r = 0.5 - 0.5 * cos(3.14159265 * x);
    E[SI[t]] -= SA[t] * r * sin(ph);
}

@compute @workgroup_size(1)
fn advance() {
    ST[0] = ST[0] + 1u;
}

// Lumped ports, after both updates. SI: per port (first edge, edges, middle edge, 0), then the edges. SA: the source at
// each step of the chunk, then from p2 on what it takes off each edge of SI. ST: the step, then per step and port the
// loop current and the sum of E along the port.
@compute @workgroup_size(1)
fn ports() {
    let t = ST[0];
    let n = p.n;
    let sy = p.nx1;
    let sz = p.nx1 * p.ny1;
    for (var q = 0u; q < p.p1; q++) {
        let first = SI[4u * q];
        let mid = SI[4u * q + 2u];
        let a = mid / n;
        let k = mid % n;
        var turn = 0.0;
        if (a == 0u) { turn = (H[2u * n + k] - H[2u * n + k - sy]) - (H[n + k] - H[n + k - sz]); }
        else if (a == 1u) { turn = (H[k] - H[k - sz]) - (H[2u * n + k] - H[2u * n + k - 1u]); }
        else { turn = (H[n + k] - H[n + k - 1u]) - (H[k] - H[k - sy]); }
        var sum = 0.0;
        for (var m = first; m < first + SI[4u * q + 1u]; m++) {
            let e = E[SI[m]] - SA[p.p2 + m] * SA[t];
            E[SI[m]] = e;
            sum += e;
        }
        let at = 1u + 2u * (t * p.p1 + q);
        ST[at] = bitcast<u32>(turn);
        ST[at + 1u] = bitcast<u32>(sum);
    }
    ST[0] = t + 1u;
}
"#;

pub(crate) struct Gpu {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipes: [wgpu::ComputePipeline; 5],
    bind: wgpu::BindGroup,
    params: wgpu::Buffer,
    ebuf: wgpu::Buffer,
    dbuf: wgpu::Buffer,
    sources: wgpu::Buffer,
    state: wgpu::Buffer,
    staging: wgpu::Buffer,
    groups: (u32, u32),
    params_data: [u32; 12],
    name: String,
    fault: std::sync::Arc<std::sync::Mutex<Option<String>>>,
}

impl Gpu {
    /// Sources as sheets that run at the setup's frequency.
    fn new(s: &Setup) -> Result<Gpu> {
        Self::open(s, &s.src_idx, &s.src_amp, 4, 2 * 3 * s.nn, [0, 0])
    }
    /// `sums`: length of the buffer for running sums; `state`: of the one for the step and records; `extra`: p1 and p2.
    fn open(s: &Setup, src: &[u32], amp: &[f32], state: usize, sums: usize, extra: [u32; 2]) -> Result<Gpu> {
        let adapter = crate::gpu::pick_adapter(false)?;
        let info = adapter.get_info();
        let al = adapter.limits();
        let nn = s.nn;
        let big = (6 * nn * 4) as u64;
        if big > al.max_storage_buffer_binding_size as u64 || big > al.max_buffer_size {
            bail!("FDTD grid ({} MB per buffer) exceeds the GPU's buffer size limit", big / 1_000_000);
        }
        let limits = wgpu::Limits {
            max_storage_buffers_per_shader_stage: 8,
            max_storage_buffer_binding_size: al.max_storage_buffer_binding_size,
            max_buffer_size: al.max_buffer_size,
            ..wgpu::Limits::default()
        };
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("simcraft-fdtd"),
            required_features: wgpu::Features::empty(),
            required_limits: limits,
            experimental_features: Default::default(),
            memory_hints: wgpu::MemoryHints::Performance,
            trace: Default::default(),
        }))
        .map_err(|e| anyhow!("could not open GPU device: {e}"))?;
        let fault: std::sync::Arc<std::sync::Mutex<Option<String>>> = Default::default();
        let f2 = fault.clone();
        device.on_uncaptured_error(std::sync::Arc::new(move |e: wgpu::Error| {
            *f2.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(e.to_string());
        }));
        let oom = device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
        let val = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("fdtd"), source: wgpu::ShaderSource::Wgsl(SHADER.into()) });
        let entry = |binding: u32, ty: wgpu::BufferBindingType| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let rw = wgpu::BufferBindingType::Storage { read_only: false };
        let ro = wgpu::BufferBindingType::Storage { read_only: true };
        let entries = [entry(0, rw), entry(1, rw), entry(2, ro), entry(3, ro), entry(4, rw), entry(5, ro), entry(6, ro), entry(7, rw), entry(8, wgpu::BufferBindingType::Uniform)];
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: None, entries: &entries });
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&bgl)], immediate_size: 0 });
        let mk = |e: &str| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some(e), layout: Some(&pl), module: &module, entry_point: Some(e), compilation_options: Default::default(), cache: None })
        };
        let pipes = [mk("update_h"), mk("update_e"), mk("inject"), mk("advance"), mk("ports")];
        let buf = |label: &str, size: u64, usage: wgpu::BufferUsages| device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: size.max(16).div_ceil(4) * 4, usage, mapped_at_creation: false });
        let st = wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC;
        let f = (3 * nn * 4) as u64;
        let e = buf("E", f, st);
        let h = buf("H", f, st);
        let ec = buf("EC", 2 * f, st);
        let hc = buf("HC", 2 * f, st);
        let d = buf("D", (sums * 4) as u64, st);
        let si = buf("SI", (src.len() * 4) as u64, st);
        let sa = buf("SA", (amp.len() * 4) as u64, st);
        let stp = buf("ST", (state * 4) as u64, st);
        let params = buf("params", 48, wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST);
        let staging = buf("staging", 4 * (3 * nn + state).max(sums) as u64, wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
        queue.write_buffer(&ec, 0, bytemuck::cast_slice(&s.ecoef));
        queue.write_buffer(&hc, 0, bytemuck::cast_slice(&s.hcoef));
        queue.write_buffer(&si, 0, bytemuck::cast_slice(src));
        queue.write_buffer(&sa, 0, bytemuck::cast_slice(amp));
        let nwg = (nn as u32).div_ceil(256);
        let gx = nwg.min(32768);
        let gy = nwg.div_ceil(gx);
        let n1 = s.n1();
        let params_data = [n1[0] as u32, n1[1] as u32, n1[2] as u32, nn as u32, s.period as u32, (RAMP_PERIODS * s.period) as u32, src.len() as u32, 0, gx * 256, extra[0], extra[1], 0];
        queue.write_buffer(&params, 0, bytemuck::cast_slice(&params_data));
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &bgl,
            entries: &[&e, &h, &ec, &hc, &d, &si, &sa, &stp, &params].iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: i as u32, resource: b.as_entire_binding() }).collect::<Vec<_>>(),
        });
        if let Some(err) = pollster::block_on(val.pop()) {
            bail!("GPU setup failed: {err}");
        }
        if let Some(err) = pollster::block_on(oom.pop()) {
            bail!("not enough free GPU memory for the FDTD grid ({} MB): {err}", (f * 9) / 1_000_000);
        }
        crate::gpu::set_last_device(info.name.clone());
        Ok(Gpu { device, queue, pipes, bind, params, ebuf: e, dbuf: d, sources: sa, state: stp, staging, groups: (gx, gy), params_data, name: info.name, fault })
    }
    fn check(&self) -> Result<()> {
        if let Some(e) = self.fault.lock().unwrap_or_else(std::sync::PoisonError::into_inner).take() {
            bail!("GPU error during FDTD: {e}");
        }
        Ok(())
    }
}

impl Gpu {
    /// The first `bytes` of the staging buffer, after what was submitted before.
    fn read(&self, bytes: u64) -> Result<Vec<f32>> {
        let slice = self.staging.slice(..bytes);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).map_err(|e| anyhow!("GPU poll failed: {e:?}"))?;
        rx.recv().map_err(|_| anyhow!("GPU map callback lost"))?.map_err(|e| anyhow!("GPU buffer map failed: {e:?}"))?;
        let all: Vec<f32> = {
            let data = slice.get_mapped_range().map_err(|e| anyhow!("GPU buffer view failed: {e:?}"))?;
            bytemuck::cast_slice::<u8, f32>(&data[..bytes as usize]).to_vec()
        };
        self.staging.unmap();
        Ok(all)
    }
}

impl Engine for Gpu {
    fn run(&mut self, s: &Setup, steps: usize, acc: bool) -> Result<()> {
        if self.params_data[7] != acc as u32 {
            self.params_data[7] = acc as u32;
            self.queue.write_buffer(&self.params, 0, bytemuck::cast_slice(&self.params_data));
        }
        let nsrc_groups = (s.src_idx.len() as u32).div_ceil(64).max(1);
        let mut left = steps;
        while left > 0 {
            let chunk = left.min(200);
            let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
            {
                let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: None, timestamp_writes: None });
                pass.set_bind_group(0, &self.bind, &[]);
                for _ in 0..chunk {
                    pass.set_pipeline(&self.pipes[0]);
                    pass.dispatch_workgroups(self.groups.0, self.groups.1, 1);
                    pass.set_pipeline(&self.pipes[1]);
                    pass.dispatch_workgroups(self.groups.0, self.groups.1, 1);
                    pass.set_pipeline(&self.pipes[2]);
                    pass.dispatch_workgroups(nsrc_groups, 1, 1);
                    pass.set_pipeline(&self.pipes[3]);
                    pass.dispatch_workgroups(1, 1, 1);
                }
            }
            self.queue.submit(Some(enc.finish()));
            self.device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).map_err(|e| anyhow!("GPU poll failed: {e:?}"))?;
            self.check()?;
            left -= chunk;
        }
        Ok(())
    }
    fn reset_dft(&mut self) -> Result<()> {
        let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
        enc.clear_buffer(&self.dbuf, 0, None);
        self.queue.submit(Some(enc.finish()));
        Ok(())
    }
    fn dft(&mut self, s: &Setup) -> Result<(Vec<f32>, Vec<f32>)> {
        let bytes = (6 * s.nn * 4) as u64;
        let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
        enc.copy_buffer_to_buffer(&self.dbuf, 0, &self.staging, 0, bytes);
        self.queue.submit(Some(enc.finish()));
        let all = self.read(bytes)?;
        self.check()?;
        let im = all[3 * s.nn..].to_vec();
        let mut re = all;
        re.truncate(3 * s.nn);
        Ok((re, im))
    }
    fn name(&self) -> String {
        format!("FDTD on GPU ({})", self.name)
    }
}

/// A lumped port for the stepper: its edges and what a source of 1 takes off each of them per step.
pub(crate) struct Feed {
    pub edges: Vec<u32>,
    pub mid: u32,
    pub amp: f32,
}

/// Time steps driven through lumped ports, on the CPU or the GPU.
pub(crate) enum Stepper {
    Cpu { e: Vec<f32>, h: Vec<f32> },
    Gpu { gpu: Box<Gpu>, e: Vec<f32>, chunk: usize },
}

impl Stepper {
    /// Runs at most `chunk` steps at a time.
    pub(crate) fn new(s: &Setup, feeds: &[Feed], chunk: usize, gpu: bool) -> Result<Stepper> {
        if !gpu {
            return Ok(Stepper::Cpu { e: vec![0.0; 3 * s.nn], h: vec![0.0; 3 * s.nn] });
        }
        let mut list = vec![0u32; 4 * feeds.len()];
        let mut amp = vec![0f32; chunk + list.len()];
        for (q, f) in feeds.iter().enumerate() {
            let first = list.len() as u32;
            list[4 * q..4 * q + 3].copy_from_slice(&[first, f.edges.len() as u32, f.mid]);
            list.extend(&f.edges);
            amp.resize(chunk + list.len(), f.amp);
        }
        let gpu = Gpu::open(s, &list, &amp, 1 + 2 * chunk * feeds.len(), 4, [feeds.len() as u32, chunk as u32])?;
        Ok(Stepper::Gpu { gpu: Box::new(gpu), e: vec![], chunk })
    }
    pub(crate) fn field(&self) -> &[f32] {
        match self {
            Stepper::Cpu { e, .. } | Stepper::Gpu { e, .. } => e,
        }
    }
    pub(crate) fn name(&self) -> String {
        match self {
            Stepper::Cpu { .. } => format!("CPU ({} threads)", rayon::current_num_threads()),
            Stepper::Gpu { gpu, .. } => format!("GPU ({})", gpu.name),
        }
    }
    /// One step per value of the source: (loop current, sum of E) of each port after each step.
    pub(crate) fn run(&mut self, s: &Setup, feeds: &[Feed], wave: &[f32]) -> Result<Vec<(f64, f64)>> {
        match self {
            Stepper::Cpu { e, h } => {
                let mut out = Vec::with_capacity(wave.len() * feeds.len());
                for w in wave {
                    step_h(s, e, h);
                    step_e(s, h, e);
                    for f in feeds {
                        f.edges.iter().for_each(|&k| e[k as usize] -= f.amp * w);
                        out.push((loop_current(s, h, f.mid as usize), f.edges.iter().map(|&k| e[k as usize] as f64).sum()));
                    }
                }
                Ok(out)
            }
            Stepper::Gpu { gpu, e, chunk } => {
                if wave.len() > *chunk {
                    bail!("{} steps do not fit a chunk of {chunk}", wave.len());
                }
                gpu.queue.write_buffer(&gpu.sources, 0, bytemuck::cast_slice(wave));
                gpu.queue.write_buffer(&gpu.state, 0, bytemuck::cast_slice(&[0u32]));
                let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
                {
                    let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: None, timestamp_writes: None });
                    pass.set_bind_group(0, &gpu.bind, &[]);
                    for _ in 0..wave.len() {
                        for (pipe, groups) in [(0, gpu.groups), (1, gpu.groups), (4, (1, 1))] {
                            pass.set_pipeline(&gpu.pipes[pipe]);
                            pass.dispatch_workgroups(groups.0, groups.1, 1);
                        }
                    }
                }
                let (fields, records) = (12 * s.nn as u64, 8 * (wave.len() * feeds.len()) as u64);
                enc.copy_buffer_to_buffer(&gpu.ebuf, 0, &gpu.staging, 0, fields);
                enc.copy_buffer_to_buffer(&gpu.state, 4, &gpu.staging, fields, records);
                gpu.queue.submit(Some(enc.finish()));
                *e = gpu.read(fields + records)?;
                gpu.check()?;
                let out = e[3 * s.nn..].as_chunks::<2>().0.iter().map(|r| (r[0] as f64, r[1] as f64)).collect();
                e.truncate(3 * s.nn);
                Ok(out)
            }
        }
    }
}

// ------------------------------------------------------------------ steady state + post-processing

/// Steady-state phasors of every E edge (unnormalised: source current amplitude ≈ 1 A/m²).
pub struct Solution {
    /// Ê = re − i·im per edge (3·nn each), already scaled by 2/M.
    pub re: Vec<f32>,
    pub im: Vec<f32>,
    pub periods: usize,
    pub change: f64,
    pub converged: bool,
    pub engine: String,
    pub fallback: Option<String>,
}

pub(crate) fn use_gpu(model: &Model, s: &Setup) -> bool {
    use crate::gpu::ComputeMode::*;
    match model.analysis.compute {
        Cpu => false,
        Gpu => true,
        Auto => s.cells() >= 150_000,
    }
}

/// Delivered and absorbed power (raw units) from DFT sums over `m` steps.
fn powers(s: &Setup, re: &[f32], im: &[f32], m: usize) -> (f64, f64) {
    let k = 2.0 / m as f64;
    let h3 = s.h.powi(3);
    let pin: f64 = s.src_idx.iter().zip(&s.src_j).map(|(&i, &j)| 0.5 * j * h3 * (-k * im[i as usize] as f64)).sum();
    let pabs: f64 = cell_power(s, re, im, k).iter().sum::<f64>() * h3;
    (pin, pabs)
}

/// Absorbed power density per cell (raw units / m³) in the real domain (0 in the padding).
fn cell_power(s: &Setup, re: &[f32], im: &[f32], k: f64) -> Vec<f64> {
    let nn = s.nn;
    let n = s.n;
    let pad = s.pad;
    (0..s.cells())
        .into_par_iter()
        .map(|c| {
            let sig = s.cell_sig[c];
            if sig == 0.0 || s.cell_pec[c] {
                return 0.0;
            }
            let (i, j, kk) = (c % n[0], (c / n[0]) % n[1], c / (n[0] * n[1]));
            if i < pad || j < pad || kk < pad || i >= n[0] - pad || j >= n[1] - pad || kk >= n[2] - pad {
                return 0.0;
            }
            let mut e2 = 0.0;
            for (a, (da, db, dc)) in [(0usize, (0, 1, 1)), (1, (1, 0, 1)), (2, (1, 1, 0))] {
                for x in 0..=da {
                    for y in 0..=db {
                        for z in 0..=dc {
                            let idx = a * nn + s.node(i + x, j + y, kk + z);
                            e2 += (re[idx] as f64).powi(2) + (im[idx] as f64).powi(2);
                        }
                    }
                }
            }
            // ½σ|E|², each edge shared by 4 cells
            0.5 * sig * e2 * k * k / 4.0
        })
        .collect()
}

/// Peak |E| at a cell centre (raw units).
pub(crate) fn cell_e(s: &Setup, re: &[f32], im: &[f32], k: f64, c: usize) -> f64 {
    let nn = s.nn;
    let n = s.n;
    let (i, j, kk) = (c % n[0], (c / n[0]) % n[1], c / (n[0] * n[1]));
    let mut tot = 0.0;
    for (a, (da, db, dc)) in [(0usize, (0, 1, 1)), (1, (1, 0, 1)), (2, (1, 1, 0))] {
        let (mut sr, mut si) = (0.0, 0.0);
        for x in 0..=da {
            for y in 0..=db {
                for z in 0..=dc {
                    let idx = a * nn + s.node(i + x, j + y, kk + z);
                    sr += re[idx] as f64;
                    si += im[idx] as f64;
                }
            }
        }
        let per_metre = s.h / s.width(a, [i, j, kk][a]) / 4.0;
        tot += (sr * per_metre).powi(2) + (si * per_metre).powi(2);
    }
    tot.sqrt() * k
}

pub fn solve_steady(model: &Model, s: &Setup, prog: Prog) -> Result<Solution> {
    let mut fallback = None;
    let mut engine: Box<dyn Engine> = if use_gpu(model, s) {
        match Gpu::new(s) {
            Ok(g) => Box::new(g),
            Err(e) => {
                let msg = format!("GPU unavailable for FDTD ({e:#}); ran on the CPU");
                crate::gpu::note_fallback(msg.clone());
                fallback = Some(msg);
                Box::new(Cpu::new(s))
            }
        }
    } else {
        Box::new(Cpu::new(s))
    };
    let max_periods = model.analysis.max_periods.clamp(RAMP_PERIODS + 2 * BLOCK_PERIODS, 20_000);
    let block = BLOCK_PERIODS * s.period;
    prog.report(0.02, "ramping up the source")?;
    engine.run(s, RAMP_PERIODS * s.period, false)?;
    let mut periods = RAMP_PERIODS;
    let mut prev: Option<(f64, f64)> = None;
    let mut stable = 0;
    let mut change = 1.0;
    let (re, im) = loop {
        prog.check()?;
        engine.reset_dft()?;
        engine.run(s, block, true)?;
        periods += BLOCK_PERIODS;
        let tb = std::time::Instant::now();
        let (re, im) = engine.dft(s)?;
        let (pin, pabs) = powers(s, &re, &im, block);
        if std::env::var_os("SIMCRAFT_PROFILE").is_some() {
            eprintln!("[fdtd] block at period {periods}: readback+powers {:.3} s", tb.elapsed().as_secs_f64());
        }
        if !pin.is_finite() || !pabs.is_finite() {
            bail!("the FDTD solution became unstable (non-finite fields)");
        }
        if let Some((p0, a0)) = prev {
            let scale = pin.abs().max(1e-300);
            change = ((pin - p0).abs() / scale).max((pabs - a0).abs() / pabs.abs().max(1e-3 * scale));
            stable = if change < TOL { stable + 1 } else { 0 };
        }
        prev = Some((pin, pabs));
        prog.report(0.02 + 0.93 * (periods as f64 / max_periods as f64).min(1.0), &format!("{} · period {periods}, change {:.2}%", engine.name(), change * 100.0))?;
        if stable >= 2 || periods + BLOCK_PERIODS > max_periods {
            break (re, im);
        }
    };
    let k = 2.0 / block as f64;
    let re: Vec<f32> = re.iter().map(|v| (*v as f64 * k) as f32).collect();
    let im: Vec<f32> = im.iter().map(|v| (*v as f64 * k) as f32).collect();
    Ok(Solution { re, im, periods, change, converged: stable >= 2, engine: engine.name(), fallback })
}

/// Full-wave solve; fills E, absorbed power and SAR fields and quantities. Returns the absorbed
/// power density per mesh element [W/m³].
pub fn full_wave(model: &Model, mesh: &Mesh, prog: Prog, res: &mut Results) -> Result<Vec<f64>> {
    let t0 = std::time::Instant::now();
    prog.report(0.0, "building the FDTD grid")?;
    let s = setup(model, mesh)?;
    if std::env::var_os("SIMCRAFT_PROFILE").is_some() {
        eprintln!("[fdtd] setup {:.2} s", t0.elapsed().as_secs_f64());
    }
    res.warnings.extend(s.warnings.iter().cloned());
    let sol = solve_steady(model, &s, prog)?;
    if std::env::var_os("SIMCRAFT_PROFILE").is_some() {
        eprintln!("[fdtd] time stepping done {:.2} s", t0.elapsed().as_secs_f64());
    }
    let (pin, pabs) = powers(&s, &sol.re, &sol.im, 2);
    if !(pin > 0.0) || pin < 1e-12 * pabs.abs() {
        bail!("the port delivers no power into this model (closed lossless cavity or a port facing metal): add a lossy material such as food or water, or use em_boundary = open");
    }
    let scale2 = s.power / pin;
    let scale = scale2.sqrt();
    let cp = cell_power(&s, &sol.re, &sol.im, 1.0);
    let ne = mesh.elems.len();
    let pad = s.pad;
    let cell_of = |e: usize| {
        let c = mesh.elem_cell[e];
        s.cell(c[0] as usize + pad, c[1] as usize + pad, c[2] as usize + pad)
    };
    let q: Vec<f64> = (0..ne).map(|e| cp[cell_of(e)] * scale2).collect();
    let emag: Vec<f64> = (0..ne).into_par_iter().map(|e| cell_e(&s, &sol.re, &sol.im, scale, cell_of(e))).collect();

    // nodal fields
    let nn = mesh.nodes.len();
    let (mut e_acc, mut e_cnt) = (vec![0.0; nn], vec![0u32; nn]);
    let (mut q_acc, mut sar_acc, mut q_cnt) = (vec![0.0; nn], vec![0.0; nn], vec![0u32; nn]);
    for (e, en) in mesh.elems.iter().enumerate() {
        let lossy = s.cell_sig[cell_of(e)] > 0.0 && !s.cell_pec[cell_of(e)];
        let rho = mesh.materials[mesh.elem_mat[e] as usize].density.max(1e-9);
        for &n in en {
            let n = n as usize;
            e_acc[n] += emag[e];
            e_cnt[n] += 1;
            if lossy {
                q_acc[n] += q[e];
                sar_acc[n] += q[e] / rho;
                q_cnt[n] += 1;
            }
        }
    }
    let avg = |a: Vec<f64>, c: &[u32]| a.into_iter().zip(c).map(|(v, &k)| if k > 0 { v / k as f64 } else { 0.0 }).collect::<Vec<f64>>();
    res.extra.insert(Field::ElectricField, avg(e_acc, &e_cnt));
    res.extra.insert(Field::AbsorbedPower, avg(q_acc, &q_cnt));
    res.extra.insert(Field::Sar, avg(sar_acc, &q_cnt));

    // powers per body
    let v = (mesh.h * 1e-3).powi(3);
    let mut per_body: BTreeMap<String, f64> = BTreeMap::new();
    for e in 0..ne {
        if q[e] > 0.0 {
            let name = mesh.body_names.get(mesh.elem_body[e] as usize).cloned().unwrap_or_else(|| "?".into());
            *per_body.entry(name).or_insert(0.0) += q[e] * v;
        }
    }
    let total_abs = pabs * scale2;
    let lambda0 = C0 / s.freq;
    res.quantity("Frequency", s.freq / 1e9, "GHz");
    res.quantity("Wavelength in air", lambda0 * 1e3, "mm");
    res.quantity("Cells per wavelength (densest material)", s.cells_per_wavelength, "");
    res.quantity("Input power", s.power, "W");
    res.quantity("Absorbed power", total_abs, "W");
    res.quantity("Absorbed fraction", 100.0 * total_abs / s.power, "%");
    for (b, p) in &per_body {
        res.quantity(&format!("Absorbed in {b}"), *p, "W");
    }
    res.quantity("Peak |E|", emag.iter().cloned().fold(0.0, f64::max), "V/m");
    res.quantity("RF periods simulated", sol.periods as f64, "");
    res.quantity("Time step", s.dt * 1e12, "ps");
    res.quantity("FDTD cells", s.cells() as f64, "");
    if !sol.converged {
        res.warnings.push(format!(
            "did not reach a steady state within {} RF periods (last change {:.1}%): the cavity is weakly damped; raise max_periods or check that a lossy load is present",
            sol.periods,
            sol.change * 100.0
        ));
    }
    if s.pad == 0 && total_abs < 0.97 * s.power {
        res.warnings.push(format!("power balance: only {:.1}% of the input is absorbed in a closed cavity (expected ~100%) — results may not be converged", 100.0 * total_abs / s.power));
    }
    if s.pad > 0 {
        prog.report(0.97, "far field")?;
        let ff = far_field(&s, &sol.re, &sol.im, scale)?;
        let eta = (MU0 / EPS0).sqrt();
        let d = 4.0 * std::f64::consts::PI * ff.umax / ff.prad.max(1e-300);
        let gain = 4.0 * std::f64::consts::PI * ff.umax / s.power;
        res.quantity("Radiated power (far field)", ff.prad, "W");
        res.quantity("Radiation efficiency (radiated / input)", 100.0 * ff.prad / s.power, "%");
        res.quantity("Power balance (radiated + absorbed) / input", 100.0 * (ff.prad + total_abs) / s.power, "%");
        res.quantity("Max directivity", 10.0 * d.max(1e-12).log10(), "dBi");
        res.quantity("Max gain", 10.0 * gain.max(1e-12).log10(), "dBi");
        res.quantity("Max direction θ", ff.dir.0, "°");
        res.quantity("Max direction φ", ff.dir.1, "°");
        // rms field in the strongest direction: |E|rms = √(η U) / r
        let dbuv = |r: f64| 20.0 * ((eta * ff.umax).sqrt() / r * 1e6).max(1e-12).log10();
        let (e3, e10) = (dbuv(3.0), dbuv(10.0));
        res.quantity("Field strength at 3 m (max direction, rms)", e3, "dBµV/m");
        res.quantity("Field strength at 10 m (max direction, rms)", e10, "dBµV/m");
        let fcc = fcc_class_b_3m(s.freq);
        res.quantity("FCC Part 15 class B limit at 3 m", fcc, "dBµV/m");
        res.quantity("Margin to FCC class B (negative = fails)", fcc - e3, "dB");
        if let Some(c) = cispr32_class_b_10m(s.freq) {
            res.quantity("CISPR 32 class B limit at 10 m", c, "dBµV/m");
            res.quantity("Margin to CISPR 32 class B (negative = fails)", c - e10, "dB");
        }
        res.history = ff.cut.clone();
        res.history_label = format!("directivity [dBi] vs θ [°] at φ = {:.0}°", ff.dir.1);
        if ff.outside > 0 {
            res.warnings.push(format!("{} cells of material lie within 2 cells of the enclosure boundary, outside the far-field surface: enlarge the enclosure so the far field includes them", ff.outside));
        }
        res.warnings.push("far field: free-space radiation of the model as driven (no ground plane, no antenna-height scan); EMI field strengths are estimates for pre-compliance, expect ±6 dB against a test site".into());
    }
    if let Some(f) = &sol.fallback {
        res.warnings.push(f.clone());
    }
    res.note = format!("{:.3} GHz steady state, {} W delivered; |E| is the peak amplitude", s.freq / 1e9, crate::results::float(s.power));
    res.info.solver = sol.engine.clone();
    res.info.dofs = 6 * s.cells();
    res.info.iterations = sol.periods * s.period;
    res.info.linear_solve_seconds = t0.elapsed().as_secs_f64();
    Ok(q)
}

/// Microwave heating: full-wave EM, then transient conduction in the solids with the absorbed power.
pub fn microwave_heating(model: &Model, mesh: &Mesh, prog: Prog, res: &mut Results) -> Result<()> {
    let q = full_wave(model, mesh, prog.slice(0.0, 0.7), res)?;
    let fdtd = res.info.solver.clone();
    let periods = res.info.iterations;
    let sel: Vec<bool> = mesh.elem_region.iter().map(|r| *r == REGION_SOLID).collect();
    let qs: Vec<f64> = q.iter().zip(&sel).map(|(v, s)| if *s { *v } else { 0.0 }).collect();
    let v = (mesh.h * 1e-3).powi(3);
    let heat: f64 = qs.iter().sum::<f64>() * v;
    if heat <= 0.0 {
        res.warnings.push("no power is absorbed in the solid bodies: check their materials (loss tangent) and the port".into());
    }
    crate::dynamics::transient_thermal_sel(model, mesh, Some(&qs), Some(&sel), prog.slice(0.7, 0.3), res)?;
    res.info.solver = format!("{fdtd} + {}", res.info.solver);
    res.info.iterations = periods;
    res.quantity("Heating power in solids", heat, "W");
    res.quantity("Energy absorbed", heat * model.analysis.end_time / 1000.0, "kJ");
    // temperatures of heated bodies at the end
    if let Some(t) = res.temp.clone() {
        let mut per: BTreeMap<String, (f64, f64, f64, f64)> = BTreeMap::new();
        for (e, en) in mesh.elems.iter().enumerate().filter(|(e, _)| sel[*e]) {
            let name = mesh.body_names.get(mesh.elem_body[e] as usize).cloned().unwrap_or_default();
            let te = en.iter().map(|&n| t[n as usize]).sum::<f64>() / 8.0;
            let x = per.entry(name).or_insert((0.0, 0.0, f64::INFINITY, f64::NEG_INFINITY));
            x.0 += te;
            x.1 += 1.0;
            x.2 = x.2.min(te);
            x.3 = x.3.max(te);
        }
        let mut spread: f64 = 0.0;
        for (b, (sum, cnt, lo, hi)) in per {
            res.quantity(&format!("Mean temperature of {b}"), sum / cnt, "°C");
            res.quantity(&format!("Coldest / hottest spot in {b}"), lo, &format!("°C / {hi:.1} °C"));
            spread = spread.max(hi - lo);
        }
        res.quantity("Temperature spread", spread, "K");
        let watery = mesh.used_materials().any(|m| m.relative_permittivity > 20.0 && m.loss_tangent > 0.0);
        let tmax = t.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        if watery && tmax > 100.0 {
            res.warnings.push(format!(
                "hot spots reach {tmax:.0} °C: water-rich material would boil there (evaporation and changing dielectric properties are not modelled), so real peaks stay near 100 °C — use the pattern to judge uneven heating, or shorten the heating time"
            ));
        }
    }
    res.note = format!("{} — temperatures after {} s of heating", res.note, crate::results::float(model.analysis.end_time));
    Ok(())
}

// ------------------------------------------------------------------ far field (NTFF)

#[derive(Clone, Copy, Default, Debug)]
pub(crate) struct Cx {
    pub(crate) re: f64,
    pub(crate) im: f64,
}
impl Cx {
    pub(crate) fn new(re: f64, im: f64) -> Cx {
        Cx { re, im }
    }
    pub(crate) fn add(self, o: Cx) -> Cx {
        Cx::new(self.re + o.re, self.im + o.im)
    }
    pub(crate) fn sub(self, o: Cx) -> Cx {
        Cx::new(self.re - o.re, self.im - o.im)
    }
    pub(crate) fn mul(self, o: Cx) -> Cx {
        Cx::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
    pub(crate) fn scale(self, s: f64) -> Cx {
        Cx::new(self.re * s, self.im * s)
    }
    pub(crate) fn norm2(self) -> f64 {
        self.re * self.re + self.im * self.im
    }
}
pub(crate) type CV = [Cx; 3];
fn cross_c(a: [f64; 3], b: CV) -> CV {
    [b[2].scale(a[1]).sub(b[1].scale(a[2])), b[0].scale(a[2]).sub(b[2].scale(a[0])), b[1].scale(a[0]).sub(b[0].scale(a[1]))]
}

/// Far-field result of a radiating model.
pub struct FarField {
    /// radiated power [W]
    pub prad: f64,
    /// max radiation intensity [W/sr] and its direction (θ, φ) in degrees
    pub umax: f64,
    pub dir: (f64, f64),
    /// directivity [dBi] vs θ in the plane φ = dir.1 (θ from 0 to 180°)
    pub cut: Vec<(f64, f64)>,
    /// cells of material outside the transform surface (should be 0)
    pub outside: usize,
}

/// Transform box (cell indices) two cells inside the absorbing layer.
pub(crate) fn ntff_box(s: &Setup) -> Result<([usize; 3], [usize; 3])> {
    if s.pad == 0 {
        bail!("far field needs an open boundary");
    }
    let m = 2usize;
    let b0 = [s.pad + m; 3];
    let b1 = [s.n[0] - s.pad - m, s.n[1] - s.pad - m, s.n[2] - s.pad - m];
    if (0..3).any(|a| b1[a] < b0[a] + 2) {
        bail!("the enclosure is too small for the far-field transform");
    }
    Ok((b0, b1))
}

/// Flat E indices (component·nn + node) the far-field transform reads: every edge on the three
/// node layers around each face of the transform box.
pub(crate) fn ntff_shell(s: &Setup) -> Result<Vec<u32>> {
    let (b0, b1) = ntff_box(s)?;
    let n1 = s.n1();
    let mut out = Vec::new();
    for k in b0[2] - 1..=(b1[2] + 1).min(n1[2] - 1) {
        for j in b0[1] - 1..=(b1[1] + 1).min(n1[1] - 1) {
            for i in b0[0] - 1..=(b1[0] + 1).min(n1[0] - 1) {
                let p = [i, j, k];
                let on = (0..3).any(|a| p[a] + 1 >= b0[a] && p[a] <= b0[a] + 1 || p[a] + 1 >= b1[a] && p[a] <= b1[a] + 1);
                if on {
                    for c in 0..3 {
                        out.push((c * s.nn + s.node(i, j, k)) as u32);
                    }
                }
            }
        }
    }
    Ok(out)
}

/// Equivalent surface currents of the transform box at one frequency (radiation vectors N, L).
pub(crate) struct Ntff {
    patches: Vec<([f64; 3], CV, CV)>,
    /// Per patch: outward normal and area [m²] (J and M are stored already multiplied by it).
    normals: Vec<([f64; 3], f64)>,
    pub k0: f64,
    /// Box centre [m], in the coordinates of the grid lines.
    pub centre: [f64; 3],
    pub outside: usize,
}

impl Ntff {
    /// Equivalent currents J = n×H, M = −n×E on a box two cells inside the absorbing layer;
    /// `scale` turns the raw phasors (Ê = re − i·im) into V/m.
    pub(crate) fn new(s: &Setup, re: &[f32], im: &[f32], scale: f64, freq: f64) -> Result<Ntff> {
        let nn = s.nn;
        let n1 = s.n1();
        let (sy, sz) = (n1[0], n1[0] * n1[1]);
        let h = s.h;
        let omega = std::f64::consts::TAU * freq;
        // discrete-time angular frequency (Yee leapfrog)
        let wt = 2.0 / s.dt * (omega * s.dt / 2.0).sin();
        // stored fields: E·l/h
        let e = |c: usize, idx: usize| Cx::new(re[c * nn + idx] as f64 * scale, -(im[c * nn + idx] as f64) * scale);
        let at = |a: usize, idx: usize| [idx % n1[0], (idx / n1[0]) % n1[1], idx / sz][a];
        let field = |c: usize, idx: usize| e(c, idx).scale(h / s.width(c, at(c, idx)));
        // H = j curl E / (ω μ0), curl from the Yee update stencils
        let hf = |c: usize, idx: usize| -> Cx {
            let curl = match c {
                0 => e(2, idx + sy).sub(e(2, idx)).sub(e(1, idx + sz).sub(e(1, idx))),
                1 => e(0, idx + sz).sub(e(0, idx)).sub(e(2, idx + 1).sub(e(2, idx))),
                _ => e(1, idx + 1).sub(e(1, idx)).sub(e(0, idx + sy).sub(e(0, idx))),
            };
            let (b, d) = ((c + 1) % 3, (c + 2) % 3);
            curl.mul(Cx::new(0.0, h / (wt * MU0 * s.width(b, at(b, idx)) * s.width(d, at(d, idx)))))
        };
        let (b0, b1) = ntff_box(s)?;
        // material between the transform surface and the absorber
        let mut outside = 0usize;
        for k in s.pad..s.n[2] - s.pad {
            for j in s.pad..s.n[1] - s.pad {
                for i in s.pad..s.n[0] - s.pad {
                    let inside = i >= b0[0] && i < b1[0] && j >= b0[1] && j < b1[1] && k >= b0[2] && k < b1[2];
                    let c = s.cell(i, j, k);
                    if !inside && (s.cell_pec[c] || s.cell_eps[c] > 1.01 || s.cell_sig[c] > 1e-6) {
                        outside += 1;
                    }
                }
            }
        }
        let centre = [0, 1, 2].map(|a| 0.5 * (s.lines[a][b0[a]] + s.lines[a][b1[a]]));
        let mut patches: Vec<([f64; 3], CV, CV)> = Vec::new();
        let mut normals = Vec::new();
        for a in 0..3 {
            let (u, v) = ((a + 1) % 3, (a + 2) % 3);
            for (p, sign) in [(b0[a], -1.0), (b1[a], 1.0)] {
                let mut nrm = [0.0; 3];
                nrm[a] = sign;
                // H lies half a cell to each side of the face
                let after = s.width(a, p - 1) / (s.width(a, p - 1) + s.width(a, p));
                let (before, after) = (0.5 * (1.0 - after), 0.5 * after);
                for iu in b0[u]..b1[u] {
                    for iv in b0[v]..b1[v] {
                        let node = |pa: usize, pu: usize, pv: usize| {
                            let mut q = [0usize; 3];
                            q[a] = pa;
                            q[u] = pu;
                            q[v] = pv;
                            s.node(q[0], q[1], q[2])
                        };
                        let mut ev: CV = [Cx::default(); 3];
                        ev[u] = field(u, node(p, iu, iv)).add(field(u, node(p, iu, iv + 1))).scale(0.5);
                        ev[v] = field(v, node(p, iu, iv)).add(field(v, node(p, iu + 1, iv))).scale(0.5);
                        let mut hv: CV = [Cx::default(); 3];
                        hv[u] = hf(u, node(p - 1, iu, iv)).add(hf(u, node(p - 1, iu + 1, iv))).scale(before).add(hf(u, node(p, iu, iv)).add(hf(u, node(p, iu + 1, iv))).scale(after));
                        hv[v] = hf(v, node(p - 1, iu, iv)).add(hf(v, node(p - 1, iu, iv + 1))).scale(before).add(hf(v, node(p, iu, iv)).add(hf(v, node(p, iu, iv + 1))).scale(after));
                        let j = cross_c(nrm, hv);
                        let mm = cross_c(nrm, ev).map(|x| x.scale(-1.0));
                        let mut pos = [0.0; 3];
                        let area = s.width(u, iu) * s.width(v, iv);
                        pos[a] = s.lines[a][p] - centre[a];
                        pos[u] = s.lines[u][iu] + 0.5 * s.width(u, iu) - centre[u];
                        pos[v] = s.lines[v][iv] + 0.5 * s.width(v, iv) - centre[v];
                        patches.push((pos, j.map(|x| x.scale(area)), mm.map(|x| x.scale(area))));
                        normals.push((nrm, area));
                    }
                }
            }
        }
        Ok(Ntff { patches, normals, k0: omega / C0, centre, outside })
    }

    /// Radiation vectors N = ∫J e^{jk r̂·r'} dA and L = ∫M e^{jk r̂·r'} dA towards unit `rhat`.
    pub(crate) fn nl(&self, rhat: [f64; 3]) -> (CV, CV) {
        let (mut nv, mut lv): (CV, CV) = ([Cx::default(); 3], [Cx::default(); 3]);
        for (pos, j, mm) in &self.patches {
            let phase = self.k0 * (rhat[0] * pos[0] + rhat[1] * pos[1] + rhat[2] * pos[2]);
            let w = Cx::new(phase.cos(), phase.sin());
            for c in 0..3 {
                nv[c] = nv[c].add(j[c].mul(w));
                lv[c] = lv[c].add(mm[c].mul(w));
            }
        }
        (nv, lv)
    }

    /// Net power out of the transform box, ½ Re ∮ (E × H*)·n dA (a check on the transform).
    pub(crate) fn poynting(&self) -> f64 {
        let crs = |a: CV, b: CV| -> CV { [a[1].mul(b[2]).sub(a[2].mul(b[1])), a[2].mul(b[0]).sub(a[0].mul(b[2])), a[0].mul(b[1]).sub(a[1].mul(b[0]))] };
        let mut p = 0.0;
        for ((_, j, m), (n, area)) in self.patches.iter().zip(&self.normals) {
            let nc: CV = n.map(|v| Cx::new(v, 0.0));
            let ht = crs(*j, nc); // J × n = H_t (·dA)
            let et = crs(nc, *m); // n × M = E_t (·dA)
            let hc = ht.map(|x| Cx::new(x.re, -x.im));
            let sv = crs(et, hc);
            p += 0.5 * (sv[0].re * n[0] + sv[1].re * n[1] + sv[2].re * n[2]) / area;
        }
        p
    }

    /// Radiation intensity U(θ, φ) [W/sr] = k²/(32π²η)(|L_φ+ηN_θ|²+|L_θ−ηN_φ|²).
    pub(crate) fn u(&self, th: f64, ph: f64) -> f64 {
        let (st, ct, sp, cp) = (th.sin(), th.cos(), ph.sin(), ph.cos());
        let (nv, lv) = self.nl([st * cp, st * sp, ct]);
        let th_c = |x: CV| x[0].scale(ct * cp).add(x[1].scale(ct * sp)).sub(x[2].scale(st));
        let ph_c = |x: CV| x[1].scale(cp).sub(x[0].scale(sp));
        let (nt, np, lt, lp) = (th_c(nv), ph_c(nv), th_c(lv), ph_c(lv));
        let eta = (MU0 / EPS0).sqrt();
        self.k0 * self.k0 / (32.0 * std::f64::consts::PI.powi(2) * eta) * (lp.add(nt.scale(eta)).norm2() + lt.sub(np.scale(eta)).norm2())
    }
}

/// Near-to-far-field transform at the setup's frequency.
pub fn far_field(s: &Setup, re: &[f32], im: &[f32], scale: f64) -> Result<FarField> {
    far_field_at(s, re, im, scale, s.freq)
}

/// Far field at `freq`: radiated power, peak intensity and its direction, and a θ cut.
pub fn far_field_at(s: &Setup, re: &[f32], im: &[f32], scale: f64, freq: f64) -> Result<FarField> {
    let nt = Ntff::new(s, re, im, scale, freq)?;
    let (nth, nph) = (60usize, 72usize);
    let (dth, dph) = (std::f64::consts::PI / nth as f64, std::f64::consts::TAU / nph as f64);
    let dirs: Vec<(f64, f64)> = (0..nth).flat_map(|i| (0..nph).map(move |j| ((i as f64 + 0.5) * dth, j as f64 * dph))).collect();
    let us: Vec<f64> = dirs.par_iter().map(|&(t, p)| nt.u(t, p)).collect();
    let prad: f64 = dirs.iter().zip(&us).map(|(&(t, _), u)| u * t.sin() * dth * dph).sum();
    let (imax, umax) = us.iter().enumerate().fold((0, 0.0f64), |b, (i, &u)| if u > b.1 { (i, u) } else { b });
    let (tmax, pmax) = dirs[imax];
    let cut: Vec<(f64, f64)> = (0..=60)
        .into_par_iter()
        .map(|i| {
            let t = (i as f64 * 3.0).to_radians();
            let u = nt.u(t, pmax);
            (i as f64 * 3.0, 10.0 * (4.0 * std::f64::consts::PI * u / prad.max(1e-300)).max(1e-12).log10())
        })
        .collect();
    Ok(FarField { prad, umax, dir: (tmax.to_degrees(), pmax.to_degrees()), cut, outside: nt.outside })
}

/// FCC Part 15 class B radiated limit at 3 m [dBµV/m] (quasi-peak below 1 GHz, average above).
pub fn fcc_class_b_3m(f: f64) -> f64 {
    let mhz = f / 1e6;
    if mhz < 88.0 {
        40.0
    } else if mhz < 216.0 {
        43.5
    } else if mhz < 960.0 {
        46.0
    } else {
        54.0
    }
}

/// CISPR 32 class B radiated limit at 10 m [dBµV/m], 30 MHz–1 GHz (None above).
pub fn cispr32_class_b_10m(f: f64) -> Option<f64> {
    let mhz = f / 1e6;
    if mhz < 30.0 || mhz > 1000.0 {
        None
    } else if mhz <= 230.0 {
        Some(30.0)
    } else {
        Some(37.0)
    }
}
