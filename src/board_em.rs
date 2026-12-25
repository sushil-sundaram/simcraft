//! Field grid for an imported circuit board: fine across the board, one or more thin cells through each layer of
//! insulation, and cells that grow through the air around it.
//!
//! * Every copper layer lies on a grid plane, where tracks, zones and pads are perfect conductors without thickness: the
//!   grid edges they cover are metal. Vias and plated holes are metal edges from layer to layer.
//! * Copper is drawn net by net. A track narrower than a cell becomes a path one edge wide along the nearest grid lines,
//!   so it stays joined to its pads; two nets never touch, and where the cells are too coarse to part them it is said so.

use crate::fdtd::{Cells, NPML, Setup, assemble};
use crate::geometry::{Body, Op, Role, Shape};
use crate::kicad::{Copper, CopperShape, PcbData};
use crate::material::Material;
use crate::model::Model;
use anyhow::{Result, anyhow, bail};
use rayon::prelude::*;
use std::collections::BTreeSet;

const C0: f64 = 299_792_458.0;
const EPS0: f64 = 8.854_187_817e-12;
/// Growth of the cells from one to the next.
const GROW: f64 = 1.3;
/// Most cells of the grid, absorbing layer included.
const MAX_CELLS: usize = 40_000_000;
const NONE: u32 = u32::MAX;

/// Grid lines from `lo` to `hi` that pass through `hard` and, where there is room, `soft`. `fine` lists (from, to, size).
fn axis(lo: f64, hi: f64, hard: &[f64], soft: &[f64], fine: &[(f64, f64, f64)], max: f64) -> Vec<f64> {
    let size = |x: f64| fine.iter().map(|(a, b, s)| s + (GROW - 1.0) / GROW * (a - x).max(x - b).max(0.0)).fold(max, f64::min);
    let mut fixed = vec![lo, hi];
    fixed.extend(hard.iter().filter(|x| **x > lo && **x < hi));
    for &x in soft {
        if x > lo && x < hi && fixed.iter().all(|f| (f - x).abs() > 0.6 * size(x)) {
            fixed.push(x);
        }
    }
    fixed.sort_by(f64::total_cmp);
    fixed.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let mut out = vec![fixed[0]];
    for w in fixed.windows(2) {
        // cells that all hold the same share of ∫ dx / size
        let steps = 400;
        let dx = (w[1] - w[0]) / steps as f64;
        let mut sum = vec![0.0];
        for i in 0..steps {
            sum.push(sum[i] + dx / size(w[0] + (i as f64 + 0.5) * dx));
        }
        let n = (sum[steps] - 0.05).ceil().max(1.0) as usize;
        for q in 1..n {
            let want = sum[steps] * q as f64 / n as f64;
            let i = sum.partition_point(|v| *v < want).clamp(1, steps);
            out.push(w[0] + dx * ((i - 1) as f64 + (want - sum[i - 1]) / (sum[i] - sum[i - 1])));
        }
        out.push(w[1]);
    }
    out
}

/// Copper of one board on the grid nodes of its layers.
struct Drawing<'a> {
    board: &'a PcbData,
    /// Grid lines in board coordinates [mm].
    x: Vec<f64>,
    y: Vec<f64>,
    /// Per layer and node: the net there, whether only a zone claims it, whether it was moved there from beside the node.
    net: Vec<Vec<u32>>,
    fill: Vec<Vec<bool>>,
    moved: Vec<Vec<bool>>,
    /// Edges (layer, axis, node) on the way of a track.
    way: BTreeSet<(usize, usize, usize)>,
    clashes: usize,
}

fn nearest(l: &[f64], x: f64) -> usize {
    let i = l.partition_point(|v| *v < x).clamp(1, l.len() - 1);
    if x - l[i - 1] < l[i] - x { i - 1 } else { i }
}

impl Drawing<'_> {
    fn node(&self, i: usize, j: usize) -> usize {
        i + self.x.len() * j
    }
    /// Everything that lies under the copper itself.
    fn cover(&mut self, c: &Copper) {
        let mut hit = Vec::new();
        match &c.shape {
            CopperShape::Area(p) if p.len() > 2 => {
                for (j, &y) in self.y.iter().enumerate() {
                    let mut xs: Vec<f64> = (0..p.len())
                        .map(|k| (p[k], p[(k + 1) % p.len()]))
                        .filter(|(a, b)| (a[1] > y) != (b[1] > y))
                        .map(|(a, b)| a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]))
                        .collect();
                    xs.sort_by(f64::total_cmp);
                    for s in xs.as_chunks::<2>().0 {
                        let (i0, i1) = (self.x.partition_point(|x| *x < s[0] - 1e-6), self.x.partition_point(|x| *x <= s[1] + 1e-6));
                        hit.extend((i0..i1).map(|i| self.node(i, j)));
                    }
                }
            }
            CopperShape::Area(_) => {}
            CopperShape::Line(a, b, w) => {
                let r = w / 2.0 + 1e-6;
                let d = [b[0] - a[0], b[1] - a[1]];
                let l2 = (d[0] * d[0] + d[1] * d[1]).max(1e-18);
                let span = |l: &[f64], k: usize| (l.partition_point(|v| *v < a[k].min(b[k]) - r), l.partition_point(|v| *v <= a[k].max(b[k]) + r));
                let ((i0, i1), (j0, j1)) = (span(&self.x, 0), span(&self.y, 1));
                for j in j0..j1 {
                    for i in i0..i1 {
                        let p = [self.x[i] - a[0], self.y[j] - a[1]];
                        let t = ((p[0] * d[0] + p[1] * d[1]) / l2).clamp(0.0, 1.0);
                        if (p[0] - t * d[0]).hypot(p[1] - t * d[1]) <= r {
                            hit.push(self.node(i, j));
                        }
                    }
                }
            }
        }
        for &l in &c.layers {
            for &k in &hit {
                if self.net[l][k] == NONE || self.fill[l][k] {
                    (self.net[l][k], self.fill[l][k]) = (c.net, c.fill);
                }
            }
        }
    }
    /// Give a node to a net, taking it from a zone if need be. False when another net's track or pad has it.
    fn claim(&mut self, l: usize, k: usize, net: u32) -> bool {
        if self.net[l][k] == net {
            return true;
        }
        if self.net[l][k] != NONE && !self.fill[l][k] {
            return false;
        }
        (self.net[l][k], self.fill[l][k], self.moved[l][k]) = (net, false, true);
        true
    }
    /// A path along the grid under the middle of a track or pad, however thin.
    fn thread(&mut self, c: &Copper) {
        let (a, b) = match &c.shape {
            CopperShape::Line(a, b, _) => (*a, *b),
            CopperShape::Area(p) if !p.is_empty() => {
                let m = [0, 1].map(|k| p.iter().map(|q| q[k]).sum::<f64>() / p.len() as f64);
                (m, m)
            }
            CopperShape::Area(_) => return,
        };
        let step = self.x.windows(2).chain(self.y.windows(2)).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min) / 3.0;
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / step).ceil().max(1.0) as usize;
        for &l in &c.layers {
            let mut last: Option<(usize, usize)> = None;
            let mut clash = false;
            for q in 0..=n {
                let t = q as f64 / n as f64;
                let (i, j) = (nearest(&self.x, a[0] + t * (b[0] - a[0])), nearest(&self.y, a[1] + t * (b[1] - a[1])));
                if last == Some((i, j)) {
                    continue;
                }
                let corner = last.map(|(i0, _)| (i0, j)).filter(|p| *p != (i, j) && last != Some(*p));
                for p in corner.into_iter().chain([(i, j)]) {
                    let k = self.node(p.0, p.1);
                    if !self.claim(l, k, c.net) {
                        (last, clash) = (None, true);
                        continue;
                    }
                    if let Some((i0, j0)) = last {
                        let from = self.node(i0.min(p.0), j0.min(p.1));
                        self.way.insert((l, (j0 != p.1) as usize, from));
                    }
                    last = Some(p);
                }
            }
            self.clashes += clash as usize;
        }
    }
    /// Metal edges in the layers: (layer, axis, i, j).
    fn edges(&self) -> Vec<(usize, usize, usize, usize)> {
        let mut out = Vec::new();
        for l in 0..self.net.len() {
            for j in 0..self.y.len() {
                for i in 0..self.x.len() {
                    let k = self.node(i, j);
                    if self.net[l][k] == NONE {
                        continue;
                    }
                    for (axis, (p, q)) in [(i + 1, j), (i, j + 1)].into_iter().enumerate() {
                        if p >= self.x.len() || q >= self.y.len() || self.net[l][self.node(p, q)] != self.net[l][k] {
                            continue;
                        }
                        let gap = || {
                            // two parts of a net with a slot between them stay apart
                            let (x, y, r) = (0.5 * (self.x[i] + self.x[p]), 0.5 * (self.y[j] + self.y[q]), self.board.res);
                            self.board.column(x - r, y - r, x + r, y + r).0[l] < 0.25
                        };
                        if self.way.contains(&(l, axis, k)) || !self.moved[l][k] && !self.moved[l][self.node(p, q)] && !gap() {
                            out.push((l, axis, i, j));
                        }
                    }
                }
            }
        }
        out
    }
}

/// Bodies that hold matter, with their materials.
fn solids(model: &Model) -> Result<Vec<(&Body, Material)>> {
    let lib = model.materials();
    let of = |b: &Body| crate::material::find(&lib, &b.material).ok_or_else(|| anyhow!("unknown material '{}'", b.material));
    model.bodies.iter().filter(|b| b.role.is_solid()).map(|b| Ok((b, of(b)?))).collect()
}
fn is_metal(m: &Material, freq: f64) -> bool {
    m.sigma_at(freq) > 10.0 * std::f64::consts::TAU * freq * EPS0 * m.relative_permittivity
}
/// Wavelength [mm].
fn wave(freq: f64, eps: f64) -> f64 {
    C0 * 1e3 / (freq * eps.max(1.0).sqrt())
}

/// Cells of the field grid of a model with a board, absorbing layer included.
pub fn count(model: &Model) -> Result<usize> {
    let (lo, hi) = model.analysis.band();
    Ok(lines(model, &solids(model)?, model.em_cell(), 0.5 * (lo + hi), hi)?.0.iter().map(|l| l.len() - 1).product())
}

/// Grid lines [mm] and the width of the absorbing layer in cells.
fn lines(model: &Model, solids: &[(&Body, Material)], cell: f64, freq: f64, freq_top: f64) -> Result<([Vec<f64>; 3], usize)> {
    let (lo, hi) = model.bodies.iter().find(|b| b.role == Role::Enclosure).map(|b| b.shape.bounds()).ok_or_else(|| anyhow!("the field around the board needs an enclosure (add_enclosure)"))?;
    let open = match model.analysis.em_boundary.as_str() {
        "open" => true,
        "pec" => false,
        b => bail!("em_boundary must be pec or open, not '{b}'"),
    };
    // ---- grid lines [mm]
    let (mut hard, mut soft, mut fine) = ([vec![], vec![], vec![]], [vec![], vec![], vec![]], [vec![], vec![], vec![]]);
    for (b, m) in solids {
        let (p, q) = b.shape.bounds();
        if (0..3).any(|a| p[a] < lo[a] - 1e-6 || q[a] > hi[a] + 1e-6) {
            bail!("'{}' reaches outside the enclosure: make the enclosure larger", b.name);
        }
        if let Shape::Pcb { data: Some(d), offset, .. } = &b.shape {
            for a in 0..2 {
                fine[a].push((p[a], q[a], cell));
                hard[a].extend([p[a], q[a]]);
            }
            let z: Vec<f64> = d.heights.iter().map(|h| offset[2] + h).collect();
            for w in z.windows(2) {
                let gap = w[0] - w[1];
                fine[2].push((w[1], w[0], gap / (gap / cell - 0.05).ceil().max(1.0)));
            }
            hard[2].extend(z);
            continue;
        }
        let thin = (0..3).map(|a| q[a] - p[a]).fold(f64::INFINITY, f64::min);
        let limit = if is_metal(m, freq) { f64::INFINITY } else { wave(freq_top, m.relative_permittivity) / 12.0 };
        let size = (thin / 2.0).clamp(cell, 4.0 * cell).min(limit);
        for a in 0..3 {
            fine[a].push((p[a], q[a], size));
            soft[a].extend([p[a], q[a]]);
        }
    }
    let pad = if open { NPML } else { 0 };
    let lines: [Vec<f64>; 3] = std::array::from_fn(|a| {
        let l = axis(lo[a], hi[a], &hard[a], &soft[a], &fine[a], wave(freq_top, 1.0) / 15.0);
        let (first, last) = (l[1] - l[0], l[l.len() - 1] - l[l.len() - 2]);
        let before = (1..=pad).rev().map(|i| l[0] - i as f64 * first);
        let after = (1..=pad).map(|i| l[l.len() - 1] + i as f64 * last);
        before.chain(l.iter().copied()).chain(after).collect()
    });
    Ok((lines, pad))
}

/// The grid of a model with a board: `cell` is the cell size [mm] across the board.
pub fn setup(model: &Model, cell: f64, freq: f64, freq_top: f64) -> Result<Setup> {
    let solids = solids(model)?;
    let (lines, pad) = lines(model, &solids, cell, freq, freq_top)?;
    let mut warnings = Vec::new();
    let n = [0, 1, 2].map(|a| lines[a].len() - 1);
    let count = n[0] * n[1] * n[2];
    if count > MAX_CELLS {
        bail!("the grid would have {} million cells (at most {}): use a larger element size or a smaller enclosure", count / 1_000_000, MAX_CELLS / 1_000_000);
    }

    // ---- materials; the padding continues what lies at the wall
    let centre = |a: usize, i: usize| {
        let i = i.clamp(pad, n[a] - pad - 1);
        0.5 * (lines[a][i] + lines[a][i + 1])
    };
    let air = (1.0, 0.0, false);
    let value: Vec<(f64, f64, bool)> = solids.iter().map(|(_, m)| if is_metal(m, freq) { (1.0, 0.0, true) } else { (m.relative_permittivity.max(1.0), m.sigma_at(freq), false) }).collect();
    let cells: Vec<(f64, f64, bool)> = (0..count)
        .into_par_iter()
        .map(|c| {
            let p = [centre(0, c % n[0]), centre(1, (c / n[0]) % n[1]), centre(2, c / (n[0] * n[1]))];
            solids.iter().zip(&value).fold(air, |now, ((b, _), v)| {
                let within = match &b.shape {
                    Shape::Pcb { data: Some(d), offset, .. } => {
                        let z = p[2] - offset[2];
                        z < d.heights[0] && z > d.heights[d.heights.len() - 1] && d.inside(p[0] - offset[0], p[1] - offset[1])
                    }
                    s => s.contains(p),
                };
                match (within, b.op) {
                    (false, _) => now,
                    (true, Op::Subtract) => air,
                    (true, _) => *v,
                }
            })
        })
        .collect();

    // ---- copper
    let n1 = n.map(|v| v + 1);
    let nn = n1[0] * n1[1] * n1[2];
    if nn as u64 * 6 >= u32::MAX as u64 {
        bail!("the grid is too large: use a larger element size");
    }
    let node = |i: usize, j: usize, k: usize| i + n1[0] * (j + n1[1] * k);
    let mut metal: Vec<u32> = Vec::new();
    for (b, _) in &solids {
        let Shape::Pcb { data: Some(d), offset, .. } = &b.shape else { continue };
        let (p, q) = b.shape.bounds();
        let range = |a: usize| (nearest(&lines[a], p[a]), nearest(&lines[a], q[a]));
        let ((i0, i1), (j0, j1)) = (range(0), range(1));
        let (x, y): (Vec<f64>, Vec<f64>) = (lines[0][i0..=i1].iter().map(|v| v - offset[0]).collect(), lines[1][j0..=j1].iter().map(|v| v - offset[1]).collect());
        let size = x.len() * y.len();
        let nl = d.layers.len();
        let mut draw = Drawing { board: d, x, y, net: vec![vec![NONE; size]; nl], fill: vec![vec![false; size]; nl], moved: vec![vec![false; size]; nl], way: BTreeSet::new(), clashes: 0 };
        d.copper.iter().filter(|c| c.fill).for_each(|c| draw.cover(c));
        d.copper.iter().filter(|c| !c.fill).for_each(|c| draw.cover(c));
        d.copper.iter().filter(|c| !c.fill).for_each(|c| draw.thread(c));
        let level: Vec<usize> = d.heights.iter().map(|h| nearest(&lines[2], offset[2] + h)).collect();
        for (l, axis, i, j) in draw.edges() {
            metal.push((axis * nn + node(i0 + i, j0 + j, level[l])) as u32);
        }
        for c in d.copper.iter().filter(|c| c.barrel) {
            let at = match &c.shape {
                CopperShape::Line(a, b, _) => [0, 1].map(|k| 0.5 * (a[k] + b[k])),
                CopperShape::Area(p) => [0, 1].map(|k| p.iter().map(|q| q[k]).sum::<f64>() / p.len().max(1) as f64),
            };
            let (i, j) = (nearest(&draw.x, at[0]), nearest(&draw.y, at[1]));
            let k = draw.node(i, j);
            for w in c.layers.windows(2) {
                // another net's pad in the same place: leave the hole out there rather than join them
                if draw.net[w[0]][k] == c.net && draw.net[w[1]][k] == c.net {
                    metal.extend((level[w[1]]..level[w[0]]).map(|z| (2 * nn + node(i0 + i, j0 + j, z)) as u32));
                }
            }
        }
        if draw.clashes > 0 {
            warnings.push(format!("'{}': {} tracks, pads or vias of different nets lie closer together than the cells and are cut there: use an element size of at most half their spacing", b.name, draw.clashes));
        }
        let thin = d.copper.iter().filter(|c| !c.barrel && matches!(c.shape, CopperShape::Line(a, b, w) if a != b && w < 0.75 * cell)).count();
        if thin > 0 {
            warnings.push(format!("'{}': {thin} track pieces are narrower than the cells ({cell} mm) and are drawn about one cell wide: their impedance is approximate", b.name));
        }
        if d.copper.is_empty() {
            warnings.push(format!("'{}' has no copper", b.name));
        }
    }

    let worst = (0..count)
        .into_par_iter()
        .filter(|&c| !cells[c].2)
        .map(|c| {
            let i = [c % n[0], (c / n[0]) % n[1], c / (n[0] * n[1])];
            wave(freq_top, cells[c].0) / (0..3).map(|a| lines[a][i[a] + 1] - lines[a][i[a]]).fold(0.0, f64::max)
        })
        .reduce(|| f64::INFINITY, f64::min);
    if worst < 3.0 {
        bail!("the cells are far too coarse for {:.3} GHz ({worst:.1} per wavelength): use a smaller element size", freq_top / 1e9);
    }
    if worst < 10.0 {
        warnings.push(format!("only {worst:.1} cells per wavelength at {:.3} GHz: use a smaller element size for accurate fields (at least 10)", freq_top / 1e9));
    }
    let grid = Cells {
        lines: lines.map(|l| l.into_iter().map(|v| v * 1e-3).collect()),
        pad,
        eps: cells.iter().map(|c| c.0).collect(),
        sig: cells.iter().map(|c| c.1).collect(),
        pec: cells.iter().map(|c| c.2).collect(),
    };
    Ok(assemble(grid, &metal, freq, cell * 1e-3, worst, warnings))
}
