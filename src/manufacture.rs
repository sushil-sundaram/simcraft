//! Manufacturing limits of topology optimisation.
//!
//! Each process turns the optimiser's layout into the nearest one that can be made, smoothly enough to
//! have gradients: printing drops material that nothing below holds up (after Langelaar 2017), milling
//! fills whatever lies under other material as seen by every tool, extrusion and sheet share one density
//! per column. The finished shape goes through the exact version of the same rule (`Rule::repair`) and is
//! then measured (`Rule::checks`). The rules bind the material the optimiser removes: holes and hollows of
//! the original part are taken as made afterwards.

use crate::limits::LimitCheck;
use crate::mesh::Mesh;
use anyhow::{Result, bail};
use rayon::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dir {
    pub axis: usize,
    pub positive: bool,
}

impl Dir {
    pub fn parse(s: &str) -> Option<Dir> {
        let (positive, a) = match s.strip_prefix('-') {
            Some(a) => (false, a),
            None => (true, s.strip_prefix('+').unwrap_or(s)),
        };
        Some(Dir { axis: ["x", "y", "z"].iter().position(|n| *n == a)?, positive })
    }
    fn label(self) -> String {
        format!("{}{}", if self.positive { "+" } else { "-" }, ["x", "y", "z"][self.axis])
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Process {
    /// Layer by layer; `direction` points from the bed upwards, the angle is measured from the vertical.
    Fdm { direction: Dir, max_overhang_deg: f64 },
    /// Powder bed: any overhang, but no enclosed cavity.
    Sls,
    /// 3-axis milling; each direction points to the side the tool comes from.
    Milling { directions: Vec<Dir>, tool_diameter_mm: f64 },
    Extrusion { axis: usize },
    /// Flat cut sheet; `at_mm` is the position of its lower face.
    Sheet { axis: usize, thickness_mm: f64, at_mm: Option<f64> },
}

#[derive(Clone, Debug, Default)]
pub struct Manufacturing {
    pub min_member_mm: Option<f64>,
    pub max_member_mm: Option<f64>,
    pub process: Option<Process>,
}

/// Overhangs that a voxel grid can hold: angle from the vertical, layers looked down, sideways reach.
const OVERHANGS: [(f64, usize, f64); 5] = [(26.57, 2, 1.0), (35.26, 2, 1.42), (45.0, 1, 1.0), (54.74, 1, 1.42), (63.43, 1, 2.0)];

impl Manufacturing {
    pub fn any(&self) -> bool {
        self.min_member_mm.is_some() || self.max_member_mm.is_some() || self.process.is_some()
    }

    fn validate(&self, h: f64, rules: &crate::design::Rules) -> Result<()> {
        for (v, n, least) in [(self.min_member_mm, "min_member_mm", 2.0), (self.max_member_mm, "max_member_mm", 3.0)] {
            if let Some(v) = v {
                if !(v.is_finite() && v > 0.0) {
                    bail!("{n} must be more than 0");
                }
                if v < least * h * (1.0 - 1e-6) {
                    bail!("{n} = {v} needs elements of {:.3} mm or smaller (now {h:.3} mm)", v / least);
                }
            }
        }
        if let (Some(a), Some(b)) = (self.min_member_mm, self.max_member_mm)
            && b < a + h
        {
            bail!("max_member_mm must be at least one element larger than min_member_mm");
        }
        let axes = ["x", "y", "z"];
        match &self.process {
            Some(Process::Fdm { direction, max_overhang_deg }) => {
                if !(*max_overhang_deg >= OVERHANGS[0].0 - 0.6 && *max_overhang_deg < 90.0) {
                    bail!("max_overhang_deg is measured from the vertical and must be from 26 to below 90, got {max_overhang_deg}");
                }
                if rules.mirror.iter().any(|m| m.0 == direction.axis) {
                    bail!("a mirror plane across the build direction ({}) cannot be printed as asked: every overhang would appear on both sides", axes[direction.axis]);
                }
                if rules.repeat.as_ref().is_some_and(|r| r.axis != direction.axis) {
                    bail!("with fdm, repeat must go around the build direction ({})", axes[direction.axis]);
                }
            }
            Some(Process::Milling { directions, tool_diameter_mm }) => {
                if directions.is_empty() {
                    bail!("milling needs directions: the sides the tool comes from, e.g. [\"+z\", \"-z\"]");
                }
                if !(tool_diameter_mm.is_finite() && *tool_diameter_mm >= 0.0) {
                    bail!("tool_diameter_mm must be 0 or more");
                }
                for m in &rules.mirror {
                    if directions.iter().any(|d| d.axis == m.0 && !directions.contains(&Dir { positive: !d.positive, ..*d })) {
                        bail!("a mirror plane across {0} needs the tool from both sides: add both \"+{0}\" and \"-{0}\"", axes[m.0]);
                    }
                }
                if let Some(r) = &rules.repeat
                    && directions.iter().any(|d| d.axis != r.axis)
                {
                    bail!("with milling, repeat must go around the tool's axis");
                }
            }
            Some(Process::Extrusion { axis } | Process::Sheet { axis, .. }) => {
                if rules.repeat.as_ref().is_some_and(|r| r.axis != *axis) {
                    bail!("repeat must go around the {} axis, along which the shape is constant", axes[*axis]);
                }
            }
            Some(Process::Sls) | None => {}
        }
        Ok(())
    }
}

/// What to do about members that came out too thin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mend {
    Drop,
    Thicken,
    Leave,
}

/// Smooth larger / smaller of two, exact where they are equal, with their derivatives.
const SOFT: f64 = 1e-4;
fn smax(a: f64, b: f64) -> (f64, f64, f64) {
    let r = ((a - b) * (a - b) + SOFT).sqrt();
    (0.5 * (a + b + r - SOFT.sqrt()), 0.5 * (1.0 + (a - b) / r), 0.5 * (1.0 - (a - b) / r))
}
fn smin(a: f64, b: f64) -> (f64, f64, f64) {
    let r = ((a - b) * (a - b) + SOFT).sqrt();
    (0.5 * (a + b - r + SOFT.sqrt()), 0.5 * (1.0 - (a - b) / r), 0.5 * (1.0 + (a - b) / r))
}

const NONE: u32 = u32::MAX;

/// The rule set, laid out on one mesh.
pub struct Rule {
    pub spec: Manufacturing,
    dims: [usize; 3],
    h: f64,
    grid: Vec<u32>,
    cell: Vec<[usize; 3]>,
    /// Printing: elements from the bed upwards, and per element what may hold it: one list per layer looked down.
    order: Vec<u32>,
    below: Vec<Vec<Vec<u32>>>,
    /// Milling: per direction, columns of elements from the tool inwards.
    columns: Vec<Vec<Vec<u32>>>,
    /// Extrusion, sheet: elements that share one density.
    pub groups: Vec<Vec<u32>>,
    /// Largest member: elements of a ball of that size, and how many a full ball has.
    ball: Vec<Vec<u32>>,
    ball_full: f64,
    /// The overhang really used [° from vertical].
    pub overhang: Option<f64>,
}

/// Intermediate values for the way back.
pub enum Tape {
    Same,
    Print { v: Vec<f64>, out: Vec<f64> },
    Mill { v: Vec<f64>, runs: Vec<Vec<f64>> },
}

impl Rule {
    /// Lays the rules out and fits `keep` and `void` to them. `loads` are elements that must stay where they are.
    pub fn new(mesh: &Mesh, spec: &Manufacturing, rules: &crate::design::Rules, keep: &mut [bool], void: &mut [bool], fixed: &[(String, Vec<u32>)], warnings: &mut Vec<String>) -> Result<Rule> {
        let h = mesh.h;
        spec.validate(h, rules)?;
        let cell: Vec<[usize; 3]> = mesh.elem_cell.iter().map(|c| c.map(|v| v as usize)).collect();
        let dims = mesh.dims;
        let mut grid = vec![NONE; dims.iter().product()];
        for (e, c) in cell.iter().enumerate() {
            grid[c[0] + dims[0] * (c[1] + dims[1] * c[2])] = e as u32;
        }
        let mut r = Rule { spec: spec.clone(), dims, h, grid, cell, order: vec![], below: vec![], columns: vec![], groups: vec![], ball: vec![], ball_full: 0.0, overhang: None };
        let ne = r.cell.len();
        match &spec.process {
            Some(Process::Fdm { direction, max_overhang_deg }) => {
                let &(angle, layers, reach) = OVERHANGS.iter().rev().find(|o| o.0 <= max_overhang_deg + 0.6).unwrap_or(&OVERHANGS[0]);
                if (angle - max_overhang_deg).abs() > 0.6 {
                    warnings.push(format!("The overhang is held to {angle:.0}° from the vertical, the next angle below {max_overhang_deg}° that cubic elements can follow (27, 35, 45, 55, 63)."));
                }
                r.overhang = Some(angle);
                let up = |e: u32| {
                    let c = r.cell[e as usize][direction.axis];
                    if direction.positive { c } else { dims[direction.axis] - 1 - c }
                };
                let mut order: Vec<u32> = (0..ne as u32).collect();
                order.sort_by_key(|&e| (up(e), e));
                let bed = order.first().map_or(0, |&e| up(e));
                r.below = (0..ne as u32)
                    .into_par_iter()
                    .map(|e| (1..=layers.min(up(e) - bed)).map(|l| r.under(e, *direction, l, reach)).collect())
                    .collect();
                r.order = order;
            }
            Some(Process::Milling { directions, .. }) => {
                r.columns = directions.iter().map(|d| r.columns_along(d.axis, d.positive)).collect();
                r.open_to_tool(directions, keep, void)?;
            }
            Some(Process::Extrusion { axis }) => r.groups = r.columns_along(*axis, false),
            Some(Process::Sheet { axis, thickness_mm, at_mm }) => {
                r.groups = r.sheet(mesh, *axis, *thickness_mm, *at_mm, keep, void, fixed)?;
            }
            Some(Process::Sls) | None => {}
        }
        if let Some(d) = spec.max_member_mm {
            let rad = 0.5 * d / h;
            let n = rad.floor() as i64;
            let mut off = vec![];
            for z in -n..=n {
                for y in -n..=n {
                    for x in -n..=n {
                        if ((x * x + y * y + z * z) as f64) <= rad * rad + 1e-9 {
                            off.push([x, y, z]);
                        }
                    }
                }
            }
            r.ball_full = off.len() as f64;
            r.ball = (0..ne).into_par_iter().map(|e| off.iter().filter_map(|o| r.at(r.cell[e], *o)).collect()).collect();
        }
        Ok(r)
    }

    fn at(&self, c: [usize; 3], o: [i64; 3]) -> Option<u32> {
        let mut q = [0usize; 3];
        for k in 0..3 {
            let v = c[k] as i64 + o[k];
            if v < 0 || v >= self.dims[k] as i64 {
                return None;
            }
            q[k] = v as usize;
        }
        let e = self.grid[q[0] + self.dims[0] * (q[1] + self.dims[1] * q[2])];
        (e != NONE).then_some(e)
    }

    /// Elements `l` layers below `e` that are near enough to hold it.
    fn under(&self, e: u32, d: Dir, l: usize, reach: f64) -> Vec<u32> {
        let (b, c) = ((d.axis + 1) % 3, (d.axis + 2) % 3);
        let n = reach.floor() as i64;
        let mut v = vec![];
        for i in -n..=n {
            for j in -n..=n {
                if ((i * i + j * j) as f64) <= reach * reach + 1e-9 {
                    let mut o = [0i64; 3];
                    o[d.axis] = if d.positive { -(l as i64) } else { l as i64 };
                    o[b] = i;
                    o[c] = j;
                    v.extend(self.at(self.cell[e as usize], o));
                }
            }
        }
        v
    }

    /// Elements in lines along an axis, starting at its high end if `from_top`.
    fn columns_along(&self, axis: usize, from_top: bool) -> Vec<Vec<u32>> {
        let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
        let mut col: Vec<Vec<u32>> = vec![vec![]; self.dims[b] * self.dims[c]];
        for (e, q) in self.cell.iter().enumerate() {
            col[q[b] + self.dims[b] * q[c]].push(e as u32);
        }
        for v in &mut col {
            v.sort_by_key(|&e| self.cell[e as usize][axis]);
            if from_top {
                v.reverse();
            }
        }
        col.retain(|v| !v.is_empty());
        col
    }

    /// A tool has to get to every keep-out: empties the way to it from the nearest open side.
    fn open_to_tool(&self, dirs: &[Dir], keep: &[bool], void: &mut [bool]) -> Result<()> {
        let was = void.to_vec();
        // per direction: how many elements must go to reach this one, or none if kept material is in the way
        let mut place = vec![vec![(0u32, 0u32, true); void.len()]; dirs.len()];
        for (p, cols) in place.iter_mut().zip(&self.columns) {
            for (ci, col) in cols.iter().enumerate() {
                let mut open = true;
                for (i, &e) in col.iter().enumerate() {
                    open &= !keep[e as usize];
                    p[e as usize] = (ci as u32, i as u32, open);
                }
            }
        }
        for e in (0..was.len()).filter(|&e| was[e]) {
            let Some((d, p)) = place.iter().map(|p| p[e]).enumerate().filter(|(_, p)| p.2).min_by_key(|(_, p)| p.1) else {
                let c = self.cell[e];
                bail!("a keep-out cannot be milled free from {}: material that must stay is in the tool's way (near element {}, {}, {} along x, y, z). Add a direction or move a region", dirs.iter().map(|d| d.label()).collect::<Vec<_>>().join(", "), c[0], c[1], c[2]);
            };
            for &o in &self.columns[d][p.0 as usize][..p.1 as usize] {
                void[o as usize] = true;
            }
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn sheet(&self, mesh: &Mesh, axis: usize, t: f64, at: Option<f64>, keep: &mut [bool], void: &mut [bool], fixed: &[(String, Vec<u32>)]) -> Result<Vec<Vec<u32>>> {
        let h = self.h;
        let name = ["x", "y", "z"][axis];
        if !(t.is_finite() && t > 0.0) {
            bail!("thickness_mm must be more than 0");
        }
        let layers = (t / h).round().max(1.0);
        if (layers * h - t).abs() > 0.02 * t {
            bail!("a {t} mm sheet is not a whole number of {h:.3} mm elements: set element_size_mm to {:.3}", t / (t / h).ceil().max(1.0));
        }
        let layers = layers as usize;
        let of = |e: u32| self.cell[e as usize][axis];
        let lo = match at {
            Some(z) => {
                let v = (z - mesh.origin[axis]) / h;
                if !z.is_finite() || v.round() < 0.0 || v.round() as usize + layers > self.dims[axis] {
                    bail!("a {t} mm sheet at {name} = {z} mm does not lie inside the design space");
                }
                if (v - v.round()).abs() > 0.05 {
                    bail!("at_mm = {z} is not on an element boundary: the nearest are {:.3} and {:.3} mm", mesh.origin[axis] + v.floor() * h, mesh.origin[axis] + v.ceil() * h);
                }
                v.round() as usize
            }
            None => {
                let all = || fixed.iter().flat_map(|(_, v)| v.iter().map(|&e| of(e)));
                match (all().min(), all().max()) {
                    (Some(a), Some(b)) if b - a < layers => a.min(self.dims[axis].saturating_sub(layers)),
                    (None, _) => 0,
                    _ => bail!("the loads and keep regions span more than one {t} mm sheet across {name}: give at_mm, or move them into one plane"),
                }
            }
        };
        let inside = |e: u32| (lo..lo + layers).contains(&of(e));
        for (n, v) in fixed {
            if let Some(out) = Some(v.iter().filter(|&&e| !inside(e)).count()).filter(|n| *n > 0) {
                bail!("{n} is not wholly in the sheet, which spans {name} = {:.3} to {:.3} mm ({out} of {} elements are outside)", mesh.origin[axis] + lo as f64 * h, mesh.origin[axis] + (lo + layers) as f64 * h, v.len());
            }
        }
        for e in 0..keep.len() {
            if !inside(e as u32) {
                keep[e] = false;
                void[e] = true;
            }
        }
        let mut cols = self.columns_along(axis, false);
        for c in &mut cols {
            c.retain(|&e| inside(e));
        }
        cols.retain(|c| !c.is_empty());
        Ok(cols)
    }

    /// Smooth version of the process rule: what can be made of the layout `v` (keep = 1, empty = 0).
    pub fn forward(&self, v: Vec<f64>, keep: &[bool], void: &[bool]) -> (Vec<f64>, Tape) {
        if !self.order.is_empty() {
            let mut out = v.clone();
            for &e in &self.order {
                let e = e as usize;
                if keep[e] || void[e] {
                    continue;
                }
                for l in &self.below[e] {
                    out[e] = smin(out[e], held(l, &out).0).0;
                }
            }
            return (out.clone(), Tape::Print { v, out });
        }
        if !self.columns.is_empty() {
            let runs: Vec<Vec<f64>> = self
                .columns
                .par_iter()
                .map(|cols| {
                    let mut r = v.clone();
                    for c in cols {
                        for w in c.windows(2) {
                            let (a, b) = (w[0] as usize, w[1] as usize);
                            r[b] = smax(r[a], v[b]).0;
                        }
                    }
                    r
                })
                .collect();
            let out = (0..v.len()).map(|e| if keep[e] { 1.0 } else if void[e] { 0.0 } else { runs[1..].iter().fold(runs[0][e], |a, r| smin(a, r[e]).0) }).collect();
            return (out, Tape::Mill { v, runs });
        }
        (v, Tape::Same)
    }

    /// Gradient by the layout from one by what is made of it.
    pub fn back(&self, tape: &Tape, mut g: Vec<f64>, keep: &[bool], void: &[bool]) -> Vec<f64> {
        for e in 0..g.len() {
            if keep[e] || void[e] {
                g[e] = 0.0;
            }
        }
        match tape {
            Tape::Same => {}
            Tape::Print { v, out } => {
                for &e in self.order.iter().rev() {
                    let e = e as usize;
                    if keep[e] || void[e] || g[e] == 0.0 {
                        continue;
                    }
                    // replay the chain of minima, then undo it
                    let mut a = v[e];
                    let steps: Vec<_> = self.below[e]
                        .iter()
                        .map(|l| {
                            let (s, d) = held(l, out);
                            let (m, da, ds) = smin(a, s);
                            a = m;
                            (da, ds, d)
                        })
                        .collect();
                    let mut w = g[e];
                    for (l, (da, ds, d)) in self.below[e].iter().zip(&steps).rev() {
                        for &o in l {
                            let x = out[o as usize];
                            if !keep[o as usize] && !void[o as usize] && x > 0.0 {
                                g[o as usize] += w * ds * d * x.powf(HOLD_P - 1.0);
                            }
                        }
                        w *= da;
                    }
                    g[e] = w;
                }
            }
            Tape::Mill { v, runs } => {
                // share of each direction
                let n = g.len();
                let mut share = vec![vec![0.0; n]; runs.len()];
                for e in (0..n).filter(|&e| g[e] != 0.0) {
                    let mut a = runs[0][e];
                    let d: Vec<(f64, f64)> = runs[1..]
                        .iter()
                        .map(|r| {
                            let (m, da, db) = smin(a, r[e]);
                            a = m;
                            (da, db)
                        })
                        .collect();
                    let mut w = g[e];
                    for (k, (da, db)) in d.iter().enumerate().rev() {
                        share[k + 1][e] = w * db;
                        w *= da;
                    }
                    share[0][e] = w;
                }
                let parts: Vec<Vec<f64>> = share
                    .into_par_iter()
                    .zip(&self.columns)
                    .zip(runs)
                    .map(|((mut s, cols), r)| {
                        for c in cols {
                            for w in c.windows(2).rev() {
                                let (a, b) = (w[0] as usize, w[1] as usize);
                                let (_, da, db) = smax(r[a], v[b]);
                                s[a] += s[b] * da;
                                s[b] *= db;
                            }
                        }
                        s
                    })
                    .collect();
                g = (0..n).map(|e| if keep[e] || void[e] { 0.0 } else { parts.iter().map(|p| p[e]).sum() }).collect();
            }
        }
        g
    }

    /// How full the fullest ball of the largest allowed size is (≤ 0 is fine) and its gradient; None without that limit.
    pub fn crowding(&self, rho: &[f64], keep: &[bool], void: &[bool]) -> Option<(f64, Vec<f64>)> {
        const P: f64 = 16.0;
        // a ball this full still has room for a gap through it
        const FULL: f64 = 0.8;
        if self.ball.is_empty() {
            return None;
        }
        let free = |e: usize| !keep[e] && !void[e];
        let mean: Vec<f64> = self.ball.par_iter().map(|b| b.iter().filter(|&&o| free(o as usize)).map(|&o| rho[o as usize]).sum::<f64>() / self.ball_full).collect();
        let n = mean.len() as f64;
        let pm = (mean.iter().map(|m| m.powf(P)).sum::<f64>() / n).powf(1.0 / P).max(1e-30);
        let top = mean.iter().fold(0.0f64, |a, b| a.max(*b));
        let k = top / pm / FULL;
        let d: Vec<f64> = mean.iter().map(|m| k * (m / pm).powf(P - 1.0) / n / self.ball_full).collect();
        // balls are symmetric: the elements a ball holds are those whose balls hold it
        let g = self.ball.par_iter().enumerate().map(|(e, b)| if free(e) { b.iter().map(|&o| d[o as usize]).sum() } else { 0.0 }).collect();
        Some((top / FULL - 1.0, g))
    }

    /// The exact rule, applied to the finished shape: drop what cannot be printed, fill what no tool reaches.
    pub fn repair(&self, solid: &mut [bool], keep: &[bool], void: &[bool]) {
        match &self.spec.process {
            Some(Process::Fdm { .. }) => {
                for &e in &self.unsupported(solid, keep).0 {
                    solid[e as usize] = false;
                }
            }
            Some(Process::Milling { .. }) => {
                let open = self.reached_by_tool(solid);
                for e in 0..solid.len() {
                    solid[e] |= !open[e] && !void[e];
                }
            }
            Some(Process::Sls) => {
                for (e, _) in self.cavities(solid).1.iter().enumerate().filter(|(_, c)| **c) {
                    solid[e] |= !void[e];
                }
            }
            _ => {}
        }
    }

    /// Solid elements that nothing holds up, from the bed upwards: free ones (as if each were dropped at once), and kept ones.
    fn unsupported(&self, solid: &[bool], keep: &[bool]) -> (Vec<u32>, Vec<u32>) {
        let mut s = solid.to_vec();
        let (mut free, mut kept) = (vec![], vec![]);
        let Some(Process::Fdm { direction: d, .. }) = &self.spec.process else { return (free, kept) };
        let up = |e: u32| if d.positive { self.cell[e as usize][d.axis] } else { self.dims[d.axis] - 1 - self.cell[e as usize][d.axis] };
        // the part stands on its own lowest layer
        let Some(bed) = self.order.iter().find(|&&e| solid[e as usize]).map(|&e| up(e)) else { return (free, kept) };
        for &e in self.order.iter().filter(|&&e| solid[e as usize]) {
            let n = up(e) - bed;
            if self.below[e as usize].iter().take(n).all(|l| l.iter().any(|&o| s[o as usize])) {
                continue;
            }
            if keep[e as usize] {
                kept.push(e);
            } else {
                s[e as usize] = false;
                free.push(e);
            }
        }
        (free, kept)
    }

    /// Per element, whether a tool can cut it away without touching solid material.
    fn reached_by_tool(&self, solid: &[bool]) -> Vec<bool> {
        let Some(Process::Milling { directions, tool_diameter_mm }) = &self.spec.process else { return vec![true; solid.len()] };
        let n = (tool_diameter_mm / self.h - 1e-6).ceil().max(1.0) as i64;
        // cells under the tool, about a centre that is a cell or (even widths) a cell corner
        let (mid, r) = (if n % 2 == 0 { 0.5 } else { 0.0 }, 0.5 * n as f64);
        let mut foot = vec![];
        for i in -n..=n {
            for j in -n..=n {
                if (i as f64 - mid).hypot(j as f64 - mid) <= r + 1e-9 {
                    foot.push((i, j));
                }
            }
        }
        let mut open = vec![false; solid.len()];
        for d in directions {
            let (a, b, c) = (d.axis, (d.axis + 1) % 3, (d.axis + 2) % 3);
            let depth = |e: usize| if d.positive { self.dims[a] - 1 - self.cell[e][a] } else { self.cell[e][a] };
            // the tool's centre may run outside the part
            let (nb, nc) = (self.dims[b] as i64 + 2 * n, self.dims[c] as i64 + 2 * n);
            let id = |i: i64, j: i64| if i < 0 || j < 0 || i >= nb || j >= nc { None } else { Some((i + nb * j) as usize) };
            let mut top = vec![usize::MAX; (nb * nc) as usize];
            for e in (0..solid.len()).filter(|&e| solid[e]) {
                if let Some(q) = id(self.cell[e][b] as i64 + n, self.cell[e][c] as i64 + n) {
                    top[q] = top[q].min(depth(e));
                }
            }
            let sweep = |src: &[usize], sign: i64, pick: fn(usize, usize) -> usize, start: usize| -> Vec<usize> {
                (0..nb * nc).into_par_iter().map(|q| foot.iter().filter_map(|&(i, j)| id(q % nb + sign * i, q / nb + sign * j)).map(|k| src[k]).fold(start, pick)).collect()
            };
            let centre = sweep(&top, 1, usize::min, usize::MAX);
            let cut = sweep(&centre, -1, usize::max, 0);
            for e in 0..solid.len() {
                open[e] |= id(self.cell[e][b] as i64 + n, self.cell[e][c] as i64 + n).is_some_and(|q| depth(e) < cut[q]);
            }
        }
        open
    }

    /// Hollows without a way out: how many, and the elements in them.
    fn cavities(&self, solid: &[bool]) -> (usize, Vec<bool>) {
        let [nx, ny, nz] = self.dims.map(|d| d + 2);
        let id = |c: [usize; 3]| c[0] + nx * (c[1] + ny * c[2]);
        let mut full = vec![false; nx * ny * nz];
        for e in (0..solid.len()).filter(|&e| solid[e]) {
            full[id(self.cell[e].map(|v| v + 1))] = true;
        }
        // everything the outside air gets to
        full[0] = true;
        let mut todo = vec![0];
        while let Some(q) = todo.pop() {
            let c = [q % nx, q / nx % ny, q / nx / ny];
            for (k, size, step) in [(0, nx, 1), (1, ny, nx), (2, nz, nx * ny)] {
                for o in [(c[k] > 0).then(|| q - step), (c[k] + 1 < size).then_some(q + step)].into_iter().flatten() {
                    if !std::mem::replace(&mut full[o], true) {
                        todo.push(o);
                    }
                }
            }
        }
        let mut count = 0;
        let mut inside = vec![false; solid.len()];
        for q in 0..full.len() {
            if !full[q] {
                let c = [q % nx, q / nx % ny, q / nx / ny].map(|v| v - 1);
                let e = self.grid[c[0] + self.dims[0] * (c[1] + self.dims[1] * c[2])];
                if e != NONE {
                    inside[e as usize] = true;
                }
            }
        }
        for q in 0..full.len() {
            if full[q] {
                continue;
            }
            count += 1;
            full[q] = true;
            let mut todo = vec![q];
            while let Some(q) = todo.pop() {
                // a hollow never touches the rim of the padded grid
                for o in [q - 1, q + 1, q - nx, q + nx, q - nx * ny, q + nx * ny] {
                    if !std::mem::replace(&mut full[o], true) {
                        todo.push(o);
                    }
                }
            }
        }
        (count, inside)
    }

    /// Measure the finished shape against every rule.
    pub fn checks(&self, solid: &[bool], keep: &[bool]) -> (Vec<LimitCheck>, Vec<String>) {
        let (mut out, mut notes) = (vec![], vec![]);
        let vol = self.h.powi(3);
        let mut add = |name: &str, value: f64, limit: f64, unit: &str, at_least: bool| {
            let met = if at_least { value >= limit * (1.0 - 1e-6) } else { value <= limit * (1.0 + 1e-6) };
            out.push(LimitCheck { name: name.into(), value: Some(value), limit, unit: unit.into(), at_least, met });
        };
        match &self.spec.process {
            Some(Process::Fdm { .. }) => {
                let (free, kept) = self.unsupported(solid, keep);
                add("Material printed over nothing", free.len() as f64 * vol, 0.0, "mm³", false);
                if !kept.is_empty() {
                    notes.push(format!("{:.0} mm² under keep regions and loaded or supported faces overhangs more than {:.0}°: print supports there, or turn the part.", kept.len() as f64 * self.h * self.h, self.overhang.unwrap_or(45.0)));
                }
            }
            Some(Process::Sls) => add("Enclosed cavities", self.cavities(solid).0 as f64, 0.0, "", false),
            Some(Process::Milling { .. }) => {
                let open = self.reached_by_tool(solid);
                add("Empty space no tool reaches", (0..solid.len()).filter(|&e| !solid[e] && !open[e]).count() as f64 * vol, 0.0, "mm³", false);
            }
            Some(Process::Extrusion { .. } | Process::Sheet { .. }) => {
                let bad: usize = self.groups.iter().map(|g| g.iter().filter(|&&e| solid[e as usize]).count().min(g.iter().filter(|&&e| !solid[e as usize]).count())).sum();
                add("Material out of line with the profile", bad as f64 * vol, 0.0, "mm³", false);
            }
            None => {}
        }
        if let Some(d) = self.spec.min_member_mm {
            add("Thinnest member", self.thinnest(solid, keep, d), d, "mm", true);
        }
        if let Some(d) = self.spec.max_member_mm {
            // kept material may be as thick as it was drawn
            let s: Vec<bool> = solid.iter().zip(keep).map(|(s, k)| *s && !k).collect();
            let far = self.depth(&s).into_iter().fold(0.0f64, f64::max);
            add("Thickest member", far.sqrt() * self.h, d, "mm", false);
        }
        (out, notes)
    }

    /// Squared distance to empty space in half elements, on the grid of element corners, edges and centres.
    fn depth(&self, solid: &[bool]) -> Vec<f64> {
        let n = self.dims.map(|d| 2 * d + 1);
        let mut inside = vec![true; n[0] * n[1] * n[2]];
        let id = |c: [usize; 3]| c[0] + n[0] * (c[1] + n[1] * c[2]);
        for z in 0..n[2] {
            for y in 0..n[1] {
                for x in 0..n[0] {
                    if x == 0 || y == 0 || z == 0 || x == n[0] - 1 || y == n[1] - 1 || z == n[2] - 1 {
                        inside[id([x, y, z])] = false;
                    }
                }
            }
        }
        let [nx, ny, nz] = self.dims;
        for z in 0..nz {
            for y in 0..ny {
                for x in 0..nx {
                    let e = self.grid[x + nx * (y + ny * z)];
                    if e != NONE && solid[e as usize] {
                        continue;
                    }
                    for k in 0..27 {
                        inside[id([2 * x + k % 3, 2 * y + k / 3 % 3, 2 * z + k / 9])] = false;
                    }
                }
            }
        }
        distance2(n, |i| !inside[i])
    }

    /// Free elements of members thinner than `d`: farther than two radii from where the centre of such a ball
    /// may be (nearer, it is an edge or corner that the ball does not fill).
    fn thin(&self, solid: &[bool], keep: &[bool], depth: &[f64], d: f64) -> Vec<bool> {
        let n = self.dims.map(|d| 2 * d + 1);
        let r = d / self.h;
        let far = distance2(n, |i| depth[i] >= r * r * (1.0 - 1e-9));
        (0..solid.len())
            .into_par_iter()
            .map(|e| {
                let c = self.cell[e];
                solid[e] && !keep[e] && far[2 * c[0] + 1 + n[0] * (2 * c[1] + 1 + n[1] * (2 * c[2] + 1))] > 4.0 * r * r * (1.0 + 1e-9)
            })
            .collect()
    }

    /// Drop or thicken members thinner than allowed; tells whether there were any.
    pub fn mend_thin(&self, solid: &mut [bool], keep: &[bool], void: &[bool], groups: &[Vec<u32>], how: Mend) -> bool {
        let Some(d) = self.spec.min_member_mm else { return false };
        let thin = self.thin(solid, keep, &self.depth(solid), d);
        if !thin.contains(&true) {
            return false;
        }
        // elements that share a density go together
        let shared = groups.iter().filter(|g| g.len() > 1);
        match how {
            Mend::Leave => {}
            Mend::Drop => {
                for e in 0..solid.len() {
                    solid[e] &= !thin[e];
                }
                for g in shared.filter(|g| g.iter().any(|&e| thin[e as usize])) {
                    g.iter().filter(|&&e| !keep[e as usize]).for_each(|&e| solid[e as usize] = false);
                }
            }
            Mend::Thicken => {
                let r = (0.5 * d / self.h - 0.5).max(1.0);
                let n = r.floor() as i64;
                for e in (0..solid.len()).filter(|&e| thin[e]) {
                    for q in 0..(2 * n + 1).pow(3) {
                        let o = [q % (2 * n + 1) - n, q / (2 * n + 1) % (2 * n + 1) - n, q / (2 * n + 1) / (2 * n + 1) - n];
                        if ((o[0] * o[0] + o[1] * o[1] + o[2] * o[2]) as f64) <= r * r + 1e-9
                            && let Some(x) = self.at(self.cell[e], o)
                        {
                            solid[x as usize] |= !void[x as usize];
                        }
                    }
                }
                for g in shared {
                    if g.iter().any(|&e| solid[e as usize]) {
                        g.iter().filter(|&&e| !void[e as usize]).for_each(|&e| solid[e as usize] = true);
                    }
                }
            }
        }
        true
    }

    /// Diameter of the largest ball that rolls through all of the free material; looks up to a little above `want`.
    fn thinnest(&self, solid: &[bool], keep: &[bool], want: f64) -> f64 {
        let depth = self.depth(solid);
        let ok = |d: f64| !self.thin(solid, keep, &depth, d).contains(&true);
        if ok(want) {
            return want;
        }
        let mut d = (want / self.h - 1e-6).floor() * self.h;
        while d > 0.0 && !ok(d) {
            d -= 0.5 * self.h;
        }
        d.max(0.0)
    }
}

/// What the elements below offer as support: a power mean that is close to the largest, and the common
/// factor of its derivatives (times x^(P−1)).
const HOLD_P: f64 = 40.0;
fn held(l: &[u32], x: &[f64]) -> (f64, f64) {
    let s: f64 = l.iter().map(|&o| x[o as usize].max(0.0).powf(HOLD_P)).sum();
    if s < 1e-280 {
        return (0.0, 0.0);
    }
    let q = HOLD_P + (l.len() as f64).ln() / 0.5f64.ln();
    let v = s.powf(1.0 / q);
    (v, HOLD_P / q * v / s)
}

/// Squared distance from every grid point to the nearest that satisfies `target` (exact, one axis after the other).
fn distance2(n: [usize; 3], target: impl Fn(usize) -> bool + Sync) -> Vec<f64> {
    const FAR: f64 = 1e18;
    let mut d: Vec<f64> = (0..n[0] * n[1] * n[2]).into_par_iter().map(|i| if target(i) { 0.0 } else { FAR }).collect();
    let line = |f: &[f64]| -> Vec<f64> {
        let mut hull: Vec<(usize, f64)> = Vec::with_capacity(f.len());
        for (q, &fq) in f.iter().enumerate() {
            if fq >= FAR {
                continue;
            }
            let mut from = f64::NEG_INFINITY;
            while let Some(&(v, s)) = hull.last() {
                let x = ((fq + (q * q) as f64) - (f[v] + (v * v) as f64)) / (2.0 * (q as f64 - v as f64));
                if x > s {
                    from = x;
                    break;
                }
                hull.pop();
            }
            hull.push((q, from));
        }
        let mut k = 0;
        (0..f.len())
            .map(|q| {
                if hull.is_empty() {
                    return FAR;
                }
                while k + 1 < hull.len() && hull[k + 1].1 < q as f64 {
                    k += 1;
                }
                let v = hull[k].0;
                (q as f64 - v as f64).powi(2) + f[v]
            })
            .collect()
    };
    d.par_chunks_mut(n[0]).for_each(|r| {
        let v = line(r);
        r.copy_from_slice(&v);
    });
    d.par_chunks_mut(n[0] * n[1]).for_each(|plane| {
        for x in 0..n[0] {
            let v = line(&(0..n[1]).map(|y| plane[x + n[0] * y]).collect::<Vec<_>>());
            v.into_iter().enumerate().for_each(|(y, a)| plane[x + n[0] * y] = a);
        }
    });
    let area = n[0] * n[1];
    let cols: Vec<Vec<f64>> = (0..area).into_par_iter().map(|q| line(&(0..n[2]).map(|z| d[q + area * z]).collect::<Vec<_>>())).collect();
    d.par_chunks_mut(area).enumerate().for_each(|(z, plane)| plane.iter_mut().zip(&cols).for_each(|(a, c)| *a = c[z]));
    d
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::{Shared, new_core};
    use serde_json::json;

    fn block(size: [f64; 3]) -> std::sync::Arc<Mesh> {
        let c: Shared = new_core();
        c.call("add_box", &json!({"name": "D", "size": size})).unwrap();
        c.call("set_mesh", &json!({"element_size_mm": 1})).unwrap();
        c.session.lock().unwrap().ensure_plain_mesh().unwrap()
    }
    fn rule(mesh: &Mesh, m: Manufacturing) -> Rule {
        let n = mesh.elems.len();
        Rule::new(mesh, &m, &Default::default(), &mut vec![false; n], &mut vec![false; n], &[], &mut vec![]).unwrap()
    }
    fn with(p: Process) -> Manufacturing {
        Manufacturing { process: Some(p), ..Default::default() }
    }
    fn up(positive: bool) -> Dir {
        Dir { axis: 2, positive }
    }
    /// Elements whose cell satisfies `f`.
    fn shape(mesh: &Mesh, f: impl Fn(u32, u32, u32) -> bool) -> Vec<bool> {
        mesh.elem_cell.iter().map(|c| f(c[0], c[1], c[2])).collect()
    }

    #[test]
    fn gradients_match_finite_differences() {
        let mesh = block([5.0, 4.0, 5.0]);
        let n = mesh.elems.len();
        let rnd = |i: usize, k: usize| ((i * 7919 + k * 104729) % 1009) as f64 / 1009.0;
        let mut keep = vec![false; n];
        let mut void = vec![false; n];
        keep[57] = true;
        void[23] = true;
        for m in [
            with(Process::Fdm { direction: up(true), max_overhang_deg: 45.0 }),
            with(Process::Fdm { direction: Dir { axis: 0, positive: false }, max_overhang_deg: 27.0 }),
            with(Process::Milling { directions: vec![up(true)], tool_diameter_mm: 0.0 }),
            with(Process::Milling { directions: vec![up(true), up(false), Dir { axis: 1, positive: true }], tool_diameter_mm: 2.0 }),
        ] {
            let r = rule(&mesh, m.clone());
            let v: Vec<f64> = (0..n).map(|e| if keep[e] { 1.0 } else if void[e] { 0.0 } else { 0.05 + 0.9 * rnd(e, 1) }).collect();
            let w: Vec<f64> = (0..n).map(|e| rnd(e, 2) - 0.3).collect();
            let f = |v: &[f64]| -> f64 { r.forward(v.to_vec(), &keep, &void).0.iter().zip(&w).map(|(a, b)| a * b).sum() };
            let g = r.back(&r.forward(v.clone(), &keep, &void).1, w.clone(), &keep, &void);
            for e in (0..n).filter(|&e| !keep[e] && !void[e]) {
                let (mut a, mut b) = (v.clone(), v.clone());
                a[e] += 1e-6;
                b[e] -= 1e-6;
                let d = (f(&a) - f(&b)) / 2e-6;
                assert!((d - g[e]).abs() < 1e-4 * (1.0 + d.abs()), "{m:?} element {e}: {} but {d}", g[e]);
            }
        }
        // the crowding gradient holds its correction factor still, so only its direction is exact
        let r = rule(&mesh, Manufacturing { max_member_mm: Some(3.0), ..Default::default() });
        let rho: Vec<f64> = (0..n).map(|e| rnd(e, 3)).collect();
        let (v, g) = r.crowding(&rho, &keep, &void).unwrap();
        let more: Vec<f64> = rho.iter().zip(&g).map(|(a, b)| a + 0.01 * b).collect();
        assert!(r.crowding(&more, &keep, &void).unwrap().0 > v);
        assert_eq!((g[57], g[23]), (0.0, 0.0));
    }

    #[test]
    fn printing_needs_something_below() {
        let mesh = block([12.0, 3.0, 8.0]);
        let r = rule(&mesh, with(Process::Fdm { direction: up(true), max_overhang_deg: 45.0 }));
        let none = vec![false; mesh.elems.len()];
        let bad = |s: &[bool]| r.unsupported(s, &none).0.len();
        // a post with a table on top: the table hangs over by more than one element
        assert_eq!(bad(&shape(&mesh, |x, _, z| x < 2 || z == 7)), 9 * 3);
        // a 45° bracket is fine, and so is the same shape floating higher up: it is put on the bed
        assert_eq!(bad(&shape(&mesh, |x, _, z| x < 2 + z)), 0);
        assert_eq!(bad(&shape(&mesh, |x, _, z| z >= 3 && x + 3 < 2 + z)), 0);
        // printed upside down the bracket stands on its wide side
        let d = rule(&mesh, with(Process::Fdm { direction: up(false), max_overhang_deg: 45.0 }));
        assert_eq!(d.unsupported(&shape(&mesh, |x, _, z| x < 2 + z), &none).0.len(), 0);
        // two elements out per layer needs 63°, one element per two layers is allowed at 27°
        let slope = shape(&mesh, |x, _, z| x < 2 + 2 * z);
        assert!(bad(&slope) > 0);
        assert_eq!(rule(&mesh, with(Process::Fdm { direction: up(true), max_overhang_deg: 64.0 })).unsupported(&slope, &none).0.len(), 0);
        let steep = rule(&mesh, with(Process::Fdm { direction: up(true), max_overhang_deg: 27.0 }));
        assert_eq!(steep.unsupported(&shape(&mesh, |x, _, z| x < 2 + z / 2), &none).0.len(), 0);
        assert!(!steep.unsupported(&shape(&mesh, |x, _, z| x < 2 + z), &none).0.is_empty());
        let mut s = shape(&mesh, |x, _, z| x < 2 || z == 7);
        r.repair(&mut s, &none, &none);
        assert_eq!(bad(&s), 0);
    }

    #[test]
    fn tools_reach_pockets_but_not_undercuts() {
        let mesh = block([12.0, 12.0, 6.0]);
        let mill = |d: Vec<Dir>, t: f64| rule(&mesh, with(Process::Milling { directions: d, tool_diameter_mm: t }));
        let none = vec![false; mesh.elems.len()];
        let lost = |r: &Rule, s: &[bool]| r.reached_by_tool(s).iter().zip(s).filter(|(o, s)| !**o && !**s).count();
        let within = |v: u32, a: u32, b: u32| (a..b).contains(&v);
        // a pocket 4 × 4 open to the top
        let pocket = shape(&mesh, |x, y, z| !(within(x, 4, 8) && within(y, 4, 8) && z >= 2));
        assert_eq!(lost(&mill(vec![up(true)], 0.0), &pocket), 0);
        assert_eq!(lost(&mill(vec![up(false)], 0.0), &pocket), 64);
        // a round tool of 4 mm leaves the corners, one of 5 does not fit, nor does 2.0 leave anything
        assert_eq!(lost(&mill(vec![up(true)], 4.0), &pocket), 4 * 4);
        assert_eq!(lost(&mill(vec![up(true)], 5.0), &pocket), 64);
        assert_eq!(lost(&mill(vec![up(true)], 2.0), &pocket), 0);
        // a hollow inside is filled again
        let r = mill(vec![up(true), up(false)], 0.0);
        let mut hollow = shape(&mesh, |x, y, z| !(within(x, 4, 8) && within(y, 4, 8) && within(z, 2, 4)));
        assert_eq!(lost(&r, &hollow), 32);
        r.repair(&mut hollow, &none, &none);
        assert!(hollow.iter().all(|s| *s));
        // the same for powder, unless it has a way out
        let sls = rule(&mesh, with(Process::Sls));
        let hollow = |hole: bool| shape(&mesh, |x, y, z| !(within(x, 4, 8) && within(y, 4, 8) && within(z, 2, 4) || hole && x == 5 && y == 5));
        assert_eq!((sls.cavities(&hollow(false)).0, sls.cavities(&hollow(true)).0), (1, 0));
    }

    #[test]
    fn members_are_measured() {
        let mesh = block([20.0, 9.0, 9.0]);
        let r = rule(&mesh, with(Process::Sls));
        let none = vec![false; mesh.elems.len()];
        let thick = |s: &[bool]| r.depth(s).into_iter().fold(0.0f64, f64::max).sqrt();
        for t in 2..=6u32 {
            // two blocks joined by a bar of t × t
            let s = shape(&mesh, |x, y, z| !(6..14).contains(&x) || y < t && z < t);
            assert_eq!(r.thinnest(&s, &none, t as f64), t as f64);
            let v = r.thinnest(&s, &none, t as f64 + 2.0);
            assert!((v - t as f64).abs() <= 0.5, "{t}: {v}");
            assert_eq!(thick(&shape(&mesh, |_, _, z| z < t)), t as f64);
        }
        // the bar may be thin where it is kept on purpose
        let s = shape(&mesh, |x, y, z| !(6..14).contains(&x) || y < 2 && z < 2);
        assert_eq!(r.thinnest(&s, &shape(&mesh, |x, _, _| (6..14).contains(&x)), 6.0), 6.0);
    }
}
