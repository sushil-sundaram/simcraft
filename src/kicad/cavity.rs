//! What gets out between the planes of a board: signals on inner layers do not radiate by themselves, but the vias that carry
//! them through the planes do.
//!
//! * Two neighbouring planes with insulation between them are a flat cavity. A via that carries a signal's current through it
//!   needs the same current back between the planes, which makes a voltage between them everywhere, most at the resonances of
//!   their size. At the planes' edges that voltage radiates like a slot.
//! * A track between two planes splits its way back between them, and the part that a via leaves behind is the part of the
//!   cavity it passed. So the source is the signal's current times the share of the height that the via covers.
//! * The voltage comes from a grid of the planes as they are: inductance µ0·h for each square, skin and dielectric losses,
//!   vias that join two planes of one net, and capacitors between two of different nets. By reciprocity one solve for each
//!   direction of view serves every via of the board.
//! * Where vias of one net pass a plane of another, the spaces above and below it are solved together: a supply between two
//!   grounds that are joined sends out next to nothing, as its two edges work against each other.
//! * The radiation of edges and the resonances are those of Shim and Hubing (IEEE Trans. EMC 48, 2006) and Zeng and others
//!   (IEEE Trans. EMC 51, 2009), against which the tests hold it.

use super::copper::BoardNets;
use super::cut::{Stack, Wiring};
use super::power::letters;
use super::supply::C;
use super::*;
use rayon::prelude::*;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

const MU0: f64 = 1.256_637_062_12e-6;
const EPS0: f64 = 8.854_187_812_8e-12;
const LIGHT: f64 = 299_792_458.0;
const COPPER: f64 = 5.8e7;
/// Most unknowns across the board's shorter side, and cells along either.
const ACROSS: usize = 64;
const SHORT: usize = 48;
const LEAST: usize = 12;
const LONG: usize = 160;
/// Smallest cell [mm].
const FINE: f64 = 1.0;
/// A layer is a plane if ground and supplies fill this much of the board.
const PLANE: f64 = 0.5;
/// Directions of view: straight up, and around the board at two heights.
const AROUND: usize = 8;
const NIL: C = C(0.0, 0.0);

/// What joins planes at a place, over one gap or several: resistance, inductance, and capacitance (infinite: none in the way).
#[derive(Debug, Clone, Copy)]
struct Bridge {
    cell: usize,
    /// First and last gap.
    from: usize,
    to: usize,
    ohm: f64,
    henry: f64,
    farad: f64,
}

/// The space between two neighbouring planes.
pub struct Gap {
    /// Layers of the planes.
    pub upper: usize,
    pub lower: usize,
    /// Distance [m], permittivity and loss tangent.
    h: f64,
    er: f64,
    tan: f64,
    /// Thinner plane [m].
    copper: f64,
    /// Net of the upper and the lower plane where both are.
    nets: Vec<Option<(usize, usize)>>,
    /// Faces at the planes' edge: cell, and the outward normal.
    rim: Vec<(usize, P2)>,
}

/// Gaps on top of each other that vias join past the planes between them, on one grid.
pub struct Cavity {
    pub gaps: Vec<Gap>,
    nx: usize,
    ny: usize,
    /// Cell [m].
    d: P2,
    bridges: Vec<Bridge>,
}

/// A place where a signal's current passes between two planes: cavity, gap, cell, and the share of the height, downwards
/// positive.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pass {
    pub cavity: usize,
    pub gap: usize,
    pub cell: usize,
    pub share: f64,
}

fn views() -> Vec<[f64; 3]> {
    let around = |up: f64| (0..AROUND).map(move |a| (up, a as f64 * TAU / AROUND as f64)).map(|(u, a)| [u.cos() * a.cos(), u.cos() * a.sin(), u.sin()]);
    [[0.0, 0.0, 1.0]].into_iter().chain(around(0.0)).chain(around(PI / 4.0)).collect()
}

/// Faces of the cells that hold something to the outside of the board; what is open inside only does not count.
fn rim(nets: &[Option<(usize, usize)>], nx: usize, ny: usize) -> Vec<(usize, P2)> {
    let (w, h) = (nx as i64, ny as i64);
    let open = |i: i64, j: i64| i < 0 || j < 0 || i >= w || j >= h || nets[(j * w + i) as usize].is_none();
    let k = |i: i64, j: i64| ((j + 1) * (w + 2) + i + 1) as usize;
    let mut out = vec![false; (nx + 2) * (ny + 2)];
    let mut todo = vec![(-1i64, -1i64)];
    while let Some((i, j)) = todo.pop() {
        if i >= -1 && j >= -1 && i <= w && j <= h && open(i, j) && !out[k(i, j)] {
            out[k(i, j)] = true;
            todo.extend([(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)]);
        }
    }
    let faces = (0..nets.len()).filter(|c| nets[*c].is_some()).flat_map(|c| [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)].map(|n| (c, n)));
    faces.filter(|(c, n)| out[k(*c as i64 % w + n.0, *c as i64 / w + n.1)]).map(|(c, n)| (c, [n.0 as f64, n.1 as f64])).collect()
}

impl Gap {
    /// Both planes are the same net in most places, so that vias can join them.
    pub fn one_net(&self) -> bool {
        let both: Vec<(usize, usize)> = self.nets.iter().flatten().copied().collect();
        2 * both.iter().filter(|n| n.0 == n.1).count() > both.len()
    }
}

impl Cavity {
    fn cell(&self, p: P2) -> usize {
        let at = |v: f64, d: f64, n: usize| ((v * 1e-3 / d).max(0.0) as usize).min(n - 1);
        at(p[1], self.d[1], self.ny) * self.nx + at(p[0], self.d[0], self.nx)
    }
    /// Middle of a cell from the board's corner [m].
    fn middle(&self, c: usize) -> P2 {
        [((c % self.nx) as f64 + 0.5) * self.d[0], ((c / self.nx) as f64 + 0.5) * self.d[1]]
    }
    /// The nearest cell that a gap has both planes in, one cell away at most.
    fn near(&self, gap: usize, p: P2) -> Option<usize> {
        let c = self.cell(p);
        let (i, j) = ((c % self.nx) as i64, (c / self.nx) as i64);
        let ring = |r: i64| (-r..=r).flat_map(move |a| (-r..=r).map(move |b| (i + a, j + b)));
        [0, 1].into_iter().flat_map(ring).filter(|q| q.0 >= 0 && q.1 >= 0 && q.0 < self.nx as i64 && q.1 < self.ny as i64).map(|q| q.1 as usize * self.nx + q.0 as usize).find(|c| self.gaps[gap].nets[*c].is_some())
    }

    /// For 1 A from the upper to the lower plane of each gap at each cell (cell by cell, gap by gap), what the edges add to the
    /// field in each direction of view, times metres [V]: x and y of the slots' sum.
    fn reach(&self, f: f64, views: &[[f64; 3]]) -> Vec<Vec<C>> {
        let (w, deep) = (TAU * f, self.gaps.len());
        let n = self.nx * self.ny * deep;
        // the band runs along the shorter side
        let flip = self.nx > self.ny;
        let short = if flip { self.ny } else { self.nx };
        let place = |c: usize, g: usize| (if flip { (c % self.nx) * short + c / self.nx } else { c }) * deep + g;
        let band = short * deep + deep - 1;
        let step = band + 1;
        // lower half, row by row: row·step + distance from the diagonal
        let mut a = vec![NIL; n * step];
        let mut put = |i: usize, j: usize, y: C| {
            let k = i.max(j) * step + i.abs_diff(j);
            a[k] = a[k] + y;
        };
        let skin = (2.0 / (w * MU0 * COPPER)).sqrt();
        for (g, gap) in self.gaps.iter().enumerate() {
            let sheet = 1.0 / (COPPER * skin.min(gap.copper));
            // each square: the field between the planes and the skins of both
            let square = C(2.0 * sheet, w * MU0 * gap.h + 2.0 * sheet);
            let cap = EPS0 * gap.er * self.d[0] * self.d[1] / gap.h;
            for (c, own) in gap.nets.iter().enumerate() {
                let i = place(c, g);
                if own.is_none() {
                    put(i, i, C(1.0, 0.0));
                    continue;
                }
                put(i, i, C(w * cap * gap.tan, w * cap));
                for (there, q, along, across) in [(c % self.nx + 1 < self.nx, c + 1, self.d[0], self.d[1]), (c + self.nx < gap.nets.len(), c + self.nx, self.d[1], self.d[0])] {
                    if there && gap.nets[q] == *own {
                        let (y, j) = ((square * C(along / across, 0.0)).inv(), place(q, g));
                        put(i, i, y);
                        put(j, j, y);
                        put(i, j, NIL - y);
                    }
                }
            }
        }
        for b in &self.bridges {
            let y = C(b.ohm, w * b.henry - 1.0 / (w * b.farad)).inv();
            for g in b.from..=b.to {
                (b.from..=g).for_each(|q| put(place(b.cell, g), place(b.cell, q), y));
            }
        }
        // L·D·Lᵀ without pivots: all that is in it has losses
        let mut work = vec![NIL; step];
        for k in 0..n {
            let inv = a[k * step].inv();
            let last = (k + band).min(n - 1);
            (k + 1..=last).for_each(|r| work[r - k] = a[r * step + r - k]);
            for r in k + 1..=last {
                let l = work[r - k] * inv;
                if l == NIL {
                    continue;
                }
                // columns k + 1 to r of row r, from the diagonal outwards
                for (x, v) in a[r * step..r * step + r - k].iter_mut().zip(work[1..=r - k].iter().rev()) {
                    *x = *x - l * *v;
                }
                a[r * step + r - k] = l;
            }
        }
        let k0 = w / LIGHT;
        views.iter().flat_map(|v| {
            // edge voltage times length, running around the planes
            let mut sum = [vec![NIL; n], vec![NIL; n]];
            for (g, gap) in self.gaps.iter().enumerate() {
                for (c, m) in &gap.rim {
                    let p = self.middle(*c);
                    let at = [p[0] + 0.5 * m[0] * self.d[0], p[1] + 0.5 * m[1] * self.d[1]];
                    let turn = k0 * (v[0] * at[0] + v[1] * at[1]);
                    let (t, long) = (C(turn.cos(), turn.sin()), if m[0] != 0.0 { self.d[1] } else { self.d[0] });
                    let i = place(*c, g);
                    sum[0][i] = sum[0][i] + t * C(-m[1] * long, 0.0);
                    sum[1][i] = sum[1][i] + t * C(m[0] * long, 0.0);
                }
            }
            sum
        }).map(|mut b| {
            for i in 0..n {
                let lo = i.saturating_sub(band);
                b[i] = (lo..i).fold(b[i], |s, q| s - a[i * step + i - q] * b[q]);
            }
            (0..n).for_each(|i| b[i] = b[i] * a[i * step].inv());
            for i in (0..n).rev() {
                let v = b[i];
                for q in i.saturating_sub(band)..i {
                    b[q] = b[q] - a[i * step + i - q] * v;
                }
            }
            (0..n).map(|k| b[place(k / deep, k % deep)]).collect()
        }).collect()
    }
}

/// All cavities of a board.
pub struct Cavities {
    pub list: Vec<Cavity>,
}
impl Cavities {
    pub fn find(b: &BoardNets, wiring: &Wiring, stack: &Stack) -> Cavities {
        let (size, nl) = (b.board.size, b.board.layers.len());
        let grid = |across: usize| {
            let cell = (size[0].min(size[1]) / across as f64).max(size[0].max(size[1]) / LONG as f64).max(FINE);
            let count = size.map(|s| ((s / cell).round() as usize).max(1));
            (count, [size[0] / count[0] as f64, size[1] / count[1] as f64])
        };
        // what covers most of a cell; a clearance hole in the middle of one does not count
        let covers = |l: usize, (count, d): ([usize; 2], P2)| -> Vec<Option<usize>> {
            (0..count[0] * count[1]).into_par_iter().map(|c| {
                let at = |x: f64, y: f64| [((c % count[0]) as f64 + x) * d[0], ((c / count[0]) as f64 + y) * d[1]];
                let seen: Vec<usize> = [(0.5, 0.5), (0.2, 0.2), (0.8, 0.2), (0.2, 0.8), (0.8, 0.8)].iter().filter_map(|p| wiring.quiet_at(l, at(p.0, p.1))).collect();
                seen.iter().copied().find(|n| seen.iter().filter(|m| *m == n).count() >= 3)
            }).collect()
        };
        let first = grid(SHORT);
        let (count, d) = first;
        let inside = (0..count[0] * count[1]).filter(|c| b.board.inside(((c % count[0]) as f64 + 0.5) * d[0], ((c / count[0]) as f64 + 0.5) * d[1])).count().max(1);
        let planes: Vec<(usize, Vec<Option<usize>>)> = (0..nl).map(|l| (l, covers(l, first))).filter(|(_, c)| c.iter().flatten().count() as f64 > PLANE * inside as f64).collect();

        // vias and plated holes of ground and supplies: net, place, drill, first and last layer
        let index: HashMap<&str, usize> = wiring.names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
        let vias = b.root.all("via").filter_map(|v| {
            let (at, net) = (v.xy("at")?, dc::net_name(v, &b.table)?);
            let on: Vec<usize> = v.layers().iter().flat_map(|l| b.on(l)).collect();
            Some((*index.get(net.as_str())?, b.to_board([at.0, at.1]), via_drill(v, v.get("size")?.num(1)?), on.iter().copied().min().unwrap_or(0), on.iter().copied().max().unwrap_or(nl - 1)))
        });
        let holes = b.pads.iter().filter_map(|p| Some((*index.get(p.net.as_deref()?)?, b.to_board(p.centre), p.drill?, 0, nl - 1)));
        let vias: Vec<(usize, P2, f64, usize, usize)> = vias.chain(holes).filter(|v| wiring.quiet[v.0]).collect();

        // two planes that such a via joins past others belong together, with all between them
        let mut joined = vec![false; planes.len()];
        for (net, at, _, top, bottom) in &vias {
            let c = |v: f64, d: f64, n: usize| ((v / d).max(0.0) as usize).min(n - 1);
            let cell = c(at[1], d[1], count[1]) * count[0] + c(at[0], d[0], count[0]);
            let on: Vec<usize> = (0..planes.len()).filter(|p| planes[*p].0 >= *top && planes[*p].0 <= *bottom && planes[*p].1[cell] == Some(*net)).collect();
            on.windows(2).for_each(|w| (w[0] + 1..w[1]).for_each(|p| joined[p] = true));
        }
        let mut list: Vec<Cavity> = Vec::new();
        let mut from = 0;
        for to in 1..planes.len() {
            if joined[to] {
                continue;
            }
            let (count, d) = grid((ACROSS / (to - from)).clamp(LEAST, SHORT));
            let nets: Vec<Vec<Option<usize>>> = planes[from..=to].iter().map(|p| covers(p.0, (count, d))).collect();
            let gaps = (from..to).map(|p| {
                let (upper, lower) = (planes[p].0, planes[p + 1].0);
                let gaps = &stack.gaps[upper..lower];
                let thick: f64 = gaps.iter().map(|g| g.0).sum();
                let nets: Vec<Option<(usize, usize)>> = nets[p - from].iter().zip(&nets[p - from + 1]).map(|(a, b)| Some(((*a)?, (*b)?))).collect();
                Gap {
                    upper, lower,
                    h: 1e-3 * stack.between(upper, lower),
                    er: thick / gaps.iter().map(|g| g.0 / g.1).sum::<f64>(),
                    tan: (gaps.iter().zip(&stack.tan[upper..lower]).map(|(g, t)| g.0 * t).sum::<f64>() / thick).max(1e-4),
                    copper: 1e-3 * stack.copper[upper].min(stack.copper[lower]).max(1e-3),
                    rim: rim(&nets, count[0], count[1]),
                    nets,
                }
            }).collect();
            list.push(Cavity { gaps, nx: count[0], ny: count[1], d: d.map(|v| 1e-3 * v), bridges: vec![] });
            from = to;
        }

        for c in list.iter_mut() {
            // the net of each plane at a cell, if all of them are there
            let nets = |c: &Cavity, k: usize| c.gaps.iter().map(|g| g.nets[k].map(|n| n.0)).chain([c.gaps.last().and_then(|g| g.nets[k]).map(|n| n.1)]).collect::<Option<Vec<usize>>>();
            let height = |c: &Cavity, from: usize, to: usize| 1e-3 * stack.between(c.gaps[from].upper, c.gaps[to].lower);
            for (net, at, drill, top, bottom) in &vias {
                let Some((cell, on)) = c.near(0, *at).and_then(|k| Some((k, nets(c, k)?))) else { continue };
                let layer = |p: usize| if p == 0 { c.gaps[0].upper } else { c.gaps[p - 1].lower };
                let on: Vec<usize> = (0..on.len()).filter(|p| on[*p] == *net && layer(*p) >= *top && layer(*p) <= *bottom).collect();
                for w in on.windows(2) {
                    let h = height(c, w[0], w[1] - 1);
                    // the grid itself is as a via of a fifth of a cell
                    let wide = 0.2 * (c.d[0] * c.d[1]).sqrt() / (0.5e-3 * drill);
                    c.bridges.push(Bridge { cell, from: w[0], to: w[1] - 1, ohm: h / (COPPER * PI * 1e-3 * drill * 20e-6), henry: MU0 * h / TAU * wide.max(1.1).ln(), farad: f64::INFINITY });
                }
            }
            // capacitors between two nets
            for f in b.board.footprints.iter().filter(|f| f.fitted && letters(&f.reference) == "C") {
                let pads: Vec<&super::copper::Pad> = b.pads.iter().filter(|p| p.reference == f.reference).collect();
                let [p, q] = pads[..] else { continue };
                let (Some(m), Some(n)) = (p.net.as_deref().and_then(|n| index.get(n)), q.net.as_deref().and_then(|n| index.get(n))) else { continue };
                let (a, z) = (b.to_board(p.centre), b.to_board(q.centre));
                let Some((cell, on)) = c.near(0, [0.5 * (a[0] + z[0]), 0.5 * (a[1] + z[1])]).and_then(|k| Some((k, nets(c, k)?))) else { continue };
                // the planes nearest to its side
                let find = |net: usize| if f.bottom { on.iter().rposition(|x| *x == net) } else { on.iter().position(|x| *x == net) };
                let (Some(x), Some(y)) = (find(*m), find(*n)) else { continue };
                if m == n {
                    continue;
                }
                let real = caps::real(Some(f), None, (a[0] - z[0]).hypot(a[1] - z[1]), p.drill.is_some());
                let (from, to) = (x.min(y), x.max(y) - 1);
                // its two vias, from the side it sits on to the farther plane
                let deep = if f.bottom { stack.between(c.gaps[from].upper, nl - 1) } else { stack.between(0, c.gaps[to].lower) };
                c.bridges.push(Bridge { cell, from, to, ohm: 1e-3 * real.mohm, henry: 1e-9 * (real.nh + 2.0 * loops::via(0.3, deep)), farad: 1e-6 * real.uf });
            }
        }
        Cavities { list }
    }

    /// The gap between two planes, by their layers.
    pub fn gap(&self, upper: usize, lower: usize) -> Option<&Gap> {
        self.list.iter().flat_map(|c| &c.gaps).find(|g| (g.upper, g.lower) == (upper, lower))
    }

    /// Where a current that goes from one layer to another at a place passes between planes. A track that lies in the layer of
    /// a plane is taken to have its way back in the next one.
    pub fn passes(&self, stack: &Stack, at: P2, from: usize, to: usize) -> Vec<Pass> {
        let (top, low, sign) = if from < to { (from, to, 1.0) } else { (to, from, -1.0) };
        self.list.iter().enumerate().flat_map(|(k, c)| c.gaps.iter().enumerate().map(move |(g, x)| (k, c, g, x))).filter_map(|(cavity, c, gap, x)| {
            if [top, low].iter().any(|l| *l == x.upper || *l == x.lower) || low < x.upper || top > x.lower {
                return None;
            }
            let (a, z) = (top.max(x.upper), low.min(x.lower));
            let share = if (a, z) == (x.upper, x.lower) { 1.0 } else { (stack.between(a, z) / stack.between(x.upper, x.lower)).min(1.0) };
            Some(Pass { cavity, gap, cell: c.near(gap, at)?, share: sign * share })
        }).collect()
    }

    /// Fields at 3 m [V/m, amplitude] at one frequency. `lots`: for each signal, its passes and the current in each; the answer
    /// is the strongest direction of all cavities together, and what is loudest in it by itself: pass and field.
    pub fn fields(&self, f: f64, lots: &[Vec<(Pass, C)>]) -> Vec<(f64, usize)> {
        let views = views();
        let used: Vec<bool> = (0..self.list.len()).map(|k| lots.iter().flatten().any(|p| p.0.cavity == k)).collect();
        let reach: Vec<Vec<Vec<C>>> = self.list.iter().zip(&used).map(|(c, u)| if *u { c.reach(f, &views) } else { vec![] }).collect();
        // E = j·k/(4πr)·|r × ∮V dl|
        let far = TAU * f / LIGHT / (4.0 * PI * 3.0);
        let size = |v: &[f64; 3], m: [C; 2]| {
            let along = m[0] * C(v[0], 0.0) + m[1] * C(v[1], 0.0);
            far * (m[0].abs().powi(2) + m[1].abs().powi(2) - along.abs().powi(2)).max(0.0).sqrt()
        };
        lots.iter().map(|lot| {
            let of = |i: usize, p: &(Pass, C)| [0, 1].map(|x| reach[p.0.cavity][2 * i + x][p.0.cell * self.list[p.0.cavity].gaps.len() + p.0.gap] * p.1 * C(p.0.share, 0.0));
            let (i, e) = views.iter().enumerate().map(|(i, v)| (i, size(v, lot.iter().map(|p| of(i, p)).fold([NIL; 2], |s, m| [s[0] + m[0], s[1] + m[1]])))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((0, 0.0));
            let loudest = (0..lot.len()).max_by(|a, b| size(&views[i], of(i, &lot[*a])).total_cmp(&size(&views[i], of(i, &lot[*b])))).unwrap_or(0);
            (e, loudest)
        }).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Bare planes [mm] with gaps of the same height.
    fn bare(size: P2, h: f64, er: f64, tan: f64, cells: [usize; 2], gaps: usize) -> Cavity {
        let nets = vec![Some((0, 0)); cells[0] * cells[1]];
        let gap = |g: usize| Gap { upper: g, lower: g + 1, h: 1e-3 * h, er, tan, copper: 35e-6, rim: rim(&nets, cells[0], cells[1]), nets: nets.clone() };
        Cavity { gaps: (0..gaps).map(gap).collect(), nx: cells[0], ny: cells[1], d: [1e-3 * size[0] / cells[0] as f64, 1e-3 * size[1] / cells[1] as f64], bridges: vec![] }
    }
    /// Field at 3 m [dBµV/m, amplitude] for 1 mA at a place [mm].
    fn field(c: Cavity, at: P2, f: f64) -> f64 {
        // through all of its gaps
        let lot = (0..c.gaps.len()).map(|gap| (Pass { cavity: 0, gap, cell: c.cell(at), share: 1.0 }, C(1e-3, 0.0))).collect();
        let all = Cavities { list: vec![c] };
        20.0 * (all.fields(f, &[lot])[0].0 * 1e6).log10()
    }

    /// The board of Clemson University's power bus calculator, 125 × 100 × 1 mm with εr 4.5: resonances at 566, 707 and 906 MHz.
    #[test]
    fn resonances_as_published() {
        let peak = |lo: f64, hi: f64| (0..=40).map(|i| lo + (hi - lo) * i as f64 / 40.0).max_by(|a, b| {
            let e = |f: f64| field(bare([125.0, 100.0], 1.0, 4.5, 0.015, [40, 32], 1), [2.0, 2.0], f * 1e6);
            e(*a).total_cmp(&e(*b))
        }).unwrap();
        for (want, lo, hi) in [(566.0, 500.0, 620.0), (707.0, 660.0, 760.0), (906.0, 850.0, 960.0)] {
            let got = peak(lo, hi);
            println!("resonance {got} MHz, published {want}");
            assert!((got / want - 1.0).abs() < 0.015, "{got} instead of {want}");
        }
    }

    /// At a resonance along one side the field is 120·I·h·Q/(εr·r·that side) for a source at its end, elsewhere less by the
    /// mode's cosine: Shim and Hubing's equation 14.
    #[test]
    fn field_at_resonance_as_published() {
        let (w, l, h, er, tan) = (100.0, 250.0, 1.0, 4.5, 0.02);
        let f = LIGHT / (2.0 * 0.25 * f64::sqrt(er));
        let skin = 1.0 / (PI * f * MU0 * COPPER).sqrt();
        let q = 1.0 / (tan + skin / (h * 1e-3));
        let want = 20.0 * (120.0 * 1e-3 * h * 1e-3 * q / (er * 3.0 * l * 1e-3) * 1e6).log10();
        let got = field(bare([l, w], h, er, tan, [80, 32], 1), [0.5, 50.0], f);
        println!("{got:.2} dBµV/m, published {want:.2}");
        assert!((got - want).abs() < 1.0, "{got} instead of {want}");
        let part = field(bare([l, w], h, er, tan, [80, 32], 1), [l / 3.0, 50.0], f);
        assert!((part - got + 6.02).abs() < 0.6, "{part} against {got}");
    }

    /// SimCraft's broadband field solver on a board of 120 × 80 mm with a plane on each side (1.5 mm, 2 mm cells, 190 mm of air,
    /// a port between the planes at 30 and 24 mm), for 1 mA in the port.
    #[test]
    fn agrees_with_the_full_field_solver() {
        for (f, want) in [(400e6, 36.4), (460e6, 41.0), (520e6, 47.6), (550e6, 52.4), (640e6, 56.7), (700e6, 50.9), (760e6, 50.3), (820e6, 53.6), (850e6, 57.4), (940e6, 63.1), (1000e6, 55.9)] {
            let got = field(bare([120.0, 80.0], 1.5, 4.4, 0.02, [60, 40], 1), [30.0, 24.0], f);
            println!("{:.0} MHz: {got:.1} dBµV/m, field solver {want}", f * 1e-6);
            // within 2 dB but on the flanks of the resonances, which lie 1 % apart
            assert!((got - want).abs() < 3.5, "{got} instead of {want} at {f}");
        }
    }

    /// The same with vias that join the planes, on 120 × 40 mm with the port at 20 and 20 mm: none, one at 4 mm, four around it.
    /// One can be worse than none, as it shifts the resonance. (The bare board's peak itself lies 2.5 % apart, at 595 and 610 MHz.)
    #[test]
    fn vias_agree_with_the_full_field_solver() {
        let table = [(400e6, [37.7, 33.2, 17.4]), (520e6, [48.7, 36.0, 15.7]), (700e6, [52.7, 46.1, 20.6]), (760e6, [49.5, 52.2, 22.9]), (880e6, [46.6, 57.2, 28.9]), (940e6, [45.9, 50.9, 33.6])];
        let around: [&[P2]; 3] = [&[], &[[24.0, 20.0]], &[[16.0, 20.0], [24.0, 20.0], [20.0, 16.0], [20.0, 24.0]]];
        for (f, want) in table {
            for (vias, want) in around.iter().zip(want) {
                let mut c = bare([120.0, 40.0], 1.5, 4.4, 0.02, [60, 20], 1);
                for p in *vias {
                    // as wide as the solver's cells make them
                    c.bridges.push(Bridge { cell: c.cell(*p), from: 0, to: 0, ohm: 0.01, henry: 0.0, farad: f64::INFINITY });
                }
                let got = field(c, [20.0, 20.0], f);
                println!("{:.0} MHz, {} vias: {got:.1} dBµV/m, field solver {want}", f * 1e-6, vias.len());
                assert!((got - want).abs() < 3.0, "{got} instead of {want} at {f} with {} vias", vias.len());
            }
        }
    }

    /// Vias that join the planes around a source keep it in.
    #[test]
    fn vias_that_join_the_planes_help() {
        let make = |n: usize| {
            let mut c = bare([100.0, 80.0], 0.5, 4.3, 0.02, [50, 40], 1);
            for k in 0..n {
                let a = TAU * k as f64 / n as f64;
                let cell = c.cell([30.0 + 5.0 * a.cos(), 30.0 + 5.0 * a.sin()]);
                c.bridges.push(Bridge { cell, from: 0, to: 0, ohm: 1e-3, henry: 0.1e-9, farad: f64::INFINITY });
            }
            field(c, [30.0, 30.0], 723e6)
        };
        let (none, one, four) = (make(0), make(1), make(4));
        println!("no via {none:.1}, one {one:.1}, four {four:.1} dBµV/m");
        assert!(one < none && four < none - 10.0);
    }

    /// A supply between two grounds: a via beside the signal's that joins the grounds quietens it, though it does not touch the
    /// supply; far away it does not.
    #[test]
    fn grounds_joined_around_a_supply() {
        // the loudest from 300 MHz to 1 GHz, as the via shifts the resonances too
        let make = |at: Option<P2>| (0..=35).map(|k| 300e6 + 20e6 * k as f64).map(|f| {
            let mut c = bare([100.0, 80.0], 0.2, 4.3, 0.02, [40, 32], 2);
            if let Some(cell) = at.map(|p| c.cell(p)) {
                c.bridges.push(Bridge { cell, from: 0, to: 1, ohm: 1e-3, henry: 0.1e-9, farad: f64::INFINITY });
            }
            field(c, [30.0, 30.0], f)
        }).fold(f64::NEG_INFINITY, f64::max);
        let (none, close, far) = (make(None), make(Some([30.0, 30.0])), make(Some([90.0, 70.0])));
        println!("no via {none:.1}, beside it {close:.1}, far away {far:.1} dBµV/m");
        assert!(close < none - 10.0 && far > close + 10.0);
    }
}
