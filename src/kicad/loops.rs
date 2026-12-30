//! Inductance and capacitance of a supply's copper with the ground as its way back.
//!
//! Fast current in a supply returns in the ground copper nearest to it. A square of supply copper at a height h from that
//! ground has an inductance of µ0·h, less where a narrow track lets the field spread. A square is all that a raster of the
//! copper needs: the network that `copper` solves for direct current then gives the inductance between any two pads.

use super::copper::{BoardNets, NetCopper, paint};
use super::cut::Stack;
use super::power::is_ground;
use super::*;
use rayon::prelude::*;
use std::collections::BinaryHeap;

/// µ0 [nH/mm] and ε0 [nF/mm].
pub const MU0: f64 = 1.256_637;
const EPS0: f64 = 8.854_188e-6;
/// Ground farther away than this counts as this far [mm].
const FAR: f64 = 20.0;
/// Ground copper seen around the supply's own [mm].
const MARGIN: f64 = 3.0;
/// Distance taken between a via and the one that brings its current back [mm].
const MATE: f64 = 1.0;

/// Inductance of a via or pin `length` mm long [nH].
pub fn via(drill: f64, length: f64) -> f64 {
    MU0 / std::f64::consts::TAU * length * (2.0 * MATE / drill.min(MATE)).ln()
}

/// Inductance of a square of copper `w` wide at a height `h` over ground [nH]: Hammerstad's microstrip in air.
pub fn square(w: f64, h: f64) -> f64 {
    let u = w / h;
    if u < 1.0 { MU0 / std::f64::consts::TAU * w * (8.0 / u + u / 4.0).ln() } else { MU0 * h * u / (u + 1.393 + 0.667 * (u + 1.444).ln()) }
}

/// All ground copper of a board.
pub struct Ground {
    tracks: Vec<(usize, P2, P2, f64)>,
    fills: Vec<(usize, Vec<P2>)>,
    pads: Vec<usize>,
    /// Vias and plated holes: place, drill.
    pub holes: Vec<(P2, f64)>,
}
impl Ground {
    pub fn new(b: &BoardNets) -> Ground {
        let ours = |s: &Sx| dc::net_name(s, &b.table).is_some_and(|n| is_ground(&n));
        let mut g = Ground { tracks: vec![], fills: vec![], pads: (0..b.pads.len()).filter(|i| b.pads[*i].net.as_deref().is_some_and(is_ground)).collect(), holes: vec![] };
        for s in b.root.all("segment").chain(b.root.all("arc")).filter(|s| ours(s)) {
            let (Some(p), Some(q), Some(w)) = (s.xy("start"), s.xy("end"), s.get("width").and_then(|w| w.num(1))) else { continue };
            let (p, q) = ([p.0, p.1], [q.0, q.1]);
            let pts = s.xy("mid").map_or(vec![p, q], |m| arc_points(p, [m.0, m.1], q));
            for l in b.on(s.str_of("layer").unwrap_or("F.Cu")) {
                g.tracks.extend(pts.windows(2).map(|p| (l, p[0], p[1], w)));
            }
        }
        for z in b.root.all("zone").filter(|z| ours(z)) {
            for f in z.all("filled_polygon") {
                let layer = f.str_of("layer").map(String::from).or_else(|| z.layers().first().cloned()).unwrap_or_default();
                let pts: Vec<P2> = f.get("pts").map(|p| p.all("xy").filter_map(|q| Some([q.num(1)?, q.num(2)?])).collect()).unwrap_or_default();
                g.fills.extend(b.on(&layer).into_iter().map(|l| (l, pts.clone())));
            }
        }
        for v in b.root.all("via").filter(|v| ours(v)) {
            if let (Some((x, y, _)), Some(d)) = (v.xy("at"), v.get("size").and_then(|s| s.num(1))) {
                g.holes.push(([x, y], via_drill(v, d)));
            }
        }
        g.holes.extend(g.pads.iter().filter_map(|p| Some((b.pads[*p].centre, b.pads[*p].drill?))));
        g
    }

    fn is_empty(&self) -> bool {
        self.fills.is_empty() && self.tracks.is_empty()
    }
}

/// Squared distance of each pixel to the nearest marked one, in pixels (Felzenszwalb and Huttenlocher).
fn distance(marked: &[bool], nx: usize, ny: usize) -> Vec<f32> {
    const NO: f64 = 1e12;
    let line = |f: &[f64], out: &mut [f64]| {
        let n = f.len();
        let (mut v, mut z) = (vec![0usize; n], vec![0.0; n + 1]);
        let mut k = 0;
        (z[0], z[1]) = (f64::NEG_INFINITY, f64::INFINITY);
        for q in 1..n {
            loop {
                let p = v[k];
                let s = ((f[q] + (q * q) as f64) - (f[p] + (p * p) as f64)) / (2.0 * (q as f64 - p as f64));
                // z[0] is −∞: the first one always stays
                if s <= z[k] {
                    k -= 1;
                    continue;
                }
                k += 1;
                (v[k], z[k], z[k + 1]) = (q, s, f64::INFINITY);
                break;
            }
        }
        k = 0;
        for (q, o) in out.iter_mut().enumerate() {
            while z[k + 1] < q as f64 {
                k += 1;
            }
            *o = (q as f64 - v[k] as f64).powi(2) + f[v[k]];
        }
    };
    let mut d: Vec<f64> = marked.iter().map(|m| if *m { 0.0 } else { NO }).collect();
    let (mut col, mut out) = (vec![0.0; ny], vec![0.0; ny]);
    for i in 0..nx {
        (0..ny).for_each(|j| col[j] = d[i + j * nx]);
        line(&col, &mut out);
        (0..ny).for_each(|j| d[i + j * nx] = out[j]);
    }
    let mut out = vec![0.0; nx];
    for row in d.chunks_mut(nx) {
        line(row, &mut out);
        row.copy_from_slice(&out);
    }
    d.into_iter().map(|v| v as f32).collect()
}

/// Width of the copper around each of its pixels, in pixels: that of the largest disc in the copper that covers it.
fn widths(metal: &[bool], nx: usize, ny: usize) -> Vec<f32> {
    let holes: Vec<bool> = metal.iter().map(|m| !m).collect();
    let d = distance(&holes, nx, ny);
    let mut out = vec![0f32; metal.len()];
    // (squared radius, pixel, middle of the disc)
    let mut heap: BinaryHeap<(u32, u32, u32)> = (0..metal.len()).filter(|k| metal[*k]).map(|k| (d[k] as u32, k as u32, k as u32)).collect();
    while let Some((r2, k, c)) = heap.pop() {
        let k = k as usize;
        if out[k] > 0.0 {
            continue;
        }
        out[k] = 2.0 * (r2 as f32).sqrt() - 0.5;
        let (ci, cj) = ((c as usize % nx) as i64, (c as usize / nx) as i64);
        for q in [k.wrapping_sub(1), k + 1, k.wrapping_sub(nx), k + nx] {
            if q < metal.len() && metal[q] && out[q] == 0.0 {
                let (i, j) = ((q % nx) as i64 - ci, (q / nx) as i64 - cj);
                if i * i + j * j < r2 as i64 {
                    heap.push((r2, q as u32, c));
                }
            }
        }
    }
    out
}

/// A supply's copper seen with the ground.
pub struct Loops {
    /// Inductance of a square at each node [nH].
    pub square: Vec<f64>,
    /// The layer that most of the return current takes.
    pub back: Vec<u8>,
    /// Capacitance to ground of each node [nF].
    pub nf: Vec<f64>,
    margin: usize,
    nx: usize,
    /// Distance to the ground copper of each layer, squared, in pixels.
    away: Vec<Vec<f32>>,
}

impl Loops {
    pub fn new(b: &BoardNets, g: &Ground, cu: &NetCopper, stack: &Stack) -> Loops {
        let nl = b.board.layers.len();
        let margin = (MARGIN / cu.res).ceil() as usize;
        let (nx, ny) = (cu.nx + 2 * margin, cu.ny + 2 * margin);
        let away: Vec<Vec<f32>> = (0..nl)
            .into_par_iter()
            .map(|l| {
                let mut r = Raster { nx, ny, res: cu.res, x0: cu.x0 - margin as f64 * cu.res, y0: cu.y0 - margin as f64 * cu.res, bits: vec![0u8; nx * ny] };
                g.tracks.iter().filter(|t| t.0 == l).for_each(|t| r.capsule(t.1, t.2, t.3));
                g.fills.iter().filter(|f| f.0 == l).for_each(|f| r.polygon(&f.1));
                g.pads.iter().map(|p| &b.pads[*p]).filter(|p| p.layers.contains(&l)).for_each(|p| paint(&mut r, &p.geo));
                distance(&r.bits.iter().map(|b| b.count_ones() >= 2).collect::<Vec<_>>(), nx, ny)
            })
            .collect();
        let np = cu.nx * cu.ny;
        let wide: Vec<Vec<f32>> = (0..nl).into_par_iter().map(|l| widths(&(0..np).map(|k| cu.node(l, k).is_some()).collect::<Vec<_>>(), cu.nx, cu.ny)).collect();
        let per: Vec<(f64, u8, f64)> = cu
            .nodes
            .par_iter()
            .map(|n| {
                let [i, j, l] = n.map(|v| v as usize);
                let k = i + margin + (j + margin) * nx;
                // nearest above, below and beside
                let mut near = [(f64::INFINITY, l); 3];
                let mut flat = [None; 2];
                for (q, a) in away.iter().enumerate() {
                    let side = (a[k] as f64).sqrt() * cu.res;
                    let gap = if q == l { 0.0 } else { stack.between(l, q) };
                    let (d, s) = (side.hypot(gap), if q < l { 0 } else if q > l { 1 } else { 2 });
                    if d < near[s].0.min(FAR) {
                        near[s] = (d.max(0.02), q);
                    }
                    if side == 0.0 && q != l && flat[s].is_none_or(|x: (f64, usize)| gap < x.0) {
                        flat[s] = Some((gap, q));
                    }
                }
                let h = 1.0 / near.iter().map(|n| 1.0 / n.0).sum::<f64>().max(1.0 / FAR);
                let back = near.iter().min_by(|a, b| a.0.total_cmp(&b.0)).map_or(l, |x| x.1);
                let area = cu.res * cu.res * cu.share(l, i + j * cu.nx);
                let nf = flat.iter().flatten().map(|(gap, q)| {
                    let (lo, hi) = (l.min(*q), l.max(*q));
                    let part = &stack.gaps[lo..hi];
                    EPS0 * area * (part.iter().map(|g| g.0).sum::<f64>() / part.iter().map(|g| g.0 / g.1).sum::<f64>()) / gap.max(0.02)
                }).sum();
                (square(wide[l][i + j * cu.nx] as f64 * cu.res, h), back as u8, nf)
            })
            .collect();
        Loops { square: per.iter().map(|p| p.0).collect(), back: per.iter().map(|p| p.1).collect(), nf: per.iter().map(|p| p.2).collect(), margin, nx, away }
    }

    /// Inductance from a ground pad to the layer that carries the return current [nH].
    pub fn to_ground(&self, b: &BoardNets, g: &Ground, cu: &NetCopper, pad: usize, back: usize) -> f64 {
        if g.is_empty() {
            return 0.0;
        }
        let p = &b.pads[pad];
        if p.layers.contains(&back) && p.drill.is_none() {
            return 0.0;
        }
        let z = |l: usize| b.board.heights[l];
        let long = p.layers.iter().map(|l| (z(*l) - z(back)).abs()).fold(0.0, f64::max).max(0.02);
        if let Some(d) = p.drill {
            return via(d, long);
        }
        // the vias next to it, through its own track or the fill around it
        let reach = |h: &P2| match &p.geo {
            PadGeo::Capsule(a, b, w) => {
                let d = [b[0] - a[0], b[1] - a[1]];
                let t = (((h[0] - a[0]) * d[0] + (h[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
                ((a[0] + t * d[0] - h[0]).hypot(a[1] + t * d[1] - h[1]) - w / 2.0).max(0.0)
            }
            PadGeo::Poly(v) if point_in_loops(std::slice::from_ref(v), h[0], h[1]) => 0.0,
            PadGeo::Poly(v) => (0..v.len()).map(|i| (v[i], v[(i + 1) % v.len()])).map(|(a, c)| {
                let d = [c[0] - a[0], c[1] - a[1]];
                let t = (((h[0] - a[0]) * d[0] + (h[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
                (a[0] + t * d[0] - h[0]).hypot(a[1] + t * d[1] - h[1])
            }).fold(f64::INFINITY, f64::min),
        };
        let mut near: Vec<(f64, f64)> = g.holes.iter().map(|h| (reach(&h.0), h.1)).filter(|h| h.0 < 10.0).collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let size = b.area(pad).sqrt();
        // ground copper on most sides of the pad: a fill
        let l = p.layers[0];
        let around = (0..8).filter(|k| {
            let t = *k as f64 * std::f64::consts::FRAC_PI_4;
            let at = [p.centre[0] + (size + 0.4) * t.cos(), p.centre[1] + (size + 0.4) * t.sin()];
            let (i, j) = ((at[0] - cu.x0) / cu.res + self.margin as f64, (at[1] - cu.y0) / cu.res + self.margin as f64);
            i >= 0.0 && j >= 0.0 && self.away[l].get(i as usize + j as usize * self.nx).is_some_and(|d| (i as usize) < self.nx && *d == 0.0)
        }).count();
        let width = if around >= 4 { size + 2.0 } else { size.min(0.5) };
        let Some(first) = near.first().map(|n| n.0) else { return square(width, long) * 10.0 / width };
        // as much as they lead, side by side
        1.0 / near.iter().take_while(|n| n.0 <= first + 0.5).take(9).map(|n| 1.0 / (via(n.1, long) + square(width, long) * n.0 / width)).sum::<f64>()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_and_widths() {
        let (nx, ny) = (40, 30);
        let marks = [(3usize, 4usize), (30, 20), (12, 28)];
        let m: Vec<bool> = (0..nx * ny).map(|k| marks.contains(&(k % nx, k / nx))).collect();
        for (k, d) in distance(&m, nx, ny).iter().enumerate() {
            let want = marks.iter().map(|q| (q.0 as f32 - (k % nx) as f32).powi(2) + (q.1 as f32 - (k / nx) as f32).powi(2)).fold(f32::INFINITY, f32::min);
            assert_eq!(*d, want, "{k}");
        }
        // a band 9 wide that opens into one 17 wide
        let m: Vec<bool> = (0..nx * ny).map(|k| (k % nx, k / nx)).map(|(i, j)| (1..39).contains(&i) && if i < 20 { (10..19).contains(&j) } else { (6..23).contains(&j) }).collect();
        let w = widths(&m, nx, ny);
        assert!((w[8 + 14 * nx] - 9.5).abs() <= 1.0 && (w[8 + 10 * nx] - 9.5).abs() <= 1.0, "{} {}", w[8 + 14 * nx], w[8 + 10 * nx]);
        assert!((w[29 + 14 * nx] - 17.5).abs() <= 1.0, "{}", w[29 + 14 * nx]);
    }

    /// A wide sheet has µ0·h for a square, and both branches of the formula meet.
    #[test]
    fn inductance_of_a_square() {
        assert!((square(1000.0, 0.1) / (MU0 * 0.1) - 1.0).abs() < 0.01);
        assert!((square(0.9999, 1.0) / square(1.0001, 1.0) - 1.0).abs() < 0.01);
    }
}
