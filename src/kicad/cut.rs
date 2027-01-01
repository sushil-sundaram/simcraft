//! Cuts across the tracks of a board: which copper lies beside, above and below a track at one place, and the board's
//! layers there, ready for `section`.

use super::copper::BoardNets;
use super::section::{Bar, Section};
use super::*;
use std::collections::HashMap;

/// Farthest copper that counts [mm].
const FAR: f64 = 12.0;
/// Most lines in one cut, the track itself among them.
const LINES: usize = 6;
/// Tracks within 20° of each other run side by side.
const ALONG: f64 = 0.94;
/// Permittivity of laminate and solder mask when the file does not give them, as KiCad has them.
const FR4: f64 = 4.5;
const MASK: (f64, f64) = (0.01, 3.3);
/// Loss tangent of ordinary laminate, as KiCad has it.
const TAN: f64 = 0.02;
/// Insulation under the outer layers of a board with four layers or more when the file has no stack-up [mm].
const PREPREG: f64 = 0.2;
const TILE: f64 = 1.0;
/// Least distance between copper in one layer of a cut [µm].
const APART: i32 = 20;

/// The board's layers: insulation below each copper layer but the last (thickness, permittivity), from the top.
pub struct Stack {
    pub gaps: Vec<(f64, f64)>,
    pub copper: Vec<f64>,
    pub mask: (f64, f64),
    /// Loss tangent of each sheet of insulation, and whether the file has it.
    pub tan: Vec<f64>,
    pub tan_known: bool,
    pub from_file: bool,
    pub notes: Vec<String>,
}

impl Stack {
    pub fn read(b: &BoardNets, outer_gap: Option<f64>) -> Stack {
        let layers = &b.board.layers;
        let copper: Vec<f64> = layers.iter().map(|l| l.1).collect();
        let nl = copper.len();
        let mut gaps = vec![(0.0, 0.0); nl.saturating_sub(1)]; // thickness, thickness over permittivity
        let mut mask = MASK;
        let mut lost = vec![0.0; nl.saturating_sub(1)]; // loss tangent times thickness
        let mut tan_known = nl > 1;
        let mut above = None;
        for l in b.root.get("setup").and_then(|s| s.get("stackup")).iter().flat_map(|s| s.all("layer")) {
            let name = l.atom(1).unwrap_or("");
            let all = |what| l.all(what).filter_map(|t| t.num(1)).filter(|v| *v > 0.0).collect::<Vec<f64>>();
            let (t, e) = (all("thickness"), all("epsilon_r"));
            if let Some(i) = layers.iter().position(|x| x.0 == name) {
                above = Some(i);
            } else if name == "F.Mask" {
                mask = (t.first().copied().unwrap_or(MASK.0), e.first().copied().unwrap_or(MASK.1));
            } else if let Some(g) = above.and_then(|i| gaps.get_mut(i)) {
                let tan = all("loss_tangent");
                tan_known &= !tan.is_empty();
                // pressed sheets lie in series
                for (k, t) in t.iter().enumerate() {
                    g.0 += t;
                    g.1 += t / e.get(k).or(e.last()).copied().unwrap_or(FR4).max(1.0);
                    lost[above.unwrap_or(0)] += t * tan.get(k).or(tan.last()).copied().unwrap_or(TAN).min(0.5);
                }
            }
        }
        let room = (b.board.thickness - copper.iter().sum::<f64>()).max(0.1);
        let from_file = !gaps.is_empty() && gaps.iter().all(|g| g.0 > 0.0);
        let tan = gaps.iter().zip(&lost).map(|(g, l)| if g.0 > 0.0 { l / g.0 } else { TAN }).collect();
        let mut notes = Vec::new();
        let mut gaps: Vec<(f64, f64)> = if from_file {
            gaps.into_iter().map(|(t, s)| (t, t / s)).collect()
        } else if nl >= 4 {
            notes.push(format!("the board file has no layer stack-up: {PREPREG} mm of insulation is taken under the outer layers. Impedances rest on this guess; enter the maker's stack-up in KiCad (Board Setup, Physical Stackup) or give 'outer_gap_mm'"));
            let inner = ((room - 2.0 * PREPREG) / (nl - 3) as f64).max(0.05);
            (0..nl - 1).map(|i| (if i == 0 || i == nl - 2 { PREPREG } else { inner }, FR4)).collect()
        } else {
            (1..nl).map(|_| (room / (nl - 1) as f64, FR4)).collect()
        };
        if from_file && nl >= 4 && outer_gap.is_none() && gaps[0].0 > 0.3 && gaps.iter().all(|g| (g.0 / gaps[0].0 - 1.0).abs() < 0.02) {
            notes.push(format!("the stack-up in the file has {:.2} mm between all layers, which is what KiCad fills in by itself; makers usually press the outer layers much closer (about 0.1 to 0.2 mm), and impedances then come out far lower. Enter the maker's stack-up in KiCad or give 'outer_gap_mm'", gaps[0].0));
        }
        if let (Some(t), true) = (outer_gap, nl >= 2) {
            let last = nl - 2;
            let inner: f64 = gaps[1..last.max(1)].iter().map(|g| g.0).sum();
            let left = room - if last > 0 { 2.0 * t } else { t };
            gaps[0].0 = t;
            gaps[last].0 = t;
            for g in gaps[1..last.max(1)].iter_mut() {
                g.0 = (g.0 * left / inner).max(0.05);
            }
        }
        Stack { gaps, copper, mask, tan, tan_known: tan_known && from_file, from_file, notes }
    }

    /// Insulation and copper between the faces of two layers [mm].
    pub fn between(&self, p: usize, q: usize) -> f64 {
        let (p, q) = (p.min(q), p.max(q));
        self.gaps[p..q].iter().map(|g| g.0).sum::<f64>() + self.copper[(p + 1).min(q)..q].iter().sum::<f64>()
    }
}

/// A straight piece of track, in board coordinates.
#[derive(Debug, Clone, Copy)]
pub struct Piece {
    pub net: usize,
    pub layer: usize,
    pub a: P2,
    pub b: P2,
    pub w: f64,
}
impl Piece {
    pub fn length(&self) -> f64 {
        (self.b[0] - self.a[0]).hypot(self.b[1] - self.a[1])
    }
    pub fn at(&self, t: f64) -> P2 {
        [self.a[0] + t * (self.b[0] - self.a[0]), self.a[1] + t * (self.b[1] - self.a[1])]
    }
}

struct Zone {
    net: usize,
    /// Corners, running so that the copper lies on the left.
    pts: Vec<P2>,
    /// Edges by the rows of tiles they cross.
    rows: HashMap<i32, Vec<u32>>,
    lo: P2,
    hi: P2,
    /// Old files draw the outline of a fill with a pen of this width.
    pen: f64,
}
impl Zone {
    fn holds(&self, p: P2) -> bool {
        if p[0] < self.lo[0] || p[1] < self.lo[1] || p[0] > self.hi[0] || p[1] > self.hi[1] {
            return false;
        }
        let n = self.pts.len();
        let mut inside = false;
        for &i in self.rows.get(&tile(p[1])).into_iter().flatten() {
            let (a, b) = (self.pts[i as usize], self.pts[(i as usize + 1) % n]);
            if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                inside = !inside;
            }
        }
        inside
    }
}

fn tile(x: f64) -> i32 {
    (x / TILE).floor() as i32
}
/// Tiles that a line passes, with its neighbours at `r`.
fn tiles(a: P2, b: P2, r: f64, mut each: impl FnMut((i32, i32))) {
    let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / (0.5 * TILE)).ceil().max(1.0) as usize;
    let mut last: Option<(i32, i32, i32, i32)> = None;
    for k in 0..n {
        let at = |t: f64| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
        let (p, q) = (at(k as f64 / n as f64), at((k + 1) as f64 / n as f64));
        let part = (tile(p[0].min(q[0]) - r), tile(p[0].max(q[0]) + r), tile(p[1].min(q[1]) - r), tile(p[1].max(q[1]) + r));
        if last != Some(part) {
            for j in part.2..=part.3 {
                for i in part.0..=part.1 {
                    if last.is_none_or(|l| i < l.0 || i > l.1 || j < l.2 || j > l.3) {
                        each((i, j));
                    }
                }
            }
            last = Some(part);
        }
    }
}

type Grid<T> = HashMap<(i32, i32), Vec<T>>;

/// The copper of a board, ready to be cut anywhere.
pub struct Wiring {
    pub names: Vec<String>,
    pub pieces: Vec<Piece>,
    /// Ground or a supply: a way back for the signals.
    pub quiet: Vec<bool>,
    zones: Vec<Vec<Zone>>,
    lines: Vec<Grid<u32>>,
    /// Zone and edge.
    edges: Vec<Grid<(u32, u32)>>,
}

/// Copper on the cut: from, to, net.
pub type Span = (f64, f64, usize);

impl Wiring {
    pub fn new(b: &BoardNets, quiet: impl Fn(&str) -> bool) -> Wiring {
        let nl = b.board.layers.len();
        let mut names: Vec<String> = Vec::new();
        let mut index: HashMap<String, usize> = HashMap::new();
        let mut net_of = |s: &Sx| -> Option<usize> {
            let n = dc::net_name(s, &b.table).filter(|n| !n.is_empty() && n != "0")?;
            Some(*index.entry(n.clone()).or_insert_with(|| {
                names.push(n);
                names.len() - 1
            }))
        };
        let mut pieces = Vec::new();
        for s in b.root.all("segment").chain(b.root.all("arc")) {
            let (Some(p), Some(q), Some(w), Some(net)) = (s.xy("start"), s.xy("end"), s.get("width").and_then(|w| w.num(1)).filter(|w| *w > 0.0), net_of(s)) else { continue };
            let (p, q) = ([p.0, p.1], [q.0, q.1]);
            let pts = s.xy("mid").map_or(vec![p, q], |m| arc_points(p, [m.0, m.1], q));
            for layer in b.on(s.str_of("layer").unwrap_or("F.Cu")) {
                pieces.extend(pts.windows(2).map(|p| Piece { net, layer, a: b.to_board(p[0]), b: b.to_board(p[1]), w }).filter(|p| p.length() > 1e-6));
            }
        }
        let old = b.root.get("version").and_then(|v| v.num(1)).is_some_and(|v| v < 2.021e7);
        let mut zones: Vec<Vec<Zone>> = (0..nl).map(|_| vec![]).collect();
        for z in b.root.all("zone") {
            let Some(net) = net_of(z) else { continue };
            let pen = if old { z.get("min_thickness").or_else(|| z.get("fill")?.get("min_thickness")).and_then(|t| t.num(1)).unwrap_or(0.0) } else { 0.0 };
            for f in z.all("filled_polygon") {
                let layer = f.str_of("layer").map(String::from).or_else(|| z.layers().first().cloned()).unwrap_or_default();
                let mut pts: Vec<P2> = f.get("pts").map(|p| p.all("xy").filter_map(|q| Some(b.to_board([q.num(1)?, q.num(2)?]))).collect()).unwrap_or_default();
                let n = pts.len();
                if n < 3 {
                    continue;
                }
                if (0..n).map(|i| (pts[i], pts[(i + 1) % n])).map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>() < 0.0 {
                    pts.reverse();
                }
                let mut rows: HashMap<i32, Vec<u32>> = HashMap::new();
                for i in 0..n {
                    let (a, b) = (pts[i][1], pts[(i + 1) % n][1]);
                    (tile(a.min(b))..=tile(a.max(b))).for_each(|r| rows.entry(r).or_default().push(i as u32));
                }
                let lo = [0, 1].map(|k| pts.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min));
                let hi = [0, 1].map(|k| pts.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max));
                for l in b.on(&layer) {
                    zones[l].push(Zone { net, pts: pts.clone(), rows: rows.clone(), lo, hi, pen });
                }
            }
        }
        let mut lines: Vec<Grid<u32>> = vec![HashMap::new(); nl];
        for (i, p) in pieces.iter().enumerate() {
            tiles(p.a, p.b, p.w / 2.0, |t| lines[p.layer].entry(t).or_default().push(i as u32));
        }
        let mut edges: Vec<Grid<(u32, u32)>> = vec![HashMap::new(); nl];
        for (l, z) in zones.iter().enumerate() {
            for (k, z) in z.iter().enumerate() {
                for i in 0..z.pts.len() {
                    tiles(z.pts[i], z.pts[(i + 1) % z.pts.len()], 0.0, |t| edges[l].entry(t).or_default().push((k as u32, i as u32)));
                }
            }
        }
        let quiet = names.iter().map(|n| quiet(n)).collect();
        Wiring { names, pieces, quiet, zones, lines, edges }
    }

    /// The ground or supply whose fill covers a place.
    pub fn quiet_at(&self, layer: usize, p: P2) -> Option<usize> {
        self.zones[layer].iter().find(|z| self.quiet[z.net] && z.holds(p)).map(|z| z.net)
    }

    /// Copper of a layer along the cut through `p`, across the direction `t`, out to `half` on both sides.
    pub fn spans(&self, layer: usize, p: P2, t: P2, half: f64) -> Vec<Span> {
        let n = [-t[1], t[0]];
        let end = |s: f64| [p[0] + s * n[0], p[1] + s * n[1]];
        let (mut found, mut cut) = (Vec::<u32>::new(), Vec::<(u32, u32)>::new());
        tiles(end(-half), end(half), 0.0, |c| {
            found.extend(self.lines[layer].get(&c).into_iter().flatten());
            cut.extend(self.edges[layer].get(&c).into_iter().flatten());
        });
        found.sort_unstable();
        found.dedup();
        cut.sort_unstable();
        cut.dedup();
        let local = |q: P2| {
            let d = [q[0] - p[0], q[1] - p[1]];
            (d[0] * t[0] + d[1] * t[1], d[0] * n[0] + d[1] * n[1])
        };
        let mut out: Vec<Span> = Vec::new();
        for i in found {
            let q = &self.pieces[i as usize];
            let ((a0, u0), (a1, u1)) = (local(q.a), local(q.b));
            let (along, len) = ((a1 - a0).abs() / q.length(), a1 - a0);
            if along < ALONG || a0.min(a1) > 1e-9 || a0.max(a1) < -1e-9 {
                continue;
            }
            let u = u0 - a0 / len * (u1 - u0);
            out.push((u - 0.5 * q.w / along, u + 0.5 * q.w / along, q.net));
        }
        // zones: where their edges cross the cut, and whether the copper begins or ends there
        let mut crossed: Vec<(u32, f64, i32)> = Vec::new();
        for (z, i) in cut {
            let pts = &self.zones[layer][z as usize].pts;
            let ((a0, u0), (a1, u1)) = (local(pts[i as usize]), local(pts[(i as usize + 1) % pts.len()]));
            if (a0 > 0.0) != (a1 > 0.0) {
                let u = u0 - a0 / (a1 - a0) * (u1 - u0);
                if u.abs() < half {
                    // running along t, the copper on the left is on the side of +n
                    crossed.push((z, u, if a1 > a0 { 1 } else { -1 }));
                }
            }
        }
        crossed.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(b.2.cmp(&a.2)));
        for (k, z) in self.zones[layer].iter().enumerate() {
            let from = crossed.partition_point(|c| (c.0 as usize) < k);
            // a slit from the outline to a hole has no width: its two edges cancel
            let mut own: Vec<(u32, f64, i32)> = Vec::new();
            for c in crossed[from..].iter().take_while(|c| c.0 as usize == k) {
                match own.iter().rposition(|o| c.1 - o.1 < 1e-6 && o.2 == -c.2) {
                    Some(i) => drop(own.remove(i)),
                    None => own.push(*c),
                }
            }
            if own.is_empty() {
                if z.holds(p) {
                    out.push((-half, half, z.net));
                }
                continue;
            }
            let (mut depth, mut low) = (0, 0);
            for c in &own {
                depth += c.2;
                low = low.min(depth);
            }
            depth = -low;
            let mut start = (depth > 0).then_some(-half);
            for c in own {
                depth += c.2;
                match start {
                    None if depth > 0 => start = Some(c.1),
                    Some(s) if depth <= 0 => {
                        out.push((s - 0.5 * z.pen, c.1 + 0.5 * z.pen, z.net));
                        start = None;
                    }
                    _ => {}
                }
            }
            if let Some(s) = start {
                out.push((s - 0.5 * z.pen, half, z.net));
            }
        }
        out.iter_mut().for_each(|s| (s.0, s.1) = (s.0.max(-half), s.1.min(half)));
        out.retain(|s| s.1 > s.0);
        out
    }

    /// The cut through a track at `at` (0 to 1 along it).
    pub fn cut(&self, piece: &Piece, at: f64, stack: &Stack) -> Cut {
        let (p, len) = (piece.at(at), piece.length());
        let t = [(piece.b[0] - piece.a[0]) / len, (piece.b[1] - piece.a[1]) / len];
        let (nl, own) = (stack.copper.len(), piece.layer);
        // the nearest ground or supply straight above and below
        let covers = |l: usize| self.spans(l, p, t, 0.05).into_iter().find(|s| self.quiet[s.2] && s.0 <= 0.0 && s.1 >= 0.0).map(|_| l);
        let over = (0..own).rev().find_map(covers);
        let under = (own + 1..nl).find_map(covers);
        let near = [over, under].into_iter().flatten().map(|r| stack.between(own, r)).fold(f64::INFINITY, f64::min);
        let half = (6.0 * near + 3.0 * piece.w).clamp(1.0, FAR);
        let half = 0.1 * (half * 10.0).ceil();
        let mut cut = Cut { key: Key { own, half: (half * 1e3).round() as i32, ..Default::default() }, nets: vec![piece.net], state: State::Alone };
        let me = 0.5 * piece.w;
        // ---- layers upwards and downwards until one closes the view
        let mut layers: Vec<(usize, Vec<Span>, Vec<Span>)> = Vec::new(); // layer, quiet copper, tracks
        let mut look = |l: usize| -> bool {
            let (mut quiet, mut busy): (Vec<Span>, Vec<Span>) = self.spans(l, p, t, half).into_iter().filter(|s| s.2 != piece.net).partition(|s| self.quiet[s.2]);
            if l == own {
                // nothing touches the track
                let clear = |v: &mut Vec<Span>| {
                    *v = v.iter().flat_map(|s| [(s.0, s.1.min(-me - 0.02), s.2), (s.0.max(me + 0.02), s.1, s.2)]).filter(|s| s.1 - s.0 > 0.01).collect();
                };
                clear(&mut quiet);
                clear(&mut busy);
            }
            quiet.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut merged: Vec<Span> = Vec::new();
            let depth = if l == own { 0.0 } else { stack.between(own, l) };
            for s in quiet {
                match merged.last_mut() {
                    // small holes away from the track do not matter
                    Some(m) if s.0 - m.1 < 0.15 * depth + if l == own { 0.0 } else { 0.1 * (s.0 + m.1).abs() } + 1e-9 => m.1 = m.1.max(s.1),
                    _ => merged.push(s),
                }
            }
            // of tracks that the window cuts off only the others count
            busy.retain(|s| s.0 > -half && s.1 < half);
            // what leaves the track beside a plane this wide does not matter: 1/(1 + 4²) of the current is out there at most
            let wide = (me + 4.0 * depth).min(half * 0.98);
            let closed = l != own && merged.iter().any(|m| m.0 <= -wide && m.1 >= wide);
            if closed {
                merged = vec![(-half, half, merged[0].2)];
            }
            layers.push((l, merged, if closed { vec![] } else { busy }));
            closed
        };
        if look(own) {
            return cut;
        }
        // in a fill of its own net it is no line
        if self.zones[own].iter().any(|z| z.net == piece.net && z.holds(p)) {
            cut.state = State::Filled;
            return cut;
        }
        // behind an opening in a plane the field is weak: no need to look far, but beyond the nearest plane
        let deep = |l: usize| near.is_finite() && stack.between(own, l) > near.max(0.5 * half);
        cut.key.first = (0..own).rev().find(|&l| look(l) || deep(l)).unwrap_or(0);
        cut.key.last = (own + 1..nl).find(|&l| look(l) || deep(l)).unwrap_or(nl - 1);
        if layers.iter().all(|l| l.1.is_empty()) {
            return cut;
        }
        cut.state = State::Line;
        // ---- the nearest lines
        let mut lines: Vec<(f64, usize, Span)> = layers.iter().flat_map(|l| l.2.iter().map(|s| (s.0.max(-s.1).max(0.0).hypot(if l.0 == own { 0.0 } else { stack.between(own, l.0) }), l.0, *s))).collect();
        lines.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.2.0.total_cmp(&b.2.0)));
        let mut kept: Vec<(usize, Span)> = Vec::new();
        for (_, l, s) in lines {
            let known = kept.iter().any(|k| k.1.2 == s.2);
            let count = kept.iter().map(|k| k.1.2).collect::<std::collections::BTreeSet<_>>().len();
            if !known && count + 1 >= LINES || kept.iter().any(|k| k.0 == l && k.1.2 != s.2 && s.0 < k.1.1 + 0.02 && s.1 > k.1.0 - 0.02) {
                continue;
            }
            match kept.iter_mut().find(|k| k.0 == l && k.1.2 == s.2 && s.0 <= k.1.1 && s.1 >= k.1.0) {
                Some(k) => (k.1.0, k.1.1) = (k.1.0.min(s.0), k.1.1.max(s.1)),
                None => kept.push((l, s)),
            }
        }
        // ---- in whole steps: tracks keep their width and stay apart, quiet copper gives way to them
        let mut bars: Vec<(usize, i32, i32, usize)> = Vec::new(); // layer, from, to, net or NONE for quiet copper
        let w = ((piece.w * 1e3).round() as i32).max(1);
        bars.push((own, -(w / 2), w - w / 2, piece.net));
        for (l, s) in &kept {
            let (w, left) = ((((s.1 - s.0) * 1e3).round() as i32).max(1), s.0 + s.1 < 0.0);
            let mut from = if left { round(s.1) - w } else { round(s.0) };
            // those placed before are nearer
            while let Some(b) = bars.iter().find(|b| b.0 == *l && from < b.2 + APART && from + w > b.1 - APART) {
                from = if left { b.1 - APART - w } else { b.2 + APART };
            }
            bars.push((*l, from, from + w, s.2));
        }
        let lines = bars.clone();
        for (l, quiet, _) in &layers {
            for s in quiet {
                let mut parts = vec![(round(s.0), round(s.1))];
                for k in lines.iter().filter(|k| k.0 == *l) {
                    parts = parts.iter().flat_map(|q| [(q.0, q.1.min(k.1 - APART)), (q.0.max(k.2 + APART), q.1)]).filter(|q| q.1 - q.0 > 10).collect();
                }
                bars.extend(parts.into_iter().map(|q| (*l, q.0, q.1, usize::MAX)));
            }
        }
        bars.retain(|b| b.2 > b.1);
        // a cut and its mirror image are the same
        bars.sort_unstable();
        let mut other: Vec<_> = bars.iter().map(|b| (b.0, -b.2, -b.1, b.3)).collect();
        other.sort_unstable();
        let plain = |v: &[(usize, i32, i32, usize)]| v.iter().map(|b| (b.0, b.1, b.2, b.3 == usize::MAX)).collect::<Vec<_>>();
        if plain(&other) < plain(&bars) {
            bars = other;
        }
        for b in bars {
            let line = if b.3 == usize::MAX {
                0
            } else {
                cut.nets.iter().position(|n| *n == b.3).unwrap_or_else(|| {
                    cut.nets.push(b.3);
                    cut.nets.len() - 1
                }) + 1
            };
            cut.key.bars.push((b.0, b.1, b.2, line));
        }
        cut
    }
}

/// To µm, in steps that grow with the distance, so that cuts that hardly differ are the same.
fn round(x: f64) -> i32 {
    let step = (0.03 * x.abs()).max(0.002);
    let step = 2.0 * 2f64.powf((step / 0.002).log2().floor());
    ((x * 1e3 / step).round() * step) as i32
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Line,
    /// No ground or supply within reach.
    Alone,
    /// Inside a zone of its own net.
    Filled,
}

/// What two equal cuts have in common [µm].
#[derive(Debug, Clone, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Key {
    pub own: usize,
    pub half: i32,
    /// Layers in view.
    pub first: usize,
    pub last: usize,
    /// Layer, from, to, line (0: quiet copper).
    pub bars: Vec<(usize, i32, i32, usize)>,
}

pub struct Cut {
    pub key: Key,
    /// Nets of the lines; the track itself first.
    pub nets: Vec<usize>,
    pub state: State,
}

impl Key {
    pub fn section(&self, stack: &Stack) -> Section {
        let nl = stack.copper.len();
        let half = self.half as f64 * 1e-3;
        // how far the air matters
        let air = (0.7 * half).max(1.0);
        let mut bands: Vec<(f64, f64)> = Vec::new();
        let mut band = vec![0; nl];
        let mut coat = Vec::new();
        if self.last == nl - 1 {
            bands.push((air, 1.0));
            coat.push((1, false));
        }
        for l in (self.first..=self.last).rev() {
            band[l] = bands.len();
            // the copper of an inner layer lies in the resin of the sheets around it
            let er = if l == nl - 1 || l == 0 { 1.0 } else { 0.5 * (stack.gaps[l - 1].1 + stack.gaps[l].1) };
            bands.push((stack.copper[l], er));
            if l > self.first {
                bands.push(stack.gaps[l - 1]);
            }
        }
        if self.first == 0 {
            coat.push((band[0], true));
            bands.push((air, 1.0));
        }
        let bars = self.bars.iter().map(|b| Bar { x0: b.1 as f64 * 1e-3, x1: b.2 as f64 * 1e-3, band: band[b.0], line: b.3 }).collect();
        Section { half, bands, bars, coat, mask: stack.mask }
    }
}
