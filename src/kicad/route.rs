//! The way of a signal through the copper of a board: from pad to pad along tracks and vias and through the small parts in
//! between, with every branch that hangs on it.

use super::copper::BoardNets;
use super::cut::Piece;
use super::power::{is_ground, letters, other_net};
use super::signals::Cuts;
use super::*;
use std::collections::{BinaryHeap, HashMap, HashSet};

/// Vias and plated holes of the signals and the ground, in board coordinates.
#[derive(Debug, Clone)]
pub struct Hole {
    pub at: P2,
    /// Radius of its copper, and drill.
    pub r: f64,
    pub drill: f64,
    pub from: usize,
    pub to: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Step {
    /// Piece of track, from and to (0 to 1 along it).
    Track(usize, f64, f64),
    /// Down or up a via or plated hole between two layers next to each other: place, drill, upper layer.
    Barrel(P2, f64, usize),
    /// Through a part: its name and resistance.
    Part(String, f64),
}

/// The copper of the nets that make one half of a link, as a graph.
pub struct Web {
    /// Place and layer.
    pub nodes: Vec<(P2, usize)>,
    /// To, by which edge.
    next: Vec<Vec<(usize, usize)>>,
    pub edges: Vec<(Step, f64)>,
    /// Pads (of `BoardNets`) and their nodes.
    pub pads: Vec<(usize, usize)>,
}

/// A tree over a web from one node: the node before and the edge to it, and the distance [mm].
pub struct Tree {
    pub back: Vec<Option<(usize, usize)>>,
    pub far: Vec<f64>,
}

/// What of a board all links need.
pub struct Ways<'a> {
    pub b: &'a BoardNets,
    pub cuts: &'a Cuts,
    index: HashMap<&'a str, usize>,
    holes: HashMap<String, Vec<Hole>>,
    pads: HashMap<&'a str, Vec<usize>>,
    pieces: Vec<Vec<usize>>,
    values: HashMap<&'a str, &'a str>,
}

/// A part in series that a fast signal passes: resistance.
fn passes(letter: &str, value: &str) -> Option<f64> {
    match letter {
        "R" | "RN" | "RR" | "RP" | "RA" => super::draw::ohms(value).filter(|r| *r <= 200.0),
        "C" => super::caps::microfarads(value).is_none_or(|c| c >= 1e-3).then_some(0.0),
        "L" | "FB" | "FL" | "NT" | "JP" => Some(0.0),
        _ => None,
    }
}

impl<'a> Ways<'a> {
    pub fn new(b: &'a BoardNets, cuts: &'a Cuts) -> Ways<'a> {
        let names = &cuts.wiring.names;
        let mut holes: HashMap<String, Vec<Hole>> = HashMap::new();
        let last = b.board.layers.len() - 1;
        for v in b.root.all("via") {
            let (Some(net), Some((x, y, _)), Some(d)) = (dc::net_name(v, &b.table), v.xy("at"), v.get("size").and_then(|s| s.num(1))) else { continue };
            let span: Vec<usize> = v.layers().iter().flat_map(|l| b.on(l)).collect();
            let (from, to) = (span.iter().copied().min().unwrap_or(0), span.iter().copied().max().unwrap_or(last));
            holes.entry(net).or_default().push(Hole { at: b.to_board([x, y]), r: 0.5 * d, drill: via_drill(v, d), from, to });
        }
        let mut pads: HashMap<&str, Vec<usize>> = HashMap::new();
        for (i, p) in b.pads.iter().enumerate() {
            if let Some(n) = p.net.as_deref().filter(|n| !n.is_empty()) {
                pads.entry(n).or_default().push(i);
                if let Some(drill) = p.drill.filter(|_| p.layers.len() > 1) {
                    holes.entry(n.to_string()).or_default().push(Hole { at: b.to_board(p.centre), r: (b.area(i) / std::f64::consts::PI).sqrt(), drill, from: 0, to: last });
                }
            }
        }
        let mut pieces = vec![vec![]; names.len()];
        cuts.wiring.pieces.iter().enumerate().for_each(|(i, p)| pieces[p.net].push(i));
        let values = b.board.footprints.iter().filter(|f| f.fitted).map(|f| (f.reference.as_str(), f.value.as_str())).collect();
        Ways { b, cuts, index: names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect(), holes, pads, pieces, values }
    }
    pub fn holes(&self, net: usize) -> &[Hole] {
        self.holes.get(&self.cuts.wiring.names[net]).map_or(&[], |v| v)
    }
    pub fn grounds(&self) -> impl Iterator<Item = &Hole> {
        self.holes.iter().filter(|h| is_ground(h.0)).flat_map(|h| h.1)
    }
    pub fn value(&self, part: &str) -> Option<&str> {
        self.values.get(part).copied()
    }

    /// Nets that carry the same signal as `net` through parts in series, itself first, and those parts: name, resistance.
    pub fn chain(&self, net: usize, partner: &[Option<usize>]) -> (Vec<usize>, Vec<(String, f64)>) {
        let names = &self.cuts.wiring.names;
        let mut nets = vec![net];
        let mut parts: Vec<(String, f64)> = Vec::new();
        let mut k = 0;
        while k < nets.len() && nets.len() < 12 {
            let n = nets[k];
            k += 1;
            for part in self.b.parts_on(&names[n]) {
                let Some(r) = self.value(part).and_then(|v| passes(&letters(part), v)) else { continue };
                let far = other_net(self.b, part, &names[n]).and_then(|m| self.index.get(m).copied()).or_else(|| self.across(part, &names[n])).or_else(|| {
                    // a choke for both tracks: the way out that belongs to this way in
                    let q = partner[n]?;
                    let mut on: Vec<usize> = self.b.pads.iter().filter(|p| p.reference == part).filter_map(|p| self.index.get(p.net.as_deref()?).copied()).collect();
                    on.sort_unstable();
                    on.dedup();
                    let rest: Vec<usize> = on.iter().copied().filter(|m| *m != n && *m != q).collect();
                    let first = |i: usize| self.cuts.first(partner, i) == i;
                    (on.contains(&q) && rest.len() == 2 && partner[rest[0]] == Some(rest[1])).then(|| if first(rest[0]) == first(n) { rest[0] } else { rest[1] })
                });
                let Some(m) = far.filter(|m| !self.cuts.wiring.quiet[*m] && partner[n] != Some(*m) && partner[n].is_some() == partner[*m].is_some()) else { continue };
                if !parts.iter().any(|p| p.0 == part) {
                    parts.push((part.to_string(), r));
                }
                if !nets.contains(&m) {
                    nets.push(m);
                }
            }
        }
        (nets, parts)
    }

    /// The other end of a resistor in an array: the pin opposite.
    fn across(&self, part: &str, net: &str) -> Option<usize> {
        if !letters(part).starts_with('R') {
            return None;
        }
        let pads: Vec<_> = self.b.pads.iter().filter(|p| p.reference == part).collect();
        let nets: Vec<Option<usize>> = pads.iter().map(|p| self.index.get(p.net.as_deref()?).copied()).collect();
        // one with a common pin has a supply on it
        if pads.len() < 4 || pads.len() % 2 == 1 || nets.iter().flatten().any(|n| self.cuts.wiring.quiet[*n]) || pads.iter().any(|p| p.net.as_deref().is_some_and(is_ground)) {
            return None;
        }
        let pin: usize = pads.iter().find(|p| p.net.as_deref() == Some(net))?.number.parse().ok()?;
        let far = (pads.len() + 1).checked_sub(pin)?.to_string();
        nets[pads.iter().position(|p| p.number == far)?]
    }

    fn in_pad(&self, pad: usize, p: P2) -> bool {
        // back to the file's coordinates
        let q = [p[0] + self.b.board.frame[0], self.b.board.frame[1] - p[1]];
        match &self.b.pads[pad].geo {
            PadGeo::Capsule(a, b, w) => apart(q, *a, *b).0 <= 0.5 * w + 1e-6,
            PadGeo::Poly(v) => {
                let n = v.len();
                (0..n).filter(|i| { let (a, b) = (v[*i], v[(i + 1) % n]); (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) }).count() % 2 == 1
            }
        }
    }

    /// The copper of these nets, joined by these parts.
    pub fn web(&self, nets: &[usize], parts: &[(String, f64)]) -> Web {
        let names = &self.cuts.wiring.names;
        let mut nodes: Vec<(P2, usize)> = Vec::new();
        let mut edges: Vec<(usize, usize, Step, f64)> = Vec::new();
        let mut same: Vec<usize> = Vec::new();
        fn top(same: &mut [usize], mut i: usize) -> usize {
            while same[i] != i {
                same[i] = same[same[i]];
                i = same[i];
            }
            i
        }
        let mut pads: Vec<(usize, usize)> = Vec::new();
        for &net in nets {
            let mut add = |at: P2, layer: usize, same: &mut Vec<usize>| {
                nodes.push((at, layer));
                same.push(same.len());
                nodes.len() - 1
            };
            // ---- vias and pads: a node on each layer
            struct Joint {
                at: P2,
                r: f64,
                pad: Option<usize>,
                nodes: Vec<(usize, usize)>,
            }
            let mut joints: Vec<Joint> = Vec::new();
            let mut barrel = |at: P2, drill: f64, on: &[(usize, usize)]| {
                for w in on.windows(2) {
                    edges.push((w[0].1, w[1].1, Step::Barrel(at, drill, w[0].0), self.cuts.stack.between(w[0].0, w[1].0) + 0.5 * (self.cuts.stack.copper[w[0].0] + self.cuts.stack.copper[w[1].0])));
                }
            };
            for h in self.holes(net).iter().filter(|h| !self.pads.get(names[net].as_str()).is_some_and(|v| v.iter().any(|p| self.b.pads[*p].drill.is_some() && dist(self.b.to_board(self.b.pads[*p].centre), h.at) < 1e-6))) {
                let on: Vec<(usize, usize)> = (h.from..=h.to).map(|l| (l, add(h.at, l, &mut same))).collect();
                barrel(h.at, h.drill, &on);
                joints.push(Joint { at: h.at, r: h.r, pad: None, nodes: on });
            }
            for &p in self.pads.get(names[net].as_str()).into_iter().flatten() {
                let pad = &self.b.pads[p];
                let at = self.b.to_board(pad.centre);
                let on: Vec<(usize, usize)> = pad.layers.iter().map(|l| (*l, add(at, *l, &mut same))).collect();
                if let Some(d) = pad.drill {
                    barrel(at, d, &on);
                }
                // a plug's contact goes in on the side of its body
                let back = self.b.board.footprints.iter().any(|f| f.reference == pad.reference && f.bottom);
                let own = if back { on.last() } else { on.first() };
                pads.extend(own.map(|n| (p, n.1)));
                joints.push(Joint { at, r: 0.0, pad: Some(p), nodes: on });
            }
            // a via inside a pad
            for h in joints.iter().filter(|j| j.pad.is_none()) {
                for (j, pad) in joints.iter().filter_map(|j| Some((j, j.pad?))) {
                    for (l, a) in &h.nodes {
                        if let Some((_, c)) = j.nodes.iter().find(|n| n.0 == *l && self.in_pad(pad, h.at)) {
                            let (x, y) = (top(&mut same, *a), top(&mut same, *c));
                            same[x] = y;
                        }
                    }
                }
            }
            // ---- tracks: where something touches them
            let pieces: Vec<(usize, &Piece)> = self.pieces[net].iter().map(|i| (*i, &self.cuts.wiring.pieces[*i])).collect();
            let mut stops: Vec<Vec<(f64, usize)>> = pieces.iter().map(|(_, p)| vec![(0.0, add(p.a, p.layer, &mut same)), (1.0, add(p.b, p.layer, &mut same))]).collect();
            let ends: Vec<[usize; 2]> = stops.iter().map(|s| [s[0].1, s[1].1]).collect();
            for (k, (_, p)) in pieces.iter().enumerate() {
                for j in &joints {
                    let Some(&(_, node)) = j.nodes.iter().find(|n| n.0 == p.layer) else { continue };
                    let holds = |q: P2| j.pad.map_or(dist(q, j.at) <= j.r + 1e-6, |pad| self.in_pad(pad, q));
                    let mut hit = false;
                    for (q, e) in [(p.a, ends[k][0]), (p.b, ends[k][1])] {
                        if holds(q) {
                            let (x, y) = (top(&mut same, e), top(&mut same, node));
                            same[x] = y;
                            hit = true;
                        }
                    }
                    let (_, t) = apart(j.at, p.a, p.b);
                    if !hit && holds(p.at(t)) {
                        stops[k].push((t, node));
                    }
                }
                // ends of other tracks on this one
                for (m, (_, o)) in pieces.iter().enumerate().filter(|(m, o)| *m != k && o.1.layer == p.layer) {
                    for (q, e) in [(o.a, ends[m][0]), (o.b, ends[m][1])] {
                        let (d, t) = apart(q, p.a, p.b);
                        if d > 0.5 * p.w {
                            continue;
                        }
                        let near = [t * p.length(), (1.0 - t) * p.length()];
                        match near.iter().position(|x| *x < 1e-3) {
                            Some(side) => {
                                let (x, y) = (top(&mut same, e), top(&mut same, ends[k][side]));
                                same[x] = y;
                            }
                            None => stops[k].push((t, e)),
                        }
                    }
                }
            }
            for ((i, p), s) in pieces.iter().zip(&mut stops) {
                s.sort_by(|a, b| a.0.total_cmp(&b.0));
                for w in s.windows(2) {
                    edges.push((w[0].1, w[1].1, Step::Track(*i, w[0].0, w[1].0), (w[1].0 - w[0].0) * p.length()));
                }
            }
        }
        for (name, r) in parts {
            let on: Vec<(usize, usize)> = pads.iter().copied().filter(|p| self.b.pads[p.0].reference == *name).collect();
            for (i, a) in on.iter().enumerate() {
                for c in on[i + 1..].iter().filter(|c| self.b.pads[c.0].net != self.b.pads[a.0].net) {
                    edges.push((a.1, c.1, Step::Part(name.clone(), *r), 0.1));
                }
            }
        }
        let mut next = vec![vec![]; nodes.len()];
        for (k, e) in edges.iter().enumerate() {
            let (a, c) = (top(&mut same, e.0), top(&mut same, e.1));
            if a != c {
                next[a].push((c, k));
                next[c].push((a, k));
            }
        }
        pads.iter_mut().for_each(|p| p.1 = top(&mut same, p.1));
        Web { nodes, next, edges: edges.into_iter().map(|e| (e.2, e.3)).collect(), pads }
    }
}

fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
/// Distance of a place from a line, and where on it is the nearest (0 to 1).
pub fn apart(q: P2, a: P2, b: P2) -> (f64, f64) {
    let d = [b[0] - a[0], b[1] - a[1]];
    let t = (((q[0] - a[0]) * d[0] + (q[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
    (dist([a[0] + t * d[0], a[1] + t * d[1]], q), t)
}

impl Web {
    pub fn tree(&self, from: usize) -> Tree {
        let mut t = Tree { back: vec![None; self.nodes.len()], far: vec![f64::INFINITY; self.nodes.len()] };
        t.far[from] = 0.0;
        // in nm, for the heap
        let mut heap = BinaryHeap::from([(std::cmp::Reverse(0u64), from)]);
        let mut done = HashSet::new();
        while let Some((_, k)) = heap.pop() {
            if !done.insert(k) {
                continue;
            }
            for &(q, e) in &self.next[k] {
                let d = t.far[k] + self.edges[e].1;
                if d < t.far[q] {
                    (t.far[q], t.back[q]) = (d, Some((k, e)));
                    heap.push((std::cmp::Reverse((d * 1e6) as u64), q));
                }
            }
        }
        t
    }
}
impl Tree {
    /// Nodes from the root to `to`, with the edge that leads to each.
    pub fn path(&self, to: usize) -> Vec<(usize, Option<usize>)> {
        let mut out = vec![];
        let mut k = to;
        while let Some((q, e)) = self.back[k] {
            out.push((k, Some(e)));
            k = q;
        }
        out.push((k, None));
        out.reverse();
        out
    }
    /// The nodes that hang on each node.
    pub fn children(&self) -> Vec<Vec<(usize, usize)>> {
        let mut out = vec![vec![]; self.back.len()];
        for (k, b) in self.back.iter().enumerate() {
            if let Some((q, e)) = b {
                out[*q].push((k, *e));
            }
        }
        out
    }
}
