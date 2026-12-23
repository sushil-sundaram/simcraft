//! Finished voxels made of a few layers of constant cross-section, as a solid whose walls are planes and
//! cylinders: outlines are drawn with lines and tangent arcs, original lines and circles stay exact.

use crate::brep::{Brep, Curve, Edge, Face, Surface, turn};
use crate::geometry::{V3, cross, normalize, scale, sub};
use crate::manufacture::Process;
use crate::outcome::{Cells, FREE, Geo, join_corners};
use anyhow::{Result, anyhow, bail};
use std::collections::{BTreeMap, HashMap};

type P2 = [f64; 2];

fn s2(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn a2(a: P2, b: P2, t: f64) -> P2 {
    [a[0] + t * b[0], a[1] + t * b[1]]
}
fn d2(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn x2(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn n2(a: P2) -> f64 {
    a[0].hypot(a[1])
}

/// A piece of outline from one point to the next.
#[derive(Clone, Copy, Debug)]
enum Piece {
    Line,
    /// Centre, radius, counter-clockwise.
    Arc(P2, f64, bool),
}

/// Outline between two junctions, or a closed one.
struct Chain {
    nodes: Vec<usize>,
    closed: bool,
    /// Per layer: solid on the left, solid on the right.
    sides: Vec<(bool, bool)>,
    tag: u32,
    points: Vec<P2>,
    pieces: Vec<Piece>,
}

/// None: the shape has too many layers for this to be the better way.
pub fn build(full: &Cells, process: Option<&Process>) -> Result<Option<(Brep, Vec<String>)>> {
    let most = match process {
        Some(Process::Extrusion { .. } | Process::Sheet { .. }) => 12,
        Some(Process::Milling { .. }) => 6,
        _ => 3,
    };
    let mut best: Option<(usize, usize, Vec<usize>)> = None;
    for a in 0..3 {
        let starts = layers(full, a);
        if best.as_ref().is_none_or(|b| starts.len() - 1 < b.1) {
            best = Some((a, starts.len() - 1, starts));
        }
    }
    let Some((a, n, starts)) = best.filter(|b| b.1 <= most) else { return Ok(None) };
    let (u, v) = ((a + 1) % 3, (a + 2) % 3);
    // one cell per layer
    let d = [full.dims[u], full.dims[v], n];
    let at = |i: usize, j: usize, k: usize| i + d[0] * (j + d[1] * k);
    let cell = |i: usize, j: usize, k: usize| {
        let mut c = [0; 3];
        (c[u], c[v], c[a]) = (i, j, k);
        full.id(c)
    };
    let all = |m: &[bool]| -> Vec<bool> { (0..d[0] * d[1] * n).map(|q| (starts[q / d[0] / d[1]]..starts[q / d[0] / d[1] + 1]).all(|k| m[cell(q % d[0], q / d[0] % d[1], k)])).collect() };
    let mut s = all(&full.solid);
    let changed = join_corners(d, &mut s, &all(&full.fill), &all(&full.drop))?;
    let mut fine = full.solid.clone();
    let mut volume = 0usize;
    for (q, &on) in s.iter().enumerate() {
        for k in starts[q / d[0] / d[1]]..starts[q / d[0] / d[1] + 1] {
            fine[cell(q % d[0], q / d[0] % d[1], k)] = on;
            volume += on as usize;
        }
    }
    let mut cells = full.with_solid(fine);
    let quads = cells.quads();
    let on = |i: i64, j: i64, k: i64| i >= 0 && j >= 0 && k >= 0 && (i as usize) < d[0] && (j as usize) < d[1] && (k as usize) < n && s[at(i as usize, j as usize, k as usize)];

    // heights of the layer borders, and what each wall of the 2D grid lies on
    let mut level: Vec<f64> = starts.iter().map(|&k| full.origin[a] + k as f64 * full.h).collect();
    let mut exact: Vec<Option<f64>> = vec![None; n + 1];
    let mut cap_name: HashMap<(usize, bool), String> = HashMap::new();
    // an edge runs from node (i, j) along u (0) or v (1)
    let mut wall: HashMap<(usize, usize, usize), u32> = HashMap::new();
    for (c, dir, t) in quads {
        let c = cells.cell(c);
        let (axis, up) = ((dir / 2) as usize, dir % 2 == 1);
        if axis == a {
            if t == FREE {
                continue;
            }
            let k = starts.iter().position(|&x| x == c[a] + up as usize).ok_or_else(|| anyhow!("layers do not match"))?;
            let tag = &cells.tags[t as usize];
            let Geo::Plane { o, n } = tag.geo else { bail!("'{}' is not flat across the profile", tag.name) };
            if n[a].abs() < 1.0 - 1e-9 {
                bail!("'{}' is oblique to the profile", tag.name);
            }
            if exact[k].is_some_and(|z| (z - o[a]).abs() > 1e-6 * full.h) {
                bail!("two faces at slightly different heights fall into one layer");
            }
            exact[k] = Some(o[a]);
            cap_name.entry((k, up)).or_insert_with(|| tag.name.clone());
        } else {
            let (i, j) = (c[u] + (axis == u && up) as usize, c[v] + (axis == v && up) as usize);
            let w = wall.entry((i, j, (axis == u) as usize)).or_insert(FREE);
            if t != FREE {
                if *w != FREE && *w != t {
                    bail!("two original faces lie in one wall of the profile");
                }
                *w = t;
            }
        }
    }
    for (z, e) in level.iter_mut().zip(&exact) {
        *z = e.unwrap_or(*z);
    }
    if level.windows(2).any(|w| w[1] - w[0] < 1e-3 * full.h) {
        bail!("a layer has no height");
    }
    for &t in wall.values().filter(|t| **t != FREE) {
        let tag = &cells.tags[t as usize];
        let ok = match tag.geo {
            Geo::Plane { n, .. } => n[a].abs() < 1e-9,
            Geo::Cylinder { axis, .. } => axis[a].abs() > 1.0 - 1e-9,
            _ => false,
        };
        if !ok {
            bail!("'{}' does not run along the profile", tag.name);
        }
    }

    // the network of outlines
    let nn = d[0] + 1;
    let xy = |q: usize| -> P2 { [full.origin[u] + (q % nn) as f64 * full.h, full.origin[v] + (q / nn) as f64 * full.h] };
    // left and right of an edge from its lower node, per layer
    let sides = |&(i, j, w): &(usize, usize, usize)| -> Vec<(bool, bool)> {
        let (i, j) = (i as i64, j as i64);
        (0..n as i64).map(|k| if w == 0 { (on(i, j, k), on(i, j - 1, k)) } else { (on(i - 1, j, k), on(i, j, k)) }).collect()
    };
    let mut edges: Vec<(usize, usize, usize)> = wall.keys().copied().collect();
    edges.sort_unstable();
    let ends = |&(i, j, w): &(usize, usize, usize)| (i + nn * j, i + (w == 0) as usize + nn * (j + w));
    let seen_from = |e: &(usize, usize, usize), from: usize| -> Vec<(bool, bool)> { if ends(e).0 == from { sides(e) } else { sides(e).into_iter().map(|(l, r)| (r, l)).collect() } };
    let lift = |p: P2| -> V3 {
        let mut q = [0.0; 3];
        (q[u], q[v], q[a]) = (p[0], p[1], level[0]);
        q
    };
    let flat_of = |cells: &Cells, known: &[u32], p: V3| -> Option<P2> { cells.project_all(known, p).map(|p| [p[u], p[v]]) };
    let tool = match process {
        Some(Process::Milling { tool_diameter_mm, .. }) => 0.5 * tool_diameter_mm,
        _ => 0.0,
    };
    let mut rounds = 0;
    let (chains, _, plain) = 'network: loop {
        rounds += 1;
        if rounds > 200 {
            bail!("original faces lie too close together for the elements");
        }
        let mut at_node: BTreeMap<usize, Vec<(usize, usize, usize)>> = BTreeMap::new();
        for e in &edges {
            let (p, q) = ends(e);
            at_node.entry(p).or_default().push(*e);
            at_node.entry(q).or_default().push(*e);
        }
        let through = |q: usize| -> bool {
            let e = &at_node[&q];
            // what is on the left going in is on the left going out
            e.len() == 2 && wall[&e[0]] == wall[&e[1]] && seen_from(&e[0], q).iter().zip(seen_from(&e[1], q)).all(|(x, y)| (x.1, x.0) == y)
        };
        let mut used: std::collections::HashSet<(usize, usize, usize)> = Default::default();
        let mut chains: Vec<Chain> = vec![];
        let joints: Vec<usize> = at_node.keys().copied().filter(|&q| !through(q)).collect();
        let starts_at: Vec<(usize, bool)> = joints.iter().map(|&q| (q, false)).chain(at_node.keys().map(|&q| (q, true))).collect();
        for (q0, closed) in starts_at {
            for e0 in &at_node[&q0] {
                if used.contains(e0) {
                    continue;
                }
                let mut ch = Chain { nodes: vec![q0], closed, sides: seen_from(e0, q0), tag: wall[e0], points: vec![], pieces: vec![] };
                let (mut e, mut q) = (*e0, q0);
                loop {
                    used.insert(e);
                    let (x, y) = ends(&e);
                    q = if x == q { y } else { x };
                    ch.nodes.push(q);
                    if q == q0 && closed || !closed && !through(q) {
                        break;
                    }
                    e = *at_node[&q].iter().find(|x| **x != e).unwrap();
                }
                chains.push(ch);
            }
        }

        // where outlines meet
        let mut joint: HashMap<usize, P2> = HashMap::new();
        for &q in &joints {
            let mut tags: Vec<u32> = at_node[&q].iter().map(|e| wall[e]).collect();
            tags.sort_unstable();
            tags.dedup();
            let known: Vec<u32> = tags.iter().copied().filter(|t| *t != FREE).collect();
            let mut p = xy(q);
            let r = flat_of(&cells, &known, lift(p)).filter(|r| n2(s2(*r, p)) < 1.5 * full.h);
            if r.is_none() {
                // faces that do not meet here (a gap smaller than an element): the lesser one gives way
                let t = *known.iter().min_by_key(|t| wall.values().filter(|w| w == t).count()).unwrap();
                let gone: Vec<_> = at_node[&q].iter().filter(|e| wall[e] == t).copied().collect();
                gone.into_iter().for_each(|e| *wall.get_mut(&e).unwrap() = FREE);
                continue 'network;
            }
            if known.is_empty() {
                // between the middles of the edges that meet here
                let es = &at_node[&q];
                p = es.iter().fold([0.0; 2], |s, e| {
                    let (x, y) = ends(e);
                    a2(a2(s, xy(x), 0.5 / es.len() as f64), xy(y), 0.5 / es.len() as f64)
                });
            }
            let r = if known.is_empty() { p } else { r.unwrap() };
            joint.insert(q, r);
        }
        // two joints in one place pinch the solid between them to nothing (round faces that just touch)
        for (i, p) in joints.iter().enumerate() {
            for q in &joints[i + 1..] {
                if n2(s2(joint[p], joint[q])) < 0.3 * full.h {
                    let gone: Vec<_> = at_node[p].iter().chain(&at_node[q]).filter(|e| wall[e] != FREE).copied().collect();
                    if gone.is_empty() {
                        bail!("outlines meet in one point");
                    }
                    gone.into_iter().for_each(|e| *wall.get_mut(&e).unwrap() = FREE);
                    continue 'network;
                }
            }
        }
        for tol in [0.5, 0.25, 0.0] {
            for ch in &mut chains {
                if draw(ch, &cells, &joint, &xy, (u, v), tol * full.h, tool).is_err() {
                    for w in ch.nodes.windows(2) {
                        wall.insert(edge_between(w[0], w[1], nn), FREE);
                    }
                    continue 'network;
                }
            }
            let Some(at) = crossing(&chains, full.h) else { break 'network (chains, joints, tol == 0.0) };
            if tol == 0.0 {
                // original faces that touch: they part there, along the elements
                let near: Vec<_> = edges.iter().filter(|e| wall[e] != FREE && [ends(e).0, ends(e).1].iter().all(|q| n2(s2(xy(*q), at)) < 2.1 * full.h)).copied().collect();
                if near.is_empty() {
                    bail!("outlines cross");
                }
                near.into_iter().for_each(|e| *wall.get_mut(&e).unwrap() = FREE);
                continue 'network;
            }
        }
        bail!("outlines cross");
    };

    // points of the outlines, then the solid
    let mut pts: Vec<P2> = vec![];
    let mut of_joint: HashMap<usize, usize> = HashMap::new();
    // start, end, piece, chain
    let mut flat_edges: Vec<(usize, usize, Piece, usize)> = vec![];
    for (ci, ch) in chains.iter().enumerate() {
        let last = ch.points.len() - 1;
        let first_id = pts.len();
        let ids: Vec<usize> = (0..=last)
            .map(|i| match i {
                _ if ch.closed && i == last => first_id,
                _ if !ch.closed && (i == 0 || i == last) => *of_joint.entry(ch.nodes[if i == 0 { 0 } else { ch.nodes.len() - 1 }]).or_insert_with(|| {
                    pts.push(ch.points[i]);
                    pts.len() - 1
                }),
                _ => {
                    pts.push(ch.points[i]);
                    pts.len() - 1
                }
            })
            .collect();
        // a closed outline must start with its own first point
        for (i, p) in ch.pieces.iter().enumerate() {
            flat_edges.push((ids[i], ids[i + 1], *p, ci));
        }
    }
    let mut b = Brep::default();
    let mut vert: HashMap<(usize, usize), usize> = HashMap::new();
    let place = |p: P2, k: usize| -> V3 {
        let mut q = [0.0; 3];
        (q[u], q[v], q[a]) = (p[0], p[1], level[k]);
        q
    };
    let mut up = [0.0; 3];
    up[a] = 1.0;
    // an outline is an edge of the solid at the levels where what it separates changes
    let mut rim: HashMap<(usize, usize), usize> = HashMap::new();
    let empty = (false, false);
    let layer = |ci: usize, k: usize| if k < n { chains[ci].sides[k] } else { empty };
    let parts = |s: (bool, bool)| s.0 != s.1;
    for (ei, &(p, q, piece, ci)) in flat_edges.iter().enumerate() {
        for k in 0..=n {
            let (below, above) = (if k > 0 { layer(ci, k - 1) } else { empty }, layer(ci, k));
            if below == above || !parts(below) && !parts(above) {
                continue;
            }
            let mut id = |x: usize| {
                *vert.entry((x, k)).or_insert_with(|| {
                    b.verts.push(place(pts[x], k));
                    b.verts.len() - 1
                })
            };
            let (va, vb) = (id(p), id(q));
            let curve = match piece {
                Piece::Line => Curve::Line,
                Piece::Arc(c, r, ccw) => Curve::Circle { center: place(c, k), axis: scale(up, if ccw { 1.0 } else { -1.0 }), radius: r },
            };
            b.edges.push(Edge { a: va, b: vb, curve });
            rim.insert((ei, k), b.edges.len() - 1);
        }
    }
    let mut upright: HashMap<(usize, usize), usize> = HashMap::new();
    let mut climb = |b: &mut Brep, p: usize, k0: usize, k1: usize| -> Vec<(usize, bool)> {
        let stops: Vec<usize> = (k0..=k1).filter(|k| vert.contains_key(&(p, *k))).collect();
        stops
            .windows(2)
            .map(|w| {
                let e = *upright.entry((p, w[0])).or_insert_with(|| {
                    b.edges.push(Edge { a: vert[&(p, w[0])], b: vert[&(p, w[1])], curve: Curve::Line });
                    b.edges.len() - 1
                });
                (e, true)
            })
            .collect()
    };
    let back = |l: &[(usize, bool)]| -> Vec<(usize, bool)> { l.iter().rev().map(|&(e, f)| (e, !f)).collect() };
    for (ei, &(p, q, piece, ci)) in flat_edges.iter().enumerate() {
        let ch = &chains[ci];
        let name = if ch.tag == FREE { "free".to_string() } else { cells.tags[ch.tag as usize].name.clone() };
        let mut k0 = 0;
        while k0 < n {
            let s = ch.sides[k0];
            let k1 = (k0..n).find(|&k| ch.sides[k] != s).unwrap_or(n);
            if parts(s) {
                let (bottom, top) = (rim[&(ei, k0)], rim[&(ei, k1)]);
                let right = climb(&mut b, q, k0, k1);
                let left = climb(&mut b, p, k0, k1);
                let mut l = vec![(bottom, true)];
                l.extend(right);
                l.push((top, false));
                l.extend(back(&left));
                if !s.0 {
                    l = back(&l);
                }
                let (pa, pb) = (b.verts[b.edges[bottom].a], b.verts[b.edges[bottom].b]);
                let surface = match piece {
                    Piece::Line => {
                        let n = normalize(cross(sub(pb, pa), up));
                        Surface::Plane { o: pa, n: if s.0 { n } else { scale(n, -1.0) } }
                    }
                    Piece::Arc(c, r, ccw) => {
                        let o = place(c, k0);
                        let (x, y) = if ccw { (pa, pb) } else { (pb, pa) };
                        let from = normalize(sub(x, o));
                        let full_turn = p == q;
                        Surface::Cylinder { o, axis: up, radius: r, outward: s.0 == ccw, from, turn: if full_turn { std::f64::consts::TAU } else { turn(up, from, sub(y, o)) }, height: level[k1] - level[k0] }
                    }
                };
                b.faces.push(Face { name: name.clone(), surface, loops: vec![l] });
            }
            k0 = k1;
        }
    }
    // flat faces between layers
    let mut edge_chain: HashMap<(usize, usize, usize), (usize, bool)> = HashMap::new();
    for (ci, ch) in chains.iter().enumerate() {
        for w in ch.nodes.windows(2) {
            edge_chain.insert(edge_between(w[0], w[1], nn), (ci, w[0] < w[1]));
        }
    }
    let mut pieces_of: Vec<Vec<usize>> = vec![vec![]; chains.len()];
    for (ei, e) in flat_edges.iter().enumerate() {
        pieces_of[e.3].push(ei);
    }
    for k in 0..=n {
        for facing_up in [true, false] {
            let open = |i: i64, j: i64| {
                let (below, above) = (on(i, j, k as i64 - 1), on(i, j, k as i64));
                if facing_up { below && !above } else { !below && above }
            };
            let mut done = vec![false; d[0] * d[1]];
            for s0 in 0..d[0] * d[1] {
                if done[s0] || !open((s0 % d[0]) as i64, (s0 / d[0]) as i64) {
                    continue;
                }
                let (mut todo, mut runs) = (vec![s0], BTreeMap::new());
                done[s0] = true;
                while let Some(c) = todo.pop() {
                    let (i, j) = (c % d[0], c / d[0]);
                    // neighbour, the edge between, and whether that edge runs forward with this cell on its left
                    for (di, dj, e, fwd) in [(0i64, -1i64, (i, j, 0), true), (1, 0, (i + 1, j, 1), true), (0, 1, (i, j + 1, 0), false), (-1, 0, (i, j, 1), false)] {
                        let (x, y) = (i as i64 + di, j as i64 + dj);
                        if open(x, y) {
                            let q = x as usize + d[0] * y as usize;
                            if !done[q] {
                                done[q] = true;
                                todo.push(q);
                            }
                        } else {
                            let (ci, same) = edge_chain[&e];
                            runs.insert(ci, fwd == same);
                        }
                    }
                }
                // join the outlines end to end
                let mut loops: Vec<Vec<(usize, bool)>> = vec![];
                let mut left: Vec<(usize, bool)> = runs.into_iter().collect();
                while let Some((ci, fwd)) = left.pop() {
                    let end = |ci: usize, fwd: bool| *if fwd { chains[ci].nodes.last() } else { chains[ci].nodes.first() }.unwrap();
                    let start = end(ci, !fwd);
                    let mut here = end(ci, fwd);
                    let mut l = vec![(ci, fwd)];
                    while here != start {
                        let i = left.iter().position(|&(c, f)| end(c, !f) == here).ok_or_else(|| anyhow!("the outline of a flat face is open"))?;
                        let (c, f) = left.swap_remove(i);
                        here = end(c, f);
                        l.push((c, f));
                    }
                    let mut es = vec![];
                    for (c, f) in l {
                        let r: Vec<(usize, bool)> = pieces_of[c].iter().map(|&ei| rim.get(&(ei, k)).map(|&e| (e, true)).ok_or_else(|| anyhow!("a flat face has no rim"))).collect::<Result<_>>()?;
                        es.extend(if f { r } else { back(&r) });
                    }
                    loops.push(if facing_up { es } else { back(&es) });
                }
                let mut o = [0.0; 3];
                o[a] = level[k];
                b.faces.push(Face { name: cap_name.get(&(k, facing_up)).cloned().unwrap_or_else(|| "free".into()), surface: Surface::Plane { o, n: scale(up, if facing_up { 1.0 } else { -1.0 }) }, loops });
            }
        }
    }
    b.shells()?;
    let (got, want) = (b.volume(), volume as f64 * full.h.powi(3));
    if (got / want - 1.0).abs() > 0.25 {
        bail!("the outlines enclose {got:.0} mm³ instead of about {want:.0}");
    }
    let mut notes = vec![];
    if changed > 0 {
        notes.push(format!("{changed} places where the shape only touched itself at an edge were joined for the STEP file."));
    }
    if plain {
        notes.push("Outlines lie too close together to be smoothed, so the STEP file follows the elements.".into());
    }
    Ok(Some((b, notes)))
}

/// The grid edge between neighbouring nodes.
fn edge_between(p: usize, q: usize, nn: usize) -> (usize, usize, usize) {
    let (lo, hi) = (p.min(q), p.max(q));
    (lo % nn, lo / nn, (hi - lo != 1) as usize)
}

/// Where the cross-section along `a` changes, from the first to the last layer with material.
fn layers(c: &Cells, a: usize) -> Vec<usize> {
    let (u, v) = ((a + 1) % 3, (a + 2) % 3);
    let mask = |k: usize| -> Vec<bool> {
        (0..c.dims[u] * c.dims[v])
            .map(|q| {
                let mut x = [0; 3];
                (x[u], x[v], x[a]) = (q % c.dims[u], q / c.dims[u], k);
                c.solid[c.id(x)]
            })
            .collect()
    };
    let masks: Vec<Vec<bool>> = (0..c.dims[a]).map(mask).collect();
    let lo = masks.iter().position(|m| m.contains(&true)).unwrap_or(0);
    let hi = masks.iter().rposition(|m| m.contains(&true)).unwrap_or(0);
    let mut s = vec![lo];
    s.extend((lo + 1..=hi).filter(|&k| masks[k] != masks[k - 1]));
    s.push(hi + 1);
    s
}

/// Draw one chain: exact on an original face, else lines with tangent arcs within `tol` of the elements.
fn draw(ch: &mut Chain, cells: &Cells, joint: &HashMap<usize, P2>, xy: &dyn Fn(usize) -> P2, (u, v): (usize, usize), tol: f64, tool: f64) -> Result<()> {
    let nodes: Vec<P2> = ch.nodes.iter().map(|&q| xy(q)).collect();
    let ends = (!ch.closed).then(|| (joint[&ch.nodes[0]], joint[ch.nodes.last().unwrap()]));
    ch.points.clear();
    ch.pieces.clear();
    if ch.tag != FREE {
        match cells.tags[ch.tag as usize].geo {
            Geo::Plane { .. } => {
                let (p, q) = ends.ok_or_else(|| anyhow!("a flat face cannot close on itself"))?;
                if d2(s2(q, p), s2(nodes[nodes.len() - 1], nodes[0])) <= 0.0 {
                    bail!("an original face shrinks to nothing");
                }
                (ch.points, ch.pieces) = (vec![p, q], vec![Piece::Line]);
            }
            Geo::Cylinder { o, radius, .. } => {
                let c = [o[u], o[v]];
                let area: f64 = nodes.windows(2).map(|w| x2(s2(w[0], c), s2(w[1], c)).atan2(d2(s2(w[0], c), s2(w[1], c)))).sum();
                let ccw = area > 0.0;
                if ch.closed && area.abs() < 6.0 {
                    bail!("a round face does not go round its axis");
                }
                match ends {
                    None => {
                        let p = [c[0] + radius, c[1]];
                        ch.points = vec![p, p];
                    }
                    Some((p, q)) => {
                        let (a, b) = (s2(p, c), s2(q, c));
                        let t = x2(a, b).atan2(d2(a, b)).rem_euclid(std::f64::consts::TAU);
                        let t = if ccw { t } else { std::f64::consts::TAU - t };
                        if (t - area.abs()).abs() > 1.5 {
                            bail!("an original round face shrinks to nothing");
                        }
                        ch.points = vec![p, q];
                    }
                }
                ch.pieces = vec![Piece::Arc(c, radius, ccw)];
            }
            Geo::Other { .. } => bail!("not a profile"),
        }
        return Ok(());
    }
    // free outline: the middles of the element edges run along its true course
    let mut pts: Vec<P2> = nodes.windows(2).map(|w| a2(a2([0.0; 2], w[0], 0.5), w[1], 0.5)).collect();
    match ends {
        Some((p, q)) => {
            pts.insert(0, p);
            pts.push(q);
        }
        None => {
            // start at a corner: the point farthest from the middle
            let m = pts.iter().fold([0.0; 2], |s, p| a2(s, *p, 1.0 / pts.len() as f64));
            let i = (0..pts.len()).max_by(|&i, &j| n2(s2(pts[i], m)).total_cmp(&n2(s2(pts[j], m)))).unwrap();
            pts.rotate_left(i);
            pts.push(pts[0]);
        }
    }
    if tol == 0.0 {
        ch.points = nodes;
        if let Some((p, q)) = ends {
            let l = ch.points.len() - 1;
            (ch.points[0], ch.points[l]) = (p, q);
        }
        ch.pieces = vec![Piece::Line; ch.points.len() - 1];
        return Ok(());
    }
    // fewest lines that stay within the tolerance, then the closest of those
    let n = pts.len();
    let mut best = vec![(usize::MAX, f64::INFINITY, 0usize); n];
    best[0] = (0, 0.0, 0);
    for j in 1..n {
        for i in (j.saturating_sub(400)..j).rev() {
            if best[i].0 == usize::MAX || ch.closed && i == 0 && j == n - 1 {
                continue;
            }
            let t = s2(pts[j], pts[i]);
            let l = n2(t);
            if l < 1e-9 {
                continue;
            }
            let (mut far, mut sum) = (0.0f64, 0.0);
            for p in &pts[i + 1..j] {
                let e = x2(t, s2(*p, pts[i])).abs() / l;
                far = far.max(e);
                sum += e * e;
            }
            if far <= tol {
                // long lines first among equals, so that mirrored outlines come out alike
                let c = (best[i].0 + 1, best[i].1 + sum - 1e-6 * tol * l.powf(1.5));
                if c.0 < best[j].0 || c.0 == best[j].0 && c.1 < best[j].1 {
                    best[j] = (c.0, c.1, i);
                }
            } else if far > 6.0 * tol {
                break;
            }
        }
    }
    let mut at = vec![n - 1];
    while *at.last().unwrap() > 0 {
        at.push(best[*at.last().unwrap()].2);
    }
    at.reverse();
    let mut poly: Vec<P2> = at.iter().map(|&i| pts[i]).collect();
    // each inner corner moves to where the best lines through its two runs of points meet
    let fit = |i: usize, j: usize| -> Option<(P2, P2)> {
        let run = &pts[i..=j];
        if run.len() < 4 {
            return None;
        }
        let m = run.iter().fold([0.0; 2], |s, p| a2(s, *p, 1.0 / run.len() as f64));
        let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
        for p in run {
            let e = s2(*p, m);
            (xx, xy, yy) = (xx + e[0] * e[0], xy + e[0] * e[1], yy + e[1] * e[1]);
        }
        let th = 0.5 * (2.0 * xy).atan2(xx - yy);
        Some((m, [th.cos(), th.sin()]))
    };
    let lines: Vec<Option<(P2, P2)>> = at.windows(2).map(|w| fit(w[0], w[1])).collect();
    let k = poly.len() - 1;
    for c in (if ch.closed { 0 } else { 1 })..k {
        let before = if c == 0 { k - 1 } else { c - 1 };
        let through = |s: usize| lines[s].unwrap_or((poly_at(&pts, &at, s), s2(pts[at[s + 1]], pts[at[s]])));
        let ((p, r), (q, s)) = (through(before), through(c));
        let den = x2(r, s);
        if den.abs() > 0.2 * n2(r) * n2(s) {
            let x = a2(p, r, x2(s2(q, p), s) / den);
            if n2(s2(x, pts[at[c]])) < 1.5 * tol {
                poly[c] = x;
            }
        }
    }
    if ch.closed {
        poly[k] = poly[0];
    }
    round_corners(ch, &poly, tol, tool);
    Ok(())
}

fn poly_at(pts: &[P2], at: &[usize], s: usize) -> P2 {
    pts[at[s]]
}

/// Replace corners by tangent arcs that cut off no more than `tol`; inner corners take the tool's radius
/// where there is room.
fn round_corners(ch: &mut Chain, poly: &[P2], tol: f64, tool: f64) {
    let k = poly.len() - 1;
    let solid_left = ch.sides.iter().any(|s| s.0 && !s.1);
    let len = |i: usize| n2(s2(poly[i + 1], poly[i]));
    // per corner: start and end of its arc
    let arc = |c: usize| -> Option<(P2, P2, P2, f64, bool)> {
        let before = if c == 0 { if ch.closed { k - 1 } else { return None } } else { c - 1 };
        if c >= k {
            return None;
        }
        let (l0, l1) = (len(before), len(c));
        let (p, x, q) = (poly[before], poly[c], poly[c + 1]);
        let (r, s) = (a2([0.0; 2], s2(x, p), 1.0 / l0), a2([0.0; 2], s2(q, x), 1.0 / l1));
        let turn = x2(r, s).atan2(d2(r, s));
        if turn.abs() < 1e-4 || turn.abs() > 3.0 {
            return None;
        }
        let half = 0.5 * turn.abs();
        // a left turn with the solid on its right is an inner corner of the solid
        let inner = (turn > 0.0) != solid_left;
        let mut radius = tol / (1.0 / half.cos() - 1.0);
        if inner {
            radius = radius.max(tool);
        }
        let t = (radius * half.tan()).min(0.499 * l0).min(0.499 * l1);
        let radius = t / half.tan();
        let (a, b) = (a2(x, r, -t), a2(x, s, t));
        let left = if turn > 0.0 { 1.0 } else { -1.0 };
        Some((a, b, a2(a, [-r[1], r[0]], left * radius), radius, turn > 0.0))
    };
    let first = arc(0);
    ch.points.push(first.map_or(poly[0], |a| a.1));
    for c in 1..=k {
        match if c == k { first } else { arc(c) } {
            Some((a, b, o, r, ccw)) => {
                ch.points.extend([a, b]);
                ch.pieces.extend([Piece::Line, Piece::Arc(o, r, ccw)]);
            }
            None => {
                ch.points.push(poly[c]);
                ch.pieces.push(Piece::Line);
            }
        }
    }
    if ch.closed {
        *ch.points.last_mut().unwrap() = ch.points[0];
    }
}

/// Where two outlines cross or touch away from their common ends.
fn crossing(chains: &[Chain], h: f64) -> Option<P2> {
    let mut segs: Vec<(P2, P2)> = vec![];
    // neighbours in the list are neighbours along an outline; a new outline starts far away
    let mut order_of: Vec<usize> = vec![];
    let mut n = 0;
    for ch in chains {
        for (i, p) in ch.pieces.iter().enumerate() {
            let (a, b) = (ch.points[i], ch.points[i + 1]);
            match *p {
                Piece::Line => segs.push((a, b)),
                Piece::Arc(c, r, ccw) => {
                    let (x, y) = (s2(a, c), s2(b, c));
                    let mut t = x2(x, y).atan2(d2(x, y));
                    if ccw && t <= 1e-9 {
                        t += std::f64::consts::TAU;
                    } else if !ccw && t >= -1e-9 {
                        t -= std::f64::consts::TAU;
                    }
                    let m = ((t.abs() * r / (0.25 * h)).ceil() as usize).clamp(4, 200);
                    let at = |i: usize| {
                        let (s, co) = (t * i as f64 / m as f64).sin_cos();
                        [c[0] + x[0] * co - x[1] * s, c[1] + x[0] * s + x[1] * co]
                    };
                    segs.extend((0..m).map(|i| (at(i), if i + 1 == m { b } else { at(i + 1) })));
                }
            }
            while order_of.len() < segs.len() {
                order_of.push(n);
                n += 1;
            }
        }
        n += 100;
    }
    let eps = 1e-6 * h;
    let joints: Vec<P2> = chains.iter().flat_map(|c| [c.points[0], c.points[c.points.len() - 1]]).collect();
    // segments that follow each other along an outline or meet in a joint are near by nature
    let close = |i: usize, j: usize| [segs[i].0, segs[i].1].iter().any(|p| [segs[j].0, segs[j].1].iter().any(|q| n2(s2(*p, *q)) < 0.3 * h && (order_of[i].abs_diff(order_of[j]) < 6 || joints.iter().any(|o| n2(s2(*o, *p)) < 0.3 * h))));
    let mut order: Vec<usize> = (0..segs.len()).collect();
    let lo = |s: &(P2, P2), k: usize| s.0[k].min(s.1[k]);
    let hi = |s: &(P2, P2), k: usize| s.0[k].max(s.1[k]);
    order.sort_by(|&i, &j| lo(&segs[i], 0).total_cmp(&lo(&segs[j], 0)));
    for (n, &i) in order.iter().enumerate() {
        let s = &segs[i];
        for &j in &order[n + 1..] {
            let t = &segs[j];
            if lo(t, 0) > hi(s, 0) + 0.02 * h {
                break;
            }
            if lo(t, 1) > hi(s, 1) + 0.02 * h || lo(s, 1) > hi(t, 1) + 0.02 * h {
                continue;
            }
            let near = |p: P2, q: P2| n2(s2(p, q)) < eps;
            if near(s.0, t.0) || near(s.0, t.1) || near(s.1, t.0) || near(s.1, t.1) {
                // neighbours: they must not fold back onto each other
                let (c, p, q) = if near(s.0, t.0) { (s.0, s.1, t.1) } else if near(s.0, t.1) { (s.0, s.1, t.0) } else if near(s.1, t.0) { (s.1, s.0, t.1) } else { (s.1, s.0, t.0) };
                let (p, q) = (s2(p, c), s2(q, c));
                if d2(p, q) > 0.0 && x2(p, q).abs() < 1e-3 * n2(p) * n2(q) {
                    return Some(c);
                }
                continue;
            }
            let (r, w) = (s2(s.1, s.0), s2(t.1, t.0));
            let side = |o: P2, d: P2, p: P2| x2(d, s2(p, o)) / n2(d).max(1e-30);
            let (a, b, c, d) = (side(s.0, r, t.0), side(s.0, r, t.1), side(t.0, w, s.0), side(t.0, w, s.1));
            let apart = |a: f64, b: f64| a > eps && b > eps || a < -eps && b < -eps;
            if !apart(a, b) && !apart(c, d) {
                return Some(s.0);
            }
            // a sliver of a gap is no gap either
            let gap = |p: P2, o: P2, d: P2| n2(s2(p, a2(o, d, (d2(s2(p, o), d) / d2(d, d).max(1e-30)).clamp(0.0, 1.0))));
            let least = gap(t.0, s.0, r).min(gap(t.1, s.0, r)).min(gap(s.0, t.0, w)).min(gap(s.1, t.0, w));
            if least < 0.02 * h && !close(i, j) {
                return Some(s.0);
            }
        }
    }
    None
}
