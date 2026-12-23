//! Finished voxels of any shape as a smooth closed solid: original flat faces and whole holes are exact,
//! the surface the optimiser made is smoothed and covered with as few triangles as it takes.

use crate::brep::{Brep, Curve, Edge, Face, Surface, turn};
use crate::geometry::{V3, add, cross, dot, norm, normalize, scale, sub};
use crate::outcome::{Cells, FREE, Geo, join_corners};
use anyhow::{Result, anyhow, bail};
use std::collections::{BTreeMap, HashMap, HashSet};

struct Skin {
    p: Vec<V3>,
    tris: Vec<[u32; 3]>,
    tag: Vec<u32>,
}

pub fn build(cells: Cells) -> Result<(Brep, Vec<String>)> {
    let mut solid = cells.solid.clone();
    let changed = join_corners(cells.dims, &mut solid, &cells.fill, &cells.drop)?;
    let mut cells = cells.with_solid(solid);
    let quads = cells.quads();
    let mut notes = vec![];
    if changed > 0 {
        notes.push(format!("{changed} elements were added to the STEP solid where the shape only touched itself at an edge or corner."));
    }
    let want = cells.solid.iter().filter(|s| **s).count() as f64 * cells.h.powi(3);
    // smooth and thinned out; if that crosses itself, only smooth; at worst as the elements are
    let mut why = anyhow!("");
    for (smooth, thin) in [(true, true), (true, false), (false, false)] {
        let r = (|| -> Result<Brep> {
            // where the surface runs into itself (a gap thinner than an element) it stays on the grid
            let mut held = HashSet::new();
            let mut s = surface(&cells, &quads, smooth, &held)?;
            for round in 0.. {
                let hit = crossings(&s, cells.h);
                if hit.is_empty() {
                    break;
                }
                let before = held.len();
                held.extend(hit);
                if !smooth || round > 15 || held.len() == before {
                    bail!("the surface crosses itself");
                }
                s = surface(&cells, &quads, smooth, &held)?;
            }
            if thin {
                thin_out(&mut s, &cells)?;
                if !crossings(&s, cells.h).is_empty() {
                    bail!("the surface crosses itself");
                }
            }
            let b = assemble(&s, &cells)?;
            b.shells()?;
            let got = b.volume();
            if (got / want - 1.0).abs() > 0.25 {
                bail!("the surface encloses {got:.0} mm³ instead of about {want:.0}");
            }
            Ok(b)
        })();
        match r {
            Ok(b) => {
                if !smooth {
                    notes.push(format!("The shape is too fine for its elements to be smoothed ({why:#}), so the STEP file follows the elements."));
                }
                return Ok((b, notes));
            }
            Err(e) => why = e,
        }
    }
    Err(why)
}

/// Triangles on the surfaces the quads lie on; what is free is smoothed within half an element.
fn surface(cells: &Cells, quads: &[(usize, u8, u32)], smooth: bool, held: &HashSet<u32>) -> Result<Skin> {
    let h = cells.h;
    let nd = cells.dims.map(|d| d + 1);
    let mut id: HashMap<usize, u32> = HashMap::new();
    let mut start: Vec<V3> = vec![];
    let mut tag: Vec<u32> = quads.iter().map(|q| if smooth { q.2 } else { FREE }).collect();
    let corners: Vec<[u32; 4]> = quads
        .iter()
        .map(|&(c, dir, _)| {
            let c = cells.cell(c);
            let (a, up) = ((dir / 2) as usize, dir % 2 == 1);
            let (b, d) = ((a + 1) % 3, (a + 2) % 3);
            let mut q = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(x, y)| {
                let mut n = c;
                n[a] += up as usize;
                n[b] += x;
                n[d] += y;
                *id.entry(n[0] + nd[0] * (n[1] + nd[1] * n[2])).or_insert_with(|| {
                    start.push(cells.node(n));
                    start.len() as u32 - 1
                })
            });
            if !up {
                q.swap(1, 3);
            }
            q
        })
        .collect();
    let nv = start.len();
    let mut around: Vec<Vec<u32>> = vec![vec![]; nv];
    for (qi, q) in corners.iter().enumerate() {
        q.iter().for_each(|&v| around[v as usize].push(qi as u32));
    }
    for &v in held {
        around[v as usize].iter().for_each(|&q| tag[q as usize] = FREE);
    }
    // where surfaces do not meet near a node (a step smaller than an element), the smaller one gives way
    let mut size: HashMap<u32, usize> = HashMap::new();
    tag.iter().for_each(|t| *size.entry(*t).or_default() += 1);
    let known = |tag: &[u32], v: usize| -> Vec<u32> {
        let mut t: Vec<u32> = around[v].iter().map(|&q| tag[q as usize]).filter(|t| *t != FREE).collect();
        t.sort_unstable();
        t.dedup();
        t
    };
    let mut p = start.clone();
    for round in 0.. {
        let mut bad = false;
        for v in 0..nv {
            let mut t = known(&tag, v);
            while !t.is_empty() {
                match cells.project_all(&t, start[v]) {
                    Some(q) if norm(sub(q, start[v])) < 1.5 * h => {
                        p[v] = q;
                        break;
                    }
                    _ => {
                        bad = true;
                        let i = (0..t.len()).min_by_key(|&i| size[&t[i]]).unwrap();
                        let gone = t.swap_remove(i);
                        around[v].iter().filter(|q| tag[**q as usize] == gone).copied().collect::<Vec<_>>().into_iter().for_each(|q| tag[q as usize] = FREE);
                    }
                }
            }
            if t.is_empty() {
                p[v] = start[v];
            }
        }
        // a face that folded over is not on that surface either
        for (q, c) in corners.iter().enumerate() {
            if tag[q] == FREE {
                continue;
            }
            let x = c.map(|v| p[v as usize]);
            let n = cross(sub(x[2], x[0]), sub(x[3], x[1]));
            let out = match cells.tags[tag[q] as usize].geo {
                Geo::Plane { n, .. } => n,
                Geo::Cylinder { o, axis, outward, .. } => {
                    let d = sub(scale(add(add(x[0], x[1]), add(x[2], x[3])), 0.25), o);
                    scale(normalize(sub(d, scale(axis, dot(d, axis)))), if outward { 1.0 } else { -1.0 })
                }
                Geo::Other { .. } => crate::mesh::dir_normal(quads[q].1),
            };
            if dot(n, out) < 1e-4 * h * h {
                // steps of a staircase may shrink to nothing on an oblique face; inside out is wrong
                if dot(n, out) < -1e-4 * h * h || matches!(cells.tags[tag[q] as usize].geo, Geo::Other { .. }) {
                    tag[q] = FREE;
                    bad = true;
                }
            }
        }
        if !bad {
            break;
        }
        if round > 20 {
            bail!("the original faces cannot be told apart at this element size");
        }
    }
    if smooth {
        relax(cells, &corners, &tag, &around, &start, held, &mut p);
    }
    let mut s = Skin { p, tris: vec![], tag: vec![] };
    for (q, c) in corners.iter().enumerate() {
        let x = c.map(|v| s.p[v as usize]);
        // the shorter diagonal, and never a fold
        let least = |a: [usize; 3], b: [usize; 3]| {
            let n = |t: [usize; 3]| cross(sub(x[t[1]], x[t[0]]), sub(x[t[2]], x[t[0]]));
            dot(n(a), n(b))
        };
        let (one, two) = (least([0, 1, 2], [0, 2, 3]), least([0, 1, 3], [1, 2, 3]));
        let first = if (one > 0.0) != (two > 0.0) { one > 0.0 } else { norm(sub(x[2], x[0])) <= norm(sub(x[3], x[1])) };
        for t in if first { [[0, 1, 2], [0, 2, 3]] } else { [[0, 1, 3], [1, 2, 3]] } {
            s.tris.push(t.map(|i| c[i]));
            s.tag.push(tag[q]);
        }
    }
    Ok(s)
}

/// Smoothing that does not shrink (Taubin): a step towards the neighbours and a longer one back.
fn relax(cells: &Cells, corners: &[[u32; 4]], tag: &[u32], around: &[Vec<u32>], start: &[V3], held: &HashSet<u32>, p: &mut [V3]) {
    let h = cells.h;
    let mut near: Vec<Vec<(u32, bool)>> = vec![vec![]; p.len()];
    let mut side: HashMap<(u32, u32), u32> = HashMap::new();
    for (q, c) in corners.iter().enumerate() {
        for i in 0..4 {
            let (a, b) = (c[i], c[(i + 1) % 4]);
            if let Some(t) = side.remove(&(b, a)) {
                near[a as usize].push((b, t != tag[q]));
                near[b as usize].push((a, t != tag[q]));
            } else {
                side.insert((a, b), tag[q]);
            }
        }
    }
    let moves: Vec<Option<(Vec<u32>, Vec<u32>)>> = (0..p.len())
        .map(|v| {
            let mut t: Vec<u32> = around[v].iter().map(|&q| tag[q as usize]).collect();
            t.sort_unstable();
            t.dedup();
            // only the free surface and its borders move
            if !t.contains(&FREE) || held.contains(&(v as u32)) {
                return None;
            }
            let border: Vec<u32> = near[v].iter().filter(|n| n.1).map(|n| n.0).collect();
            let known: Vec<u32> = t.into_iter().filter(|t| *t != FREE).collect();
            match (known.len(), border.len()) {
                (0, _) => Some((near[v].iter().map(|n| n.0).collect(), known)),
                (1, 2) => Some((border, known)),
                _ => None,
            }
        })
        .collect();
    for it in 0..30 {
        let w = if it % 2 == 0 { 0.5 } else { -0.52 };
        let old = p.to_vec();
        for (v, m) in moves.iter().enumerate() {
            let Some((nb, known)) = m else { continue };
            let mean = scale(nb.iter().fold([0.0; 3], |s, &n| add(s, old[n as usize])), 1.0 / nb.len() as f64);
            let mut q = add(old[v], scale(sub(mean, old[v]), w));
            for k in 0..3 {
                q[k] = q[k].clamp(start[v][k] - 0.49 * h, start[v][k] + 0.49 * h);
            }
            if let Some(q) = cells.project_all(known, q)
                && norm(sub(q, start[v])) < 1.5 * h
            {
                p[v] = q;
            }
        }
    }
}

fn normal(p: &[V3], t: &[u32; 3]) -> V3 {
    let x = t.map(|v| p[v as usize]);
    cross(sub(x[1], x[0]), sub(x[2], x[0]))
}

/// Sum of squared distances to planes, as a symmetric 4×4 form.
#[derive(Clone, Copy, Default)]
struct Quadric([f64; 10]);

impl Quadric {
    fn plane(n: V3, o: V3) -> Quadric {
        let d = -dot(n, o);
        Quadric([n[0] * n[0], n[0] * n[1], n[0] * n[2], n[0] * d, n[1] * n[1], n[1] * n[2], n[1] * d, n[2] * n[2], n[2] * d, d * d])
    }
    fn add(&mut self, o: &Quadric) {
        self.0.iter_mut().zip(o.0).for_each(|(a, b)| *a += b);
    }
    fn at(&self, p: V3) -> f64 {
        let q = &self.0;
        let [x, y, z] = p;
        q[0] * x * x + 2.0 * (q[1] * x * y + q[2] * x * z + q[3] * x + q[5] * y * z + q[6] * y + q[8] * z) + q[4] * y * y + q[7] * z * z + q[9]
    }
}

/// Collapse edges while the surface stays within a tenth of an element of where it was.
fn thin_out(s: &mut Skin, cells: &Cells) -> Result<()> {
    let h = cells.h;
    let most = (0.1 * h) * (0.1 * h);
    // whole round faces keep their vertices, so that they stay recognisable
    let r = regions(s, cells)?;
    let mut fixed = vec![false; s.p.len()];
    for (t, whole) in r.tris.iter().zip(&r.whole) {
        let tag = s.tag[t[0]];
        if whole.is_some() && !matches!(cells.tags[tag as usize].geo, Geo::Plane { .. }) {
            t.iter().flat_map(|&i| s.tris[i]).for_each(|v| fixed[v as usize] = true);
        }
    }
    // distances are taken from the middle of the grid, for the sake of rounding
    let mid = cells.node(cells.dims.map(|d| d / 2));
    s.p.iter_mut().for_each(|p| *p = sub(*p, mid));
    let nv = s.p.len();
    let mut star: Vec<Vec<u32>> = vec![vec![]; nv];
    let mut form = vec![Quadric::default(); nv];
    for (i, t) in s.tris.iter().enumerate() {
        let n = normal(&s.p, t);
        t.iter().for_each(|&v| star[v as usize].push(i as u32));
        if norm(n) > 1e-12 {
            let q = Quadric::plane(normalize(n), s.p[t[0] as usize]);
            t.iter().for_each(|&v| form[v as usize].add(&q));
        }
    }
    let mut dead = vec![false; s.tris.len()];
    // tags around a vertex, and its neighbours across a border between tags
    let look = |s: &Skin, star: &[Vec<u32>], v: u32| -> (Vec<u32>, Vec<u32>, Vec<u32>) {
        let mut tags: Vec<u32> = vec![];
        let mut link: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
        for &i in &star[v as usize] {
            let t = s.tag[i as usize];
            if !tags.contains(&t) {
                tags.push(t);
            }
            for &w in s.tris[i as usize].iter().filter(|w| **w != v) {
                link.entry(w).or_default().push(t);
            }
        }
        tags.sort_unstable();
        let border = link.iter().filter(|(_, t)| t.iter().any(|x| *x != t[0])).map(|(w, _)| *w).collect();
        (tags, link.into_keys().collect(), border)
    };
    // borders hold their course
    for v in 0..nv as u32 {
        let (_, _, border) = look(s, &star, v);
        for w in border {
            let d = sub(s.p[w as usize], s.p[v as usize]);
            for &i in &star[v as usize] {
                let t = s.tris[i as usize];
                let n = cross(d, normal(&s.p, &t));
                if t.contains(&w) && norm(n) > 1e-12 {
                    form[v as usize].add(&Quadric::plane(normalize(n), s.p[v as usize]));
                }
            }
        }
    }
    for _ in 0..40 {
        let mut todo: Vec<(f64, u32, u32)> = vec![];
        for v in 0..nv as u32 {
            if star[v as usize].is_empty() {
                continue;
            }
            let (tags, link, border) = look(s, &star, v);
            if fixed[v as usize] {
                continue;
            }
            let to = match (tags.len(), border.len()) {
                (1, _) => link,
                (2, 2) => border,
                _ => continue,
            };
            for w in to {
                let mut q = form[v as usize];
                q.add(&form[w as usize]);
                let e = q.at(s.p[w as usize]).max(0.0);
                if e <= most {
                    todo.push((e + 1e-9 * dot(sub(s.p[w as usize], s.p[v as usize]), sub(s.p[w as usize], s.p[v as usize])), v, w));
                }
            }
        }
        todo.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut touched = vec![false; nv];
        let mut done = 0;
        for (_, v, w) in todo {
            if touched[v as usize] || touched[w as usize] {
                continue;
            }
            let (tags, link, _) = look(s, &star, v);
            let (_, other, _) = look(s, &star, w);
            // the surface must stay one: exactly the two triangles on the edge go
            if link.iter().filter(|x| other.binary_search(x).is_ok()).count() != 2 || link.len() <= 3 {
                continue;
            }
            let fine = star[v as usize].iter().filter(|i| !s.tris[**i as usize].contains(&w)).all(|&i| {
                let t = s.tris[i as usize];
                let (a, b) = (normal(&s.p, &t), normal(&s.p, &t.map(|x| if x == v { w } else { x })));
                let x = t.map(|x| s.p[if x == v { w } else { x } as usize]);
                let long = (0..3).map(|k| norm(sub(x[k], x[(k + 1) % 3]))).fold(0.0, f64::max);
                let flat = tags.len() == 1 && tags[0] != FREE && matches!(cells.tags[tags[0] as usize].geo, Geo::Plane { .. });
                norm(b) > if flat { 1e-6 } else { 0.05 } * h * long && dot(a, b) > 0.5 * norm(a) * norm(b)
            });
            if !fine {
                continue;
            }
            for i in std::mem::take(&mut star[v as usize]) {
                let t = &mut s.tris[i as usize];
                if t.contains(&w) {
                    dead[i as usize] = true;
                    for &x in t.iter().filter(|x| **x != v) {
                        star[x as usize].retain(|j| *j != i);
                    }
                } else {
                    t.iter_mut().filter(|x| **x == v).for_each(|x| *x = w);
                    star[w as usize].push(i);
                }
            }
            let f = form[v as usize];
            form[w as usize].add(&f);
            link.iter().chain([&v, &w]).for_each(|&x| touched[x as usize] = true);
            done += 1;
        }
        if done == 0 {
            break;
        }
    }
    let keep: Vec<usize> = (0..dead.len()).filter(|&i| !dead[i]).collect();
    s.tris = keep.iter().map(|&i| s.tris[i]).collect();
    s.tag = keep.iter().map(|&i| s.tag[i]).collect();
    s.p.iter_mut().for_each(|p| *p = add(*p, mid));
    Ok(())
}

/// Corners of triangles that meet although they share no corner.
fn crossings(s: &Skin, h: f64) -> HashSet<u32> {
    let cell = 2.0 * h;
    let mut bins: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let bounds: Vec<(V3, V3)> = s
        .tris
        .iter()
        .map(|t| {
            let x = t.map(|v| s.p[v as usize]);
            (std::array::from_fn(|k| x[0][k].min(x[1][k]).min(x[2][k])), std::array::from_fn(|k| x[0][k].max(x[1][k]).max(x[2][k])))
        })
        .collect();
    for (i, (lo, hi)) in bounds.iter().enumerate() {
        let (a, b) = (lo.map(|v| (v / cell).floor() as i64), hi.map(|v| (v / cell).floor() as i64));
        for z in a[2]..=b[2] {
            for y in a[1]..=b[1] {
                for x in a[0]..=b[0] {
                    bins.entry([x, y, z]).or_default().push(i as u32);
                }
            }
        }
    }
    let pierces = |a: V3, b: V3, t: &[u32; 3]| -> bool {
        let x = t.map(|v| s.p[v as usize]);
        let (e, f, d) = (sub(x[1], x[0]), sub(x[2], x[0]), sub(b, a));
        let q = cross(d, f);
        let det = dot(e, q);
        if det.abs() < 1e-12 * h * h * h {
            return false;
        }
        let o = sub(a, x[0]);
        let u = dot(o, q) / det;
        let r = cross(o, e);
        let (v, w) = (dot(d, r) / det, dot(f, r) / det);
        u >= 0.0 && v >= 0.0 && u + v <= 1.0 && (0.0..=1.0).contains(&w)
    };
    use rayon::prelude::*;
    bins.par_iter()
        .flat_map_iter(|(_, l)| {
            let mut out = vec![];
            for (n, &i) in l.iter().enumerate() {
                for &j in &l[n + 1..] {
                    let (a, b) = (&s.tris[i as usize], &s.tris[j as usize]);
                    let (x, y) = (&bounds[i as usize], &bounds[j as usize]);
                    if (0..3).any(|k| x.0[k] > y.1[k] || y.0[k] > x.1[k]) || a.iter().any(|v| b.contains(v)) {
                        continue;
                    }
                    if (0..3).any(|k| pierces(s.p[a[k] as usize], s.p[a[(k + 1) % 3] as usize], b) || pierces(s.p[b[k] as usize], s.p[b[(k + 1) % 3] as usize], a)) {
                        out.extend(a.iter().chain(b).copied());
                    }
                }
            }
            out
        })
        .collect()
}

/// Connected triangles with one tag, and the outlines of those that can be one face of the solid.
struct Regions {
    half: HashMap<(u32, u32), usize>,
    of: Vec<usize>,
    tris: Vec<Vec<usize>>,
    whole: Vec<Option<Vec<Vec<u32>>>>,
}

fn regions(s: &Skin, cells: &Cells) -> Result<Regions> {
    let mut half: HashMap<(u32, u32), usize> = HashMap::new();
    for (i, t) in s.tris.iter().enumerate() {
        for k in 0..3 {
            if half.insert((t[k], t[(k + 1) % 3]), i).is_some() {
                bail!("the surface is not that of a solid");
            }
        }
    }
    let twin = |a: u32, b: u32| half.get(&(b, a)).copied().ok_or_else(|| anyhow!("the surface is not closed"));
    // connected triangles with one tag
    let mut region = vec![usize::MAX; s.tris.len()];
    let mut regions: Vec<Vec<usize>> = vec![];
    for i in 0..s.tris.len() {
        if region[i] != usize::MAX {
            continue;
        }
        let r = regions.len();
        regions.push(vec![]);
        region[i] = r;
        let mut todo = vec![i];
        while let Some(j) = todo.pop() {
            regions[r].push(j);
            if s.tag[i] == FREE {
                continue;
            }
            let t = s.tris[j];
            for k in 0..3 {
                let o = twin(t[k], t[(k + 1) % 3])?;
                if region[o] == usize::MAX && s.tag[o] == s.tag[i] {
                    region[o] = r;
                    todo.push(o);
                }
            }
        }
    }
    // outlines of a region, each a closed run of vertices
    let outline = |region: &[usize], r: usize, tris: &[usize]| -> Result<Vec<Vec<u32>>> {
        let mut edges: Vec<(u32, u32)> = vec![];
        for &i in tris {
            let t = s.tris[i];
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if region[twin(a, b)?] != r {
                    edges.push((a, b));
                }
            }
        }
        let mut left: HashSet<(u32, u32)> = edges.iter().copied().collect();
        let mut loops = vec![];
        for e in edges {
            if !left.remove(&e) {
                continue;
            }
            let (first, mut a, mut b) = (e.0, e.0, e.1);
            let mut l = vec![first];
            while b != first {
                l.push(b);
                // turn about b inside the region until its border comes
                let mut i = half[&(a, b)];
                let next = loop {
                    let t = s.tris[i];
                    let c = t[(t.iter().position(|v| *v == b).unwrap() + 1) % 3];
                    let o = twin(b, c)?;
                    if region[o] != r {
                        break c;
                    }
                    i = o;
                };
                if !left.remove(&(b, next)) {
                    bail!("the outline of a face is open");
                }
                (a, b) = (b, next);
            }
            loops.push(l);
        }
        Ok(loops)
    };
    // round faces: those bounded by circles and straight lines stay whole, the others become triangles
    let is_plane = |r: usize| match regions[r].first().map(|&i| s.tag[i]) {
        Some(t) if t != FREE => match cells.tags[t as usize].geo {
            Geo::Plane { n, .. } => Some(n),
            _ => None,
        },
        _ => None,
    };
    let mut whole: Vec<Option<Vec<Vec<u32>>>> = vec![None; regions.len()];
    for r in 0..regions.len() {
        let t = s.tag[regions[r][0]];
        if t == FREE {
            continue;
        }
        let loops = outline(&region, r, &regions[r])?;
        match cells.tags[t as usize].geo {
            Geo::Plane { .. } => whole[r] = Some(loops),
            Geo::Cylinder { axis, .. } => {
                let mut kinds: Vec<Vec<(usize, bool)>> = vec![];
                let ok = loops.iter().all(|l| {
                    let mut k = vec![];
                    let ok = (0..l.len()).all(|i| {
                        let o = region[half[&(l[(i + 1) % l.len()], l[i])]];
                        let Some(n) = is_plane(o) else { return false };
                        let c = dot(n, axis).abs();
                        k.push((o, c > 0.5));
                        c > 1.0 - 1e-9 || c < 1e-9
                    });
                    kinds.push(k);
                    ok
                });
                let ring = |k: &[(usize, bool)]| k.iter().all(|x| *x == k[0]) && k[0].1;
                let full = ok && loops.len() == 2 && kinds.iter().all(|k| ring(k));
                // arc, line, arc, line
                let part = ok && loops.len() == 1 && {
                    let k = &kinds[0];
                    let turns: Vec<usize> = (0..k.len()).filter(|&i| k[i] != k[(i + 1) % k.len()]).collect();
                    turns.len() == 4 && (0..4).all(|i| k[turns[i]].1 != k[turns[(i + 1) % 4]].1)
                };
                if ok && (full || part) {
                    whole[r] = Some(loops);
                }
            }
            Geo::Other { .. } => {}
        }
    }
    Ok(Regions { half, of: region, tris: regions, whole })
}

/// One face per flat original face and per whole round one, one per triangle elsewhere.
fn assemble(s: &Skin, cells: &Cells) -> Result<Brep> {
    let Regions { half, of: region, tris: regions, whole } = regions(s, cells)?;
    // final faces
    let mut face = region.clone();
    let mut n_faces = regions.len();
    for r in 0..regions.len() {
        if whole[r].is_none() {
            for &i in &regions[r] {
                face[i] = n_faces;
                n_faces += 1;
            }
        }
    }
    // a vertex is a corner unless just two faces meet there
    let mut meets: Vec<Vec<usize>> = vec![vec![]; s.p.len()];
    for (i, t) in s.tris.iter().enumerate() {
        for &v in t {
            if !meets[v as usize].contains(&face[i]) {
                meets[v as usize].push(face[i]);
            }
        }
    }
    let kind = |f: usize| -> Option<Geo> {
        let r = whole.get(f)?.as_ref().map(|_| f)?;
        Some(cells.tags[s.tag[regions[r][0]] as usize].geo.clone())
    };
    let mut b = Brep::default();
    let mut vert: HashMap<u32, usize> = HashMap::new();
    let mut vid = |b: &mut Brep, v: u32| {
        *vert.entry(v).or_insert_with(|| {
            b.verts.push(s.p[v as usize]);
            b.verts.len() - 1
        })
    };
    // an edge by its first and second vertex, as run through by the face on its left
    let mut edge: HashMap<(u32, u32), (usize, bool)> = HashMap::new();
    let mut seams: HashMap<u32, usize> = HashMap::new();
    let mut run = |b: &mut Brep, l: &[u32], f: usize| -> Result<Vec<(usize, bool)>> {
        let n = l.len();
        let other = |i: usize| face[half[&(l[(i + 1) % n], l[i])]];
        let corner = |i: usize| other((i + n - 1) % n) != other(i) || meets[l[i] as usize].len() != 2;
        // both faces must split a closed ring at the same vertex
        let first = (0..n).find(|&i| corner(i)).unwrap_or_else(|| (0..n).min_by_key(|&i| l[i]).unwrap());
        let mut out = vec![];
        let mut i = first;
        loop {
            let from = i;
            let mut mids = vec![];
            loop {
                i = (i + 1) % n;
                if i == first || corner(i) {
                    break;
                }
                mids.push(l[i]);
            }
            let (x, y) = (l[from], l[i]);
            let second = l[(from + 1) % n];
            let before = l[(i + n - 1) % n];
            if let Some(&(e, _)) = edge.get(&(y, before)) {
                out.push((e, false));
            } else {
                let curve = match (kind(f), kind(other(from))) {
                    (Some(Geo::Cylinder { o, axis, radius, .. }), Some(Geo::Plane { n, .. })) | (Some(Geo::Plane { n, .. }), Some(Geo::Cylinder { o, axis, radius, .. })) if dot(n, axis).abs() > 0.5 => {
                        let center = add(o, scale(axis, dot(sub(s.p[x as usize], o), axis)));
                        // which way round: by the run's own vertices
                        let mut all = vec![x];
                        all.extend(&mids);
                        all.push(y);
                        let t: f64 = all.windows(2).map(|w| {
                            let (p, q) = (sub(s.p[w[0] as usize], center), sub(s.p[w[1] as usize], center));
                            dot(axis, cross(p, q)).atan2(dot(p, q))
                        }).sum();
                        Curve::Circle { center, axis: if t > 0.0 { axis } else { scale(axis, -1.0) }, radius }
                    }
                    _ => {
                        let (p, q) = (s.p[x as usize], s.p[y as usize]);
                        let d = sub(q, p);
                        if x == y || mids.iter().any(|m| norm(cross(sub(s.p[*m as usize], p), d)) > 1e-5 * cells.h * norm(d)) {
                            bail!("two faces meet along a line that is not straight");
                        }
                        Curve::Line
                    }
                };
                let (a, c) = (vid(b, x), vid(b, y));
                b.edges.push(Edge { a, b: c, curve });
                edge.insert((x, second), (b.edges.len() - 1, true));
                out.push((b.edges.len() - 1, true));
            }
            if i == first {
                return Ok(out);
            }
        }
    };
    for r in 0..regions.len() {
        let t = s.tag[regions[r][0]];
        let name = if t == FREE { "free".to_string() } else { cells.tags[t as usize].name.clone() };
        let Some(ls) = &whole[r] else {
            for &i in &regions[r] {
                let t = &s.tris[i];
                let n = normal(&s.p, t);
                if norm(n) < 1e-9 * cells.h * cells.h {
                    bail!("a triangle has no area");
                }
                let l = run(&mut b, t, face[i])?;
                b.faces.push(Face { name: name.clone(), surface: Surface::Plane { o: s.p[t[0] as usize], n: normalize(n) }, loops: vec![l] });
            }
            continue;
        };
        let mut loops = ls.iter().map(|l| run(&mut b, l, r)).collect::<Result<Vec<_>>>()?;
        let surface = match cells.tags[t as usize].geo {
            Geo::Plane { o, n } => Surface::Plane { o, n },
            Geo::Cylinder { o, axis, radius, outward } => {
                let along = |b: &Brep, e: usize| dot(sub(b.verts[b.edges[e].a], o), axis);
                if loops.len() == 2 {
                    // two rings: a seam joins them into one outline
                    if loops.iter().any(|l| l.len() != 1) {
                        bail!("a round face has a broken rim");
                    }
                    if along(&b, loops[0][0].0) > along(&b, loops[1][0].0) {
                        loops.swap(0, 1);
                    }
                    let (low, high) = (loops[0][0], loops[1][0]);
                    let (lo, hi) = (along(&b, low.0), along(&b, high.0));
                    let foot = b.verts[b.edges[low.0].a];
                    // both rims start on the seam
                    let top = b.edges[high.0].a;
                    b.verts[top] = add(foot, scale(axis, hi - lo));
                    b.edges.push(Edge { a: b.edges[low.0].a, b: top, curve: Curve::Line });
                    let seam = b.edges.len() - 1;
                    seams.insert(r as u32, seam);
                    // seen from outside the solid the lower rim runs with the axis on its left
                    let l = vec![low, (seam, true), high, (seam, false)];
                    let base = add(o, scale(axis, lo));
                    loops = vec![l];
                    Surface::Cylinder { o: base, axis, radius, outward, from: normalize(sub(foot, base)), turn: std::f64::consts::TAU, height: hi - lo }
                } else {
                    let arcs: Vec<(usize, bool)> = loops[0].iter().copied().filter(|(e, _)| matches!(b.edges[*e].curve, Curve::Circle { .. })).collect();
                    let (Some(&low), Some(hi)) = (arcs.iter().min_by(|x, y| along(&b, x.0).total_cmp(&along(&b, y.0))), arcs.iter().map(|x| along(&b, x.0)).reduce(f64::max)) else { bail!("a round face has no rim") };
                    let lo = along(&b, low.0);
                    let base = add(o, scale(axis, lo));
                    let e = b.edges[low.0];
                    let Curve::Circle { axis: way, .. } = e.curve else { unreachable!() };
                    let (p, q) = if dot(way, axis) > 0.0 { (e.a, e.b) } else { (e.b, e.a) };
                    let from = normalize(sub(b.verts[p], base));
                    Surface::Cylinder { o: base, axis, radius, outward, from, turn: turn(axis, from, sub(b.verts[q], base)), height: hi - lo }
                }
            }
            Geo::Other { .. } => unreachable!("only planes and cylinders stay whole"),
        };
        b.faces.push(Face { name, surface, loops });
    }
    Ok(b)
}
