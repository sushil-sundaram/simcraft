//! From a lattice layout to triangles: skin, gyroid walls, solid regions and drilled openings are one field,
//! positive in material, cut by marching tetrahedra, which always gives a closed surface.

use crate::design::{Rules, Space};
use crate::fem;
use crate::geometry::{V3, add, closest_point_triangle, dot, norm, scale, sub};
use crate::lattice::{Layout, Spec, level};
use crate::mesh::Mesh;
use crate::model::Model;
use crate::step::StepData;
use anyhow::{Context, Result, anyhow, bail};
use rayon::prelude::*;
use std::f64::consts::PI;
use std::io::Write;

/// The surface of the part as drawn, less what keep-outs empty.
pub struct Outer {
    parts: Vec<StepData>,
    pub area: f64,
    pub volume: f64,
    lo: V3,
    hi: V3,
}

struct Nearest {
    d: f64,
    part: usize,
    tri: usize,
}

impl Outer {
    pub fn new(model: &Model, mesh: &Mesh, space: &Space, rules: &Rules) -> Result<Outer> {
        let dense: Vec<bool> = space.void.iter().map(|v| !v).collect();
        // the CAD export already finds exact faces; its file is read back for the triangles
        let (b, ..) = crate::outcome::solid(model, mesh, space, rules, &dense).context("the outer surface could not be built")?;
        static COUNT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let tmp = std::env::temp_dir().join(format!("simcraft-outer-{}-{}.step", std::process::id(), COUNT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)));
        let path = tmp.to_string_lossy().to_string();
        let parts = b.write_step("outer", &path).and_then(|_| crate::step::load_step_bodies(&path, 1.0, [0.0; 3], None));
        let _ = std::fs::remove_file(&tmp);
        let parts = parts.context("the outer surface could not be read back")?;
        let (mut area, mut volume, mut lo, mut hi) = (0.0, 0.0, [f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in &parts {
            volume += p.volume_mm3;
            area += p.mesh.tris.iter().map(|t| 0.5 * norm(crate::geometry::cross(sub(t[1], t[0]), sub(t[2], t[0])))).sum::<f64>();
            for k in 0..3 {
                lo[k] = lo[k].min(p.mesh.min[k]);
                hi[k] = hi[k].max(p.mesh.max[k]);
            }
        }
        if (volume / b.volume() - 1.0).abs() > 0.02 {
            bail!("the outer surface could not be read back: {volume:.0} mm³ instead of {:.0}", b.volume());
        }
        Ok(Outer { parts, area, volume, lo, hi })
    }

    fn nearest(&self, p: V3) -> Nearest {
        let mut best = Nearest { d: f64::INFINITY, part: 0, tri: 0 };
        for (i, s) in self.parts.iter().enumerate() {
            s.mesh.visit_closest(p, |t, limit| {
                *limit = limit.min(best.d);
                let v = sub(p, closest_point_triangle(p, &s.mesh.tris[t]));
                let d = dot(v, v);
                if d < *limit {
                    *limit = d;
                    best = Nearest { d, part: i, tri: t };
                }
            });
        }
        best.d = best.d.sqrt();
        best
    }
    fn inside(&self, p: V3) -> bool {
        self.parts.iter().any(|s| s.mesh.x_crossings(p[1], p[2]).iter().filter(|x| **x < p[0]).count() % 2 == 1)
    }
    /// Distance to the surface, positive inside.
    pub fn depth(&self, p: V3) -> f64 {
        let d = self.nearest(p).d;
        if self.inside(p) { d } else { -d }
    }
    /// Closest point of the exact surface behind the triangles, and the outward normal there.
    fn on_surface(&self, p: V3) -> Option<(V3, V3)> {
        let n = self.nearest(p);
        let s = &self.parts[n.part];
        Some((s.project(s.mesh.segment[n.tri] as usize, p)?, s.mesh.normals[n.tri]))
    }
}

/// Most triangles a file may get.
const MOST: f64 = 5e6;
/// Most sampling points: each takes about 9 bytes.
const POINTS: f64 = 3e8;

/// Sampling of the field.
pub struct Fine {
    step: f64,
}

impl Fine {
    fn step_of(spec: &Spec, cell: f64) -> f64 {
        (cell / 16.0).min(spec.min_wall / 1.6).min(spec.skin / 2.0)
    }
    /// Triangles that `core` mm³ of lattice and the skins need.
    fn triangles(spec: &Spec, cell: f64, outer: &Outer, core: f64) -> f64 {
        // a gyroid has 3.09 cell² of middle surface per cell, and two sides
        let area = 6.18 / cell * core + 2.0 * outer.area;
        PER_AREA * area / Self::step_of(spec, cell).powi(2)
    }
    pub fn new(spec: &Spec, outer: &Outer, core: f64) -> Result<Fine> {
        let n = Self::triangles(spec, spec.cell, outer, core);
        if n > MOST {
            let fits = (1..200).map(|i| spec.cell * (1.0 + 0.05 * i as f64)).find(|c| Self::triangles(spec, *c, outer, core) <= MOST);
            bail!(
                "this lattice would need about {:.0} million triangles, more than the {:.0} million a slicer can be expected to take. {}",
                n / 1e6,
                MOST / 1e6,
                match fits {
                    Some(c) => format!("Cells of {c:.1} mm fit."),
                    None => "Use thicker walls and skin with larger cells, or a smaller part.".into(),
                }
            );
        }
        // a wide but mostly empty part
        let step = Self::step_of(spec, spec.cell);
        let points: f64 = (0..3).map(|k| (outer.hi[k] - outer.lo[k]) / step + 3.0).product();
        if points > POINTS {
            bail!("sampling this part every {step:.2} mm would take {:.0} million points, more than the {:.0} million that fit in memory: use larger cells with thicker walls and skin, or a smaller part", points / 1e6, POINTS / 1e6);
        }
        Ok(Fine { step })
    }
}

/// Triangles left per surface area and squared step (measured 1.4 to 1.9).
const PER_AREA: f64 = 2.0;

struct Drill {
    /// Where the axis enters, and its direction into the part.
    at: V3,
    dir: V3,
    radius: f64,
    depth: f64,
}

/// The field of one layout.
struct Field<'a> {
    mesh: &'a Mesh,
    lay: &'a Layout,
    outer: &'a Outer,
    grid: Vec<u32>,
    skin: f64,
    cell: f64,
    drills: Vec<Drill>,
}

impl Field<'_> {
    fn element(&self, c: [i64; 3]) -> Option<usize> {
        let d = self.mesh.dims;
        if (0..3).any(|k| c[k] < 0 || c[k] >= d[k] as i64) {
            return None;
        }
        let e = self.grid[c[0] as usize + d[0] * (c[1] as usize + d[1] * c[2] as usize)];
        (e != u32::MAX).then_some(e as usize)
    }
    fn gyroid(&self, p: V3) -> f64 {
        let (s, c): (V3, V3) = {
            let a = p.map(|v| (v * 2.0 * PI / self.cell).sin_cos());
            (a.map(|v| v.0), a.map(|v| v.1))
        };
        s[0] * c[1] + s[1] * c[2] + s[2] * c[0]
    }
    /// Density of the lattice at a point: between the middles of the elements around that hold some.
    fn density(&self, p: V3) -> Option<f64> {
        let h = self.mesh.h;
        let q: V3 = std::array::from_fn(|k| (p[k] - self.mesh.origin[k]) / h - 0.5);
        let c = q.map(|v| v.floor());
        let (mut sum, mut all) = (0.0, 0.0);
        for i in 0..8 {
            let o = [i & 1, i >> 1 & 1, i >> 2 & 1];
            if let Some(e) = self.element(std::array::from_fn(|k| c[k] as i64 + o[k]))
                && self.lay.has_lattice(e)
            {
                let w: f64 = (0..3).map(|k| if o[k] == 1 { q[k] - c[k] } else { 1.0 - q[k] + c[k] }).product();
                sum += w * self.lay.rho[e];
                all += w;
            }
        }
        (all > 1e-9).then_some(sum / all)
    }
    /// How deep a point lies in elements that are solid all through (negative outside them).
    fn solid(&self, p: V3) -> f64 {
        let h = self.mesh.h;
        // boxes overlap by a hair, so that no gap opens between neighbours
        let hair = 0.01 * h;
        let c: [i64; 3] = std::array::from_fn(|k| ((p[k] - self.mesh.origin[k]) / h).floor() as i64);
        let mut best = -h;
        for i in 0..27i64 {
            let q = [c[0] + i % 3 - 1, c[1] + i / 3 % 3 - 1, c[2] + i / 9 - 1];
            if self.element(q).is_some_and(|e| self.lay.share[e] >= 1.0) {
                let far = (0..3).map(|k| (p[k] - self.mesh.origin[k] - (q[k] as f64 + 0.5) * h).abs()).fold(0.0, f64::max);
                best = best.max(0.5 * h + hair - far);
            }
        }
        best
    }
    /// Positive in material [mm, roughly the distance to the surface].
    fn at(&self, p: V3) -> f64 {
        let d = self.outer.depth(p);
        if d <= 0.0 {
            return d.min(-1e-9);
        }
        let mut wall = self.skin - d;
        if wall < d {
            wall = wall.max(self.solid(p));
            if let Some(r) = self.density(p) {
                wall = wall.max((level(r) - self.gyroid(p).abs()) * self.cell / (2.0 * PI * 3f64.sqrt()));
            }
        }
        let mut f = d.min(wall);
        for b in &self.drills {
            let v = sub(p, b.at);
            let along = dot(v, b.dir);
            let off = norm(sub(v, scale(b.dir, along))) - b.radius;
            f = f.min(off.max(along - b.depth));
        }
        f
    }
}

/// One drilled hole per face, where it reaches both channel systems of the gyroid best.
fn drills(f: &Field, spec: &Spec) -> Result<Vec<Drill>> {
    let Some(o) = &spec.openings else { return Ok(vec![]) };
    let radius = 0.5 * o.diameter;
    let depth = spec.skin + 0.75 * spec.cell;
    let mut out: Vec<Drill> = vec![];
    for name in &o.faces {
        let quads = f.mesh.resolve_faces(std::slice::from_ref(name))?;
        let best = quads
            .par_iter()
            .filter_map(|&q| {
                let n = f.mesh.faces[q as usize].nodes.map(|n| f.mesh.nodes[n as usize]);
                let (at, out) = f.outer.on_surface(scale(add(add(n[0], n[1]), add(n[2], n[3])), 0.25))?;
                let dir = scale(out, -1.0);
                let u = crate::brep::across(dir);
                let v = crate::geometry::cross(dir, u);
                let ring = |r: f64, a: f64, z: f64| add(add(at, scale(dir, z)), add(scale(u, r * a.cos()), scale(v, r * a.sin())));
                // away from the borders of the face, and out through no other
                let turns = || (0..8).map(|i| i as f64 * PI / 4.0);
                if turns().any(|a| f.outer.depth(ring(radius + spec.skin, a, 0.0)).abs() > 0.3 * radius) || turns().any(|a| f.outer.depth(ring(radius, a, depth)) < spec.skin) {
                    return None;
                }
                let mut open = [0usize; 2];
                for k in 0..8 {
                    let z = spec.skin + (k as f64 + 0.5) / 8.0 * (depth - spec.skin);
                    for r in [0.0, 0.5 * radius, 0.95 * radius] {
                        for a in turns() {
                            let p = ring(r, a, z);
                            if f.solid(p) > 0.0 {
                                return None;
                            }
                            let g = f.gyroid(p);
                            if g.abs() > level(f.density(p)?) {
                                open[(g > 0.0) as usize] += 1;
                            }
                        }
                    }
                }
                let score = open[0].min(open[1]);
                (score > 0).then_some((score, std::cmp::Reverse(q), at, dir))
            })
            .max_by_key(|b| (b.0, b.1))
            .ok_or_else(|| anyhow!("no {} mm opening fits on {name}: it needs a place away from the face's border and from solid regions, with lattice behind it", o.diameter))?;
        out.push(Drill { at: best.2, dir: best.3, radius, depth });
    }
    Ok(out)
}

/// The lattice as triangles.
pub struct Drawn {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    pub volume: f64,
    /// Empty space inside that no opening reaches.
    pub trapped_mm3: f64,
    pub notes: Vec<String>,
    picture: (usize, usize, Vec<u8>),
}

/// The seven edges a grid point owns: to the points one step further along any mix of axes.
const EDGES: u8 = 7;

/// Connected groups of grid points of one sign: (group per point, points per group).
fn groups(n: [usize; 3], pos: &[bool]) -> (Vec<u32>, Vec<usize>) {
    let id = |c: [usize; 3]| c[0] + n[0] * (c[1] + n[1] * c[2]);
    let mut group = vec![u32::MAX; pos.len()];
    let mut size = vec![];
    let mut stack = vec![];
    for s in 0..pos.len() {
        if group[s] != u32::MAX {
            continue;
        }
        let g = size.len() as u32;
        size.push(0);
        group[s] = g;
        stack.push(s);
        while let Some(i) = stack.pop() {
            size[g as usize] += 1;
            let c = [i % n[0], i / n[0] % n[1], i / n[0] / n[1]];
            for m in 1..=EDGES as usize {
                for up in [true, false] {
                    let q: [usize; 3] = std::array::from_fn(|k| if m >> k & 1 == 0 { c[k] } else if up { c[k] + 1 } else { c[k].wrapping_sub(1) });
                    if (0..3).all(|k| q[k] < n[k]) {
                        let j = id(q);
                        if group[j] == u32::MAX && pos[j] == pos[s] {
                            group[j] = g;
                            stack.push(j);
                        }
                    }
                }
            }
        }
    }
    (group, size)
}

pub fn draw(mesh: &Mesh, lay: &Layout, spec: &Spec, outer: &Outer, fine: &Fine, prog: fem::Prog) -> Result<Drawn> {
    let mut grid = vec![u32::MAX; mesh.dims.iter().product()];
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        grid[c[0] as usize + mesh.dims[0] * (c[1] as usize + mesh.dims[1] * c[2] as usize)] = e as u32;
    }
    let mut f = Field { mesh, lay, outer, grid, skin: spec.skin, cell: spec.cell, drills: vec![] };
    f.drills = drills(&f, spec)?;
    let s = fine.step;
    // uneven offsets keep grid points off the faces of the part
    let o: V3 = std::array::from_fn(|k| outer.lo[k] - [1.317, 1.4371, 1.2718][k] * s);
    let n: [usize; 3] = std::array::from_fn(|k| ((outer.hi[k] - o[k]) / s).ceil() as usize + 2);
    let point = |i: usize| -> V3 { [o[0] + (i % n[0]) as f64 * s, o[1] + (i / n[0] % n[1]) as f64 * s, o[2] + (i / n[0] / n[1]) as f64 * s] };
    let layer = n[0] * n[1];
    let mut pos: Vec<bool> = Vec::with_capacity(layer * n[2]);
    for z in 0..n[2] {
        pos.par_extend((z * layer..(z + 1) * layer).into_par_iter().map(|i| f.at(point(i)) > 0.0));
        if z % 8 == 0 {
            prog.report(0.8 + 0.1 * z as f64 / n[2] as f64, "drawing the lattice")?;
        }
    }

    // loose bits go, tiny closed pockets fill up
    let (group, size) = groups(n, &pos);
    let point_mm3 = s.powi(3);
    let kept: usize = pos.iter().filter(|p| **p).count();
    let mut sign = vec![None; size.len()];
    let mut seen = vec![false; size.len()];
    let (mut trapped, mut loose, mut filled) = (0.0, 0, 0);
    for (i, &g) in group.iter().enumerate() {
        let g = g as usize;
        if std::mem::replace(&mut seen[g], true) || g == 0 {
            continue;
        }
        let v = size[g] as f64 * point_mm3;
        if pos[i] {
            if size[g] * 100 < kept {
                sign[g] = Some(false);
                loose += 1;
            }
        } else if v < 0.05 * spec.cell.powi(3) {
            sign[g] = Some(true);
            filled += 1;
        } else {
            trapped += v;
        }
    }
    for (p, g) in pos.iter_mut().zip(&group) {
        if let Some(v) = sign[*g as usize] {
            *p = v;
        }
    }
    let mut notes = vec![];
    if loose + filled > 0 {
        let what: Vec<String> = [(loose, "loose bits left out"), (filled, "tiny closed pockets filled")].iter().filter(|w| w.0 > 0).map(|w| format!("{} {}", w.0, w.1)).collect();
        notes.push(format!("Where the skin cuts the lattice: {}.", what.join(", ")));
    }

    // one vertex on every grid edge between material and empty space
    let step = |m: usize| (m & 1) + n[0] * (m >> 1 & 1) + layer * (m >> 2 & 1);
    let mask: Vec<u8> = (0..pos.len())
        .into_par_iter()
        .map(|i| {
            let c = [i % n[0], i / n[0] % n[1], i / layer];
            (1..=EDGES as usize).filter(|&m| (0..3).all(|k| m >> k & 1 == 0 || c[k] + 1 < n[k]) && pos[i] != pos[i + step(m)]).fold(0, |b, m| b | 1 << (m - 1))
        })
        .collect();
    let mut base = Vec::with_capacity(mask.len());
    let mut edges = vec![];
    for (i, m) in mask.iter().enumerate() {
        base.push(edges.len() as u32);
        edges.extend((1..=EDGES).filter(|b| m >> (b - 1) & 1 == 1).map(|b| (i as u32, b)));
    }
    if edges.is_empty() {
        bail!("nothing is left of the part");
    }
    prog.report(0.9, "drawing the lattice")?;
    let (mut verts, mut fixed): (Vec<V3>, Vec<bool>) = edges
        .par_iter()
        .map(|&(i, m)| {
            let (i, j) = (i as usize, i as usize + step(m as usize));
            let (a, b) = if pos[i] { (point(i), point(j)) } else { (point(j), point(i)) };
            // from material (0) to empty (1); false position with halving
            let on = |t: f64| add(a, scale(sub(b, a), t));
            let (mut t0, mut t1, mut f0, mut f1) = (0.0, 1.0, f.at(a).max(1e-9), f.at(b).min(-1e-9));
            for _ in 0..14 {
                let t: f64 = (t0 * f1 - t1 * f0) / (f1 - f0);
                let v = f.at(on(t));
                if v.abs() < 1e-7 {
                    (t0, t1) = (t, t);
                    break;
                }
                if v > 0.0 {
                    (t0, f0) = (t, v);
                    f1 *= 0.5;
                } else {
                    (t1, f1) = (t, v);
                    f0 *= 0.5;
                }
            }
            let p = on((0.5 * (t0 + t1)).clamp(1e-3, 1.0 - 1e-3));
            // triangles stand for curved faces: move onto the face itself
            if outer.nearest(p).d < 1e-3 * s
                && let Some((q, _)) = outer.on_surface(p)
                && norm(sub(p, q)) < 0.25 * s
            {
                return (q, true);
            }
            (p, false)
        })
        .unzip();
    let vertex = |i: usize, j: usize, m: usize| -> u32 {
        let (i, m) = if i < j { (i, m) } else { (j, m) };
        base[i] + (mask[i] & ((1 << (m - 1)) - 1)).count_ones()
    };
    // six tetrahedra around the diagonal of every grid cube
    const PATHS: [[usize; 4]; 6] = [[0, 1, 3, 7], [0, 1, 5, 7], [0, 2, 3, 7], [0, 2, 6, 7], [0, 4, 5, 7], [0, 4, 6, 7]];
    let corner = |m: usize| -> V3 { [(m & 1) as f64, (m >> 1 & 1) as f64, (m >> 2 & 1) as f64] };
    let mut tris: Vec<[u32; 3]> = (0..pos.len())
        .into_par_iter()
        .filter(|&i| i % n[0] + 1 < n[0] && i / n[0] % n[1] + 1 < n[1] && i / layer + 1 < n[2])
        .flat_map_iter(|i| {
            let mut out = vec![];
            let first = pos[i];
            if (1..8).all(|m| pos[i + step(m)] == first) {
                return out;
            }
            for t in PATHS {
                let (full, empty): (Vec<usize>, Vec<usize>) = t.iter().partition(|&&m| pos[i + step(m)]);
                if full.is_empty() || empty.is_empty() {
                    continue;
                }
                let mean = |v: &[usize]| scale(v.iter().fold([0.0; 3], |a, &m| add(a, corner(m))), 1.0 / v.len() as f64);
                let away = sub(mean(&empty), mean(&full));
                // corners as (material, empty) pairs, in order around the cut
                let ring: Vec<(usize, usize)> = match (full.len(), empty.len()) {
                    (1, _) => empty.iter().map(|&e| (full[0], e)).collect(),
                    (_, 1) => full.iter().map(|&f| (f, empty[0])).collect(),
                    _ => vec![(full[0], empty[0]), (full[0], empty[1]), (full[1], empty[1]), (full[1], empty[0])],
                };
                let mid: Vec<V3> = ring.iter().map(|&(a, b)| scale(add(corner(a), corner(b)), 0.5)).collect();
                let turned = dot(crate::geometry::cross(sub(mid[1], mid[0]), sub(mid[2], mid[0])), away) < 0.0;
                let id: Vec<u32> = ring.iter().map(|&(a, b)| vertex(i + step(a), i + step(b), a ^ b)).collect();
                for k in 1..id.len() - 1 {
                    out.push(if turned { [id[0], id[k + 1], id[k]] } else { [id[0], id[k], id[k + 1]] });
                }
            }
            out
        })
        .collect();
    prog.report(0.95, "making the file smaller")?;
    thin_out(&mut verts, &mut tris, &mut fixed, s);
    let volume = tris.par_iter().map(|t| dot(verts[t[0] as usize], crate::geometry::cross(verts[t[1] as usize], verts[t[2] as usize])) / 6.0).sum();
    Ok(Drawn { verts, tris, volume, trapped_mm3: trapped, notes, picture: picture(&f) })
}

/// Join points along short edges, and along longer ones where the surface is flat, so that the file gets smaller.
/// The surface stays closed: an edge goes only if its ends share no neighbours but the two beside it. Points
/// never move; those on the outer surface (`fixed`) only give way to each other.
fn thin_out(verts: &mut Vec<V3>, tris: &mut Vec<[u32; 3]>, fixed: &mut Vec<bool>, step: f64) {
    let normal = |v: &[V3], t: &[u32; 3]| crate::geometry::cross(sub(v[t[1] as usize], v[t[0] as usize]), sub(v[t[2] as usize], v[t[0] as usize]));
    let mut around: Vec<Vec<u32>> = vec![vec![]; verts.len()];
    for (i, t) in tris.iter().enumerate() {
        t.iter().for_each(|&v| around[v as usize].push(i as u32));
    }
    const GONE: u32 = u32::MAX;
    let others = |tris: &[[u32; 3]], around: &[Vec<u32>], v: u32| -> Vec<u32> {
        let mut o: Vec<u32> = around[v as usize].iter().flat_map(|&t| tris[t as usize]).filter(|&x| x != v).collect();
        o.sort_unstable();
        o.dedup();
        o
    };
    for pass in 0..4 {
        let mut changed = 0usize;
        for a in 0..verts.len() as u32 {
            if around[a as usize].is_empty() {
                continue;
            }
            let near = others(tris, &around, a);
            let mut to: Vec<(f64, u32)> = near.iter().filter(|&&b| fixed[b as usize] || !fixed[a as usize]).map(|&b| (norm(sub(verts[a as usize], verts[b as usize])), b)).collect();
            to.sort_by(|x, y| x.0.total_cmp(&y.0));
            for (l, b) in to {
                let short = l < 0.45 * step;
                if !short && (pass == 0 || l > 6.0 * step) {
                    break;
                }
                let theirs = others(tris, &around, b);
                if near.iter().filter(|v| theirs.binary_search(v).is_ok()).count() != 2 {
                    continue;
                }
                // no triangle may turn over, and away from short edges none may turn at all
                let least = if short { 0.8 } else { 0.9998 };
                let fits = around[a as usize].iter().all(|&t| {
                    let old = tris[t as usize];
                    if old.contains(&b) {
                        return true;
                    }
                    let new = old.map(|v| if v == a { b } else { v });
                    let (n, m) = (normal(verts, &old), normal(verts, &new));
                    let (ln, lm) = (norm(n), norm(m));
                    if ln < 1e-4 * step * step {
                        return short && lm < 0.1 * step * step;
                    }
                    lm > 1e-3 * step * step && dot(n, m) > least * ln * lm
                });
                if !fits {
                    continue;
                }
                for t in std::mem::take(&mut around[a as usize]) {
                    let old = tris[t as usize];
                    if old.contains(&b) {
                        for v in old.into_iter().filter(|v| *v != a) {
                            around[v as usize].retain(|x| *x != t);
                        }
                        tris[t as usize] = [GONE; 3];
                    } else {
                        tris[t as usize] = old.map(|v| if v == a { b } else { v });
                        around[b as usize].push(t);
                    }
                }
                changed += 1;
                break;
            }
        }
        if changed * 200 < verts.len() {
            break;
        }
    }
    tris.retain(|t| t[0] != GONE);
    let mut new = vec![GONE; verts.len()];
    let mut n = 0u32;
    for v in 0..verts.len() {
        if !around[v].is_empty() {
            new[v] = n;
            verts[n as usize] = verts[v];
            fixed[n as usize] = fixed[v];
            n += 1;
        }
    }
    verts.truncate(n as usize);
    fixed.truncate(n as usize);
    tris.iter_mut().for_each(|t| *t = t.map(|v| new[v as usize]));
}

/// A cut through the middle, across the shortest side: solid dark, lattice by density.
fn picture(f: &Field) -> (usize, usize, Vec<u8>) {
    let (lo, hi) = (f.outer.lo, f.outer.hi);
    let size = sub(hi, lo);
    let a = (0..3).min_by(|&i, &j| size[i].total_cmp(&size[j])).unwrap_or(2);
    let (mut u, mut v) = ((a + 1) % 3, (a + 2) % 3);
    // z upwards, otherwise the longer side across
    if u == 2 || v != 2 && size[v] > size[u] {
        std::mem::swap(&mut u, &mut v);
    }
    // through the drilled hole if there is one that the cut can show
    let mid = f.drills.iter().find(|d| d.dir[a].abs() < 0.5).map_or(0.5 * (lo[a] + hi[a]) + 0.013, |d| d.at[a]);
    let px = (size[u].max(size[v]) / 1100.0).max(1e-9);
    let (w, h) = (((size[u] / px) as usize + 40).max(41), ((size[v] / px) as usize + 40).max(41));
    let data = (0..w * h)
        .into_par_iter()
        .flat_map_iter(|i| {
            let mut p = [0.0; 3];
            p[a] = mid;
            p[u] = lo[u] + ((i % w) as f64 - 19.5) * px;
            p[v] = hi[v] - ((i / w) as f64 - 19.5) * px;
            if f.at(p) <= 0.0 {
                return [255u8, 255, 255];
            }
            if f.outer.depth(p) < f.skin || f.solid(p) > 0.0 {
                return [30, 34, 72];
            }
            let r = f.density(p).unwrap_or(1.0);
            let t = ((r - 0.15) / 0.5).clamp(0.0, 1.0);
            let mix = |a: f64, b: f64| (a + (b - a) * t) as u8;
            [mix(125.0, 60.0), mix(190.0, 50.0), mix(250.0, 170.0)]
        })
        .collect();
    (w, h, data)
}

impl Drawn {
    pub fn write_stl(&self, path: &str) -> Result<()> {
        let mut w = std::io::BufWriter::with_capacity(1 << 20, std::fs::File::create(path).with_context(|| format!("cannot write {path}"))?);
        let mut head = [0u8; 80];
        let tag = b"SimCraft lattice";
        head[..tag.len()].copy_from_slice(tag);
        w.write_all(&head)?;
        w.write_all(&(self.tris.len() as u32).to_le_bytes())?;
        for t in &self.tris {
            let p = t.map(|i| self.verts[i as usize]);
            let n = crate::geometry::cross(sub(p[1], p[0]), sub(p[2], p[0]));
            let l = norm(n);
            let n = if l > 0.0 { scale(n, 1.0 / l) } else { [0.0; 3] };
            let mut b = [0u8; 50];
            for (i, v) in n.iter().chain(p.iter().flatten()).enumerate() {
                b[4 * i..4 * i + 4].copy_from_slice(&(*v as f32).to_le_bytes());
            }
            w.write_all(&b)?;
        }
        w.flush()?;
        Ok(())
    }

    /// The cut as a PNG picture.
    pub fn section(&self, path: &std::path::Path) -> Result<()> {
        let (w, h, data) = &self.picture;
        let file = std::io::BufWriter::new(std::fs::File::create(path).with_context(|| format!("cannot write {}", path.display()))?);
        let mut e = png::Encoder::new(file, *w as u32, *h as u32);
        e.set_color(png::ColorType::Rgb);
        e.set_depth(png::BitDepth::Eight);
        e.write_header()?.write_image_data(data)?;
        Ok(())
    }
}
