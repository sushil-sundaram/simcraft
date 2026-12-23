//! From the finished voxels of a topology optimisation to a CAD solid: what every boundary quad lies on,
//! the choice between a layered profile and a smooth skin, and the check of the written file.

use crate::brep::Brep;
use crate::design::{Rules, Space};
use crate::geometry::{Body, Op, Role, Shape, V3, add, dot, norm, normalize, scale, sub};
use crate::limits::{self, Finished, LimitCheck};
use crate::manufacture::Process;
use crate::mesh::{Mesh, dir_normal};
use crate::model::Model;
use crate::step::StepSurfaceAnalytic;
use anyhow::{Result, anyhow, bail};
use std::collections::HashMap;

/// Tag of a boundary quad that the optimiser made.
pub const FREE: u32 = u32::MAX;

/// A surface of the original parts, as a boundary of the solid.
#[derive(Clone, Debug)]
pub enum Geo {
    /// `n` points out of the solid.
    Plane { o: V3, n: V3 },
    /// `outward`: the solid is inside.
    Cylinder { o: V3, axis: V3, radius: f64, outward: bool },
    /// Something else: body, patch, and the distance to stay away from it.
    Other { body: usize, patch: usize, clear: f64 },
}

#[derive(Clone, Debug)]
pub struct Tag {
    pub name: String,
    pub geo: Geo,
}

/// Finished voxels on the full grid.
pub struct Cells<'a> {
    pub bodies: &'a [Body],
    pub dims: [usize; 3],
    pub origin: V3,
    pub h: f64,
    pub solid: Vec<bool>,
    /// Empty cells that may be filled, and solid ones that may be emptied.
    pub fill: Vec<bool>,
    pub drop: Vec<bool>,
    void: Vec<bool>,
    keep: Vec<bool>,
    patch: HashMap<(usize, u8), (usize, usize)>,
    pub tags: Vec<Tag>,
    known: HashMap<(usize, usize, bool, i8), u32>,
}

fn grid_id(d: [usize; 3], c: [usize; 3]) -> usize {
    c[0] + d[0] * (c[1] + d[1] * c[2])
}

impl<'a> Cells<'a> {
    pub fn new(model: &'a Model, mesh: &Mesh, space: &Space, solid: &[bool]) -> Cells<'a> {
        let n = mesh.dims.iter().product();
        let mut c = Cells {
            bodies: &model.bodies,
            dims: mesh.dims,
            origin: mesh.origin,
            h: mesh.h,
            solid: vec![false; n],
            fill: vec![false; n],
            drop: vec![false; n],
            void: vec![false; n],
            keep: vec![false; n],
            patch: HashMap::new(),
            tags: vec![],
            known: HashMap::new(),
        };
        let id: Vec<usize> = mesh.elem_cell.iter().map(|x| grid_id(mesh.dims, x.map(|v| v as usize))).collect();
        for (e, &i) in id.iter().enumerate() {
            c.solid[i] = solid[e];
            c.fill[i] = !space.void[e];
            c.drop[i] = !space.keep[e];
            c.void[i] = space.void[e];
            c.keep[i] = space.keep[e];
        }
        for f in &mesh.faces {
            if let (Some(&i), Some(&(b, p))) = (id.get(f.elem as usize), mesh.patch_src.get(f.patch as usize)) {
                c.patch.insert((i, f.dir), (b as usize, p as usize));
            }
        }
        c
    }

    /// The same grid with other solid cells.
    pub fn with_solid(&self, solid: Vec<bool>) -> Cells<'a> {
        Cells { solid, fill: self.fill.clone(), drop: self.drop.clone(), void: self.void.clone(), keep: self.keep.clone(), patch: self.patch.clone(), tags: vec![], known: HashMap::new(), ..*self }
    }

    pub fn id(&self, c: [usize; 3]) -> usize {
        grid_id(self.dims, c)
    }
    pub fn cell(&self, i: usize) -> [usize; 3] {
        [i % self.dims[0], i / self.dims[0] % self.dims[1], i / self.dims[0] / self.dims[1]]
    }
    pub fn node(&self, c: [usize; 3]) -> V3 {
        std::array::from_fn(|k| self.origin[k] + c[k] as f64 * self.h)
    }
    pub fn next(&self, i: usize, dir: u8) -> Option<usize> {
        let mut c = self.cell(i);
        let a = (dir / 2) as usize;
        if dir.is_multiple_of(2) {
            c[a] = c[a].checked_sub(1)?;
        } else {
            c[a] += 1;
            if c[a] >= self.dims[a] {
                return None;
            }
        }
        Some(self.id(c))
    }

    /// Boundary quads: solid cell, direction out of it, and the surface it lies on.
    pub fn quads(&mut self) -> Vec<(usize, u8, u32)> {
        let mut out = vec![];
        for i in 0..self.solid.len() {
            if !self.solid[i] {
                continue;
            }
            for dir in 0..6u8 {
                if !self.next(i, dir).is_some_and(|o| self.solid[o]) {
                    let t = self.tag_of(i, dir);
                    out.push((i, dir, t));
                }
            }
        }
        // where a keep region ends just short of the design space and nothing else reaches the border there,
        // its own surface counts
        let at: HashMap<(usize, u8), usize> = out.iter().enumerate().map(|(q, x)| ((x.0, x.1), q)).collect();
        let mut seen = vec![false; out.len()];
        for q in 0..out.len() {
            if seen[q] || !self.keep[out[q].0] || !self.patch.contains_key(&(out[q].0, out[q].1)) {
                continue;
            }
            seen[q] = true;
            let (mut spot, mut i, mut alone) = (vec![q], 0, true);
            while i < spot.len() {
                let (c, dir, t) = out[spot[i]];
                i += 1;
                for d in (0..6u8).filter(|d| d / 2 != dir / 2) {
                    let Some(&o) = self.next(c, d).and_then(|o| at.get(&(o, dir))) else { continue };
                    if out[o].2 != t {
                        continue;
                    }
                    alone &= self.keep[out[o].0];
                    if !std::mem::replace(&mut seen[o], true) {
                        spot.push(o);
                    }
                }
            }
            if !alone {
                continue;
            }
            let own: Vec<u32> = spot.iter().map(|&q| self.near(out[q].0, out[q].1, Role::Keep)).collect();
            if own.iter().all(|t| *t != FREE) {
                spot.iter().zip(own).for_each(|(&q, t)| out[q].2 = t);
            }
        }
        out
    }

    fn tag_of(&mut self, i: usize, dir: u8) -> u32 {
        let (h, n) = (self.h, dir_normal(dir));
        let p = add(add(self.node(self.cell(i)), [0.5 * h; 3]), scale(n, 0.5 * h));
        if let Some(&(b, patch)) = self.patch.get(&(i, dir)) {
            return self.tag(b, patch, 0.0, p, n);
        }
        match self.next(i, dir) {
            Some(o) if self.void[o] => self.near(i, dir, Role::KeepOut),
            _ if self.keep[i] => self.near(i, dir, Role::Keep),
            _ => FREE,
        }
    }

    /// The surface of a keep or keep-out region that a quad stands for.
    fn near(&mut self, i: usize, dir: u8, role: Role) -> u32 {
        let (h, n) = (self.h, dir_normal(dir));
        let p = add(add(self.node(self.cell(i)), [0.5 * h; 3]), scale(n, 0.5 * h));
        let sub_ = role == Role::KeepOut;
        let mut best: Option<(f64, usize, usize, f64)> = None;
        for (b, body) in self.bodies.iter().enumerate().filter(|(_, b)| b.role == role) {
            let (patch, score) = body.shape.best_patch(p, n, h, sub_);
            if !score.is_finite() {
                continue;
            }
            let clear = if role == Role::KeepOut { body.clearance_mm } else { 0.0 };
            let Some(q) = body.shape.project(patch, p) else { continue };
            let off = (norm(sub(p, q)) - clear).abs();
            if off <= if role == Role::KeepOut { 1.1 * h } else { 0.75 * h } && best.is_none_or(|x| off < x.0) {
                best = Some((off, b, patch, clear));
            }
        }
        best.map_or(FREE, |(_, b, patch, clear)| self.tag(b, patch, clear, p, n))
    }

    /// The tag of a body's patch as seen from a quad at `p` with outward normal `n`.
    fn tag(&mut self, b: usize, patch: usize, clear: f64, p: V3, n: V3) -> u32 {
        let side = if n.iter().sum::<f64>() > 0.0 { 1 } else { -1 };
        // planes and cylinders look the same from every quad; which way is out depends on the body
        let out = (self.bodies[b].op == Op::Add) != (self.bodies[b].role == Role::KeepOut);
        let key = (b, patch, out, if matches!(self.bodies[b].shape, Shape::Pcb { .. }) { side } else { 0 });
        if let Some(&t) = self.known.get(&key) {
            return t;
        }
        let geo = match exact(&self.bodies[b].shape, patch) {
            Some(Geo::Plane { o, n: m }) => {
                // away from the body on the side of the solid
                let m = if dot(m, n) < 0.0 { scale(m, -1.0) } else { m };
                Geo::Plane { o: sub(o, scale(m, clear)), n: m }
            }
            Some(Geo::Cylinder { o, axis, radius, .. }) => {
                let d = sub(p, o);
                let outward = dot(sub(d, scale(axis, dot(d, axis))), n) > 0.0;
                Geo::Cylinder { o, axis, radius: if outward { radius - clear } else { radius + clear }, outward }
            }
            _ => Geo::Other { body: b, patch, clear },
        };
        let same = |a: &Geo| match (a, &geo) {
            (Geo::Plane { o: a, n: m }, Geo::Plane { o: b, n }) => dot(*m, *n) > 1.0 - 1e-10 && dot(sub(*a, *b), *n).abs() < 1e-6 * self.h,
            (Geo::Cylinder { o: a, axis: m, radius: r, outward: x }, Geo::Cylinder { o: b, axis: n, radius: s, outward: y }) => {
                let d = sub(*a, *b);
                x == y && (r - s).abs() < 1e-6 * self.h && dot(*m, *n).abs() > 1.0 - 1e-10 && norm(sub(d, scale(*n, dot(d, *n)))) < 1e-6 * self.h
            }
            _ => false,
        };
        let t = self.tags.iter().position(|t| same(&t.geo)).unwrap_or_else(|| {
            let body = &self.bodies[b];
            let face = body.shape.patch_names().get(patch).cloned().unwrap_or_default();
            self.tags.push(Tag { name: format!("{}.{face}", body.name), geo });
            self.tags.len() - 1
        }) as u32;
        self.known.insert(key, t);
        t
    }

    /// Closest point on the surface of a tag.
    pub fn project(&self, t: u32, p: V3) -> Option<V3> {
        match &self.tags[t as usize].geo {
            Geo::Plane { o, n } => Some(sub(p, scale(*n, dot(sub(p, *o), *n)))),
            Geo::Cylinder { o, axis, radius, .. } => {
                let d = sub(p, *o);
                let ax = scale(*axis, dot(d, *axis));
                let rad = sub(d, ax);
                let r = norm(rad);
                (r > 1e-9).then(|| add(*o, add(ax, scale(rad, radius / r))))
            }
            Geo::Other { body, patch, clear } => {
                let q = self.bodies[*body].shape.project(*patch, p)?;
                let d = sub(p, q);
                if *clear > 0.0 && norm(d) > 1e-9 { Some(add(q, scale(normalize(d), *clear))) } else { Some(q) }
            }
        }
    }

    /// Closest point on all of the tags' surfaces, or None if they do not meet near `p`.
    pub fn project_all(&self, tags: &[u32], p: V3) -> Option<V3> {
        if tags.is_empty() {
            return Some(p);
        }
        let mut q = p;
        for _ in 0..200 {
            let before = q;
            for &t in tags {
                q = self.project(t, q)?;
            }
            if norm(sub(q, before)) < 1e-12 * self.h {
                break;
            }
        }
        tags.iter().all(|&t| self.project(t, q).is_some_and(|r| norm(sub(r, q)) < 1e-7 * self.h)).then_some(q)
    }
}

/// Plane or cylinder of a patch, if it is one (orientation as the shape has it).
fn exact(shape: &Shape, patch: usize) -> Option<Geo> {
    let plane = |o: V3, n: V3| Some(Geo::Plane { o, n });
    match shape {
        Shape::Box { min, size } => {
            let (a, up) = (patch / 2, patch % 2 == 1);
            let mut n = [0.0; 3];
            n[a] = if up { 1.0 } else { -1.0 };
            plane(if up { add(*min, *size) } else { *min }, n)
        }
        Shape::Cylinder { base, axis, radius, height } => {
            let mut a = [0.0; 3];
            a[axis.idx()] = 1.0;
            match patch {
                0 => Some(Geo::Cylinder { o: *base, axis: a, radius: *radius, outward: true }),
                1 => plane(*base, scale(a, -1.0)),
                _ => plane(add(*base, scale(a, *height)), a),
            }
        }
        Shape::Step { data: Some(d), .. } => match d.faces.get(patch)?.analytic {
            StepSurfaceAnalytic::Plane { origin, normal } => plane(origin, normal),
            StepSurfaceAnalytic::Cylinder { origin, axis, radius, outward } => Some(Geo::Cylinder { o: origin, axis, radius, outward: outward > 0.0 }),
            _ => None,
        },
        Shape::Stl { data: Some(d), .. } => {
            let mut of = (0..d.tris.len()).filter(|&i| d.segment[i] as usize == patch);
            let first = of.next()?;
            let (o, n) = (d.tris[first][0], d.normals[first]);
            let span = norm(sub(d.max, d.min));
            of.all(|i| dot(d.normals[i], n) > 1.0 - 1e-6 && d.tris[i].iter().all(|p| dot(sub(*p, o), n).abs() < 1e-5 * span)).then_some(Geo::Plane { o, n })
        }
        _ => None,
    }
}

/// Fill (or, where that is not allowed, empty) cells until the solid touches itself nowhere at a mere edge
/// or corner. Returns how many changed.
pub fn join_corners(d: [usize; 3], solid: &mut [bool], fill: &[bool], drop: &[bool]) -> Result<usize> {
    // around a grid node: solid cells hang together through faces, and so do empty ones
    let good: Vec<bool> = (0..256u32)
        .map(|bits| {
            [bits, !bits & 255].into_iter().all(|b| {
                if b == 0 {
                    return true;
                }
                let mut seen = 1 << b.trailing_zeros();
                loop {
                    let mut grown = seen;
                    for i in (0..8).filter(|i| seen >> i & 1 == 1) {
                        for k in 0..3 {
                            grown |= 1 << (i ^ (1 << k));
                        }
                    }
                    grown &= b;
                    if grown == seen {
                        return seen == b;
                    }
                    seen = grown;
                }
            })
        })
        .collect();
    let around = |n: [usize; 3]| -> [Option<usize>; 8] {
        std::array::from_fn(|i| {
            let mut c = [0; 3];
            for k in 0..3 {
                c[k] = (n[k] + (i >> k & 1)).checked_sub(1).filter(|v| *v < d[k])?;
            }
            Some(grid_id(d, c))
        })
    };
    let bits = |s: &[bool], a: &[Option<usize>; 8]| (0..8).filter(|&i| a[i].is_some_and(|c| s[c])).fold(0usize, |b, i| b | 1 << i);
    let mut changed = 0;
    for pass in 0..60 {
        let mut bad = false;
        for z in 0..=d[2] {
            for y in 0..=d[1] {
                for x in 0..=d[0] {
                    let a = around([x, y, z]);
                    if good[bits(solid, &a)] {
                        continue;
                    }
                    bad = true;
                    // the change that leaves the fewest bad nodes around the changed cell
                    let mut best: Option<(usize, usize)> = None;
                    for c in a.into_iter().flatten() {
                        // emptying is a last resort, and never undoes a filling in the same go
                        let cost = if !solid[c] && fill[c] { 0 } else if solid[c] && drop[c] && pass > 20 { 100 } else { continue };
                        solid[c] = !solid[c];
                        let p = [c % d[0], c / d[0] % d[1], c / d[0] / d[1]];
                        let left = (0..8).filter(|i| !good[bits(solid, &around(std::array::from_fn(|k| p[k] + (i >> k & 1))))]).count();
                        solid[c] = !solid[c];
                        if best.is_none_or(|b| cost + left < b.0) {
                            best = Some((cost + left, c));
                        }
                    }
                    if let Some((_, c)) = best {
                        solid[c] = !solid[c];
                        changed += 1;
                    }
                }
            }
        }
        if !bad {
            return Ok(changed);
        }
    }
    bail!("parts of the shape touch only at an edge or a corner, and the design space or a keep-out leaves no room to join them")
}

/// What became of an export.
pub struct Exported {
    pub faces: usize,
    /// "profile" or "smooth"
    pub style: &'static str,
    pub volume_mm3: f64,
    pub check: Finished,
    pub notes: Vec<String>,
}

/// Build the solid.
pub fn solid(model: &Model, mesh: &Mesh, space: &Space, rules: &Rules, dense: &[bool]) -> Result<(Brep, &'static str, Vec<String>)> {
    let cells = Cells::new(model, mesh, space, dense);
    if !cells.solid.contains(&true) {
        bail!("nothing is left of the shape");
    }
    let process = rules.making.process.as_ref();
    match crate::profile::build(&cells, process) {
        Ok(Some((b, notes))) => return Ok((b, "profile", notes)),
        Ok(None) => {}
        Err(e) if matches!(process, Some(Process::Extrusion { .. } | Process::Sheet { .. })) => {
            let (b, mut notes) = crate::skin::build(cells)?;
            notes.push(format!("The outline could not be drawn as lines and arcs ({e:#}), so its walls are made of small faces."));
            return Ok((b, "smooth", notes));
        }
        Err(_) => {}
    }
    let (b, notes) = crate::skin::build(cells)?;
    Ok((b, "smooth", notes))
}

/// Write the finished shape as STEP, read the file back, and solve what it holds.
#[allow(clippy::too_many_arguments)]
pub fn export(model: &Model, mesh: &Mesh, density: &[f64], s: &crate::topo::TopoSettings, name: &str, path: &str, prog: crate::fem::Prog) -> Result<Exported> {
    let mut rules = s.rules.clone();
    rules.watch_faces = s.limits.displacement.iter().flat_map(|d| d.faces.clone()).collect();
    let space = Space::new(model, mesh, &rules)?;
    let dense: Vec<bool> = density.iter().map(|d| *d >= 0.5).collect();
    let (b, style, mut notes) = solid(model, mesh, &space, &rules, &dense)?;
    let volume = b.volume();
    b.write_step(name, path)?;
    let mut mats: Vec<u16> = (0..dense.len()).filter(|&e| dense[e]).map(|e| mesh.elem_mat[e]).collect();
    mats.sort_unstable();
    mats.dedup();
    if mats.len() > 1 {
        notes.push("The STEP file is one solid: the borders between different materials are not in it.".into());
    }
    prog.report(0.9, "checking the STEP file")?;
    let parts = crate::step::load_step_bodies(path, 1.0, [0.0; 3], None).map_err(|e| anyhow!("the written STEP file cannot be read back: {e:#}"))?;
    let read: f64 = parts.iter().map(|p| p.volume_mm3).sum();
    if (read / volume - 1.0).abs() > 0.02 {
        bail!("the written STEP file does not hold the shape: {read:.0} mm³ read back instead of {volume:.0}");
    }
    let inside: Vec<bool> = {
        let mut rows: HashMap<(u32, u32), Vec<Vec<f64>>> = HashMap::new();
        mesh.elem_cell
            .iter()
            .map(|c| {
                let p: V3 = std::array::from_fn(|k| mesh.origin[k] + (c[k] as f64 + 0.5) * mesh.h);
                let xs = rows.entry((c[1], c[2])).or_insert_with(|| parts.iter().map(|q| q.mesh.x_crossings(p[1] + 1.3e-6 * mesh.h, p[2] + 0.9e-6 * mesh.h)).collect());
                xs.iter().any(|x| x.iter().filter(|v| **v < p[0]).count() % 2 == 1)
            })
            .collect()
    };
    let part = limits::finished_mesh(mesh, &inside);
    let cases = limits::cases(model, &s.cases)?;
    let check = limits::check(model, &part, &cases, &s.limits, prog)?;
    Ok(Exported { faces: b.faces.len(), style, volume_mm3: volume, check, notes })
}

/// Export to `path` and add what the check of the file found to the result. False: there is no file.
pub fn add_step(model: &Model, mesh: &Mesh, s: &crate::topo::TopoSettings, tr: &mut crate::topo::TopoResult, path: &str, prog: crate::fem::Prog) -> Result<bool> {
    let name = std::path::Path::new(path).file_stem().map_or("shape".into(), |n| n.to_string_lossy().to_string());
    let mut state = |met: bool| tr.limits.push(LimitCheck { name: "STEP file holds the shape".into(), value: Some(met as u8 as f64), limit: 1.0, unit: String::new(), at_least: true, met });
    let x = match export(model, mesh, &tr.density, s, &name, path, prog) {
        Ok(x) => x,
        Err(e) if e.is::<crate::fem::Cancelled>() => return Err(e),
        Err(e) => {
            state(false);
            let _ = std::fs::remove_file(path);
            tr.warnings.push(format!("No STEP file: {e:#}"));
            return Ok(false);
        }
    };
    state(true);
    tr.results.quantity("STEP: volume", x.volume_mm3, "mm³");
    tr.results.quantity("STEP: faces", x.faces as f64, "");
    tr.warnings.extend(x.notes);
    if x.faces > 5000 {
        tr.warnings.push(format!("The STEP file has {} faces, which makes CAD programs slow. Larger elements or a larger smallest member give fewer.", x.faces));
    }
    let c = x.check;
    for (n, v, u) in &c.numbers {
        tr.results.quantity(&format!("STEP: {n}"), *v, u);
    }
    for mut l in c.checks {
        l.name = format!("STEP: {}", l.name);
        if !l.met {
            tr.warnings.push(format!("The shape in the STEP file does not meet a limit: {} is {} {}, the limit is {}.", l.name, l.value.map_or("unknown".into(), crate::render::fmt_val), l.unit, crate::render::fmt_val(l.limit)));
        }
        tr.limits.push(l);
    }
    if let Some(e) = c.error {
        tr.warnings.push(format!("The shape in the STEP file could not be solved: {e}"));
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// STEP of the elements that `f` keeps, by their middle.
    fn step_of(steps: serde_json::Value, rules: Rules, f: impl Fn(V3) -> bool) -> (Brep, &'static str, Vec<String>) {
        let core = crate::session::new_core();
        for s in steps.as_array().unwrap() {
            core.call(s["op"].as_str().unwrap(), s).unwrap();
        }
        let mut s = core.session.lock().unwrap();
        let mesh = s.ensure_plain_mesh().unwrap();
        let space = Space::new(&s.model, &mesh, &rules).unwrap();
        let dense: Vec<bool> = mesh.elem_cell.iter().map(|c| f(std::array::from_fn(|k| mesh.origin[k] + (c[k] as f64 + 0.5) * mesh.h))).collect();
        solid(&s.model, &mesh, &space, &rules, &dense).unwrap()
    }

    fn block_with_hole() -> serde_json::Value {
        json!([
            {"op": "add_box", "name": "B", "size": [40, 20, 12]},
            {"op": "add_cylinder", "name": "H", "base": [30, 10, 0], "radius": 5, "height": 12, "operation": "subtract"},
            {"op": "set_mesh", "element_size_mm": 2},
            {"op": "add_fixed_support", "faces": ["B.xmin"]},
            {"op": "add_force", "faces": ["B.xmax"], "vector": [0, 0, -1]}
        ])
    }

    #[test]
    fn an_untouched_part_comes_back_exactly() {
        let want = 40.0 * 20.0 * 12.0 - std::f64::consts::PI * 25.0 * 12.0;
        let (b, style, _) = step_of(block_with_hole(), Rules::default(), |_| true);
        assert_eq!((style, b.faces.len()), ("profile", 7));
        assert!((b.volume() / want - 1.0).abs() < 1e-9, "{} {want}", b.volume());
    }

    #[test]
    fn a_smooth_shape_keeps_its_hole_and_flat_faces() {
        // an oblique cut takes a corner off, so the shape is no profile
        let (b, style, _) = step_of(block_with_hole(), Rules::default(), |p| p[0] + p[1] + 2.0 * p[2] > 18.0);
        assert_eq!(style, "smooth");
        let holes = b.faces.iter().filter(|f| matches!(f.surface, crate::brep::Surface::Cylinder { .. })).count();
        assert_eq!(holes, 1);
        assert_eq!(b.faces.iter().filter(|f| f.name == "B.zmax").count(), 1);
        // the corner is a pyramid of 18 × 18 × 9
        let want = 40.0 * 20.0 * 12.0 - std::f64::consts::PI * 25.0 * 12.0 - 18.0 * 18.0 * 9.0 / 6.0;
        assert!((b.volume() / want - 1.0).abs() < 0.02, "{} {want}", b.volume());
        assert!(b.faces.len() < 120, "{}", b.faces.len());
    }

    #[test]
    fn touching_corners_are_joined() {
        let mut s = vec![true, false, false, true];
        assert_eq!(join_corners([2, 2, 1], &mut s, &[true; 4], &[true; 4]).unwrap(), 1);
        let mut s = vec![true, false, false, true];
        assert!(join_corners([2, 2, 1], &mut s, &[false; 4], &[false; 4]).is_err());
    }
}
