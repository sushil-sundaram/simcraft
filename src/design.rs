//! The design space of a topology optimisation: which elements must stay, which must be empty,
//! where the first material goes, and symmetry. Works on the plain voxel mesh.

use crate::geometry::{Body, Role, Shape, StlData, V3, cross, dot, sub};
use crate::mesh::Mesh;
use crate::model::{AnalysisType, Load, Model};
use anyhow::{Result, bail};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

/// Rules that are not bodies.
#[derive(Clone, Debug, Default)]
pub struct Rules {
    /// Faces with a solid layer of `keep_depth_mm` behind them.
    pub keep_faces: Vec<String>,
    pub keep_depth_mm: Option<f64>,
    /// Mirror planes: axis and position [mm], at most one per axis.
    pub mirror: Vec<(usize, f64)>,
    pub repeat: Option<Repeat>,
    /// Faces whose movement is limited: like loaded faces, their elements stay.
    pub watch_faces: Vec<String>,
    pub making: crate::manufacture::Manufacturing,
}

/// `count` equal copies around an axis through `center`.
#[derive(Clone, Debug)]
pub struct Repeat {
    pub axis: usize,
    pub center: V3,
    pub count: usize,
}

/// What became of one region.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Region {
    pub name: String,
    /// "keep", "keep_out" or "keep_faces"
    pub role: String,
    /// Elements of the design space it covers.
    pub elements: usize,
    pub volume_mm3: f64,
    /// Keep: every element is solid. Keep-out: every element is empty.
    pub respected: bool,
    /// Keep: elements given up to a touching keep-out.
    #[serde(default)]
    pub lost_elements: usize,
    /// Keep: joined to a support through solid material.
    #[serde(default)]
    pub connected: Option<bool>,
}

pub struct Space {
    /// Always solid.
    pub keep: Vec<bool>,
    /// Always empty.
    pub void: Vec<bool>,
    /// Inside a starting shape (None: no starting shape).
    pub start: Option<Vec<bool>>,
    /// Elements that share one density (symmetry); empty without symmetry.
    pub groups: Vec<Vec<u32>>,
    pub warnings: Vec<String>,
    pub rule: Option<crate::manufacture::Rule>,
    regions: Vec<(Region, Vec<u32>)>,
    /// Elements on supported faces, and per load on faces its label and elements.
    supports: Vec<u32>,
    loads: Vec<(String, Vec<u32>)>,
}

fn stl_of(shape: &Shape) -> Option<&StlData> {
    match shape {
        Shape::Stl { data: Some(d), .. } => Some(d.as_ref()),
        Shape::Step { data: Some(d), .. } => Some(&d.mesh),
        _ => None,
    }
}

/// Whether a triangle meets the open box `c` ± `half` (separating axes).
fn triangle_meets_box(t: &[V3; 3], c: V3, half: f64) -> bool {
    let v = t.map(|p| sub(p, c));
    let apart = |ax: V3| {
        let r = half * (ax[0].abs() + ax[1].abs() + ax[2].abs());
        let p = v.map(|q| dot(q, ax));
        let (lo, hi) = (p[0].min(p[1]).min(p[2]), p[0].max(p[1]).max(p[2]));
        r > 0.0 && (lo >= r || hi <= -r)
    };
    let e = [sub(v[1], v[0]), sub(v[2], v[1]), sub(v[0], v[2])];
    let unit = |k: usize| std::array::from_fn(|i| (i == k) as u8 as f64);
    !((0..3).any(|k| apart(unit(k))) || apart(cross(e[0], e[1])) || e.iter().any(|&q| (0..3).any(|k| apart(cross(q, unit(k))))))
}

/// Elements whose centre box `centre ± half` meets the body (`half` = 0: the centre is inside).
pub fn elements_meeting(mesh: &Mesh, centers: &[V3], shape: &Shape, half: f64) -> Vec<bool> {
    let (lo, hi) = shape.bounds();
    let near = |p: &V3| (0..3).all(|k| p[k] + half >= lo[k] && p[k] - half <= hi[k]);
    if let Some(d) = stl_of(shape) {
        // one ray along x per row of elements, beside the centre line as the mesher does
        let row = |e: usize| (mesh.elem_cell[e][1], mesh.elem_cell[e][2]);
        let rows: HashSet<(u32, u32)> = (0..centers.len()).filter(|&e| near(&centers[e])).map(row).collect();
        let at = |k: usize, i: u32| mesh.origin[k] + (i as f64 + 0.5) * mesh.h;
        let hits: HashMap<(u32, u32), Vec<f64>> = rows.into_par_iter().map(|(j, k)| ((j, k), d.x_crossings(at(1, j) + mesh.h * 1.1e-4, at(2, k) + mesh.h * 0.7e-4))).collect();
        return (0..centers.len())
            .into_par_iter()
            .map(|e| {
                let p = centers[e];
                if !near(&p) {
                    return false;
                }
                if hits[&row(e)].iter().filter(|&&x| x < p[0]).count() % 2 == 1 {
                    return true;
                }
                if half <= 0.0 {
                    return false;
                }
                let mut found = false;
                d.visit_closest(p, |i, limit| {
                    // nothing outside the box's circumscribed sphere can meet it
                    *limit = if found { -1.0 } else { limit.min(3.0001 * half * half) };
                    if !found && triangle_meets_box(&d.tris[i], p, half) {
                        found = true;
                        *limit = -1.0;
                    }
                });
                found
            })
            .collect();
    }
    centers
        .par_iter()
        .map(|p| {
            if half <= 0.0 && !matches!(shape, Shape::Pcb { .. }) {
                return shape.contains(*p);
            }
            // distance from the box to the nearest point of an axis or centre, per direction
            let gap = |k: usize, x: f64| ((p[k] - x).abs() - half).max(0.0);
            let overlaps = |k: usize, a: f64, b: f64| p[k] + half > a && p[k] - half < b;
            match shape {
                Shape::Cylinder { base, axis, radius, height } => {
                    let a = axis.idx();
                    let (b, c) = ((a + 1) % 3, (a + 2) % 3);
                    overlaps(a, base[a], base[a] + height) && gap(b, base[b]).hypot(gap(c, base[c])) < *radius
                }
                Shape::Sphere { center, radius } => (0..3).map(|k| gap(k, center[k]).powi(2)).sum::<f64>() < radius * radius,
                // boxes, and boards by their bounding box
                _ => (0..3).all(|k| overlaps(k, lo[k], hi[k])),
            }
        })
        .collect()
}

fn is_support(l: &Load) -> bool {
    matches!(l, Load::FixedSupport { .. } | Load::Displacement { .. } | Load::CompressionOnly { .. } | Load::Symmetry { .. } | Load::Spring { .. } | Load::RemoteDisplacement { .. })
}

fn pick(mask: &[bool]) -> Vec<u32> {
    (0..mask.len() as u32).filter(|&e| mask[e as usize]).collect()
}

fn names(v: &[&str]) -> String {
    v.iter().map(|n| format!("'{n}'")).collect::<Vec<_>>().join(", ")
}

impl Space {
    pub fn new(model: &Model, mesh: &Mesh, rules: &Rules) -> Result<Space> {
        let ne = mesh.elems.len();
        let h = mesh.h;
        let eps = 1e-6 * h;
        let centers: Vec<V3> = mesh.elem_cell.iter().map(|c| std::array::from_fn(|k| mesh.origin[k] + (c[k] as f64 + 0.5) * h)).collect();
        let vol = h * h * h;
        let bodies = |r: Role| model.bodies.iter().filter(move |b| b.role == r);
        let region = |name: &str, role: &str, elems: &[u32]| Region {
            name: name.into(),
            role: role.into(),
            elements: elems.len(),
            volume_mm3: crate::results::float(elems.len() as f64 * vol),
            respected: false,
            lost_elements: 0,
            connected: None,
        };
        let mut warnings = Vec::new();
        let mut regions = Vec::new();

        // empty space first: it wins where a keep region only shares boundary elements with it
        let mut void = vec![false; ne];
        let outs: Vec<&Body> = bodies(Role::KeepOut).collect();
        for b in &outs {
            let v = pick(&elements_meeting(mesh, &centers, &b.shape, h / 2.0 + b.clearance_mm - eps));
            for &e in &v {
                void[e as usize] = true;
            }
            regions.push((region(&b.name, "keep_out", &v), v));
        }

        let mut keep = vec![false; ne];
        for b in bodies(Role::Keep) {
            let all = pick(&elements_meeting(mesh, &centers, &b.shape, 0.0));
            if all.is_empty() {
                bail!("keep region '{}' contains no element: it is thinner than the {h} mm elements, a cut removes it, or it is a small piece that does not touch the rest of the part", b.name);
            }
            for o in &outs {
                let inside = elements_meeting(mesh, &centers, &o.shape, (o.clearance_mm - eps).max(0.0));
                let n = all.iter().filter(|&&e| inside[e as usize]).count();
                if n > 0 {
                    let c = if o.clearance_mm > 0.0 { format!(" with its {} mm clearance", o.clearance_mm) } else { String::new() };
                    bail!("keep region '{}' and keep-out '{}'{c} overlap in {n} elements ({:.0} mm³): move one of them or reduce the clearance", b.name, o.name, n as f64 * vol);
                }
            }
            let v: Vec<u32> = all.iter().copied().filter(|&e| !void[e as usize]).collect();
            let lost = all.len() - v.len();
            if v.is_empty() {
                bail!("keep region '{}' lies wholly in elements touched by a keep-out: use smaller elements", b.name);
            }
            if lost > 0 {
                warnings.push(format!("Keep region '{}' gave up {lost} of its {} elements to a keep-out that touches them; smaller elements lose less.", b.name, all.len()));
            }
            for &e in &v {
                keep[e as usize] = true;
            }
            let mut r = region(&b.name, "keep", &v);
            r.lost_elements = lost;
            regions.push((r, v));
        }
        if !rules.keep_faces.is_empty() {
            let all = layer_behind(mesh, &centers, &rules.keep_faces, rules.keep_depth_mm.unwrap_or(2.0 * h))?;
            let v: Vec<u32> = all.iter().copied().filter(|&e| !void[e as usize]).collect();
            let lost = all.len() - v.len();
            if lost > 0 {
                warnings.push(format!("The solid layer behind {} gave up {lost} of its {} elements to a keep-out.", rules.keep_faces.join(", "), all.len()));
            }
            for &e in &v {
                keep[e as usize] = true;
            }
            let mut r = region(&rules.keep_faces.join(", "), "keep_faces", &v);
            r.lost_elements = lost;
            regions.push((r, v));
        }

        // loads and supports act on material
        let (mut supports, mut loads) = (Vec::new(), Vec::new());
        let kind = model.analysis.kind;
        // with heat alone, what holds the temperature takes the place of a support
        let heat_only = kind == AnalysisType::SteadyThermal;
        let is_support = |l: &Load| if heat_only { matches!(l, Load::Temperature { .. } | Load::Convection { .. }) } else { is_support(l) };
        for it in model.loads.iter().filter(|it| it.load.applies_to(kind)) {
            let mut v: Vec<u32> = match &it.load {
                // a part that makes heat is not material to remove
                Load::HeatGeneration { .. } => crate::fem::heat_source(model, mesh, &it.load)?.0.into_iter().map(|e| e as u32).collect(),
                l if l.faces().is_empty() => continue,
                l => mesh.resolve_faces(l.faces())?.into_iter().map(|f| mesh.faces[f as usize].elem).filter(|&e| (e as usize) < ne).collect(),
            };
            v.sort_unstable();
            v.dedup();
            let label = format!("{} #{}", it.load.label(), it.id);
            let empty = v.iter().filter(|&&e| void[e as usize]).count();
            if empty > 0 && (empty == v.len() || !is_support(&it.load)) {
                let who: Vec<&str> = regions.iter().filter(|(r, e)| r.role == "keep_out" && e.iter().any(|x| v.binary_search(x).is_ok())).map(|(r, _)| r.name.as_str()).collect();
                bail!("{label} acts on space that keep-out {} empties ({empty} of {} elements): move the load or the keep-out", names(&who), v.len());
            }
            v.retain(|&e| !void[e as usize]);
            if matches!(it.load, Load::Convection { .. }) {
                // cooled surfaces may go: their film goes with them
                if heat_only {
                    supports.extend(v);
                }
                continue;
            }
            for &e in &v {
                keep[e as usize] = true;
            }
            if is_support(&it.load) { supports.extend(v) } else { loads.push((label, v)) }
        }

        if !rules.watch_faces.is_empty() {
            for f in mesh.resolve_faces(&rules.watch_faces)? {
                let e = mesh.faces[f as usize].elem as usize;
                if e < ne && void[e] {
                    bail!("a displacement limit looks at {}, which a keep-out empties: choose another face", rules.watch_faces.join(", "));
                }
                if e < ne {
                    keep[e] = true;
                }
            }
        }

        let starts: Vec<&Body> = bodies(Role::Start).collect();
        let start = if starts.is_empty() {
            None
        } else {
            let mut m = vec![false; ne];
            for b in &starts {
                for (a, i) in m.iter_mut().zip(elements_meeting(mesh, &centers, &b.shape, 0.0)) {
                    *a |= i;
                }
            }
            if !(0..ne).any(|e| m[e] && !void[e]) {
                bail!("the starting shape {} contains no element of the design space", names(&starts.iter().map(|b| b.name.as_str()).collect::<Vec<_>>()));
            }
            Some(m)
        };

        let mut groups = symmetry(mesh, &centers, rules, &mut keep, &mut void, &mut warnings)?;
        let mut rule = None;
        if rules.making.any() {
            // what may not move: loads and keep regions
            let mut fixed = loads.clone();
            fixed.extend(regions.iter().filter(|(r, _)| r.role != "keep_out").map(|(r, v)| (format!("keep region '{}'", r.name), v.clone())));
            let mut r = crate::manufacture::Rule::new(mesh, &rules.making, rules, &mut keep, &mut void, &fixed, &mut warnings)?;
            if !r.groups.is_empty() {
                groups = unite(ne, &groups, &r.groups);
                for g in &groups {
                    let (k, v) = (g.iter().any(|&e| keep[e as usize]), g.iter().any(|&e| void[e as usize]));
                    if k && v {
                        let c = centers[g[0] as usize];
                        bail!("material that must stay and a keep-out lie in the same line of the profile, near ({:.1}, {:.1}, {:.1}) mm: the shape is constant along that line, so move one of them", c[0], c[1], c[2]);
                    }
                    for &e in g {
                        keep[e as usize] = k;
                        void[e as usize] = v;
                    }
                }
            }
            supports.retain(|&e| !void[e as usize]);
            if supports.is_empty() && !loads.is_empty() {
                bail!("no support is left inside the material that can be made this way");
            }
            r.spec = rules.making.clone();
            rule = Some(r);
        }
        let s = Space { keep, void, start, groups, warnings, rule, regions, supports, loads };
        let reach = s.reached(mesh, |e| !s.void[e]);
        if let Some((l, _)) = s.loads.iter().find(|(_, v)| !v.iter().any(|&e| reach[e as usize])) {
            bail!("{l} has no solid path to a support: the keep-outs cut the design space apart, or the bodies do not touch");
        }
        Ok(s)
    }

    /// Elements joined face to face with a support through elements that satisfy `solid`.
    fn reached(&self, mesh: &Mesh, solid: impl Fn(usize) -> bool) -> Vec<bool> {
        flood(mesh, &self.supports, &solid)
    }

    /// Elements that are solid and joined to a support.
    pub fn held(&self, mesh: &Mesh, density: &[f64], threshold: f64) -> Vec<bool> {
        self.reached(mesh, |e| density[e] >= threshold)
    }

    /// How many loads reach a support through solid elements, and how many there are.
    pub fn loads_held(&self, mesh: &Mesh, solid: &[bool]) -> (usize, usize) {
        let reach = self.reached(mesh, |e| solid[e]);
        (self.loads.iter().filter(|(_, v)| v.iter().any(|&e| reach[e as usize])).count(), self.loads.len())
    }

    /// Keep a way from every load that has lost its support: the elements with the most material between the two,
    /// one element thicker on each side. Returns how many elements became solid for good (0: nothing was lost).
    pub fn link(&mut self, mesh: &Mesh, density: &[f64], threshold: f64) -> usize {
        let reach = self.held(mesh, density, threshold);
        let lost: Vec<(String, Vec<u32>)> = self.loads.iter().filter(|(_, v)| !v.iter().any(|&e| reach[e as usize])).cloned().collect();
        if lost.is_empty() {
            return 0;
        }
        let g = grid(mesh);
        let beside = |e: u32| {
            let c = mesh.elem_cell[e as usize].map(|v| v as i64);
            (0..6).filter_map(|d| {
                let mut q = c;
                q[d / 2] += if d % 2 == 0 { -1 } else { 1 };
                at(mesh, &g, q)
            }).collect::<Vec<u32>>()
        };
        // steps through what is already solid cost next to nothing
        let cost = |e: u32| 1 + (1000.0 * (1.0 - density[e as usize]).clamp(0.0, 1.0)) as u64;
        let mut far = vec![u64::MAX; density.len()];
        let mut from = vec![u32::MAX; density.len()];
        let mut todo = std::collections::BinaryHeap::new();
        for &e in self.supports.iter().filter(|&&e| !self.void[e as usize]) {
            far[e as usize] = 0;
            todo.push(std::cmp::Reverse((0, e)));
        }
        while let Some(std::cmp::Reverse((d, e))) = todo.pop() {
            if d > far[e as usize] {
                continue;
            }
            for o in beside(e).into_iter().filter(|&o| !self.void[o as usize]) {
                let n = d + cost(o);
                if n < far[o as usize] {
                    (far[o as usize], from[o as usize]) = (n, e);
                    todo.push(std::cmp::Reverse((n, o)));
                }
            }
        }
        let mut way = HashSet::new();
        for (name, v) in &lost {
            let Some(&end) = v.iter().filter(|&&e| far[e as usize] < u64::MAX).min_by_key(|&&e| far[e as usize]) else { continue };
            let mut e = end;
            while e != u32::MAX {
                way.insert(e);
                way.extend(beside(e));
                e = from[e as usize];
            }
            self.warnings.push(format!("{name} is so light that the stiffest shape would drop it: a link to a support was kept."));
        }
        let twins: Vec<u32> = self.groups.iter().filter(|g| g.iter().any(|e| way.contains(e))).flatten().copied().collect();
        way.extend(twins);
        let new: Vec<usize> = way.into_iter().map(|e| e as usize).filter(|&e| !self.keep[e] && !self.void[e]).collect();
        new.iter().for_each(|&e| self.keep[e] = true);
        new.len()
    }

    /// Judge the finished design: regions, warnings, number of connected pieces, loads that reach a support.
    pub fn judge(&self, mesh: &Mesh, density: &[f64], threshold: f64) -> (Vec<Region>, Vec<String>, usize, usize) {
        let solid = |e: usize| density[e] >= threshold;
        let reach = self.reached(mesh, solid);
        let mut warnings = self.warnings.clone();
        let regions = self
            .regions
            .iter()
            .map(|(r, v)| {
                let mut r = r.clone();
                let out = r.role == "keep_out";
                r.respected = v.iter().all(|&e| solid(e as usize) != out);
                if !out && !self.supports.is_empty() {
                    let ok = v.iter().all(|&e| reach[e as usize]);
                    r.connected = Some(ok);
                    if !ok {
                        warnings.push(format!("Keep region '{}' is not joined to a support: nothing pulls material towards it. Put a load on it, or add a keep body that joins it.", r.name));
                    }
                }
                r
            })
            .collect();
        let held = self.loads.iter().filter(|(_, v)| v.iter().any(|&e| reach[e as usize])).count();
        for (l, _) in self.loads.iter().filter(|(_, v)| !v.iter().any(|&e| reach[e as usize])) {
            warnings.push(format!("{l} is not joined to a support in the finished shape: keep more material or run more iterations."));
        }
        let mut seen = vec![false; density.len()];
        let mut pieces = 0;
        for e in 0..density.len() {
            if solid(e) && !seen[e] {
                pieces += 1;
                for (s, f) in seen.iter_mut().zip(flood(mesh, &[e as u32], &solid)) {
                    *s |= f;
                }
                if pieces == 100 {
                    break; // plainly in bits: no need for the exact number
                }
            }
        }
        if pieces > 1 {
            warnings.push(format!("The shape is in {}{pieces} separate pieces.", if pieces == 100 { "at least " } else { "" }));
        }
        (regions, warnings, pieces, held)
    }
}

/// Groups that hold together whatever either set of groups holds together.
fn unite(n: usize, a: &[Vec<u32>], b: &[Vec<u32>]) -> Vec<Vec<u32>> {
    let mut up: Vec<u32> = (0..n as u32).collect();
    fn root(up: &mut [u32], mut e: u32) -> u32 {
        while up[e as usize] != e {
            up[e as usize] = up[up[e as usize] as usize];
            e = up[e as usize];
        }
        e
    }
    for g in a.iter().chain(b) {
        for &e in &g[1..] {
            let (p, q) = (root(&mut up, g[0]), root(&mut up, e));
            up[p.max(q) as usize] = p.min(q);
        }
    }
    let mut out: HashMap<u32, Vec<u32>> = HashMap::new();
    for &e in a.iter().chain(b).flatten() {
        out.entry(root(&mut up, e)).or_default().push(e);
    }
    let mut v: Vec<Vec<u32>> = out.into_values().collect();
    for g in &mut v {
        g.sort_unstable();
        g.dedup();
    }
    v.sort_unstable();
    v
}

/// Element of every grid cell (`u32::MAX`: none).
fn grid(mesh: &Mesh) -> Vec<u32> {
    let mut g = vec![u32::MAX; mesh.dims.iter().product()];
    for (e, c) in mesh.elem_cell.iter().enumerate() {
        g[c[0] as usize + mesh.dims[0] * (c[1] as usize + mesh.dims[1] * c[2] as usize)] = e as u32;
    }
    g
}

fn at(mesh: &Mesh, g: &[u32], c: [i64; 3]) -> Option<u32> {
    if (0..3).any(|k| c[k] < 0 || c[k] >= mesh.dims[k] as i64) {
        return None;
    }
    let e = g[c[0] as usize + mesh.dims[0] * (c[1] as usize + mesh.dims[1] * c[2] as usize)];
    (e != u32::MAX).then_some(e)
}

fn flood(mesh: &Mesh, from: &[u32], solid: &impl Fn(usize) -> bool) -> Vec<bool> {
    let g = grid(mesh);
    let mut seen = vec![false; mesh.elems.len()];
    let mut todo: Vec<u32> = from.iter().copied().filter(|&e| solid(e as usize)).collect();
    for &e in &todo {
        seen[e as usize] = true;
    }
    while let Some(e) = todo.pop() {
        let c = mesh.elem_cell[e as usize].map(|v| v as i64);
        for d in 0..6 {
            let mut q = c;
            q[d / 2] += if d % 2 == 0 { -1 } else { 1 };
            if let Some(o) = at(mesh, &g, q)
                && !seen[o as usize]
                && solid(o as usize)
            {
                seen[o as usize] = true;
                todo.push(o);
            }
        }
    }
    seen
}

/// Elements whose centre lies within `depth` behind the faces; always the element of the face itself.
fn layer_behind(mesh: &Mesh, centers: &[V3], faces: &[String], depth: f64) -> Result<Vec<u32>> {
    if !(depth.is_finite() && depth > 0.0) {
        bail!("keep_depth_mm must be > 0");
    }
    let g = grid(mesh);
    let h = mesh.h;
    let reach = (depth / h).ceil().min(1e6) as i64;
    let ids = mesh.resolve_faces(faces)?;
    // a reach of many cells around every face would never finish
    if ids.len() as f64 * (reach as f64).powi(3) * 4.0 > 4e9 {
        bail!("keep_depth_mm = {depth} is {reach} elements deep: use a keep body for a region this thick");
    }
    let mut set: HashSet<u32> = ids
        .into_par_iter()
        .flat_map_iter(|f| {
            let bf = &mesh.faces[f as usize];
            let e = bf.elem;
            let mut v = vec![e];
            let (a, sign) = (bf.dir as usize / 2, if bf.dir % 2 == 1 { -1i64 } else { 1 });
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            if let Some(cell) = mesh.elem_cell.get(e as usize) {
                for n in 0..reach {
                    for i in -reach..=reach {
                        for j in -reach..=reach {
                            // distance from the element centre to the face's square
                            let side = |s: i64| ((s.abs() as f64) - 0.5).max(0.0) * h;
                            if ((n as f64 + 0.5) * h).hypot(side(i)).hypot(side(j)) > depth * (1.0 + 1e-9) {
                                continue;
                            }
                            let mut q = cell.map(|x| x as i64);
                            q[a] += sign * n;
                            q[b] += i;
                            q[c] += j;
                            v.extend(at(mesh, &g, q));
                        }
                    }
                }
            }
            v
        })
        .collect();
    set.retain(|&e| (e as usize) < centers.len());
    let mut v: Vec<u32> = set.into_iter().collect();
    v.sort_unstable();
    Ok(v)
}

/// Group the elements that symmetry makes equal, and spread keep and empty space over each group.
fn symmetry(mesh: &Mesh, centers: &[V3], rules: &Rules, keep: &mut [bool], void: &mut [bool], warnings: &mut Vec<String>) -> Result<Vec<Vec<u32>>> {
    if rules.mirror.is_empty() && rules.repeat.is_none() {
        return Ok(vec![]);
    }
    if !rules.mirror.is_empty() && rules.repeat.is_some() {
        bail!("give either mirror planes or a repeat around an axis, not both");
    }
    let h = mesh.h;
    let cell = |p: V3| -> [i64; 3] { std::array::from_fn(|k| ((p[k] - mesh.origin[k]) / h + 1e-6).floor() as i64) };
    let g = grid(mesh);
    // the image of a point under each generator, and its place in the one part that is repeated
    type Map<'a> = Box<dyn Fn(V3) -> V3 + Sync + 'a>;
    let mut images: Vec<(String, Map)> = Vec::new();
    for (i, &(a, x)) in rules.mirror.iter().enumerate() {
        if !x.is_finite() || rules.mirror[..i].iter().any(|m| m.0 == a) {
            bail!("give at most one mirror plane per axis, at a finite position");
        }
        images.push((format!("the mirror plane {} = {x} mm", ["x", "y", "z"][a]), Box::new(move |mut p| { p[a] = 2.0 * x - p[a]; p })));
    }
    let turn = |r: &Repeat, p: V3, angle: f64| {
        let (b, c) = ((r.axis + 1) % 3, (r.axis + 2) % 3);
        let (u, v) = (p[b] - r.center[b], p[c] - r.center[c]);
        let mut q = p;
        q[b] = r.center[b] + u * angle.cos() - v * angle.sin();
        q[c] = r.center[c] + u * angle.sin() + v * angle.cos();
        q
    };
    if let Some(r) = &rules.repeat {
        if !(2..=64).contains(&r.count) || r.center.iter().any(|c| !c.is_finite()) {
            bail!("repeat needs a count of 2 to 64 and a finite center");
        }
        images.push((format!("the {}-fold repeat around {}", r.count, ["x", "y", "z"][r.axis]), Box::new(move |p| turn(r, p, std::f64::consts::TAU / r.count as f64))));
    }
    for (what, f) in &images {
        let (mut none, mut off) = (0usize, false);
        for p in centers {
            let q = f(*p);
            let c = cell(q);
            none += at(mesh, &g, c).is_none() as usize;
            off |= (0..3).any(|k| (mesh.origin[k] + (c[k] as f64 + 0.5) * h - q[k]).abs() > 1e-4 * h);
        }
        let share = none as f64 / centers.len().max(1) as f64;
        if share > 0.5 {
            bail!("{what} does not fit the design space: {:.0}% of it has no counterpart", share * 100.0);
        }
        if none > 0 {
            warnings.push(format!("{:.1}% of the design space has no counterpart under {what}.", (share * 100.0).max(0.1)));
        }
        if off {
            warnings.push(format!("The elements do not line up with {what}, so the copies are equal only to within an element."));
        }
    }
    let home = |p: V3| -> [i64; 3] {
        let mut q = p;
        for &(a, x) in &rules.mirror {
            q[a] = x - (q[a] - x).abs();
        }
        if let Some(r) = &rules.repeat {
            let (b, c) = ((r.axis + 1) % 3, (r.axis + 2) % 3);
            let step = std::f64::consts::TAU / r.count as f64;
            let t = (p[c] - r.center[c]).atan2(p[b] - r.center[b]).rem_euclid(std::f64::consts::TAU);
            q = turn(r, p, -step * ((t / step + 1e-9).floor() as usize % r.count) as f64);
        }
        cell(q)
    };
    let keys: Vec<[i64; 3]> = centers.par_iter().map(|p| home(*p)).collect();
    let mut index: HashMap<[i64; 3], usize> = HashMap::new();
    let mut groups: Vec<Vec<u32>> = Vec::new();
    for (e, k) in keys.into_iter().enumerate() {
        let i = *index.entry(k).or_insert_with(|| {
            groups.push(vec![]);
            groups.len() - 1
        });
        groups[i].push(e as u32);
    }
    let mut mixed = 0usize;
    for v in &groups {
        let (k, o) = (v.iter().any(|&e| keep[e as usize]), v.iter().any(|&e| void[e as usize]));
        if k && o {
            mixed += v.len();
        }
        for &e in v {
            let e = e as usize;
            if k && !void[e] {
                keep[e] = true;
            } else if o && !keep[e] {
                void[e] = true;
            }
        }
    }
    if mixed > 0 {
        warnings.push(format!("{mixed} elements are not symmetric: a kept or loaded place on one side is kept empty on another."));
    }
    Ok(groups)
}
