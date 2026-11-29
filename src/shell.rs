//! Shell elements for sheet bodies (P2.11).
//!
//! Sheet bodies (`Shape::Plate`, `Shape::CylShell`, or an open STEP surface) are meshed with
//! four-node MITC4 shells (Dvorkin & Bathe 1984): a degenerated-continuum quadrilateral with
//! nodal directors, six global dofs per node (three translations, three rotations), 2×2×2
//! Gauss integration and assumed transverse shear strains tied at the edge mid-points, which
//! removes shear locking in thin plates and shells. The rotation about the director (drilling)
//! has no stiffness of its own and gets a small penalty.
//!
//! Shell nodes are appended to `Mesh::nodes` after the solid nodes and each shell quad is also a
//! `BFace` (owner element `SHELL_ELEM`), so rendering, picking, face selection, pressure and
//! nodal result fields work unchanged. Rotations live on pseudo-nodes after the mesh nodes in
//! the structural system (`StructuralCouplings`). Shell nodes that lie in or on a solid are tied
//! to it (translations to the trilinear field, rotations to ½ curl u), which bonds sheet edges
//! to solid faces and carries moments.

use crate::geometry::{Body, Op, Role, Shape, V3, add, cross, dot, norm, normalize, scale, sub};
use crate::mesh::{BFace, Mesh, PatchInfo};
use crate::model::{Load, Model};
use anyhow::{Result, bail};
use std::collections::HashMap;

/// Thickness [mm] given to a STEP sheet body that has none set.
pub const DEFAULT_THICKNESS_MM: f64 = 1.0;
/// Owner element of a shell quad's boundary face.
pub const SHELL_ELEM: u32 = u32::MAX;
/// Largest number of shell quads in one model.
pub const MAX_SHELL_QUADS: usize = 120_000;
/// Shear correction factor.
const KAPPA: f64 = 5.0 / 6.0;
/// Drilling stiffness relative to the element's largest rotational stiffness.
const DRILL: f64 = 1e-4;

#[derive(Clone, Debug)]
pub struct ShellQuad {
    /// Mesh node ids, counter-clockwise about the shell normal.
    pub nodes: [u32; 4],
    /// Unit director (shell normal) at each corner.
    pub dirs: [V3; 4],
    pub body: u16,
    pub mat: u16,
    pub thickness_mm: f64,
}

/// A named sheet edge or corner (selectable like a face, e.g. "Plate1.edge0").
#[derive(Clone, Debug)]
pub struct ShellLine {
    pub name: String,
    pub patch: u32,
    pub nodes: Vec<u32>,
    /// Tributary length [mm] of each node (1 for a corner).
    pub weights: Vec<f64>,
    pub corner: bool,
}

#[derive(Clone, Debug, Default)]
pub struct ShellMesh {
    pub quads: Vec<ShellQuad>,
    /// Shell nodes are `mesh.nodes[first_node..]`.
    pub first_node: usize,
    /// Boundary face of quad q is `mesh.faces[first_face + q]`.
    pub first_face: usize,
    pub lines: Vec<ShellLine>,
}

impl ShellMesh {
    pub fn is_empty(&self) -> bool {
        self.quads.is_empty()
    }
    pub fn n_nodes(&self, mesh_nodes: usize) -> usize {
        if self.quads.is_empty() { 0 } else { mesh_nodes - self.first_node }
    }
    pub fn is_shell_node(&self, n: u32) -> bool {
        !self.quads.is_empty() && n as usize >= self.first_node
    }
    pub fn face_quad(&self, fi: usize) -> Option<usize> {
        (fi >= self.first_face && fi < self.first_face + self.quads.len()).then(|| fi - self.first_face)
    }
}

/// Indices of the sheet bodies of a model.
pub fn sheet_bodies(bodies: &[Body]) -> Vec<usize> {
    bodies.iter().enumerate().filter(|(_, b)| b.role == Role::Solid && b.op == Op::Add && b.shape.is_sheet()).map(|(i, _)| i).collect()
}

// ---------------------------------------------------------------------------------------------
// Meshing
// ---------------------------------------------------------------------------------------------

/// Surface mesh of one sheet body before it is merged into the mesh.
struct Sheet {
    pts: Vec<V3>,
    quads: Vec<([usize; 4], [V3; 4], usize)>,
    /// Surface patch names (relative to the body).
    surfaces: Vec<String>,
    /// (name, ordered node list, corner?)
    lines: Vec<(String, Vec<usize>, bool)>,
}

fn grid_sheet(ns: usize, nt: usize, closed_s: bool, point: impl Fn(f64, f64) -> V3, normal: impl Fn(f64, f64) -> V3) -> Sheet {
    let ncol = if closed_s { ns } else { ns + 1 };
    let id = |i: usize, j: usize| (i % ncol) + ncol * j;
    let mut pts = Vec::with_capacity(ncol * (nt + 1));
    for j in 0..=nt {
        for i in 0..ncol {
            pts.push(point(i as f64 / ns as f64, j as f64 / nt as f64));
        }
    }
    let mut quads = Vec::with_capacity(ns * nt);
    for j in 0..nt {
        for i in 0..ns {
            let c = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
            let n = c.map(|(a, b)| id(a, b));
            let d = c.map(|(a, b)| normal(a as f64 / ns as f64, b as f64 / nt as f64));
            quads.push((n, d, 0));
        }
    }
    let mut lines = vec![
        ("edge0".to_string(), (0..=ns).map(|i| id(i, 0)).collect::<Vec<_>>(), false),
        ("edge2".to_string(), (0..=ns).map(|i| id(i, nt)).collect(), false),
    ];
    if !closed_s {
        lines.push(("edge1".into(), (0..=nt).map(|j| id(ns, j)).collect(), false));
        lines.push(("edge3".into(), (0..=nt).map(|j| id(0, j)).collect(), false));
        for (k, (i, j)) in [(0, 0), (ns, 0), (ns, nt), (0, nt)].into_iter().enumerate() {
            lines.push((format!("corner{k}"), vec![id(i, j)], true));
        }
    }
    lines.sort_by(|a, b| a.0.cmp(&b.0));
    Sheet { pts, quads, surfaces: vec!["face".into()], lines }
}

fn divisions(len: f64, h: f64) -> usize {
    ((len / h) - 1e-6).ceil().clamp(1.0, 4000.0) as usize
}

fn primitive_sheet(shape: &Shape, h: f64) -> Option<Sheet> {
    match shape {
        Shape::Plate { origin, u, v, .. } => {
            let n = normalize(cross(*u, *v));
            let (o, u, v) = (*origin, *u, *v);
            Some(grid_sheet(divisions(norm(u), h), divisions(norm(v), h), false, move |s, t| add(o, add(scale(u, s), scale(v, t))), move |_, _| n))
        }
        Shape::CylShell { axis, radius, length, start_deg, span_deg, .. } => {
            let closed = *span_deg >= 360.0 - 1e-9;
            let arc = radius * span_deg.to_radians();
            let ns = divisions(arc, h).max(if closed { 8 } else { 2 });
            let nt = divisions(*length, h);
            let a = axis.idx();
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            let (st, sp) = (*start_deg, *span_deg);
            let normal = move |s: f64, _t: f64| {
                let th = (st + s * sp).to_radians();
                let mut n = [0.0; 3];
                n[b] = th.cos();
                n[c] = th.sin();
                n
            };
            Some(grid_sheet(ns, nt, closed, |s, t| shape.cyl_shell_point(s, t), normal))
        }
        _ => None,
    }
}

/// Quantised position key for merging coincident points.
fn pkey(p: V3, tol: f64) -> [i64; 3] {
    p.map(|v| (v / tol).round() as i64)
}

struct Merger {
    tol: f64,
    map: HashMap<[i64; 3], usize>,
    pts: Vec<V3>,
}

impl Merger {
    fn new(tol: f64) -> Self {
        Merger { tol, map: HashMap::new(), pts: Vec::new() }
    }
    fn id(&mut self, p: V3) -> usize {
        let k = pkey(p, self.tol);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(&i) = self.map.get(&[k[0] + dx, k[1] + dy, k[2] + dz])
                        && norm(sub(self.pts[i], p)) <= self.tol {
                            return i;
                        }
                }
            }
        }
        let i = self.pts.len();
        self.pts.push(p);
        self.map.insert(k, i);
        i
    }
}

/// Shell mesh of an open STEP surface: triangles are refined to the element size, each split into
/// three quads, orientations made consistent, and boundary loops become edge0, edge1, ….
fn step_sheet(d: &crate::step::StepData, h: f64) -> Result<Sheet> {
    let tris = &d.mesh.tris;
    if tris.is_empty() {
        bail!("STEP sheet '{}' has no triangles", d.part_name);
    }
    let span = norm(sub(d.mesh.max, d.mesh.min)).max(1e-9);
    let tol = (1e-5 * span).max(1e-9);
    // 1. merge the kernel triangles and make their winding consistent across shared edges
    let mut mg = Merger::new(tol);
    let mut tv: Vec<[usize; 3]> = tris.iter().map(|t| t.map(|p| mg.id(p))).collect();
    let base_pts = mg.pts.clone();
    let mut edge_tris: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (ti, t) in tv.iter().enumerate() {
        for e in 0..3 {
            let (a, b) = (t[e], t[(e + 1) % 3]);
            edge_tris.entry((a.min(b), a.max(b))).or_default().push(ti);
        }
    }
    let mut seen = vec![false; tv.len()];
    for start in 0..tv.len() {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let mut comp = vec![start];
        let mut stack = vec![start];
        while let Some(ti) = stack.pop() {
            let t = tv[ti];
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                for &tj in &edge_tris[&(a.min(b), a.max(b))] {
                    if tj == ti || seen[tj] {
                        continue;
                    }
                    // a consistent neighbour traverses the shared edge as b -> a
                    let u = tv[tj];
                    let same_dir = (0..3).any(|k| u[k] == a && u[(k + 1) % 3] == b);
                    if same_dir {
                        tv[tj].swap(1, 2);
                    }
                    seen[tj] = true;
                    comp.push(tj);
                    stack.push(tj);
                }
            }
        }
        // keep the orientation most triangles of the component had in the kernel
        let agree: f64 = comp
            .iter()
            .map(|&ti| {
                let t = tv[ti];
                let n = cross(sub(base_pts[t[1]], base_pts[t[0]]), sub(base_pts[t[2]], base_pts[t[0]]));
                dot(n, d.mesh.normals[ti]).signum() * norm(n)
            })
            .sum();
        if agree < 0.0 {
            for &ti in &comp {
                tv[ti].swap(1, 2);
            }
        }
    }
    // 2. uniform refinement to the element size, then three quads per triangle
    let max_edge = tv.iter().flat_map(|t| (0..3).map(move |e| (t[e], t[(e + 1) % 3]))).map(|(a, b)| norm(sub(base_pts[a], base_pts[b]))).fold(0.0, f64::max);
    let mut n = ((max_edge / (2.0 * h)).ceil() as usize).max(1);
    while n > 1 && tv.len() * n * n * 3 > MAX_SHELL_QUADS {
        n -= 1;
    }
    let mut mg = Merger::new(tol);
    let mut quads = Vec::new();
    for (ti, t) in tv.iter().enumerate() {
        let [a, b, c] = t.map(|i| base_pts[i]);
        let at = |i: usize, j: usize| add(a, add(scale(sub(b, a), i as f64 / n as f64), scale(sub(c, a), j as f64 / n as f64)));
        let mut subs: Vec<[V3; 3]> = Vec::new();
        for j in 0..n {
            for i in 0..(n - j) {
                subs.push([at(i, j), at(i + 1, j), at(i, j + 1)]);
                if i + j + 1 < n {
                    subs.push([at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
                }
            }
        }
        let seg = d.mesh.segment[ti] as usize;
        for s in subs {
            let m = |p: V3, q: V3| scale(add(p, q), 0.5);
            let g = scale(add(s[0], add(s[1], s[2])), 1.0 / 3.0);
            let (mab, mbc, mca) = (m(s[0], s[1]), m(s[1], s[2]), m(s[2], s[0]));
            for q in [[s[0], mab, g, mca], [s[1], mbc, g, mab], [s[2], mca, g, mbc]] {
                quads.push((q.map(|p| mg.id(p)), seg));
            }
        }
    }
    let pts = mg.pts;
    // 3. directors: area-weighted quad normals averaged per node within each B-rep face
    let mut nsum: HashMap<(usize, usize), V3> = HashMap::new();
    for (q, seg) in &quads {
        let x = q.map(|i| pts[i]);
        let an = cross(sub(x[2], x[0]), sub(x[3], x[1]));
        for &i in q {
            let e = nsum.entry((i, *seg)).or_insert([0.0; 3]);
            *e = add(*e, an);
        }
    }
    let sq: Vec<([usize; 4], [V3; 4], usize)> = quads.iter().map(|(q, seg)| (*q, q.map(|i| normalize(nsum[&(i, *seg)])), *seg)).collect();
    // 4. boundary loops
    let mut ecount: HashMap<(usize, usize), (usize, usize, u32)> = HashMap::new();
    for (q, _, _) in &sq {
        for e in 0..4 {
            let (a, b) = (q[e], q[(e + 1) % 4]);
            let ent = ecount.entry((a.min(b), a.max(b))).or_insert((a, b, 0));
            ent.2 += 1;
        }
    }
    let mut next: HashMap<usize, Vec<usize>> = HashMap::new();
    for &(a, b, c) in ecount.values() {
        if c == 1 {
            next.entry(a).or_default().push(b);
        }
    }
    let mut starts: Vec<usize> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut used: std::collections::HashSet<(usize, usize)> = std::collections::HashSet::new();
    let mut loops: Vec<Vec<usize>> = Vec::new();
    for s in starts {
        let Some(nb) = next.get(&s) else { continue };
        for &first in nb {
            if used.contains(&(s, first)) {
                continue;
            }
            let mut lp = vec![s];
            let (mut a, mut b) = (s, first);
            loop {
                used.insert((a, b));
                if b == s {
                    lp.push(b);
                    break;
                }
                lp.push(b);
                let Some(cand) = next.get(&b).and_then(|v| v.iter().copied().find(|&c| !used.contains(&(b, c)))) else { break };
                a = b;
                b = cand;
                let _ = a;
            }
            loops.push(lp);
        }
    }
    // split each loop at sharp corners (> 30° turn) so a rectangle has four edges
    let mut pieces: Vec<Vec<usize>> = Vec::new();
    for lp in loops {
        let closed = lp.len() > 2 && lp.first() == lp.last();
        let ring: Vec<usize> = if closed { lp[..lp.len() - 1].to_vec() } else { lp.clone() };
        let m = ring.len();
        let sharp = |k: usize| -> bool {
            if !closed && (k == 0 || k + 1 == m) {
                return false;
            }
            let (a, b, c) = (pts[ring[(k + m - 1) % m]], pts[ring[k]], pts[ring[(k + 1) % m]]);
            dot(normalize(sub(b, a)), normalize(sub(c, b))) < 30f64.to_radians().cos()
        };
        let cuts: Vec<usize> = (0..m).filter(|&k| sharp(k)).collect();
        if cuts.is_empty() {
            pieces.push(lp);
            continue;
        }
        if closed {
            for (i, &c0) in cuts.iter().enumerate() {
                let c1 = cuts[(i + 1) % cuts.len()];
                let mut piece = vec![ring[c0]];
                let mut k = c0;
                loop {
                    k = (k + 1) % m;
                    piece.push(ring[k]);
                    if k == c1 {
                        break;
                    }
                }
                pieces.push(piece);
            }
        } else {
            let mut start = 0;
            for &c in cuts.iter().chain(std::iter::once(&(m - 1))) {
                if c > start {
                    pieces.push(ring[start..=c].to_vec());
                }
                start = c;
            }
        }
    }
    let len = |l: &Vec<usize>| l.windows(2).map(|w| norm(sub(pts[w[0]], pts[w[1]]))).sum::<f64>();
    let ctr = |l: &Vec<usize>| scale(l.iter().fold([0.0; 3], |a, &i| add(a, pts[i])), 1.0 / l.len().max(1) as f64);
    // longest first; equal lengths ordered by their centre (x, then y, then z)
    pieces.sort_by(|x, y| {
        let (lx, ly) = (len(x), len(y));
        if (lx - ly).abs() > 1e-6 * lx.max(ly) {
            return ly.total_cmp(&lx);
        }
        let (cx, cy) = (ctr(x), ctr(y));
        (0..3).map(|k| (cx[k] * 1e6).round().total_cmp(&(cy[k] * 1e6).round())).find(|o| o.is_ne()).unwrap_or(std::cmp::Ordering::Equal)
    });
    let lines = pieces.into_iter().enumerate().map(|(k, l)| (format!("edge{k}"), l, false)).collect();
    Ok(Sheet { pts, quads: sq, surfaces: d.patch_names(), lines })
}

/// Mesh all sheet bodies and append them to `mesh` (nodes, faces, patches, `mesh.shell`).
/// `sizes`: per-body shell element size overrides [mm] (from mesh refinements on sheet bodies).
pub fn append_shells(mesh: &mut Mesh, bodies: &[Body], h: f64, sizes: &[(String, f64)]) -> Result<()> {
    let sheets = sheet_bodies(bodies);
    if sheets.is_empty() {
        return Ok(());
    }
    let hmin = sizes.iter().map(|(_, v)| *v).fold(h, f64::min).max(h / 64.0);
    let tol = 1e-3 * hmin;
    let mut mg = Merger::new(tol);
    // pre-seed with nothing: shell nodes are separate from solid nodes (bonded through ties)
    let mut quads = Vec::new();
    let mut lines: Vec<(String, Vec<usize>, bool, usize)> = Vec::new();
    let mut surf_patch: Vec<(String, usize, usize)> = Vec::new(); // (name, body, index in body patch list)
    for &bi in &sheets {
        let body = &bodies[bi];
        let hb = sizes.iter().filter(|(n, _)| n.eq_ignore_ascii_case(&body.name)).map(|(_, v)| *v).fold(h, f64::min).max(h / 64.0);
        let sheet = match &body.shape {
            Shape::Step { data: Some(d), .. } => step_sheet(d, hb)?,
            s => primitive_sheet(s, hb).ok_or_else(|| anyhow::anyhow!("body '{}' is not a sheet", body.name))?,
        };
        let thickness = body.shape.sheet_thickness().unwrap_or(DEFAULT_THICKNESS_MM);
        let mat = mesh.materials.iter().position(|m| m.name == body.material).unwrap_or(0) as u16;
        let ids: Vec<usize> = sheet.pts.iter().map(|&p| mg.id(p)).collect();
        let names = body.shape.patch_names();
        let base = surf_patch.len();
        for s in &sheet.surfaces {
            let idx = names.iter().position(|n| n == s).unwrap_or(0);
            surf_patch.push((format!("{}.{}", body.name, s), bi, idx));
        }
        for (q, d, seg) in sheet.quads {
            quads.push((q.map(|i| ids[i]), d, bi as u16, mat, thickness, base + seg.min(sheet.surfaces.len().saturating_sub(1))));
        }
        for (name, nodes, corner) in sheet.lines {
            lines.push((format!("{}.{}", body.name, name), nodes.into_iter().map(|i| ids[i]).collect(), corner, bi));
        }
    }
    if quads.len() > MAX_SHELL_QUADS {
        bail!("sheet bodies need {} shell elements (limit {MAX_SHELL_QUADS}); use a larger element size", quads.len());
    }
    let first_node = mesh.nodes.len();
    mesh.nodes.extend(mg.pts.iter().copied());
    let gid = |i: usize| (first_node + i) as u32;
    // surface patches
    let first_patch = mesh.patches.len() as u32;
    let mut sums: Vec<(f64, V3, V3, usize)> = vec![(0.0, [0.0; 3], [0.0; 3], 0); surf_patch.len()];
    let first_face = mesh.faces.len();
    let mut sq = Vec::with_capacity(quads.len());
    for (q, d, body, mat, t, sp) in quads {
        let nodes = q.map(gid);
        let x = q.map(|i| mg.pts[i]);
        let an = scale(cross(sub(x[2], x[0]), sub(x[3], x[1])), 0.5);
        let area = norm(an);
        let c = scale(add(add(x[0], x[1]), add(x[2], x[3])), 0.25);
        let nrm = normalize(an);
        let a = (0..3).max_by(|&i, &j| nrm[i].abs().total_cmp(&nrm[j].abs())).unwrap_or(2);
        let dir = (2 * a + usize::from(nrm[a] > 0.0)) as u8;
        mesh.faces.push(BFace { elem: SHELL_ELEM, nodes, dir, patch: first_patch + sp as u32, center: c, outer: false });
        let s = &mut sums[sp];
        s.0 += area;
        s.1 = add(s.1, scale(c, area));
        s.2 = add(s.2, an);
        s.3 += 1;
        sq.push(ShellQuad { nodes, dirs: d, body, mat, thickness_mm: t });
    }
    for ((name, bi, idx), (area, cs, ns, nf)) in surf_patch.iter().zip(&sums) {
        mesh.patches.push(PatchInfo { name: name.clone(), area_mm2: *area, centroid: scale(*cs, 1.0 / area.max(1e-300)), normal: normalize(*ns), n_faces: *nf });
        mesh.patch_src.push((*bi as u32, *idx as u32));
    }
    let mut out_lines = Vec::new();
    for (name, nodes, corner, bi) in lines {
        let p: Vec<V3> = nodes.iter().map(|&i| mg.pts[i]).collect();
        let mut w = vec![0.0; nodes.len()];
        if corner {
            w.fill(1.0);
        } else {
            for k in 0..p.len().saturating_sub(1) {
                let l = norm(sub(p[k + 1], p[k]));
                w[k] += 0.5 * l;
                w[k + 1] += 0.5 * l;
            }
        }
        // closed loops list the start node twice: fold its weight together
        let mut gnodes: Vec<u32> = nodes.iter().map(|&i| gid(i)).collect();
        if gnodes.len() > 1 && gnodes.first() == gnodes.last() {
            let wl = w.pop().unwrap_or(0.0);
            w[0] += wl;
            gnodes.pop();
        }
        let c = scale(p.iter().fold([0.0; 3], |a, &b| add(a, b)), 1.0 / p.len().max(1) as f64);
        let patch = mesh.patches.len() as u32;
        let idx = bodies[bi].shape.patch_names().iter().position(|n| name.ends_with(&format!(".{n}"))).unwrap_or(0);
        mesh.patches.push(PatchInfo { name: name.clone(), area_mm2: 0.0, centroid: c, normal: [0.0; 3], n_faces: 0 });
        mesh.patch_src.push((bi as u32, idx as u32));
        out_lines.push(ShellLine { name, patch, nodes: gnodes, weights: w, corner });
    }
    mesh.shell = ShellMesh { quads: sq, first_node, first_face, lines: out_lines };
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// MITC4 element
// ---------------------------------------------------------------------------------------------

const GP: f64 = 0.577_350_269_189_625_8;
const RS: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];

/// Element geometry in SI units: mid-surface corners [m], unit directors, thickness [m].
#[derive(Clone, Copy)]
pub struct Geo {
    pub x: [V3; 4],
    pub v: [V3; 4],
    pub a: f64,
}

fn shape(r: f64, s: f64) -> ([f64; 4], [f64; 4], [f64; 4]) {
    let mut h = [0.0; 4];
    let mut hr = [0.0; 4];
    let mut hs = [0.0; 4];
    for k in 0..4 {
        let (rk, sk) = (RS[k][0], RS[k][1]);
        h[k] = 0.25 * (1.0 + rk * r) * (1.0 + sk * s);
        hr[k] = 0.25 * rk * (1.0 + sk * s);
        hs[k] = 0.25 * sk * (1.0 + rk * r);
    }
    (h, hr, hs)
}

/// Covariant base vectors g_r, g_s, g_t at (r, s, t).
fn basis(g: &Geo, r: f64, s: f64, t: f64) -> [V3; 3] {
    let (h, hr, hs) = shape(r, s);
    let mut b = [[0.0; 3]; 3];
    for k in 0..4 {
        let p = add(g.x[k], scale(g.v[k], 0.5 * t * g.a));
        b[0] = add(b[0], scale(p, hr[k]));
        b[1] = add(b[1], scale(p, hs[k]));
        b[2] = add(b[2], scale(g.v[k], 0.5 * g.a * h[k]));
    }
    b
}

/// Dof order of the element: [u0, u1, u2, u3 (3 each), θ0, θ1, θ2, θ3 (3 each)].
const ND: usize = 24;

/// Covariant strain rows [ε_rr, ε_ss, 2ε_rs, 2ε_rt, 2ε_st] × 24 dofs at (r, s, t).
fn cov_rows(g: &Geo, r: f64, s: f64, t: f64) -> [[f64; ND]; 5] {
    let (h, hr, hs) = shape(r, s);
    let [gr, gs, gt] = basis(g, r, s, t);
    let mut rows = [[0.0; ND]; 5];
    for k in 0..4 {
        for c in 0..3 {
            let mut e = [0.0; 3];
            e[c] = 1.0;
            // translation dof
            let (ur, us) = (scale(e, hr[k]), scale(e, hs[k]));
            let col = k * 3 + c;
            rows[0][col] = dot(gr, ur);
            rows[1][col] = dot(gs, us);
            rows[2][col] = dot(gr, us) + dot(gs, ur);
            rows[3][col] = dot(gt, ur);
            rows[4][col] = dot(gt, us);
            // rotation dof: director increment θ × V
            let d = cross(e, g.v[k]);
            let f = 0.5 * g.a;
            let (ur, us, ut) = (scale(d, f * t * hr[k]), scale(d, f * t * hs[k]), scale(d, f * h[k]));
            let col = 12 + k * 3 + c;
            rows[0][col] = dot(gr, ur);
            rows[1][col] = dot(gs, us);
            rows[2][col] = dot(gr, us) + dot(gs, ur);
            rows[3][col] = dot(gr, ut) + dot(gt, ur);
            rows[4][col] = dot(gs, ut) + dot(gt, us);
        }
    }
    rows
}

/// MITC4 strain rows: transverse shears interpolated from the edge mid-point tying points.
fn mitc_rows(g: &Geo, r: f64, s: f64, t: f64) -> [[f64; ND]; 5] {
    let mut rows = cov_rows(g, r, s, t);
    let ra = cov_rows(g, 0.0, 1.0, t)[3];
    let rc = cov_rows(g, 0.0, -1.0, t)[3];
    let rb = cov_rows(g, 1.0, 0.0, t)[4];
    let rd = cov_rows(g, -1.0, 0.0, t)[4];
    for j in 0..ND {
        rows[3][j] = 0.5 * (1.0 + s) * ra[j] + 0.5 * (1.0 - s) * rc[j];
        rows[4][j] = 0.5 * (1.0 + r) * rb[j] + 0.5 * (1.0 - r) * rd[j];
    }
    rows
}

/// Local orthonormal frame (e1, e2, e3 = shell normal), covariant → local strain transform for
/// [ε11, ε22, γ12, γ13, γ23], and det J.
fn frame(b: &[V3; 3]) -> ([V3; 3], [[f64; 5]; 5], f64) {
    let j = [b[0], b[1], b[2]];
    let (jinv, det) = crate::fem::inv3(&j);
    let gi: [V3; 3] = [0, 1, 2].map(|i| [jinv[0][i], jinv[1][i], jinv[2][i]]);
    let e3 = normalize(b[2]);
    let e1 = normalize(sub(b[0], scale(e3, dot(b[0], e3))));
    let e2 = cross(e3, e1);
    let e = [e1, e2, e3];
    let c: [[f64; 3]; 3] = [0, 1, 2].map(|i| [0, 1, 2].map(|a| dot(gi[i], e[a])));
    let mut tm = [[0.0; 5]; 5];
    for (row, (a, bb, f)) in [(0usize, 0usize, 1.0), (1, 1, 1.0), (0, 1, 2.0), (0, 2, 2.0), (1, 2, 2.0)].into_iter().enumerate() {
        tm[row][0] = f * c[0][a] * c[0][bb];
        tm[row][1] = f * c[1][a] * c[1][bb];
        tm[row][2] = f * 0.5 * (c[0][a] * c[1][bb] + c[1][a] * c[0][bb]);
        tm[row][3] = f * 0.5 * (c[0][a] * c[2][bb] + c[2][a] * c[0][bb]);
        tm[row][4] = f * 0.5 * (c[1][a] * c[2][bb] + c[2][a] * c[1][bb]);
    }
    (e, tm, det)
}

fn dmat5(e: f64, nu: f64) -> [[f64; 5]; 5] {
    let c = e / (1.0 - nu * nu);
    let g = e / (2.0 * (1.0 + nu));
    let mut d = [[0.0; 5]; 5];
    d[0][0] = c;
    d[1][1] = c;
    d[0][1] = c * nu;
    d[1][0] = c * nu;
    d[2][2] = g;
    d[3][3] = KAPPA * g;
    d[4][4] = KAPPA * g;
    d
}

/// Local strain-displacement matrix B (5 × 24) at (r, s, t), the frame and det J.
fn bmat(g: &Geo, r: f64, s: f64, t: f64) -> ([[f64; ND]; 5], [V3; 3], f64) {
    let rows = mitc_rows(g, r, s, t);
    let (e, tm, det) = frame(&basis(g, r, s, t));
    let mut b = [[0.0; ND]; 5];
    for i in 0..5 {
        for k in 0..5 {
            if tm[i][k] != 0.0 {
                for j in 0..ND {
                    b[i][j] += tm[i][k] * rows[k][j];
                }
            }
        }
    }
    (b, e, det)
}

/// Element stiffness (24 × 24, row-major, dof order of `cov_rows`) [N/m, N, N·m].
pub fn stiffness(g: &Geo, e: f64, nu: f64) -> Vec<f64> {
    let d = dmat5(e, nu);
    let mut k = vec![0.0; ND * ND];
    for &r in &[-GP, GP] {
        for &s in &[-GP, GP] {
            for &t in &[-GP, GP] {
                let (b, _, det) = bmat(g, r, s, t);
                let mut db = [[0.0; ND]; 5];
                for i in 0..5 {
                    for kk in 0..5 {
                        if d[i][kk] != 0.0 {
                            for j in 0..ND {
                                db[i][j] += d[i][kk] * b[kk][j];
                            }
                        }
                    }
                }
                for i in 0..ND {
                    for j in 0..ND {
                        let mut v = 0.0;
                        for q in 0..5 {
                            v += b[q][i] * db[q][j];
                        }
                        k[i * ND + j] += v * det;
                    }
                }
            }
        }
    }
    let rmax = (12..ND).map(|i| k[i * ND + i]).fold(0.0, f64::max);
    let kd = DRILL * rmax;
    for n in 0..4 {
        let v = g.v[n];
        for a in 0..3 {
            for b in 0..3 {
                let (i, j) = (12 + n * 3 + a, 12 + n * 3 + b);
                k[i * ND + j] += kd * v[a] * v[b];
            }
        }
    }
    k
}

/// Mid-surface area [m²].
pub fn area(g: &Geo) -> f64 {
    let mut a = 0.0;
    for &r in &[-GP, GP] {
        for &s in &[-GP, GP] {
            let b = basis(g, r, s, 0.0);
            a += norm(cross(b[0], b[1]));
        }
    }
    a
}

/// Global stress tensor [Pa] (xx, yy, zz, xy, yz, xz) at (r, s, t) from element dofs `ue`.
/// On the surfaces (|t| = 1) the transverse shear stresses are zero.
pub fn stress(g: &Geo, e: f64, nu: f64, ue: &[f64; ND], r: f64, s: f64, t: f64) -> [f64; 6] {
    let (b, fr, _) = bmat(g, r, s, t);
    let d = dmat5(e, nu);
    let mut eps = [0.0; 5];
    for i in 0..5 {
        eps[i] = (0..ND).map(|j| b[i][j] * ue[j]).sum();
    }
    let mut sl = [0.0; 5];
    for i in 0..5 {
        sl[i] = (0..5).map(|k| d[i][k] * eps[k]).sum();
    }
    if t.abs() >= 1.0 - 1e-9 {
        sl[3] = 0.0;
        sl[4] = 0.0;
    }
    let loc = [[sl[0], sl[2], sl[3]], [sl[2], sl[1], sl[4]], [sl[3], sl[4], 0.0]];
    let mut gl = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut v = 0.0;
            for a in 0..3 {
                for bb in 0..3 {
                    v += fr[a][i] * loc[a][bb] * fr[bb][j];
                }
            }
            gl[i][j] = v;
        }
    }
    [gl[0][0], gl[1][1], gl[2][2], gl[0][1], gl[1][2], gl[0][2]]
}

pub fn von_mises(s: &[f64; 6]) -> f64 {
    (0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2)) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

pub fn geo_of(mesh: &Mesh, q: &ShellQuad) -> Geo {
    Geo { x: q.nodes.map(|n| mesh.nodes[n as usize].map(|v| v * 1e-3)), v: q.dirs, a: q.thickness_mm * 1e-3 }
}

// ---------------------------------------------------------------------------------------------
// Structural coupling: stiffness, mass, ties, supports, loads, results
// ---------------------------------------------------------------------------------------------

/// Shell contribution to the structural system. Rotations of shell node `n` are pseudo-node
/// `rot0 + (n - first_node)`.
#[derive(Clone, Default)]
pub struct ShellCoupling {
    pub rot0: usize,
    pub first_node: usize,
    pub n_nodes: usize,
    /// (row node, column node, 3×3 block) of the shell stiffness and the solid ties.
    blocks: Vec<(u32, u32, [f64; 9])>,
    /// Lumped mass [kg] per translational and rotational dof [kg·m²].
    mass_t: Vec<f64>,
    mass_r: Vec<f64>,
    pub tied_nodes: usize,
}

impl ShellCoupling {
    pub fn rot(&self, n: u32) -> u32 {
        (self.rot0 + n as usize - self.first_node) as u32
    }

    /// Element stiffnesses, lumped masses and shell–solid ties. Returns the coupling and the extra
    /// sparsity edges it needs.
    pub fn build(mesh: &Mesh, rot0: usize) -> Result<(Self, Vec<(u32, u32)>)> {
        let sm = &mesh.shell;
        let nn = mesh.nodes.len();
        let ns = sm.n_nodes(nn);
        let mut cp = ShellCoupling { rot0, first_node: sm.first_node, n_nodes: ns, blocks: Vec::new(), mass_t: vec![0.0; ns], mass_r: vec![0.0; ns], tied_nodes: 0 };
        if sm.is_empty() {
            return Ok((cp, Vec::new()));
        }
        use rayon::prelude::*;
        let kes: Vec<Vec<f64>> = sm
            .quads
            .par_iter()
            .map(|q| {
                let m = &mesh.materials[q.mat as usize];
                stiffness(&geo_of(mesh, q), m.youngs_modulus_gpa * 1e9, m.poisson_ratio)
            })
            .collect();
        let mut edges = Vec::new();
        cp.blocks.reserve(sm.quads.len() * 64);
        for (q, ke) in sm.quads.iter().zip(&kes) {
            let en: [u32; 8] = [q.nodes[0], q.nodes[1], q.nodes[2], q.nodes[3], cp.rot(q.nodes[0]), cp.rot(q.nodes[1]), cp.rot(q.nodes[2]), cp.rot(q.nodes[3])];
            for a in 0..8 {
                for b in 0..8 {
                    let mut blk = [0.0; 9];
                    for c in 0..3 {
                        for d in 0..3 {
                            blk[c * 3 + d] = ke[(a * 3 + c) * ND + b * 3 + d];
                        }
                    }
                    cp.blocks.push((en[a], en[b], blk));
                    if a < b {
                        edges.push((en[a], en[b]));
                    }
                }
            }
            let m = &mesh.materials[q.mat as usize];
            let g = geo_of(mesh, q);
            let ar = area(&g);
            for &n in &q.nodes {
                let i = n as usize - sm.first_node;
                cp.mass_t[i] += m.density * g.a * ar / 4.0;
                cp.mass_r[i] += m.density * g.a.powi(3) / 12.0 * ar / 4.0;
            }
        }
        // ties to solids
        if !mesh.elems.is_empty() {
            let pts: Vec<V3> = (sm.first_node..nn).map(|n| mesh.nodes[n]).collect();
            let loc = mesh.locate_points_xi(&pts);
            for (i, l) in loc.into_iter().enumerate() {
                let Some((e, xi)) = l else { continue };
                if mesh.elem_region[e] != crate::mesh::REGION_SOLID {
                    continue;
                }
                let sn = (sm.first_node + i) as u32;
                let rn = cp.rot(sn);
                let en = mesh.elems[e];
                let w = Mesh::trilin_weights(xi);
                let x = crate::fem::elem_xyz_m(mesh, e);
                let (jinv, _) = crate::fem::inv3(&crate::fem::jacobian(&x, xi));
                let grads: [V3; 8] = std::array::from_fn(|a| crate::fem::map_grad(&jinv, crate::fem::dn_dxi(a, xi)));
                let me = &mesh.materials[mesh.elem_mat[e] as usize];
                let hm = mesh.elem_h_m(e);
                let ku = 50.0 * me.youngs_modulus_gpa * 1e9 * hm;
                let kr = ku * hm * hm;
                let eye = |s: f64| [s, 0.0, 0.0, 0.0, s, 0.0, 0.0, 0.0, s];
                // translations: g = u_s - Σ w_j u_j
                let mut coef: Vec<(u32, f64)> = vec![(sn, 1.0)];
                coef.extend(en.iter().zip(&w).map(|(&n, &wj)| (n, -wj)));
                for &(a, ca) in &coef {
                    for &(b, cb) in &coef {
                        cp.blocks.push((a, b, eye(ku * ca * cb)));
                    }
                    if a != sn {
                        edges.push((sn, a));
                    }
                }
                // rotations: g = θ_s - Σ R_j u_j, R_j = ½ skew(∇N_j)
                let rj: Vec<[f64; 9]> = grads.iter().map(|gv| skew(scale(*gv, 0.5))).collect();
                cp.blocks.push((rn, rn, eye(kr)));
                for (j, &nj) in en.iter().enumerate() {
                    let r = rj[j];
                    cp.blocks.push((rn, nj, r.map(|v| -kr * v)));
                    cp.blocks.push((nj, rn, transpose(&r).map(|v| -kr * v)));
                    edges.push((rn, nj));
                    for (k, &nk) in en.iter().enumerate() {
                        let p = mat_tmul(&r, &rj[k]);
                        cp.blocks.push((nj, nk, p.map(|v| kr * v)));
                    }
                }
                cp.tied_nodes += 1;
            }
        }
        Ok((cp, edges))
    }

    pub fn apply_stiffness(&self, k: &mut crate::sparse::NodeSparse) {
        for (a, b, blk) in &self.blocks {
            k.add_block(*a as usize, *b as usize, blk);
        }
    }

    pub fn add_internal_forces(&self, u: &[f64], f: &mut [f64]) {
        for (a, b, blk) in &self.blocks {
            let (a, b) = (*a as usize, *b as usize);
            if b * 3 + 2 >= u.len() || a * 3 + 2 >= f.len() {
                continue;
            }
            for c in 0..3 {
                f[a * 3 + c] += (0..3).map(|d| blk[c * 3 + d] * u[b * 3 + d]).sum::<f64>();
            }
        }
    }

    pub fn apply_mass_diag(&self, m: &mut [f64]) {
        for i in 0..self.n_nodes {
            let n = self.first_node + i;
            let r = self.rot0 + i;
            for c in 0..3 {
                if n * 3 + c < m.len() {
                    m[n * 3 + c] += self.mass_t[i];
                }
                if r * 3 + c < m.len() {
                    m[r * 3 + c] += self.mass_r[i].max(1e-9 * self.mass_t[i]);
                }
            }
        }
    }

    /// Shell supports (rotations, edges and corners) on top of the solid ones.
    pub fn apply_bcs(&self, model: &Model, mesh: &Mesh, fixed: &mut [Option<f64>], owner: &mut [u32], support_nodes: &mut Vec<(u32, String, Vec<u32>)>) -> Result<()> {
        if mesh.shell.is_empty() {
            return Ok(());
        }
        for it in &model.loads {
            let faces = it.load.faces();
            if faces.is_empty() {
                continue;
            }
            let sel = select(mesh, faces);
            if sel.is_empty() {
                continue;
            }
            let mut add_nodes = |nodes: &[u32]| {
                if let Some(s) = support_nodes.iter_mut().find(|s| s.0 == it.id) {
                    s.2.extend_from_slice(nodes);
                    s.2.sort_unstable();
                    s.2.dedup();
                } else {
                    support_nodes.push((it.id, it.load.label().to_string(), nodes.to_vec()));
                }
            };
            match &it.load {
                Load::FixedSupport { .. } => {
                    let nodes: Vec<u32> = sel.all_nodes();
                    for &n in &nodes {
                        for c in 0..3 {
                            fixed[n as usize * 3 + c] = Some(0.0);
                            owner[n as usize * 3 + c] = it.id;
                            let r = self.rot(n) as usize * 3 + c;
                            fixed[r] = Some(0.0);
                            owner[r] = 0;
                        }
                    }
                    add_nodes(&nodes);
                }
                Load::Displacement { x, y, z, .. } => {
                    let nodes = sel.line_nodes();
                    for &n in &nodes {
                        for (c, v) in [x, y, z].iter().enumerate() {
                            if let Some(v) = v {
                                fixed[n as usize * 3 + c] = Some(v * 1e-3);
                                owner[n as usize * 3 + c] = it.id;
                            }
                        }
                    }
                    add_nodes(&nodes);
                }
                Load::Symmetry { .. } => {
                    if !sel.faces.is_empty() {
                        bail!("symmetry on a sheet body applies to its edges (e.g. '{}'), not its surface", mesh.shell.lines.first().map(|l| l.name.as_str()).unwrap_or("Plate1.edge0"));
                    }
                    let dirs = node_dirs(mesh);
                    let mut nodes_all = Vec::new();
                    for l in &sel.lines {
                        if l.corner {
                            bail!("symmetry needs a sheet edge, not a corner ('{}')", l.name);
                        }
                        let p: Vec<V3> = l.nodes.iter().map(|&n| mesh.nodes[n as usize]).collect();
                        for (k, &n) in l.nodes.iter().enumerate() {
                            let (a, b) = (k.saturating_sub(1), (k + 1).min(p.len() - 1));
                            let tng = normalize(sub(p[b], p[a]));
                            let ns = normalize(cross(tng, dirs[n as usize - mesh.shell.first_node]));
                            let ax = (0..3).max_by(|&i, &j| ns[i].abs().total_cmp(&ns[j].abs())).unwrap_or(0);
                            if ns[ax].abs() < 0.995 {
                                bail!("symmetry edge '{}' must lie in a plane normal to x, y or z", l.name);
                            }
                            let dof = n as usize * 3 + ax;
                            fixed[dof] = Some(0.0);
                            owner[dof] = it.id;
                            for c in (0..3).filter(|&c| c != ax) {
                                let r = self.rot(n) as usize * 3 + c;
                                fixed[r] = Some(0.0);
                                owner[r] = 0;
                            }
                            nodes_all.push(n);
                        }
                    }
                    add_nodes(&nodes_all);
                }
                Load::CompressionOnly { .. } => bail!("compression-only supports are not available on sheet bodies"),
                _ => {}
            }
        }
        Ok(())
    }
}

fn skew(r: V3) -> [f64; 9] {
    [0.0, -r[2], r[1], r[2], 0.0, -r[0], -r[1], r[0], 0.0]
}
fn transpose(a: &[f64; 9]) -> [f64; 9] {
    [a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]]
}
/// aᵀ b
fn mat_tmul(a: &[f64; 9], b: &[f64; 9]) -> [f64; 9] {
    let mut o = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            o[i * 3 + j] = (0..3).map(|k| a[k * 3 + i] * b[k * 3 + j]).sum();
        }
    }
    o
}

/// Average director at each shell node.
fn node_dirs(mesh: &Mesh) -> Vec<V3> {
    let sm = &mesh.shell;
    let mut d = vec![[0.0; 3]; sm.n_nodes(mesh.nodes.len())];
    for q in &sm.quads {
        for k in 0..4 {
            let i = q.nodes[k] as usize - sm.first_node;
            d[i] = add(d[i], q.dirs[k]);
        }
    }
    d.into_iter().map(normalize).collect()
}

/// Sheet entities matched by a selector list: surface faces (BFace ids) and edges / corners.
pub struct Selection<'a> {
    pub faces: Vec<u32>,
    pub lines: Vec<&'a ShellLine>,
    mesh: &'a Mesh,
}

impl Selection<'_> {
    pub fn is_empty(&self) -> bool {
        self.faces.is_empty() && self.lines.is_empty()
    }
    pub fn line_nodes(&self) -> Vec<u32> {
        let mut v: Vec<u32> = self.lines.iter().flat_map(|l| l.nodes.iter().copied()).collect();
        v.sort_unstable();
        v.dedup();
        v
    }
    pub fn all_nodes(&self) -> Vec<u32> {
        let mut v = self.line_nodes();
        v.extend(self.faces.iter().flat_map(|&f| self.mesh.faces[f as usize].nodes));
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// Resolve the sheet part of a selector list (solid faces are ignored).
pub fn select<'a>(mesh: &'a Mesh, sel: &[String]) -> Selection<'a> {
    let sm = &mesh.shell;
    let mut out = Selection { faces: Vec::new(), lines: Vec::new(), mesh };
    if sm.is_empty() {
        return out;
    }
    for s in sel {
        let sl = s.trim().to_lowercase();
        for l in &sm.lines {
            let ln = l.name.to_lowercase();
            // a whole-body selector means its surface, not its edges
            if ln == sl {
                out.lines.push(l);
            }
        }
    }
    if let Ok(fs) = mesh.resolve_faces(sel) {
        out.faces = fs.into_iter().filter(|&f| sm.face_quad(f as usize).is_some()).collect();
    } else {
        // some selectors were edges only: resolve the others one by one
        for s in sel {
            if let Ok(fs) = mesh.resolve_faces(std::slice::from_ref(s)) {
                out.faces.extend(fs.into_iter().filter(|&f| sm.face_quad(f as usize).is_some()));
            }
        }
    }
    out
}

/// Shell loads: gravity on the shell mass and forces on sheet edges / corners [N].
pub fn add_loads(model: &Model, mesh: &Mesh, f: &mut [f64]) -> Result<()> {
    let sm = &mesh.shell;
    if sm.is_empty() {
        return Ok(());
    }
    for it in &model.loads {
        match &it.load {
            Load::Gravity { acceleration } => {
                for q in &sm.quads {
                    let m = &mesh.materials[q.mat as usize];
                    let g = geo_of(mesh, q);
                    let w = m.density * g.a * area(&g) / 4.0;
                    for &n in &q.nodes {
                        for c in 0..3 {
                            f[n as usize * 3 + c] += acceleration[c] * w;
                        }
                    }
                }
            }
            Load::Force { faces, vector } => {
                let sel = select(mesh, faces);
                if sel.lines.is_empty() {
                    continue;
                }
                if !mesh.resolve_faces(faces).map(|v| v.is_empty()).unwrap_or(true) {
                    bail!("force #{}: select either faces or sheet edges / corners, not both", it.id);
                }
                let tot: f64 = sel.lines.iter().flat_map(|l| l.weights.iter()).sum::<f64>().max(1e-300);
                for l in &sel.lines {
                    for (&n, &w) in l.nodes.iter().zip(&l.weights) {
                        for c in 0..3 {
                            f[n as usize * 3 + c] += vector[c] * w / tot;
                        }
                    }
                }
            }
            Load::Pressure { faces, .. } if !select(mesh, faces).lines.is_empty() => {
                bail!("pressure #{}: pressure acts on a sheet's surface, not its edges", it.id);
            }
            _ => {}
        }
    }
    Ok(())
}

/// Shell stresses at the nodes: the top (+normal) and bottom surface stresses are averaged over
/// the adjacent quads and the surface with the larger von Mises stress is shown.
pub fn post(mesh: &Mesh, cp: &ShellCoupling, u: &[f64], res: &mut crate::results::Results) {
    let sm = &mesh.shell;
    if sm.is_empty() {
        return;
    }
    use rayon::prelude::*;
    let ns = sm.n_nodes(mesh.nodes.len());
    let per: Vec<[[[f64; 6]; 4]; 2]> = sm
        .quads
        .par_iter()
        .map(|q| {
            let g = geo_of(mesh, q);
            let m = &mesh.materials[q.mat as usize];
            let mut ue = [0.0; ND];
            for k in 0..4 {
                for c in 0..3 {
                    ue[k * 3 + c] = u[q.nodes[k] as usize * 3 + c];
                    ue[12 + k * 3 + c] = u.get(cp.rot(q.nodes[k]) as usize * 3 + c).copied().unwrap_or(0.0);
                }
            }
            let mut out = [[[0.0; 6]; 4]; 2];
            for (si, t) in [1.0, -1.0].into_iter().enumerate() {
                for k in 0..4 {
                    out[si][k] = stress(&g, m.youngs_modulus_gpa * 1e9, m.poisson_ratio, &ue, RS[k][0], RS[k][1], t).map(|v| v * 1e-6);
                }
            }
            out
        })
        .collect();
    let mut acc = vec![[[0.0; 6]; 2]; ns];
    let mut cnt = vec![0u32; ns];
    let mut yld = vec![f64::INFINITY; ns];
    for (q, p) in sm.quads.iter().zip(&per) {
        let ys = mesh.materials[q.mat as usize].yield_strength_mpa;
        for k in 0..4 {
            let i = q.nodes[k] as usize - sm.first_node;
            for si in 0..2 {
                for c in 0..6 {
                    acc[i][si][c] += p[si][k][c];
                }
            }
            cnt[i] += 1;
            yld[i] = yld[i].min(ys);
        }
    }
    let mut max_top: f64 = 0.0;
    let mut max_bot: f64 = 0.0;
    let mut max_w: f64 = 0.0;
    for i in 0..ns {
        let n = sm.first_node + i;
        let c = cnt[i].max(1) as f64;
        let top = acc[i][0].map(|v| v / c);
        let bot = acc[i][1].map(|v| v / c);
        let (vt, vb) = (von_mises(&top), von_mises(&bot));
        max_top = max_top.max(vt);
        max_bot = max_bot.max(vb);
        let (s, v) = if vt >= vb { (top, vt) } else { (bot, vb) };
        if let Some(st) = res.stress.as_mut() {
            st[n] = s;
        }
        if let Some(vm) = res.vm.as_mut() {
            vm[n] = v;
        }
        let m = [s[0], s[3], s[5], s[3], s[1], s[4], s[5], s[4], s[2]];
        let (ev, _) = crate::sparse::sym_eigen(&m, 3);
        if let Some(s1) = res.s1.as_mut() {
            s1[n] = ev.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        }
        if let Some(s3) = res.s3.as_mut() {
            s3[n] = ev.iter().cloned().fold(f64::INFINITY, f64::min);
        }
        if let Some(sf) = res.safety.as_mut() {
            sf[n] = if v > 1e-12 { (yld[i] / v).min(15.0) } else { 15.0 };
        }
        let d = [u[n * 3], u[n * 3 + 1], u[n * 3 + 2]];
        max_w = max_w.max(norm(d) * 1e3);
    }
    res.quantity("Shell elements", sm.quads.len() as f64, "");
    res.quantity("Max shell displacement", max_w, "mm");
    res.quantity("Max shell von Mises (top surface)", max_top, "MPa");
    res.quantity("Max shell von Mises (bottom surface)", max_bot, "MPa");
    if cp.tied_nodes > 0 {
        res.quantity("Shell nodes bonded to solids", cp.tied_nodes as f64, "");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(lx: f64, ly: f64, t: f64) -> Geo {
        Geo { x: [[0.0, 0.0, 0.0], [lx, 0.0, 0.0], [lx, ly, 0.0], [0.0, ly, 0.0]], v: [[0.0, 0.0, 1.0]; 4], a: t }
    }

    fn eig_count_zero(k: &[f64]) -> usize {
        let (ev, _) = crate::sparse::sym_eigen(k, ND);
        let mx = ev.iter().cloned().fold(0.0, f64::max);
        ev.iter().filter(|&&v| v.abs() < 1e-8 * mx).count()
    }

    #[test]
    fn rigid_body_modes_and_symmetry() {
        // a flat element has 6 rigid-body modes; the drilling penalty adds a little stiffness to
        // in-plane rotation, so allow 5 or 6 (near-)zero eigenvalues
        let g = flat(0.1, 0.08, 0.002);
        let k = stiffness(&g, 200e9, 0.3);
        for i in 0..ND {
            for j in 0..ND {
                assert!((k[i * ND + j] - k[j * ND + i]).abs() <= 1e-6 * k[i * ND + i].abs().max(k[j * ND + j].abs()));
            }
        }
        let z = eig_count_zero(&k);
        assert!((5..=6).contains(&z), "zero eigenvalues: {z}");
        // translation is a zero-energy mode
        let mut u = [0.0; ND];
        for kk in 0..4 {
            u[kk * 3 + 2] = 1.0;
        }
        let ku: Vec<f64> = (0..ND).map(|i| (0..ND).map(|j| k[i * ND + j] * u[j]).sum()).collect();
        assert!(ku.iter().all(|v| v.abs() < 1e-6 * k[2 * ND + 2]));
    }

    #[test]
    fn membrane_patch_constant_strain() {
        // uniform stretch eps_x = 1e-3 → σx = E/(1-ν²)·ε on both surfaces
        let g = flat(0.1, 0.1, 0.002);
        let mut ue = [0.0; ND];
        for k in 0..4 {
            ue[k * 3] = 1e-3 * g.x[k][0];
        }
        let s = stress(&g, 200e9, 0.3, &ue, 0.3, -0.2, 1.0);
        let want = 200e9 / (1.0 - 0.09) * 1e-3;
        assert!((s[0] - want).abs() < 1e-6 * want, "{} vs {want}", s[0]);
        assert!((s[1] - 0.3 * want).abs() < 1e-6 * want);
    }
}
