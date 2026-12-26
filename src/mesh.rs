//! Voxel hexahedral mesher. Every element is a cube of side `h`, so a single element
//! matrix per material is reused for the whole model.
//!
//! Two meshing modes:
//! * solids only (structural, thermal, current flow)
//! * solids + enclosure (electrostatic, magnetostatic, CFD): the enclosure body (air, water…)
//!   fills the space around the solids and is meshed as region 1.

use crate::fem::{NEVER_CANCEL, check_cancel};
use crate::geometry::*;
use crate::material::Material;
use anyhow::{Result, bail};
use rayon::prelude::*;
use serde::Serialize;
use std::sync::atomic::AtomicBool;

#[derive(Clone, Debug)]
pub struct BFace {
    pub elem: u32,
    /// Corner node ids, counter-clockwise seen from outside.
    pub nodes: [u32; 4],
    /// 0..6 => -x,+x,-y,+y,-z,+z
    pub dir: u8,
    pub patch: u32,
    pub center: V3,
    /// Outer boundary of the enclosure (not a solid surface).
    pub outer: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct PatchInfo {
    pub name: String,
    pub area_mm2: f64,
    pub centroid: V3,
    pub normal: V3,
    pub n_faces: usize,
}

pub const REGION_SOLID: u8 = 0;
pub const REGION_ENCLOSURE: u8 = 1;

/// One nodal pair on a split contact interface, paired geometrically after boundary fitting.
#[derive(Clone, Debug)]
pub struct ContactConstraint {
    pub pair_id: u32,
    pub kind: crate::model::ContactKind,
    pub friction: f64,
    /// Contactor node (body src).
    pub node_a: u32,
    /// Target quad nodes on body tgt (1 for coincident node-to-node, up to 4 for quad interpolation).
    pub nodes_b: [u32; 4],
    pub weights_b: [f64; 4],
    pub n_b: u8,
    /// Unit outward normal of body tgt (pointing into body src).
    pub normal: V3,
    /// Initial geometric normal gap [m] (>0 open, <0 interference).
    pub gap0_m: f64,
    /// Tributary contact area of `node_a` [m²].
    pub area_m2: f64,
}

#[derive(Clone, Debug)]
pub struct PretensionPair {
    pub minus: u32,
    pub plus: u32,
    pub area_m2: f64,
}

/// Interior cut section across a bolt body used for two-step bolt pretension.
#[derive(Clone, Debug)]
pub struct PretensionSection {
    pub load_id: u32,
    pub body_idx: usize,
    /// Unit normal pointing from minus side to plus side.
    pub normal: V3,
    pub cut_mm: f64,
    pub pairs: Vec<PretensionPair>,
}

#[derive(Clone, Debug)]
pub struct Mesh {
    pub h: f64,
    pub origin: V3,
    pub dims: [usize; 3],
    pub nodes: Vec<V3>,
    pub elems: Vec<[u32; 8]>,
    pub elem_mat: Vec<u16>,
    /// REGION_SOLID or REGION_ENCLOSURE
    pub elem_region: Vec<u8>,
    /// Index into the model's body list (the body that owns the cell).
    pub elem_body: Vec<u16>,
    pub elem_cell: Vec<[u32; 3]>,
    pub materials: Vec<Material>,
    pub faces: Vec<BFace>,
    pub patches: Vec<PatchInfo>,
    pub warnings: Vec<String>,
    /// Bounds of the meshed domain.
    pub bbox: (V3, V3),
    pub body_names: Vec<String>,
    pub with_enclosure: bool,
    /// Per patch: (body index, patch index within the body's shape).
    pub patch_src: Vec<(u32, u32)>,
    /// Per element: true when boundary fitting moved its nodes (general hexahedron, not a cube).
    /// Empty for plain voxel meshes.
    pub fitted: Vec<bool>,
    /// Non-bonded contact pairs built from `Model::contacts`.
    pub contacts: Vec<ContactConstraint>,
    /// Bolt pretension cut sections built from `Load::BoltPretension`.
    pub pretensions: Vec<PretensionSection>,
    /// True when the mesh was constructed by the 2:1-balanced octree builder.
    pub octree: bool,
    pub max_level: u8,
    /// Per-element octree subdivision level (empty for uniform meshes).
    pub elem_level: Vec<u8>,
    /// Per-element base cell side length [mm] before boundary fitting (empty for uniform meshes).
    pub elem_size_mm: Vec<f64>,
    /// Affine constraints on hanging nodes along 2:1 octree transitions (empty for uniform meshes).
    pub hanging: Vec<crate::octree::HangingNode>,
    /// Per-node integer lattice coordinates at `h / 2^max_level` (empty for uniform meshes).
    pub node_lat: Vec<[u32; 3]>,
    /// Shell elements of sheet bodies (nodes after the solid nodes, faces after the solid faces).
    pub shell: crate::shell::ShellMesh,
}

/// Local hex node index for corner offset (dx,dy,dz).
pub const CORNER: [[usize; 3]; 8] = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]];

pub fn dir_normal(dir: u8) -> V3 {
    let mut n = [0.0; 3];
    n[(dir / 2) as usize] = if dir.is_multiple_of(2) { -1.0 } else { 1.0 };
    n
}

pub const MAX_CELLS: usize = 400_000;
/// Largest mesh for analyses solved by multigrid (static structural, thermal stress, steady
/// thermal): the stiffness is applied matrix-free, so memory grows only with the node count.
pub const MAX_CELLS_LARGE: usize = 2_000_000;

/// Element limit for the model's current analysis.
pub fn max_cells_for(model: &crate::model::Model) -> usize {
    use crate::model::AnalysisType::*;
    match model.analysis.kind {
        FullWaveEm | MicrowaveHeating => MAX_CELLS_FDTD,
        StaticStructural | ThermalStress | SteadyThermal => MAX_CELLS_LARGE,
        _ => MAX_CELLS,
    }
}

pub fn auto_size(bodies: &[Body], with_enclosure: bool) -> f64 {
    let (lo, hi) = domain_bounds(bodies, with_enclosure);
    let d = sub(hi, lo);
    let maxd = d[0].max(d[1]).max(d[2]).max(1e-6);
    let mut h = maxd / if with_enclosure { 50.0 } else { 40.0 };
    let vol = d[0].max(h) * d[1].max(h) * d[2].max(h);
    let budget = if with_enclosure { 90_000.0 } else { 120_000.0 };
    while vol / (h * h * h) > budget {
        h *= 1.15;
    }
    nice(h)
}

fn nice(h: f64) -> f64 {
    let p = 10f64.powf(h.log10().floor());
    let m = h / p;
    let r = if m < 1.5 { 1.0 } else if m < 2.25 { 2.0 } else if m < 3.5 { 2.5 } else if m < 7.5 { 5.0 } else { 10.0 };
    r * p
}

fn union_bounds<'a>(it: impl Iterator<Item = &'a Body>) -> Option<(V3, V3)> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut any = false;
    for b in it {
        any = true;
        let (l, h) = b.shape.bounds();
        for k in 0..3 {
            lo[k] = lo[k].min(l[k]);
            hi[k] = hi[k].max(h[k]);
        }
    }
    any.then_some((lo, hi))
}

/// Bounds of the solid (additive) bodies.
pub fn additive_bounds(bodies: &[Body]) -> (V3, V3) {
    union_bounds(bodies.iter().filter(|b| b.op == Op::Add && b.role.is_solid())).unwrap_or(([0.0; 3], [0.0; 3]))
}

pub fn domain_bounds(bodies: &[Body], with_enclosure: bool) -> (V3, V3) {
    if with_enclosure
        && let Some(b) = union_bounds(bodies.iter().filter(|b| b.op == Op::Add && !b.role.is_marker())) {
            return b;
        }
    additive_bounds(bodies)
}

pub fn build_mesh(bodies: &[Body], h: f64, materials: &[Material], with_enclosure: bool) -> Result<Mesh> {
    build_mesh_max(bodies, h, materials, with_enclosure, MAX_CELLS)
}

/// Largest mesh for explicit full-wave (FDTD) analyses, which need no matrix factorisation.
pub const MAX_CELLS_FDTD: usize = 12_000_000;

pub fn build_mesh_max(bodies: &[Body], h: f64, materials: &[Material], with_enclosure: bool, max_cells: usize) -> Result<Mesh> {
    build_mesh_ex(bodies, h, materials, with_enclosure, max_cells, false)
}

/// `conservative`: keep only cells whose 8 corners are all inside the solid (for boundary
/// fitting: every surface node then lies inside the true surface and moves outward onto it).
/// Coordinates of the axis-aligned flat faces of the bodies, per axis (box faces, cylinder end caps,
/// flat axis-aligned STL faces), for snapping grid lines onto them.
fn axis_planes(bodies: &[Body]) -> [Vec<f64>; 3] {
    let mut p: [Vec<f64>; 3] = [vec![], vec![], vec![]];
    for b in bodies.iter().filter(|b| b.role.is_solid()) {
        match &b.shape {
            Shape::Box { min, size } => {
                for a in 0..3 {
                    p[a].push(min[a]);
                    p[a].push(min[a] + size[a]);
                }
            }
            Shape::Cylinder { base, axis, height, .. } => {
                let a = axis.idx();
                p[a].push(base[a]);
                p[a].push(base[a] + height);
            }
            Shape::Stl { data: Some(d), .. } => {
                for seg in 0..d.n_segments {
                    let tris: Vec<usize> = (0..d.tris.len()).filter(|&t| d.segment[t] as usize == seg).collect();
                    let Some(&t0) = tris.first() else { continue };
                    for a in 0..3 {
                        let c = d.tris[t0][0][a];
                        let tol = 1e-9 * (d.max[a] - d.min[a]).abs().max(1.0);
                        if tris.iter().all(|&t| d.tris[t].iter().all(|v| (v[a] - c).abs() <= tol)) {
                            p[a].push(c);
                        }
                    }
                }
            }
            Shape::Step { data: Some(d), .. } => {
                for f in &d.faces {
                    if let crate::step::StepSurfaceAnalytic::Plane { origin, normal } = f.analytic {
                        for a in 0..3 {
                            if normal[a].abs() > 0.999_999 {
                                p[a].push(origin[a]);
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }
    for v in p.iter_mut() {
        v.sort_by(|a, b| a.total_cmp(b));
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    }
    p
}

pub fn build_mesh_ex(bodies: &[Body], h: f64, materials: &[Material], with_enclosure: bool, max_cells: usize, conservative: bool) -> Result<Mesh> {
    build_mesh_ex_cancellable(bodies, h, materials, with_enclosure, max_cells, conservative, &NEVER_CANCEL)
}

pub fn build_mesh_ex_cancellable(bodies: &[Body], h: f64, materials: &[Material], with_enclosure: bool, max_cells: usize, conservative: bool, cancel: &AtomicBool) -> Result<Mesh> {
    let sheets = crate::shell::sheet_bodies(bodies);
    if sheets.is_empty() {
        return build_mesh_ex_model_cancellable(bodies, h, materials, with_enclosure, max_cells, conservative, None, cancel);
    }
    // plain voxel mesh of the solids only (sheet bodies need shell elements)
    let solids: Vec<Body> = bodies.iter().enumerate().filter(|(i, _)| !sheets.contains(i)).map(|(_, b)| b.clone()).collect();
    let map: Vec<usize> = (0..bodies.len()).filter(|i| !sheets.contains(i)).collect();
    let mut m = build_mesh_ex_model_cancellable(&solids, h, materials, with_enclosure, max_cells, conservative, None, cancel)?;
    m.remap_bodies(&map, bodies);
    Ok(m)
}

pub fn build_mesh_ex_model_cancellable(
    bodies: &[Body],
    h: f64,
    materials: &[Material],
    with_enclosure: bool,
    max_cells: usize,
    conservative: bool,
    model: Option<&crate::model::Model>,
    cancel: &AtomicBool,
) -> Result<Mesh> {
    use std::collections::{HashMap, HashSet};
    let pair_key = |a: usize, b: usize| if a < b { (a, b) } else { (b, a) };
    let find_body = |name: &str| bodies.iter().position(|b| b.name.eq_ignore_ascii_case(name.trim()));
    let mut non_bonded: HashSet<(usize, usize)> = HashSet::new();
    let mut protected_bodies: HashSet<usize> = HashSet::new();
    struct PendingBolt {
        load_id: u32,
        bi: usize,
        ax: usize,
        cut_val: f64,
    }
    let mut pending_bolts: Vec<PendingBolt> = Vec::new();
    if let Some(mdl) = model {
        let resolve_contact_body = |bname: &str, fnames: &[String]| -> Option<usize> {
            if !bname.trim().is_empty() {
                return find_body(bname);
            }
            fnames.first().and_then(|s| s.split('.').next()).and_then(find_body)
        };
        for c in &mdl.contacts {
            if !c.kind.splits_mesh() {
                continue;
            }
            if let (Some(ba), Some(bb)) = (resolve_contact_body(&c.body_a, &c.faces_a), resolve_contact_body(&c.body_b, &c.faces_b))
                && ba != bb {
                    non_bonded.insert(pair_key(ba, bb));
                    protected_bodies.insert(ba);
                    protected_bodies.insert(bb);
                }
        }
        for it in &mdl.loads {
            if let Some(bname) = it.load.body()
                && let Some(bi) = find_body(bname) {
                    protected_bodies.insert(bi);
                }
            for f in it.load.faces() {
                if let Some(prefix) = f.split('.').next()
                    && let Some(bi) = find_body(prefix) {
                        protected_bodies.insert(bi);
                    }
            }
            if let crate::model::Load::BoltPretension { body, axis, cut_mm, .. } = &it.load
                && let Some(bi) = find_body(body) {
                    let ax = axis.map(|a| a.idx()).unwrap_or_else(|| match &bodies[bi].shape {
                        Shape::Cylinder { axis, .. } => axis.idx(),
                        _ => {
                            let (blo, bhi) = bodies[bi].shape.bounds();
                            let d = [bhi[0] - blo[0], bhi[1] - blo[1], bhi[2] - blo[2]];
                            if d[0] >= d[1] && d[0] >= d[2] { 0 } else if d[1] >= d[2] { 1 } else { 2 }
                        }
                    });
                    let (blo, bhi) = bodies[bi].shape.bounds();
                    let cut_val = cut_mm.unwrap_or(0.5 * (blo[ax] + bhi[ax]));
                    pending_bolts.push(PendingBolt { load_id: it.id, bi, ax, cut_val });
                }
        }
    }
    let has_solid = bodies.iter().any(|b| b.op == Op::Add && b.role.is_solid());
    let mut restored: Vec<String> = Vec::new();
    let has_encl = bodies.iter().any(|b| b.op == Op::Add && b.role == Role::Enclosure);
    let with_enclosure = with_enclosure && has_encl;
    if !has_solid && !with_enclosure {
        bail!("no geometry: add at least one body (box, cylinder, sphere, STEP or STL)");
    }
    for b in bodies {
        b.shape.validate()?;
    }
    if !h.is_finite() || h <= 0.0 {
        bail!("element size must be finite and positive");
    }
    let (lo, hi) = domain_bounds(bodies, with_enclosure);
    let size = sub(hi, lo);
    if !lo.iter().chain(&hi).chain(&size).all(|v| v.is_finite()) {
        bail!("geometry bounds are not finite");
    }
    let mut dims = [0usize; 3];
    let mut origin = [0.0; 3];
    let grid_cap = max_cells.saturating_mul(4);
    for k in 0..3 {
        let count = ((size[k] / h) - 1e-6).ceil().max(1.0);
        if !count.is_finite() || count > grid_cap as f64 {
            bail!("element size {h} mm is too small for this geometry; use a larger element size");
        }
        dims[k] = count as usize;
        origin[k] = lo[k] - (dims[k] as f64 * h - size[k]) / 2.0;
    }
    let ncell = dims[0].checked_mul(dims[1]).and_then(|v| v.checked_mul(dims[2])).unwrap_or(usize::MAX);
    if ncell > grid_cap {
        bail!("element size {h} mm is too small for this geometry ({ncell} grid cells); use a larger element size");
    }
    let [nx, ny, nz] = dims;
    let cid = |i: usize, j: usize, k: usize| i + nx * (j + ny * k);
    // grid lines per axis. For boundary-fitted meshes, a grid line within 0.45 h of an axis-aligned
    // flat face (box faces, cylinder end caps, flat STL faces) is moved onto it, so those faces are
    // meshed exactly by slightly stretched or squashed boxes instead of a fitted pillow layer. Only
    // curved and oblique surfaces are then pillowed, and a part whose thickness is not a whole
    // number of cells keeps full-thickness elements (no thin core between two pillow layers).
    let mut lines: [Vec<f64>; 3] = [0, 1, 2].map(|a| (0..=dims[a]).map(|i| origin[a] + i as f64 * h).collect());
    let mut moved: [Vec<bool>; 3] = [0, 1, 2].map(|a| vec![false; dims[a] + 1]);
    if conservative {
        let planes = axis_planes(bodies);
        for a in 0..3 {
            let mut cands: Vec<(f64, usize, f64)> = planes[a]
                .iter()
                .filter_map(|&c| {
                    let k = ((c - origin[a]) / h).round();
                    if k < 0.0 || k > dims[a] as f64 {
                        return None;
                    }
                    let delta = c - (origin[a] + k * h);
                    (delta.abs() <= 0.45 * h).then_some((delta.abs(), k as usize, c))
                })
                .collect();
            cands.sort_by(|p, q| p.0.total_cmp(&q.0));
            for (dl, k, c) in cands {
                if moved[a][k] || dl <= 1e-9 * h {
                    moved[a][k] |= dl <= 1e-9 * h; // already on the grid: keep it there
                    continue;
                }
                let lo_ok = k == 0 || c - lines[a][k - 1] >= 0.3 * h;
                let hi_ok = k == dims[a] || lines[a][k + 1] - c >= 0.3 * h;
                if lo_ok && hi_ok {
                    lines[a][k] = c;
                    moved[a][k] = true;
                }
            }
            // lines that sit on a plane without moving do not make their elements general
            for k in 0..=dims[a] {
                if moved[a][k] && (lines[a][k] - (origin[a] + k as f64 * h)).abs() <= 1e-9 * h {
                    moved[a][k] = false;
                }
            }
        }
    }
    let lines = &lines;
    let center = |i: usize, j: usize, k: usize| [0.5 * (lines[0][i] + lines[0][i + 1]), 0.5 * (lines[1][j] + lines[1][j + 1]), 0.5 * (lines[2][k] + lines[2][k + 1])];
    let mat_index = |name: &str| -> i32 { materials.iter().position(|m| m.name == name).unwrap_or(0) as i32 };

    fn mesh_data_of(shape: &Shape) -> Option<&StlData> {
        match shape {
            Shape::Stl { data: Some(d), .. } => Some(d.as_ref()),
            Shape::Step { data: Some(d), .. } => Some(&d.mesh),
            _ => None,
        }
    }

    // membership of each body on the grid
    let inside_of = |body: &Body| -> Result<Vec<bool>> {
        let mut v = vec![false; ncell];
        if let Some(d) = mesh_data_of(&body.shape) {
            let cols: Vec<(usize, usize, Vec<f64>)> = (0..ny * nz)
                .into_par_iter()
                .map(|jk| -> Result<_> {
                    if jk % 64 == 0 {
                        check_cancel(cancel)?;
                    }
                    let (j, k) = (jk % ny, jk / ny);
                    let c = center(0, j, k);
                    Ok((j, k, d.x_crossings(c[1] + h * 1.1e-4, c[2] + h * 0.7e-4)))
                })
                .collect::<Result<Vec<_>>>()?;
            for (j, k, xs) in cols {
                if xs.len() < 2 {
                    continue;
                }
                for i in 0..nx {
                    let x = center(i, j, k)[0];
                    if xs.iter().filter(|&&q| q < x).count() % 2 == 1 {
                        v[cid(i, j, k)] = true;
                    }
                }
            }
        } else if matches!(&body.shape, Shape::Stl { data: None, .. } | Shape::Step { data: None, .. }) {
            bail!("CAD body '{}' is not loaded", body.name);
        } else {
            let shape = &body.shape;
            v.par_iter_mut().enumerate().try_for_each(|(c, o)| -> Result<()> {
                if c & 4095 == 0 {
                    check_cancel(cancel)?;
                }
                let (i, j, k) = (c % nx, (c / nx) % ny, c / (nx * ny));
                *o = shape.contains(center(i, j, k));
                Ok(())
            })?;
        }
        Ok(v)
    };

    // occupancy: material (-1 empty), region, owning body
    let mut occ = vec![-1i32; ncell];
    let mut region = vec![REGION_SOLID; ncell];
    let mut owner = vec![0u16; ncell];
    let mut encl_mat = vec![-1i32; ncell];
    let mut encl_owner = vec![0u16; ncell];
    if with_enclosure {
        for (bi, body) in bodies.iter().enumerate().filter(|(_, b)| b.role == Role::Enclosure && b.op == Op::Add) {
            let ins = inside_of(body)?;
            let m = mat_index(&body.material);
            for c in 0..ncell {
                if ins[c] {
                    occ[c] = m;
                    region[c] = REGION_ENCLOSURE;
                    owner[c] = bi as u16;
                    encl_mat[c] = m;
                    encl_owner[c] = bi as u16;
                }
            }
        }
    }
    // homogenised PCB materials are created per cell column and appended to the material list
    let mut extra_mats: Vec<Material> = Vec::new();
    for (bi, body) in bodies.iter().enumerate().filter(|(_, b)| b.role.is_solid()) {
        let ins = inside_of(body)?;
        let m = mat_index(&body.material);
        let pcb = match &body.shape {
            Shape::Pcb { data: Some(d), offset, .. } if body.op == Op::Add => {
                let nzc = (0..nz).filter(|&k| {
                    let z = center(0, 0, k)[2];
                    z >= offset[2] && z <= offset[2] + d.thickness
                }).count();
                if nzc == 0 {
                    bail!("element size {h} mm is too large for the {:.2} mm board '{}': use at most {:.2} mm (half the thickness or less is better)", d.thickness, body.name, d.thickness);
                }
                let base = materials.get(m.max(0) as usize).cloned().unwrap_or_else(|| materials[0].clone());
                Some((d.clone(), *offset, nzc as f64 * h, base))
            }
            _ => None,
        };
        let mut col_cache: std::collections::HashMap<(usize, usize), i32> = std::collections::HashMap::new();
        for c in 0..ncell {
            if !ins[c] {
                continue;
            }
            let m = match &pcb {
                Some((d, off, t_vox, base)) => {
                    let (i, j) = (c % nx, (c / nx) % ny);
                    *col_cache.entry((i, j)).or_insert_with(|| {
                        let p = center(i, j, 0);
                        let mat = d.material_at(&body.name, base, p[0] - off[0], p[1] - off[1], h, *t_vox);
                        match materials.iter().chain(extra_mats.iter()).position(|x| x.name == mat.name) {
                            Some(k) => k as i32,
                            None => {
                                extra_mats.push(mat);
                                (materials.len() + extra_mats.len() - 1) as i32
                            }
                        }
                    })
                }
                None => m,
            };
            match body.op {
                Op::Add => {
                    occ[c] = m;
                    region[c] = REGION_SOLID;
                    owner[c] = bi as u16;
                }
                Op::Subtract => {
                    if region[c] == REGION_SOLID && occ[c] >= 0 {
                        occ[c] = encl_mat[c];
                        region[c] = REGION_ENCLOSURE;
                        owner[c] = encl_owner[c];
                    }
                }
            }
        }
    }

    if conservative {
        let (gx, gy, gz) = (nx + 1, ny + 1, nz + 1);
        let nid = |i: usize, j: usize, k: usize| i + gx * (j + gy * k);
        let node_pt = |i: usize, j: usize, k: usize| [lines[0][i], lines[1][j], lines[2][k]];
        let eps = 1e-6 * h;
        // membership of grid nodes (boundary counts as inside for added bodies, as outside for cuts)
        let node_in = |body: &Body, strict: bool| -> Vec<bool> {
            let mut v = vec![false; gx * gy * gz];
            if let Some(d) = mesh_data_of(&body.shape) {
                // a node on the surface counts as inside: rays just beside it on all four
                // sides in y/z (a single offset ray misses nodes on the top and y-max faces)
                let cols: Vec<(usize, usize, Vec<Vec<f64>>)> = (0..gy * gz)
                    .into_par_iter()
                    .map(|jk| {
                        let (j, k) = (jk % gy, jk / gy);
                        let p = node_pt(0, j, k);
                        let (a, b) = (h * 1.1e-4, h * 0.7e-4);
                        (j, k, [(a, b), (-a, -b), (a, -b), (-a, b)].iter().map(|(dy, dz)| d.x_crossings(p[1] + dy, p[2] + dz)).collect())
                    })
                    .collect();
                for (j, k, rays) in cols {
                    for i in 0..gx {
                        let x = node_pt(i, j, k)[0];
                        let inside = rays.iter().any(|xs| {
                            let odd = |t: f64| xs.iter().filter(|&&q| q < t).count() % 2 == 1;
                            odd(x - eps) || odd(x + eps)
                        });
                        if inside {
                            v[nid(i, j, k)] = true;
                        }
                    }
                }
            } else {
                let shape = &body.shape;
                v.par_iter_mut().enumerate().for_each(|(g, o)| {
                    let p = node_pt(g % gx, (g / gx) % gy, g / (gx * gy));
                    *o = if strict {
                        (0..6).all(|q| {
                            let mut t = p;
                            t[q / 2] += if q % 2 == 0 { -eps } else { eps };
                            shape.contains(t)
                        })
                    } else {
                        shape.contains(p)
                    };
                });
            }
            v
        };
        let mut cgroup = vec![0usize; bodies.len()];
        let n_cgroups = if non_bonded.is_empty() {
            1
        } else {
            let mut par: Vec<usize> = (0..bodies.len()).collect();
            let find = |par: &mut Vec<usize>, mut x: usize| -> usize {
                while par[x] != x {
                    par[x] = par[par[x]];
                    x = par[x];
                }
                x
            };
            for a in 0..bodies.len() {
                if !bodies[a].role.is_solid() || bodies[a].op != Op::Add {
                    continue;
                }
                for b in (a + 1)..bodies.len() {
                    if !bodies[b].role.is_solid() || bodies[b].op != Op::Add {
                        continue;
                    }
                    if !non_bonded.contains(&pair_key(a, b)) {
                        let (ra, rb) = (find(&mut par, a), find(&mut par, b));
                        if ra != rb {
                            par[rb] = ra;
                        }
                    }
                }
            }
            let mut map = HashMap::new();
            for bi in 0..bodies.len() {
                if bodies[bi].role.is_solid() && bodies[bi].op == Op::Add {
                    let r = find(&mut par, bi);
                    let nxt = map.len();
                    cgroup[bi] = *map.entry(r).or_insert(nxt);
                }
            }
            map.len().max(1)
        };
        let mut solids = vec![vec![false; gx * gy * gz]; n_cgroups];
        for (bi, b) in bodies.iter().enumerate() {
            if !b.role.is_solid() {
                continue;
            }
            match b.op {
                Op::Add => {
                    let g = cgroup[bi];
                    for (s, v) in solids[g].iter_mut().zip(node_in(b, false)) {
                        *s |= v;
                    }
                }
                Op::Subtract => {
                    let nv = node_in(b, true);
                    for sg in &mut solids {
                        for (s, &v) in sg.iter_mut().zip(&nv) {
                            if v {
                                *s = false;
                            }
                        }
                    }
                }
            }
        }
        let mut dropped = 0usize;
        let before = (occ.clone(), region.clone(), owner.clone());
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let c = cid(i, j, k);
                    if occ[c] < 0 || region[c] != REGION_SOLID {
                        continue;
                    }
                    let sg = &solids[cgroup[owner[c] as usize]];
                    let all = CORNER.iter().all(|o| sg[nid(i + o[0], j + o[1], k + o[2])]);
                    if !all {
                        occ[c] = if with_enclosure { encl_mat[c] } else { -1 };
                        if with_enclosure && encl_mat[c] >= 0 {
                            region[c] = REGION_ENCLOSURE;
                            owner[c] = encl_owner[c];
                        }
                        dropped += 1;
                    }
                }
            }
        }
        // a body that keeps no whole cell (thinner than a cell somewhere it matters) would vanish:
        // give it back its centre-inside cells, unfitted, and say so
        if dropped > 0 {
            let nb = bodies.len();
            let (mut had, mut has) = (vec![0usize; nb], vec![0usize; nb]);
            for c in 0..ncell {
                if before.0[c] >= 0 && before.1[c] == REGION_SOLID {
                    had[before.2[c] as usize] += 1;
                }
                if occ[c] >= 0 && region[c] == REGION_SOLID {
                    has[owner[c] as usize] += 1;
                }
            }
            for bi in 0..nb {
                if had[bi] > 0 && has[bi] == 0 {
                    for c in 0..ncell {
                        if before.0[c] >= 0 && before.1[c] == REGION_SOLID && before.2[c] as usize == bi {
                            occ[c] = before.0[c];
                            region[c] = before.1[c];
                            owner[c] = before.2[c];
                        }
                    }
                    restored.push(bodies[bi].name.clone());
                }
            }
        }
    }

    // Connected components (face adjacency); drop tiny floating fragments.
    let mut warnings = Vec::new();
    if !restored.is_empty() {
        warnings.push(format!("{} thinner than a whole cell at {h} mm: meshed with plain voxels (not fitted to the surface) — use a smaller element size for accurate results there", restored.join(", ")));
    }
    let mut comp = vec![u32::MAX; ncell];
    let mut sizes = Vec::new();
    let mut comp_protected = Vec::new();
    for s in 0..ncell {
        if occ[s] < 0 || comp[s] != u32::MAX {
            continue;
        }
        let id = sizes.len() as u32;
        let mut cnt = 0usize;
        let mut prot = false;
        let mut stack = vec![s];
        comp[s] = id;
        while let Some(c) = stack.pop() {
            cnt += 1;
            if region[c] == REGION_SOLID && protected_bodies.contains(&(owner[c] as usize)) {
                prot = true;
            }
            let (i, j, k) = ((c % nx) as isize, ((c / nx) % ny) as isize, (c / (nx * ny)) as isize);
            for (di, dj, dk) in [(-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (0, 0, -1), (0, 0, 1)] {
                let (ii, jj, kk) = (i + di, j + dj, k + dk);
                if ii < 0 || jj < 0 || kk < 0 || ii >= nx as isize || jj >= ny as isize || kk >= nz as isize {
                    continue;
                }
                let n = cid(ii as usize, jj as usize, kk as usize);
                if occ[n] >= 0 && comp[n] == u32::MAX {
                    comp[n] = id;
                    stack.push(n);
                }
            }
        }
        sizes.push(cnt);
        comp_protected.push(prot);
    }
    if sizes.is_empty() {
        bail!("geometry produced an empty mesh; check that bodies are not fully subtracted and the element size is smaller than the part");
    }
    let largest = *sizes.iter().max().unwrap();
    let keep: Vec<bool> = sizes.iter().zip(&comp_protected).map(|(&s, &p)| (s * 50 >= largest && s >= 2) || p).collect();
    let dropped: usize = sizes.iter().zip(&keep).filter(|(_, k)| !**k).map(|(s, _)| s).sum();
    if dropped > 0 {
        warnings.push(format!("removed {dropped} disconnected fragment cell(s)"));
    }
    if !with_enclosure && keep.iter().filter(|k| **k).count() > 1 && non_bonded.is_empty() {
        warnings.push("model contains several disconnected parts; each needs its own supports".into());
    }
    for c in 0..ncell {
        if occ[c] >= 0 && !keep[comp[c] as usize] {
            occ[c] = -1;
        }
    }

    // Resolve bolt cut planes onto interior grid planes of each bolt body
    struct BoltCut {
        load_id: u32,
        bi: usize,
        ax: usize,
        k_cut: usize,
        cut_mm: f64,
    }
    let mut bolt_cuts = Vec::new();
    for pb in pending_bolts {
        let mut k_lo = usize::MAX;
        let mut k_hi = 0usize;
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let c = cid(i, j, k);
                    if occ[c] >= 0 && region[c] == REGION_SOLID && owner[c] as usize == pb.bi {
                        let ck = [i, j, k][pb.ax];
                        k_lo = k_lo.min(ck);
                        k_hi = k_hi.max(ck);
                    }
                }
            }
        }
        if k_lo == usize::MAX || k_hi <= k_lo {
            bail!(
                "bolt pretension on '{}' needs at least 2 element layers along the bolt axis (decrease element size)",
                bodies[pb.bi].name
            );
        }
        let k_cut = ((k_lo + 1)..=k_hi)
            .min_by(|&a, &b| (lines[pb.ax][a] - pb.cut_val).abs().total_cmp(&(lines[pb.ax][b] - pb.cut_val).abs()))
            .unwrap();
        bolt_cuts.push(BoltCut { load_id: pb.load_id, bi: pb.bi, ax: pb.ax, k_cut, cut_mm: lines[pb.ax][k_cut] });
    }

    // Nodes and elements (split per non-bonded contact interface and bolt pretension cut)
    let (gx, gy) = (nx + 1, ny + 1);
    let gid = |i: usize, j: usize, k: usize| i + gx * (j + gy * k);
    let has_splits = !non_bonded.is_empty() || !bolt_cuts.is_empty();
    let split_compatible = |ca: usize, ijk_a: [usize; 3], cb: usize, ijk_b: [usize; 3], g_ijk: [usize; 3]| -> bool {
        if region[ca] != REGION_SOLID || region[cb] != REGION_SOLID {
            return true;
        }
        let (ba, bb) = (owner[ca] as usize, owner[cb] as usize);
        if ba != bb && non_bonded.contains(&pair_key(ba, bb)) {
            return false;
        }
        for bc in &bolt_cuts {
            if g_ijk[bc.ax] != bc.k_cut {
                continue;
            }
            if ba == bc.bi || bb == bc.bi {
                let sa = ijk_a[bc.ax] >= bc.k_cut;
                let sb = ijk_b[bc.ax] >= bc.k_cut;
                if sa != sb {
                    return false;
                }
            }
        }
        true
    };
    let mut node_map = vec![u32::MAX; gx * gy * (nz + 1)];
    let mut split_map: HashMap<usize, Vec<(Vec<[usize; 4]>, u32)>> = HashMap::new(); // g -> [(cells in cluster as [c,i,j,k], node_id)]
    let mut nodes = Vec::new();
    let (mut elems, mut elem_mat, mut elem_region, mut elem_body, mut elem_cell) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut elem_of_cell = vec![u32::MAX; ncell];
    for k in 0..nz {
        check_cancel(cancel)?;
        for j in 0..ny {
            for i in 0..nx {
                let c = cid(i, j, k);
                if occ[c] < 0 {
                    continue;
                }
                let mut en = [0u32; 8];
                if !has_splits {
                    for (l, d) in CORNER.iter().enumerate() {
                        let g = gid(i + d[0], j + d[1], k + d[2]);
                        if node_map[g] == u32::MAX {
                            node_map[g] = nodes.len() as u32;
                            nodes.push([lines[0][i + d[0]], lines[1][j + d[1]], lines[2][k + d[2]]]);
                        }
                        en[l] = node_map[g];
                    }
                } else {
                    for (l, d) in CORNER.iter().enumerate() {
                        let gijk = [i + d[0], j + d[1], k + d[2]];
                        let g = gid(gijk[0], gijk[1], gijk[2]);
                        let clusters = split_map.entry(g).or_default();
                        let cur = [c, i, j, k];
                        let nid = if let Some(cl) = clusters.iter_mut().find(|(members, _)| {
                            members.iter().all(|m| split_compatible(c, [i, j, k], m[0], [m[1], m[2], m[3]], gijk))
                        }) {
                            cl.0.push(cur);
                            cl.1
                        } else {
                            let id = nodes.len() as u32;
                            nodes.push([lines[0][gijk[0]], lines[1][gijk[1]], lines[2][gijk[2]]]);
                            clusters.push((vec![cur], id));
                            id
                        };
                        en[l] = nid;
                    }
                }
                elem_of_cell[c] = elems.len() as u32;
                elems.push(en);
                elem_mat.push(occ[c] as u16);
                elem_region.push(region[c]);
                elem_body.push(owner[c]);
                elem_cell.push([i as u32, j as u32, k as u32]);
            }
        }
    }
    drop(split_map);
    if elems.len() > max_cells {
        bail!("mesh has {} elements (limit {}); increase the element size", elems.len(), max_cells);
    }

    // Record internal bolt pretension cut pairs across `k == bc.k_cut` inside each bolt body
    let hm = h * 1e-3;
    let mut pretensions = Vec::with_capacity(bolt_cuts.len());
    for bc in &bolt_cuts {
        let mut pmap: HashMap<(u32, u32), f64> = HashMap::new();
        let (ax, b_ax, c_ax) = (bc.ax, (bc.ax + 1) % 3, (bc.ax + 2) % 3);
        let q_area_m2 = 0.25 * (lines[b_ax][1] - lines[b_ax][0]) * 0.0; // replaced per cell below
        let _ = q_area_m2;
        for j in 0..dims[b_ax] {
            for i in 0..dims[c_ax] {
                let mut ijk_m = [0usize; 3];
                ijk_m[ax] = bc.k_cut - 1;
                ijk_m[b_ax] = j;
                ijk_m[c_ax] = i;
                let mut ijk_p = ijk_m;
                ijk_p[ax] = bc.k_cut;
                let cm = cid(ijk_m[0], ijk_m[1], ijk_m[2]);
                let cp = cid(ijk_p[0], ijk_p[1], ijk_p[2]);
                if occ[cm] >= 0 && occ[cp] >= 0 && region[cm] == REGION_SOLID && region[cp] == REGION_SOLID && owner[cm] as usize == bc.bi && owner[cp] as usize == bc.bi {
                    let em = elems[elem_of_cell[cm] as usize];
                    let ep = elems[elem_of_cell[cp] as usize];
                    let db = (lines[b_ax][ijk_m[b_ax] + 1] - lines[b_ax][ijk_m[b_ax]]) * 1e-3;
                    let dc = (lines[c_ax][ijk_m[c_ax] + 1] - lines[c_ax][ijk_m[c_ax]]) * 1e-3;
                    let share = 0.25 * db * dc;
                    for (ob, oc) in [(0usize, 0usize), (1, 0), (1, 1), (0, 1)] {
                        let mut dm = [0usize; 3];
                        dm[ax] = 1;
                        dm[b_ax] = ob;
                        dm[c_ax] = oc;
                        let mut dp = [0usize; 3];
                        dp[ax] = 0;
                        dp[b_ax] = ob;
                        dp[c_ax] = oc;
                        let lm = CORNER.iter().position(|&p| p == dm).unwrap();
                        let lp = CORNER.iter().position(|&p| p == dp).unwrap();
                        *pmap.entry((em[lm], ep[lp])).or_insert(0.0) += share;
                    }
                }
            }
        }
        let mut pairs: Vec<PretensionPair> = pmap.into_iter().map(|((minus, plus), area_m2)| PretensionPair { minus, plus, area_m2 }).collect();
        pairs.sort_by_key(|p| (p.minus, p.plus));
        let mut normal = [0.0; 3];
        normal[ax] = 1.0;
        pretensions.push(PretensionSection { load_id: bc.load_id, body_idx: bc.bi, normal, cut_mm: bc.cut_mm, pairs });
    }
    let _ = hm;

    // Boundary faces: solid surfaces (solid next to non-solid or non-bonded contact body) and the enclosure's outer boundary.
    let mut faces = Vec::new();
    let mut split_face = Vec::new();
    let order = [(0usize, 0usize), (1, 0), (1, 1), (0, 1)];
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let c = cid(i, j, k);
                if occ[c] < 0 {
                    continue;
                }
                let el = elem_of_cell[c] as usize;
                let en = elems[el];
                let mut ijk = [i, j, k];
                let _ = &mut ijk;
                for dir in 0..6u8 {
                    let a = (dir / 2) as usize;
                    let plus = dir % 2 == 1;
                    let mut n = [i as isize, j as isize, k as isize];
                    n[a] += if plus { 1 } else { -1 };
                    let inside = n[a] >= 0 && (n[a] as usize) < dims[a];
                    let ncell = inside.then(|| cid(n[0] as usize, n[1] as usize, n[2] as usize));
                    let n_active = ncell.is_some_and(|q| occ[q] >= 0);
                    let n_solid = ncell.is_some_and(|q| occ[q] >= 0 && region[q] == REGION_SOLID);
                    let is_split = n_solid && ncell.is_some_and(|nc| non_bonded.contains(&pair_key(owner[c] as usize, owner[nc] as usize)));
                    let outer = match region[c] {
                        REGION_SOLID if !n_solid || is_split => false,
                        REGION_ENCLOSURE if !n_active => true,
                        _ => continue,
                    };
                    let (b, cax) = ((a + 1) % 3, (a + 2) % 3);
                    let mut quad = [0u32; 4];
                    for (q, (ob, oc)) in order.iter().enumerate() {
                        let mut d = [0usize; 3];
                        d[a] = plus as usize;
                        d[b] = *ob;
                        d[cax] = *oc;
                        let cl = CORNER.iter().position(|&p| p == d).unwrap();
                        quad[q] = en[cl];
                    }
                    if !plus {
                        quad.swap(1, 3);
                    }
                    let mut ctr = center(i, j, k);
                    ctr[a] = lines[a][ijk[a] + plus as usize];
                    faces.push(BFace { elem: el as u32, nodes: quad, dir, patch: 0, center: ctr, outer });
                    split_face.push(is_split);
                }
            }
        }
    }

    // Patch (CAD face) assignment
    let mut offsets = Vec::new();
    let mut names = Vec::new();
    for b in bodies {
        offsets.push(names.len());
        for p in b.shape.patch_names() {
            names.push(format!("{}.{}", b.name, p));
        }
    }
    let assign: Vec<u32> = faces
        .par_iter()
        .enumerate()
        .map(|(fi, f)| -> Result<u32> {
            if fi & 1023 == 0 {
                check_cancel(cancel)?;
            }
            let n = dir_normal(f.dir);
            let owner_bi = elem_body[f.elem as usize] as usize;
            let is_split = split_face[fi];
            let mut best = (0usize, f64::INFINITY);
            for (bi, b) in bodies.iter().enumerate() {
                let wanted = if f.outer { b.role == Role::Enclosure } else { b.role.is_solid() };
                if !wanted {
                    continue;
                }
                if !f.outer {
                    if is_split && bi != owner_bi && b.op != Op::Subtract {
                        continue;
                    }
                    if !is_split && non_bonded.contains(&pair_key(bi, owner_bi)) {
                        continue;
                    }
                }
                let (pi, s) = b.shape.best_patch(f.center, n, h, b.op == Op::Subtract);
                if s < best.1 {
                    best = (offsets[bi] + pi, s);
                }
            }
            Ok(best.0 as u32)
        })
        .collect::<Result<Vec<u32>>>()?;
    let mut remap = vec![u32::MAX; names.len().max(1)];
    let mut patches: Vec<PatchInfo> = Vec::new();
    let mut patch_src: Vec<(u32, u32)> = Vec::new();
    for (f, &g) in faces.iter_mut().zip(&assign) {
        let g = g as usize;
        if remap[g] == u32::MAX {
            remap[g] = patches.len() as u32;
            let bi = offsets.iter().rposition(|&o| o <= g).unwrap_or(0);
            patch_src.push((bi as u32, (g - offsets[bi]) as u32));
            patches.push(PatchInfo { name: names.get(g).cloned().unwrap_or_else(|| "surface".into()), area_mm2: 0.0, centroid: [0.0; 3], normal: [0.0; 3], n_faces: 0 });
        }
        f.patch = remap[g];
        let p = &mut patches[f.patch as usize];
        p.n_faces += 1;
        p.area_mm2 += h * h;
        p.centroid = add(p.centroid, f.center);
        p.normal = add(p.normal, dir_normal(f.dir));
    }
    for p in patches.iter_mut() {
        p.centroid = scale(p.centroid, 1.0 / p.n_faces as f64);
        p.normal = normalize(p.normal);
        for v in p.centroid.iter_mut().chain(p.normal.iter_mut()) {
            *v = (*v * 1000.0).round() / 1000.0;
        }
    }

    // elements on snapped grid lines are boxes of another size: general hexahedra
    let snapped_elems: Vec<bool> = if moved.iter().any(|m| m.iter().any(|x| *x)) {
        elem_cell.iter().map(|c| (0..3).any(|a| moved[a][c[a] as usize] || moved[a][c[a] as usize + 1])).collect()
    } else {
        Vec::new()
    };
    let mut mesh = Mesh {
        h,
        origin,
        dims,
        nodes,
        elems,
        elem_mat,
        elem_region,
        elem_body,
        elem_cell,
        materials: materials.iter().cloned().chain(extra_mats).collect(),
        faces,
        patches,
        warnings,
        bbox: (lo, hi),
        body_names: bodies.iter().map(|b| b.name.clone()).collect(),
        with_enclosure,
        patch_src,
        fitted: snapped_elems,
        contacts: Vec::new(),
        pretensions,
        octree: false,
        max_level: 0,
        elem_level: Vec::new(),
        elem_size_mm: Vec::new(),
        hanging: Vec::new(),
        node_lat: Vec::new(),
        shell: Default::default(),
    };
    if !conservative
        && let Some(mdl) = model {
            mesh.build_contact_pairs(mdl)?;
        }
    Ok(mesh)
}

/// Mesh for a model: uniform or 2:1-balanced octree mesh, boundary-fitted when the analysis asks for it.
pub fn build_for(model: &crate::model::Model, h: f64, max_cells: usize) -> Result<Mesh> {
    build_for_cancellable(model, h, max_cells, &NEVER_CANCEL)
}

pub fn build_for_cancellable(model: &crate::model::Model, h: f64, max_cells: usize, cancel: &AtomicBool) -> Result<Mesh> {
    // the fields around a board have a grid of their own: this mesh only shows the solids
    let h = if model.graded_em() {
        let (lo, hi) = domain_bounds(&model.bodies, false);
        h.max(((hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]) / 1e5).cbrt())
    } else {
        h
    };
    build_for_octree_adaptive_cancellable(model, h, max_cells, None, cancel)
}

pub fn build_for_octree_adaptive_cancellable(
    model: &crate::model::Model,
    h: f64,
    max_cells: usize,
    hint: Option<&crate::octree::AdaptiveHint>,
    cancel: &AtomicBool,
) -> Result<Mesh> {
    let sheets = crate::shell::sheet_bodies(&model.bodies);
    if !sheets.is_empty() {
        // solids are voxel-meshed without the sheets, then the sheets are added as shells
        let mut solid_model = model.clone();
        solid_model.bodies = model.bodies.iter().enumerate().filter(|(i, _)| !sheets.contains(i)).map(|(_, b)| b.clone()).collect();
        // refinements on a sheet body set its shell element size instead of refining voxels
        let is_sheet_name = |n: &str| sheets.iter().any(|&i| model.bodies[i].name.eq_ignore_ascii_case(n.trim()));
        solid_model.mesh.refinements.retain(|r| !r.body.as_deref().is_some_and(is_sheet_name) && !r.faces.iter().any(|f| f.split('.').next().is_some_and(is_sheet_name)));
        let sizes: Vec<(String, f64)> = model
            .mesh
            .refinements
            .iter()
            .filter(|r| r.size_mm.is_finite() && r.size_mm > 0.0)
            .filter_map(|r| r.body.clone().or_else(|| r.faces.first().and_then(|f| f.split('.').next().map(String::from))).filter(|n| is_sheet_name(n)).map(|n| (n, r.size_mm)))
            .collect();
        let map: Vec<usize> = (0..model.bodies.len()).filter(|i| !sheets.contains(i)).collect();
        let mut m = if solid_model.bodies.iter().any(|b| b.op == Op::Add) {
            build_for_octree_adaptive_cancellable(&solid_model, h, max_cells, hint, cancel)?
        } else {
            Mesh::empty(h, &model.materials())
        };
        m.remap_bodies(&map, &model.bodies);
        crate::shell::append_shells(&mut m, &model.bodies, h, &sizes)?;
        return Ok(m);
    }
    let fit = model.mesh_fitted();
    let use_octree = (model.uses_octree() || hint.is_some()) && model.analysis.kind.supports_octree();
    let mut m = if use_octree {
        crate::octree::build_octree_ex_model_cancellable(
            &model.bodies,
            h,
            &model.materials(),
            model.mesh_with_enclosure(),
            max_cells,
            fit,
            Some(model),
            hint,
            cancel,
        )?
    } else {
        build_mesh_ex_model_cancellable(&model.bodies, h, &model.materials(), model.mesh_with_enclosure(), max_cells, fit, Some(model), cancel)?
    };
    if fit {
        m.fit_boundary_cancellable(&model.bodies, cancel)?;
        m.build_contact_pairs(model)?;
    }
    Ok(m)
}

impl Mesh {
    /// Faces where elements were taken away (plain voxel meshes), on a patch of their own, so that the
    /// surface is closed. To look at; nothing is loaded there.
    pub fn add_cut_faces(&mut self) {
        let d = self.dims;
        let id = |c: [usize; 3]| c[0] + d[0] * (c[1] + d[1] * c[2]);
        let mut full = vec![false; d.iter().product()];
        self.elem_cell.iter().for_each(|c| full[id(c.map(|v| v as usize))] = true);
        let have: std::collections::HashSet<(u32, u8)> = self.faces.iter().map(|f| (f.elem, f.dir)).collect();
        let patch = self.patches.len() as u32;
        let mut cut = vec![];
        for (e, c) in self.elem_cell.iter().enumerate() {
            let c = c.map(|v| v as usize);
            for dir in 0..6u8 {
                let (a, plus) = ((dir / 2) as usize, dir % 2 == 1);
                let mut o = c;
                o[a] = if plus { c[a] + 1 } else { c[a].wrapping_sub(1) };
                if have.contains(&(e as u32, dir)) || o[a] < d[a] && full[id(o)] {
                    continue;
                }
                let mut nodes = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(b, k)| {
                    let mut q = [0usize; 3];
                    (q[a], q[(a + 1) % 3], q[(a + 2) % 3]) = (plus as usize, b, k);
                    self.elems[e][CORNER.iter().position(|&p| p == q).unwrap()]
                });
                if !plus {
                    nodes.swap(1, 3);
                }
                let center = std::array::from_fn(|k| nodes.iter().map(|n| self.nodes[*n as usize][k]).sum::<f64>() / 4.0);
                cut.push(BFace { elem: e as u32, nodes, dir, patch, center, outer: false });
            }
        }
        if let (false, Some(like)) = (cut.is_empty(), self.patches.first()) {
            let area: f64 = cut.len() as f64 * self.h * self.h;
            self.patches.push(PatchInfo { name: "cut surface".into(), area_mm2: area, n_faces: cut.len(), ..like.clone() });
            self.patch_src.push((u32::MAX, u32::MAX));
            self.faces.extend(cut);
        }
    }

    /// Materials the elements are made of (`materials` lists the whole library).
    pub fn used_materials(&self) -> impl Iterator<Item = &Material> {
        let mut used = vec![false; self.materials.len()];
        for &m in self.elem_mat.iter().chain(self.shell.quads.iter().map(|q| &q.mat)) {
            used[m as usize] = true;
        }
        self.materials.iter().zip(used).filter_map(|(m, u)| u.then_some(m))
    }
    /// Mesh with no elements (a model made only of sheet bodies).
    pub fn empty(h: f64, materials: &[Material]) -> Mesh {
        Mesh {
            h,
            origin: [0.0; 3],
            dims: [0; 3],
            nodes: Vec::new(),
            elems: Vec::new(),
            elem_mat: Vec::new(),
            elem_region: Vec::new(),
            elem_body: Vec::new(),
            elem_cell: Vec::new(),
            materials: materials.to_vec(),
            faces: Vec::new(),
            patches: Vec::new(),
            warnings: Vec::new(),
            bbox: ([0.0; 3], [0.0; 3]),
            body_names: Vec::new(),
            with_enclosure: false,
            patch_src: Vec::new(),
            fitted: Vec::new(),
            contacts: Vec::new(),
            pretensions: Vec::new(),
            octree: false,
            max_level: 0,
            elem_level: Vec::new(),
            elem_size_mm: Vec::new(),
            hanging: Vec::new(),
            node_lat: Vec::new(),
            shell: Default::default(),
        }
    }

    /// Re-index body references after meshing a filtered body list (`map[i]` = index in `all`).
    pub fn remap_bodies(&mut self, map: &[usize], all: &[Body]) {
        for b in self.elem_body.iter_mut() {
            *b = map.get(*b as usize).copied().unwrap_or(0) as u16;
        }
        for p in self.patch_src.iter_mut() {
            p.0 = map.get(p.0 as usize).copied().unwrap_or(0) as u32;
        }
        for ps in self.pretensions.iter_mut() {
            ps.body_idx = map.get(ps.body_idx).copied().unwrap_or(0);
        }
        self.body_names = all.iter().map(|b| b.name.clone()).collect();
        // the bounding box covers the sheets too
        let (mut lo, mut hi) = if self.elems.is_empty() { ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]) } else { self.bbox };
        for b in all.iter().filter(|b| b.shape.is_sheet()) {
            let (l, u) = b.shape.bounds();
            for k in 0..3 {
                lo[k] = lo[k].min(l[k]);
                hi[k] = hi[k].max(u[k]);
            }
        }
        if lo.iter().all(|v| v.is_finite()) {
            self.bbox = (lo, hi);
        }
    }
}

/// Smallest det J (relative to the undistorted cube) a fitted element may have at its corners, at the points where its
/// stiffness is integrated and in its middle.
pub const MIN_QUALITY: f64 = 0.05;
/// What the nodes around an element are moved for when it falls below that.
const ROOM_QUALITY: f64 = 0.2;

/// Outcome of boundary fitting.
#[derive(Debug, Default, Clone)]
pub struct FitReport {
    pub moved_nodes: usize,
    pub max_move_mm: f64,
    pub fitted_elements: usize,
    pub relaxed_elements: usize,
    /// Surface faces left on the grid because fitting them would squash an element.
    pub plain_faces: usize,
}

/// det J of the trilinear map of hex `x` (corners in CORNER order) at ξ ∈ [-1, 1]³.
pub fn hex_det_j(x: &[V3; 8], xi: V3) -> f64 {
    let mut j = [[0.0f64; 3]; 3];
    for (i, c) in CORNER.iter().enumerate() {
        let s = c.map(|v| 2.0 * v as f64 - 1.0);
        let f = |k: usize| 1.0 + s[k] * xi[k];
        let g = [s[0] * f(1) * f(2) / 8.0, f(0) * s[1] * f(2) / 8.0, f(0) * f(1) * s[2] / 8.0];
        for r in 0..3 {
            for c2 in 0..3 {
                j[r][c2] += x[i][r] * g[c2];
            }
        }
    }
    j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1]) - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0]) + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0])
}

impl Mesh {
    #[inline]
    /// Body index owning boundary face `fi` (solid element or sheet).
    pub fn face_body(&self, fi: usize) -> usize {
        let f = &self.faces[fi];
        if f.elem == crate::shell::SHELL_ELEM {
            return self.shell.face_quad(fi).map(|q| self.shell.quads[q].body as usize).unwrap_or(0);
        }
        self.elem_body.get(f.elem as usize).copied().unwrap_or(0) as usize
    }

    /// True when boundary face `fi` is a shell quad.
    pub fn is_shell_face(&self, fi: usize) -> bool {
        self.faces.get(fi).is_some_and(|f| f.elem == crate::shell::SHELL_ELEM)
    }

    pub fn elem_h_mm(&self, e: usize) -> f64 {
        self.elem_size_mm.get(e).copied().unwrap_or(self.h)
    }
    #[inline]
    pub fn elem_h_m(&self, e: usize) -> f64 {
        self.elem_h_mm(e) * 1e-3
    }
    pub fn min_h_mm(&self) -> f64 {
        if self.elem_size_mm.is_empty() {
            self.h
        } else {
            self.elem_size_mm.iter().copied().fold(self.h, f64::min)
        }
    }
    pub fn hanging_map(&self) -> crate::octree::HangingMap {
        crate::octree::HangingMap::build(self.nodes.len(), &self.hanging)
    }
    pub fn is_fitted(&self, e: usize) -> bool {
        self.fitted.get(e).copied().unwrap_or(false)
    }
    pub fn elem_nodes(&self, e: usize) -> [V3; 8] {
        self.elems[e].map(|n| self.nodes[n as usize])
    }
    /// Element volume [mm³] (local h_e³ for unfitted octree/uniform cubes).
    pub fn elem_volume(&self, e: usize) -> f64 {
        if !self.is_fitted(e) {
            return self.elem_h_mm(e).powi(3);
        }
        let x = self.elem_nodes(e);
        let g = 0.577_350_269_189_625_8;
        let mut v = 0.0;
        for a in [-g, g] {
            for b in [-g, g] {
                for c in [-g, g] {
                    v += hex_det_j(&x, [a, b, c]);
                }
            }
        }
        v
    }

    /// Move surface nodes onto the true surfaces of the bodies (boundary fitting) and relax the
    /// next layers inward, so curved and off-grid surfaces are represented exactly at the nodes.
    /// Elements that would become too distorted are relaxed back towards the voxel shape.
    pub fn fit_boundary(&mut self, bodies: &[Body]) -> FitReport {
        self.fit_boundary_cancellable(bodies, &NEVER_CANCEL).unwrap_or_default()
    }

    /// Where the fitted layer cannot be made sound (a sloping rib running out into a plate, say), the
    /// faces around the squashed elements stay on the grid and the rest is fitted again: an inverted
    /// element makes the model unsolvable, a nearly flat one gives a stress peak that is not there.
    pub fn fit_boundary_cancellable(&mut self, bodies: &[Body], cancel: &AtomicBool) -> Result<FitReport> {
        let mut plain = vec![false; self.faces.len()];
        for round in 0.. {
            let bad = match self.fit_pass(bodies, &plain, cancel)? {
                Ok(mut rep) => {
                    rep.plain_faces = plain.iter().filter(|p| **p).count();
                    return Ok(rep);
                }
                Err(nodes) => nodes,
            };
            let mut grew = false;
            for (p, f) in plain.iter_mut().zip(&self.faces) {
                if !*p && (round >= 12 || f.nodes.iter().any(|n| bad.contains(n))) {
                    *p = true;
                    grew = true;
                }
            }
            if !grew {
                plain.fill(true);
            }
        }
        unreachable!("a mesh without fitted faces is sound")
    }

    /// One fit, leaving the `plain` faces on the grid. When elements stay too distorted the mesh is put
    /// back as it was and their grid nodes are returned.
    fn fit_pass(&mut self, bodies: &[Body], plain: &[bool], cancel: &AtomicBool) -> Result<std::result::Result<FitReport, std::collections::HashSet<u32>>> {
        let mut node_h_old = vec![self.h; self.nodes.len()];
        if !self.elem_size_mm.is_empty() {
            node_h_old.fill(f64::INFINITY);
            for (e, en) in self.elems.iter().enumerate() {
                let he = self.elem_h_mm(e);
                for &n in en {
                    node_h_old[n as usize] = node_h_old[n as usize].min(he);
                }
            }
            for v in &mut node_h_old {
                if !v.is_finite() {
                    *v = self.h;
                }
            }
        }
        // elements already general (on snapped grid lines) stay general
        let pre_fitted = std::mem::take(&mut self.fitted);
        // ---- which faces need fitting: those with a node off their true surface (curved surfaces,
        // planes that miss the grid). Decided per face, not per surface: a flat face that lies on a
        // (snapped) grid plane stays as it is even when a few faces of the same surface step off it
        // next to a hole, otherwise it would get a zero-thickness pillow that inverts at the edges.
        let n_old = self.nodes.len();
        check_cancel(cancel)?;
        let face_needs: Vec<bool> = self
            .faces
            .iter()
            .enumerate()
            .map(|(fi, f)| {
                if f.outer || plain[fi] {
                    return false;
                }
                let hf = self.elem_h_mm(f.elem as usize);
                let (bi, lp) = self.patch_src[f.patch as usize];
                let Some(b) = bodies.get(bi as usize) else { return false };
                f.nodes.iter().any(|&n| {
                    let p0 = self.nodes[n as usize];
                    b.shape.project(lp as usize, p0).is_some_and(|q| norm(sub(q, p0)) > 1e-6 * hf)
                })
            })
            .collect();
        // ---- pillow layer on those faces: a new hexahedron whose outer nodes are fitted to the
        // surface. No element then has more than one face on a curved surface, so staircase corners
        // cannot collapse.
        let mut prime: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
        let mut shrink_dir: Vec<V3> = vec![[0.0; 3]; n_old];
        let mut plane_normals: Vec<Vec<V3>> = vec![Vec::new(); n_old];
        let solid_faces: Vec<usize> = (0..self.faces.len()).filter(|&f| face_needs[f]).collect();
        for (_, f) in self.faces.iter().enumerate().filter(|(fi, f)| !f.outer && !face_needs[*fi]) {
            for &n in &f.nodes {
                let nr = dir_normal(f.dir);
                if !plane_normals[n as usize].contains(&nr) {
                    plane_normals[n as usize].push(nr);
                }
            }
        }
        let mut node_h = node_h_old.clone();
        // where two surfaces meet in one grid node (a wall one cell thick on the diagonal) each gets
        // its own outer node: one node cannot lie on both
        let mut sides = self.surface_sides(&solid_faces);
        if !self.hanging.is_empty() && !sides.is_empty() {
            // not between coarse and fine elements: their constraints know one outer node per grid node
            let tied: std::collections::HashSet<u32> = self.hanging.iter().flat_map(|h| h.parents.iter().map(|p| p.0).chain([h.node])).collect();
            sides.retain(|(_, n), _| !tied.contains(n));
        }
        let mut outer_node: std::collections::HashMap<(u32, u8), u32> = std::collections::HashMap::new();
        let mut pinched: std::collections::HashSet<u32> = std::collections::HashSet::new();
        let mut tops: Vec<[u32; 4]> = vec![[0; 4]; solid_faces.len()];
        for (si, &fi) in solid_faces.iter().enumerate() {
            let f = self.faces[fi].clone();
            let nrm = dir_normal(f.dir);
            for (k, &n) in f.nodes.iter().enumerate() {
                shrink_dir[n as usize] = add(shrink_dir[n as usize], nrm);
                let side = sides.get(&(fi as u32, n)).copied().unwrap_or(0);
                tops[si][k] = *outer_node.entry((n, side)).or_insert(self.nodes.len() as u32);
                if tops[si][k] as usize == self.nodes.len() {
                    match prime.entry(n) {
                        std::collections::hash_map::Entry::Vacant(v) => {
                            v.insert(tops[si][k]);
                        }
                        std::collections::hash_map::Entry::Occupied(_) => {
                            pinched.insert(n);
                        }
                    }
                    self.nodes.push(self.nodes[n as usize]);
                    if !self.node_lat.is_empty() {
                        self.node_lat.push(self.node_lat[n as usize]);
                    }
                    node_h.push(node_h_old[n as usize]);
                }
            }
        }
        let hanging_old = self.hanging.len();
        // Duplicate hanging constraints onto extruded `prime` surface nodes so fitted boundaries stay conforming.
        if !self.hanging.is_empty() && !prime.is_empty() {
            let orig_h = self.hanging.clone();
            for hnode in orig_h {
                if let Some(&pr_n) = prime.get(&hnode.node) {
                    let parents = hnode
                        .parents
                        .iter()
                        .map(|&(p, w)| (prime.get(&p).copied().unwrap_or(p), w))
                        .collect();
                    self.hanging.push(crate::octree::HangingNode { node: pr_n, parents });
                }
            }
        }
        // edges (pairs of old nodes) used by pillowed faces → count, to find exposed pillow sides
        let ekey = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
        let mut edge_use: std::collections::HashMap<(u32, u32), u32> = std::collections::HashMap::new();
        for top in &tops {
            for k in 0..4 {
                *edge_use.entry(ekey(top[k], top[(k + 1) % 4])).or_insert(0) += 1;
            }
        }
        // non-pillowed faces by edge (to give exposed pillow sides their patch)
        let mut plain_by_edge: std::collections::HashMap<(u32, u32), usize> = std::collections::HashMap::new();
        for (fi, f) in self.faces.iter().enumerate() {
            if f.outer || face_needs[fi] {
                continue;
            }
            for k in 0..4 {
                plain_by_edge.insert(ekey(f.nodes[k], f.nodes[(k + 1) % 4]), fi);
            }
        }
        let (faces_old, elems_old) = (self.faces.len(), self.elems.len());
        let face_elem: Vec<u32> = solid_faces.iter().map(|&fi| self.faces[fi].elem).collect();
        let mut new_faces: Vec<BFace> = Vec::new();
        for (&fi, &top) in solid_faces.iter().zip(&tops) {
            let f = self.faces[fi].clone();
            let e = f.elem as usize;
            // face nodes are counter-clockwise seen from outside: bottom (voxel face) → top (outer)
            self.elems.push([f.nodes[0], f.nodes[1], f.nodes[2], f.nodes[3], top[0], top[1], top[2], top[3]]);
            self.elem_mat.push(self.elem_mat[e]);
            self.elem_region.push(self.elem_region[e]);
            self.elem_body.push(self.elem_body[e]);
            self.elem_cell.push(self.elem_cell[e]);
            if !self.elem_size_mm.is_empty() {
                self.elem_size_mm.push(self.elem_size_mm[e]);
                self.elem_level.push(self.elem_level[e]);
            }
            let pe = (self.elems.len() - 1) as u32;
            // exposed side faces where the pillow meets an unfitted (grid-aligned) patch
            for k in 0..4 {
                let (a, b) = (f.nodes[k], f.nodes[(k + 1) % 4]);
                let (ta, tb) = (top[k], top[(k + 1) % 4]);
                if edge_use.get(&ekey(ta, tb)).copied().unwrap_or(0) >= 2 {
                    continue;
                }
                let Some(&pf) = plain_by_edge.get(&ekey(a, b)) else { continue };
                let plain = self.faces[pf].clone();
                let mut quad = [a, b, tb, ta];
                let pts = quad.map(|n| self.nodes[n as usize]);
                let nrm = cross(sub(pts[2], pts[0]), sub(pts[3], pts[1]));
                let want = dir_normal(plain.dir);
                // degenerate now (zero thickness); orient by the side's own direction from the face
                let side_out = sub(add(pts[0], pts[1]), add(self.nodes[f.nodes[(k + 2) % 4] as usize], self.nodes[f.nodes[(k + 3) % 4] as usize]));
                let ok = if norm(nrm) > 1e-12 { dot(nrm, want) > 0.0 } else { dot(cross(sub(pts[1], pts[0]), dir_normal(f.dir)), side_out) > 0.0 };
                if !ok {
                    quad = [b, a, ta, tb];
                }
                new_faces.push(BFace { elem: pe, nodes: quad, dir: plain.dir, patch: plain.patch, center: [0.0; 3], outer: false });
            }
            let face = &mut self.faces[fi];
            face.elem = pe;
            face.nodes = top;
        }
        self.faces.extend(new_faces);
        let nn = self.nodes.len();
        // patches touching each (outer, pillow) surface node
        let mut node_patches: Vec<Vec<u32>> = vec![Vec::new(); nn];
        for f in self.faces.iter().filter(|f| !f.outer) {
            for &n in &f.nodes {
                let v = &mut node_patches[n as usize];
                if !v.contains(&f.patch) {
                    v.push(f.patch);
                }
            }
        }
        let base = self.nodes.clone();
        let mut d = vec![[0.0f64; 3]; nn];
        let mut pinned = vec![false; nn];
        for &old in prime.keys() {
            pinned[old as usize] = true;
        }
        for n in 0..nn {
            if n & 511 == 0 {
                check_cancel(cancel)?;
            }
            let ps = &node_patches[n];
            if ps.is_empty() {
                continue;
            }
            pinned[n] = true;
            // closest point on the touching patches (alternating projections converge to the
            // edge where two patches meet). With a conservative voxelisation every surface node
            // is inside the solid, so moves are outward and keep their order along the surface.
            let mut q = base[n];
            let mut ok = true;
            for _ in 0..10 {
                for &p in ps {
                    let (bi, lp) = self.patch_src[p as usize];
                    match bodies.get(bi as usize).and_then(|b| b.shape.project(lp as usize, q)) {
                        Some(t) => q = t,
                        None => ok = false,
                    }
                }
            }
            let mv = sub(q, base[n]);
            if ok && norm(mv) <= 1.5 * node_h[n] {
                d[n] = mv;
            }
        }
        // tangential smoothing of fitted surface nodes on single-patch surfaces: staircase steps leave
        // uneven spacing along the surface; average with surface neighbours and re-project
        {
            let mut snbr: Vec<Vec<u32>> = vec![Vec::new(); nn];
            for f in self.faces.iter().filter(|f| !f.outer) {
                for k in 0..4 {
                    let (a, b) = (f.nodes[k], f.nodes[(k + 1) % 4]);
                    if !snbr[a as usize].contains(&b) {
                        snbr[a as usize].push(b);
                    }
                    if !snbr[b as usize].contains(&a) {
                        snbr[b as usize].push(a);
                    }
                }
            }
            for _ in 0..4 {
                let cur: Vec<V3> = (0..nn).map(|n| add(base[n], d[n])).collect();
                for n in 0..nn {
                    let ps = &node_patches[n];
                    if ps.len() != 1 || snbr[n].is_empty() || norm(d[n]) == 0.0 {
                        continue;
                    }
                    let mut avg = [0.0; 3];
                    for &m in &snbr[n] {
                        avg = add(avg, cur[m as usize]);
                    }
                    avg = scale(avg, 1.0 / snbr[n].len() as f64);
                    let target = add(scale(cur[n], 0.5), scale(avg, 0.5));
                    let (bi, lp) = self.patch_src[ps[0] as usize];
                    if let Some(q) = bodies.get(bi as usize).and_then(|b| b.shape.project(lp as usize, target)) {
                        let mv = sub(q, base[n]);
                        if norm(mv) <= 1.5 * node_h[n] {
                            d[n] = mv;
                        }
                    }
                }
            }
        }
        // the voxel surface nodes step inward along their pillowed faces' normals (kept inside any
        // unfitted plane they also lie on) so the pillow layer is at least 0.4 h thick. Only the
        // missing thickness is taken: where the true surface is already far from the voxel face the
        // pillow is thick enough, and stepping in anyway would crush a thin core between two
        // pillowed faces (a plate whose thickness is not a whole number of cells).
        {
            for (&old, &pr) in prime.iter() {
                let o = old as usize;
                if pinched.contains(&old) {
                    continue; // stays between its two surfaces
                }
                let mut sd = shrink_dir[o];
                for pnrm in &plane_normals[o] {
                    sd = sub(sd, scale(*pnrm, dot(sd, *pnrm)));
                }
                let l = norm(sd);
                if l > 1e-9 {
                    let u = scale(sd, 1.0 / l);
                    // pillow thickness the surface move already gives along this direction
                    let gap = dot(d[pr as usize], u).max(0.0);
                    let nh = node_h[o];
                    let t = (0.4 * nh - gap).max(0.1 * nh);
                    d[o] = scale(u, -t);
                }
            }
        }
        // node neighbours along element edges
        const EDGES: [(usize, usize); 12] = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)];
        let mut nbr: Vec<Vec<u32>> = vec![Vec::new(); nn];
        for en in &self.elems {
            for (a, b) in EDGES {
                let (x, y) = (en[a], en[b]);
                if !nbr[x as usize].contains(&y) {
                    nbr[x as usize].push(y);
                }
                if !nbr[y as usize].contains(&x) {
                    nbr[y as usize].push(x);
                }
            }
        }
        // relax the displacement into two interior layers
        for _ in 0..2 {
            let prev = d.clone();
            for n in 0..nn {
                if pinned[n] {
                    continue;
                }
                let moved: Vec<V3> = nbr[n].iter().map(|&m| prev[m as usize]).filter(|v| norm(*v) > 0.0).collect();
                if !moved.is_empty() {
                    let mut s = [0.0; 3];
                    for v in &nbr[n] {
                        s = add(s, prev[*v as usize]);
                    }
                    d[n] = scale(s, 0.5 / nbr[n].len() as f64);
                }
            }
        }
        let sync_hanging = |d: &mut [V3], hanging: &[crate::octree::HangingNode]| {
            for hn in hanging {
                let mut p_new = [0.0; 3];
                for &(p, w) in &hn.parents {
                    let pos_p = add(base[p as usize], d[p as usize]);
                    p_new = add(p_new, scale(pos_p, w));
                }
                d[hn.node as usize] = sub(p_new, base[hn.node as usize]);
            }
        };
        if !self.hanging.is_empty() {
            sync_hanging(&mut d, &self.hanging);
        }
        // keep every element valid: min det J ≥ MIN_QUALITY × the cube's. A cell can be sound at all corners and still inside
        // out where its stiffness is integrated, which makes the matrix indefinite
        let ne = self.elems.len();
        let elem_cubes: Vec<f64> = (0..ne).map(|e| (self.elem_h_mm(e) / 2.0).powi(3)).collect();
        let signs = CORNER.map(|c| c.map(|v| 2.0 * v as f64 - 1.0));
        let corners: Vec<V3> = signs.into_iter().chain(signs.map(|c| scale(c, 1.0 / 3f64.sqrt()))).chain([[0.0; 3]]).collect();
        let quality = |e: usize, d: &[V3]| -> f64 {
            let x = self.elems[e].map(|n| add(base[n as usize], d[n as usize]));
            corners.iter().map(|xi| hex_det_j(&x, *xi)).fold(f64::INFINITY, f64::min) / elem_cubes[e]
        };
        let touched = |e: usize, d: &[V3]| self.elems[e].iter().any(|&n| norm(d[n as usize]) > 0.0);
        let mut relaxed = vec![false; ne];
        let squashed = |d: &[V3]| -> Vec<usize> { (0..ne).filter(|&e| touched(e, d) && quality(e, d) < MIN_QUALITY).collect() };
        // nodes around a squashed element move to give it room, surface nodes along their surface; not
        // those that carry the shape of an unfitted face, another body or a hanging node
        let mut node_elems: Vec<Vec<u32>> = Vec::new();
        let mut fixed: Vec<bool> = Vec::new();
        for round in 0..16 {
            check_cancel(cancel)?;
            let mut bad = squashed(&d);
            if bad.is_empty() {
                break;
            }
            if node_elems.is_empty() {
                node_elems = vec![Vec::new(); nn];
                for (e, en) in self.elems.iter().enumerate() {
                    for &n in en {
                        node_elems[n as usize].push(e as u32);
                    }
                }
                fixed = (0..nn)
                    .map(|n| {
                        let kind = |e: u32| (self.elem_body[e as usize], self.elem_region[e as usize], self.elem_mat[e as usize]);
                        let mixed = node_elems[n].windows(2).any(|w| kind(w[0]) != kind(w[1]));
                        mixed || (n < n_old && !node_patches[n].is_empty() && !prime.contains_key(&(n as u32)))
                    })
                    .collect();
                for f in self.faces.iter().filter(|f| f.outer) {
                    f.nodes.iter().for_each(|&n| fixed[n as usize] = true);
                }
                for hn in &self.hanging {
                    fixed[hn.node as usize] = true;
                    hn.parents.iter().for_each(|p| fixed[p.0 as usize] = true);
                }
            }
            let mut around: Vec<u32> = bad.iter().flat_map(|&e| self.elems[e]).filter(|&n| !fixed[n as usize]).collect();
            around.sort_unstable();
            around.dedup();
            // how far the elements at a node are from having room
            let lack = |n: usize, d: &[V3]| -> f64 { node_elems[n].iter().map(|&e| (ROOM_QUALITY - quality(e as usize, d)).max(0.0).powi(2)).sum() };
            for sweep in 0..36 {
                check_cancel(cancel)?;
                let mut better = false;
                for &n in &around {
                    let n = n as usize;
                    let mut now = lack(n, &d);
                    if now == 0.0 {
                        continue;
                    }
                    let step = node_h[n] * [0.2, 0.08, 0.03][sweep % 3];
                    for k in 0..26 {
                        let k = k + (k >= 13) as usize;
                        let mv = scale([(k % 3) as f64 - 1.0, (k / 3 % 3) as f64 - 1.0, (k / 9) as f64 - 1.0], step);
                        let old = d[n];
                        let mut to = add(old, mv);
                        if n >= n_old {
                            // a surface node slides along its surfaces
                            let mut q = add(base[n], to);
                            for _ in 0..4 {
                                for &p in &node_patches[n] {
                                    let (bi, lp) = self.patch_src[p as usize];
                                    q = bodies.get(bi as usize).and_then(|b| b.shape.project(lp as usize, q)).unwrap_or(q);
                                }
                            }
                            to = sub(q, base[n]);
                            if norm(to) > 1.5 * node_h[n] {
                                continue;
                            }
                        } else if plane_normals[n].iter().any(|nr| dot(*nr, mv).abs() > 1e-9 * step) {
                            continue;
                        }
                        d[n] = to;
                        let t = lack(n, &d);
                        if t < now - 1e-9 {
                            now = t;
                            better = true;
                        } else {
                            d[n] = old;
                        }
                    }
                }
                if !better && sweep % 3 == 2 {
                    break;
                }
            }
            bad = squashed(&d);
            if bad.is_empty() {
                break;
            }
            for &e in &bad {
                relaxed[e] = true;
                for &n in &self.elems[e] {
                    let n = n as usize;
                    if prime.contains_key(&(n as u32)) {
                        // voxel-surface node: keep ≥ 0.1 h of the inward step so the pillow has thickness
                        let nh = node_h[n];
                        let l = norm(d[n]);
                        if l > 0.1 * nh {
                            d[n] = scale(d[n], (0.5f64).max(0.1 * nh / l));
                        }
                    } else {
                        // a little at a time: every bit is shape lost
                        d[n] = if round >= 14 { [0.0; 3] } else { scale(d[n], if n >= n_old { 0.85 } else { 0.5 }) };
                        fixed[n] |= n >= n_old;
                    }
                }
            }
            if !self.hanging.is_empty() {
                sync_hanging(&mut d, &self.hanging);
            }
        }
        let bad: Vec<usize> = if solid_faces.is_empty() { vec![] } else { (0..ne).filter(|&e| touched(e, &d) && quality(e, &d) < MIN_QUALITY).collect() };
        if !bad.is_empty() {
            let grid: std::collections::HashMap<u32, u32> = outer_node.iter().map(|(&(o, _), &p)| (p, o)).collect();
            let nodes = bad.iter().flat_map(|&e| self.elems[e]).map(|n| grid.get(&n).copied().unwrap_or(n)).collect();
            for (&fi, &e) in solid_faces.iter().zip(&face_elem) {
                let p = self.elems[self.faces[fi].elem as usize];
                self.faces[fi].nodes = [p[0], p[1], p[2], p[3]];
                self.faces[fi].elem = e;
            }
            self.faces.truncate(faces_old);
            self.elems.truncate(elems_old);
            self.elem_mat.truncate(elems_old);
            self.elem_region.truncate(elems_old);
            self.elem_body.truncate(elems_old);
            self.elem_cell.truncate(elems_old);
            if !self.elem_size_mm.is_empty() {
                self.elem_size_mm.truncate(elems_old);
                self.elem_level.truncate(elems_old);
            }
            self.nodes.truncate(n_old);
            if !self.node_lat.is_empty() {
                self.node_lat.truncate(n_old);
            }
            self.hanging.truncate(hanging_old);
            self.fitted = pre_fitted;
            return Ok(Err(nodes));
        }
        let mut rep = FitReport::default();
        for n in 0..nn {
            let m = norm(d[n]);
            if m > 0.0 {
                rep.moved_nodes += 1;
                rep.max_move_mm = rep.max_move_mm.max(m);
                self.nodes[n] = add(base[n], d[n]);
            }
        }
        self.fitted = (0..ne).map(|e| touched(e, &d) || e >= ne - solid_faces.len() || pre_fitted.get(e).copied().unwrap_or(false)).collect();
        rep.fitted_elements = self.fitted.iter().filter(|f| **f).count();
        rep.relaxed_elements = relaxed.iter().filter(|r| **r).count();
        // faces and patches follow the nodes
        for f in self.faces.iter_mut() {
            f.center = scale(f.nodes.iter().fold([0.0; 3], |a, &n| add(a, self.nodes[n as usize])), 0.25);
        }
        for p in self.patches.iter_mut() {
            p.area_mm2 = 0.0;
        }
        for f in &self.faces {
            let q = f.nodes.map(|n| self.nodes[n as usize]);
            let a = scale(cross(sub(q[2], q[0]), sub(q[3], q[1])), 0.5);
            self.patches[f.patch as usize].area_mm2 += norm(a);
        }
        Ok(Ok(rep))
    }

    /// For nodes where the surface touches itself: which side each (face, node) belongs to. Faces are on
    /// one side when they follow each other around the node, across the void where four share an edge.
    /// Nodes with a single side are left out.
    fn surface_sides(&self, faces: &[usize]) -> std::collections::HashMap<(u32, u32), u8> {
        let mut around: std::collections::HashMap<u32, Vec<u32>> = faces.iter().flat_map(|&f| self.faces[f].nodes).map(|n| (n, vec![])).collect();
        for &fi in faces {
            for n in self.faces[fi].nodes {
                if let Some(v) = around.get_mut(&n) {
                    v.push(fi as u32);
                }
            }
        }
        let void = |fi: u32| {
            let f = &self.faces[fi as usize];
            let mid = scale(f.nodes.iter().fold([0.0; 3], |a, &n| add(a, self.nodes[n as usize])), 0.25);
            add(mid, scale(dir_normal(f.dir), 0.5 * self.elem_h_mm(f.elem as usize)))
        };
        let next = |fi: u32, n: u32| {
            let q = self.faces[fi as usize].nodes;
            let k = q.iter().position(|&m| m == n).unwrap_or(0);
            [q[(k + 1) % 4], q[(k + 3) % 4]]
        };
        let mut out = std::collections::HashMap::new();
        for (&n, fs) in &around {
            let mut side: Vec<u8> = (0..fs.len()).map(|i| i as u8).collect();
            for i in 0..fs.len() {
                for j in 0..i {
                    let Some(m) = next(fs[i], n).into_iter().find(|m| next(fs[j], n).contains(m)) else { continue };
                    let crossing = fs.iter().filter(|&&f| next(f, n).contains(&m)).count() > 2;
                    let h = self.elem_h_mm(self.faces[fs[i] as usize].elem as usize);
                    if crossing && norm(sub(void(fs[i]), void(fs[j]))) > 0.2 * h {
                        continue;
                    }
                    let (a, b) = (side[i], side[j]);
                    side.iter_mut().filter(|s| **s == a).for_each(|s| *s = b);
                }
            }
            if side.iter().any(|&s| s != side[0]) {
                out.extend(fs.iter().zip(side).map(|(&f, s)| ((f, n), s)));
            }
        }
        out
    }

    /// Resolve face selectors into boundary face indices.
    /// Selectors: "body.patch" (CAD face), "body" (all faces of a body), "bbox.xmin" .. "bbox.zmax",
    /// "all" (whole outer surface).
    pub fn resolve_faces(&self, sel: &[String]) -> Result<Vec<u32>> {
        let mut out = Vec::new();
        for s in sel {
            let sl = s.trim().to_lowercase();
            let before = out.len();
            if sl == "all" {
                out.extend(self.faces.iter().enumerate().filter(|(_, f)| !f.outer).map(|(i, _)| i as u32));
            } else if let Some(side) = sl.strip_prefix("bbox.") {
                let names = ["xmin", "xmax", "ymin", "ymax", "zmin", "zmax"];
                let Some(d) = names.iter().position(|n| *n == side) else {
                    bail!("unknown bbox side '{side}', use one of {names:?}");
                };
                let a = d / 2;
                let solid = |f: &&BFace| !f.outer && f.dir as usize == d;
                let ext = self.faces.iter().filter(solid).map(|f| f.center[a]).fold(if d % 2 == 0 { f64::INFINITY } else { f64::NEG_INFINITY }, |acc, v| if d % 2 == 0 { acc.min(v) } else { acc.max(v) });
                for (i, f) in self.faces.iter().enumerate() {
                    if !f.outer && f.dir as usize == d && (f.center[a] - ext).abs() < self.elem_h_mm(f.elem as usize) * 0.25 {
                        out.push(i as u32);
                    }
                }
            } else {
                let ids: Vec<u32> = self
                    .patches
                    .iter()
                    .enumerate()
                    .filter(|(_, p)| {
                        let pl = p.name.to_lowercase();
                        pl == sl || pl.split('.').next() == Some(sl.as_str())
                    })
                    .map(|(i, _)| i as u32)
                    .collect();
                for (i, f) in self.faces.iter().enumerate() {
                    if ids.contains(&f.patch) {
                        out.push(i as u32);
                    }
                }
            }
            if out.len() == before && self.shell.lines.iter().any(|l| l.name.to_lowercase() == sl) {
                continue; // a sheet edge or corner: no faces, resolved by `shell::select`
            }
            if out.len() == before {
                let avail: Vec<&str> = self.patches.iter().map(|p| p.name.as_str()).collect();
                bail!("face selector '{s}' matched nothing in the current mesh. Available faces: {avail:?} (also bbox.xmin..bbox.zmax, all)");
            }
        }
        out.sort_unstable();
        out.dedup();
        Ok(out)
    }

    /// Elements belonging to a body (by name, case-insensitive).
    pub fn body_elems(&self, name: &str) -> Result<Vec<usize>> {
        let Some(bi) = self.body_names.iter().position(|b| b.eq_ignore_ascii_case(name)) else {
            bail!("no body named '{name}' (bodies: {:?})", self.body_names);
        };
        let v: Vec<usize> = (0..self.elems.len()).filter(|&e| self.elem_body[e] as usize == bi && self.elem_region[e] == REGION_SOLID).collect();
        if v.is_empty() {
            bail!("body '{name}' has no elements in this mesh");
        }
        Ok(v)
    }

    pub fn n_dofs_structural(&self) -> usize {
        self.nodes.len() * 3
    }

    pub fn nearest_node(&self, p: V3) -> usize {
        self.nodes
            .par_iter()
            .enumerate()
            .map(|(i, n)| (i, dot(sub(*n, p), sub(*n, p))))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|x| x.0)
            .unwrap_or(0)
    }

    pub fn volume_mm3(&self) -> f64 {
        if !self.octree && self.fitted.is_empty() {
            return self.elem_region.iter().filter(|r| **r == REGION_SOLID).count() as f64 * self.h.powi(3);
        }
        (0..self.elems.len())
            .filter(|&e| self.elem_region[e] == REGION_SOLID)
            .map(|e| self.elem_volume(e))
            .sum()
    }

    pub fn elem_center(&self, e: usize) -> V3 {
        if !self.octree && self.fitted.is_empty() {
            let c = self.elem_cell[e];
            return [
                self.origin[0] + (c[0] as f64 + 0.5) * self.h,
                self.origin[1] + (c[1] as f64 + 0.5) * self.h,
                self.origin[2] + (c[2] as f64 + 0.5) * self.h,
            ];
        }
        let mut s = [0.0; 3];
        for &n in &self.elems[e] {
            s = add(s, self.nodes[n as usize]);
        }
        scale(s, 0.125)
    }

    /// Trilinear shape-function weights for the 8 nodes of a hexahedron at reference `xi in [-1, 1]^3`.
    pub(crate) fn trilin_weights(xi: V3) -> [f64; 8] {
        let mut w = [0.0; 8];
        for (a, c) in CORNER.iter().enumerate() {
            let s = [2.0 * c[0] as f64 - 1.0, 2.0 * c[1] as f64 - 1.0, 2.0 * c[2] as f64 - 1.0];
            w[a] = 0.125 * (1.0 + s[0] * xi[0]) * (1.0 + s[1] * xi[1]) * (1.0 + s[2] * xi[2]);
        }
        w
    }

    /// Invert the trilinear map `x(xi) = p` via damped Newton iterations; returns `xi` when within `tol`.
    fn inv_hex(&self, e: usize, p: V3, tol: f64) -> Option<V3> {
        let en = self.elems[e];
        let x: [V3; 8] = en.map(|n| self.nodes[n as usize]);
        let mut xi = [0.0f64; 3];
        let he = self.elem_h_mm(e);
        let h2 = (he * 1e-8).powi(2);
        let det_min = (he.max(1e-6) * 1e-4).powi(3);
        for _ in 0..8 {
            let w = Self::trilin_weights(xi);
            let mut pos = [0.0; 3];
            for a in 0..8 {
                for k in 0..3 {
                    pos[k] += w[a] * x[a][k];
                }
            }
            let r = sub(p, pos);
            if dot(r, r) <= h2 {
                break;
            }
            // Jacobian J[row][col] = d pos[row] / d xi[col]
            let mut j = [[0.0f64; 3]; 3];
            for (a, c) in CORNER.iter().enumerate() {
                let s = [2.0 * c[0] as f64 - 1.0, 2.0 * c[1] as f64 - 1.0, 2.0 * c[2] as f64 - 1.0];
                let f = [1.0 + s[0] * xi[0], 1.0 + s[1] * xi[1], 1.0 + s[2] * xi[2]];
                let dn = [0.125 * s[0] * f[1] * f[2], 0.125 * f[0] * s[1] * f[2], 0.125 * f[0] * f[1] * s[2]];
                for row in 0..3 {
                    for col in 0..3 {
                        j[row][col] += dn[col] * x[a][row];
                    }
                }
            }
            let det = j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
                - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
                + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0]);
            if !det.is_finite() || det.abs() < det_min {
                return None;
            }
            let inv = 1.0 / det;
            let dxi = [
                inv * (r[0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
                    - j[0][1] * (r[1] * j[2][2] - j[1][2] * r[2])
                    + j[0][2] * (r[1] * j[2][1] - j[1][1] * r[2])),
                inv * (j[0][0] * (r[1] * j[2][2] - j[1][2] * r[2])
                    - r[0] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
                    + j[0][2] * (j[1][0] * r[2] - r[1] * j[2][0])),
                inv * (j[0][0] * (j[1][1] * r[2] - r[1] * j[2][1])
                    - j[0][1] * (j[1][0] * r[2] - r[1] * j[2][0])
                    + r[0] * (j[1][0] * j[2][1] - j[1][1] * j[2][0])),
            ];
            let step = dxi.iter().map(|v| v.abs()).fold(0.0, f64::max);
            let clamp = if step > 0.5 { 0.5 / step } else { 1.0 };
            for k in 0..3 {
                xi[k] += dxi[k] * clamp;
            }
            if xi.iter().any(|v| !v.is_finite() || v.abs() > 4.0) {
                return None;
            }
        }
        let max_xi = xi.iter().map(|v| v.abs()).fold(0.0, f64::max);
        (max_xi <= tol).then_some(xi)
    }

    /// Locate each query point inside the mesh, returning `(elem_idx, trilinear_node_weights)`.
    pub fn locate_points(&self, pts: &[V3]) -> Vec<Option<(usize, [f64; 8])>> {
        self.locate_points_xi(pts).into_iter().map(|o| o.map(|(e, xi)| (e, Self::trilin_weights(xi)))).collect()
    }

    /// Containing element and reference coordinates of each point (None outside the mesh).
    pub fn locate_points_xi(&self, pts: &[V3]) -> Vec<Option<(usize, V3)>> {
        if pts.is_empty() || self.elems.is_empty() {
            return vec![None; pts.len()];
        }
        let mut qlo = [f64::INFINITY; 3];
        let mut qhi = [f64::NEG_INFINITY; 3];
        for p in pts {
            for k in 0..3 {
                qlo[k] = qlo[k].min(p[k]);
                qhi[k] = qhi[k].max(p[k]);
            }
        }
        let pad = 0.08 * self.h;
        let cands: Vec<(usize, V3, V3)> = (0..self.elems.len())
            .filter_map(|e| {
                let mut lo = [f64::INFINITY; 3];
                let mut hi = [f64::NEG_INFINITY; 3];
                for &n in &self.elems[e] {
                    let pt = self.nodes[n as usize];
                    for k in 0..3 {
                        lo[k] = lo[k].min(pt[k]);
                        hi[k] = hi[k].max(pt[k]);
                    }
                }
                if (0..3).all(|k| hi[k] >= qlo[k] - pad && lo[k] <= qhi[k] + pad) {
                    Some((e, lo, hi))
                } else {
                    None
                }
            })
            .collect();

        let eps_in = 1e-4 * self.min_h_mm();
        pts.iter()
            .map(|&p| {
                let mut near: Option<(f64, usize, V3)> = None;
                for &(e, lo, hi) in &cands {
                    let e_pad = 0.08 * self.elem_h_mm(e);
                    if (0..3).any(|k| p[k] < lo[k] - e_pad || p[k] > hi[k] + e_pad) {
                        continue;
                    }
                    let strict_box = (0..3).all(|k| p[k] >= lo[k] - eps_in && p[k] <= hi[k] + eps_in);
                    if let Some(xi) = self.inv_hex(e, p, if strict_box { 1.0005 } else { 1.04 }) {
                        let mx = xi.iter().map(|v| v.abs()).fold(0.0, f64::max);
                        if mx <= 1.0005 {
                            return Some((e, xi));
                        }
                        if near.as_ref().is_none_or(|b| mx < b.0) {
                            near = Some((mx, e, xi));
                        }
                    }
                }
                near.map(|(_, e, w)| (e, w))
            })
            .collect()
    }

    /// Sample a nodal scalar field along a list of 3D query points (None outside the mesh).
    pub fn sample_path(&self, vals: &[f64], pts: &[V3]) -> Vec<Option<f64>> {
        self.locate_points(pts)
            .into_iter()
            .map(|loc| {
                let (e, w) = loc?;
                let en = self.elems[e];
                if en.iter().any(|&n| n as usize >= vals.len()) {
                    return None;
                }
                Some((0..8).map(|a| w[a] * vals[en[a] as usize]).sum())
            })
            .collect()
    }

    /// Sample a 6-component symmetric nodal tensor field along query points (None outside the mesh).
    pub fn sample_path_tensor(&self, vals: &[[f64; 6]], pts: &[V3]) -> Vec<Option<[f64; 6]>> {
        self.locate_points(pts)
            .into_iter()
            .map(|loc| {
                let (e, w) = loc?;
                let en = self.elems[e];
                if en.iter().any(|&n| n as usize >= vals.len()) {
                    return None;
                }
                let mut out = [0.0; 6];
                for a in 0..8 {
                    let s = vals[en[a] as usize];
                    for k in 0..6 {
                        out[k] += w[a] * s[k];
                    }
                }
                Some(out)
            })
            .collect()
    }

    /// Outward face normal at current (possibly fitted) vertex coordinates.
    pub fn face_normal(&self, fi: usize) -> V3 {
        let q = self.faces[fi].nodes.map(|n| self.nodes[n as usize]);
        let c = cross(sub(q[2], q[0]), sub(q[3], q[1]));
        let l = norm(c);
        if l > 1e-18 { scale(c, 1.0 / l) } else { dir_normal(self.faces[fi].dir) }
    }

    /// Populate `self.contacts` by pairing split interface nodes geometrically (call after boundary fitting).
    pub fn build_contact_pairs(&mut self, model: &crate::model::Model) -> Result<()> {
        self.contacts.clear();
        if model.contacts.is_empty() {
            return Ok(());
        }
        let body_faces = |name: &str, fsel: &[String]| -> Result<Vec<usize>> {
            if !fsel.is_empty() {
                return Ok(self.resolve_faces(fsel)?.into_iter().map(|i| i as usize).collect());
            }
            let Some(bi) = self.body_names.iter().position(|b| b.eq_ignore_ascii_case(name.trim())) else {
                anyhow::bail!("contact references unknown body '{name}' (bodies: {:?})", self.body_names);
            };
            Ok((0..self.faces.len())
                .filter(|&fi| !self.faces[fi].outer && self.face_body(fi) == bi)
                .collect())
        };
        let mut out_contacts = Vec::new();
        let mut out_warnings = Vec::new();
        let face_aabb = |list: &[usize]| -> (V3, V3) {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for &fi in list {
                for &n in &self.faces[fi].nodes {
                    let p = self.nodes[n as usize];
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
            }
            (lo, hi)
        };
        let in_box = |p: V3, b: &(V3, V3), pad: f64| (0..3).all(|k| p[k] >= b.0[k] - pad && p[k] <= b.1[k] + pad);

        for cp in &model.contacts {
            if !cp.kind.splits_mesh() {
                continue;
            }
            if !cp.friction.is_finite() || cp.friction < 0.0 {
                anyhow::bail!("contact #{}: friction coefficient must be finite and ≥ 0", cp.id);
            }
            if !cp.offset_mm.is_finite() {
                anyhow::bail!("contact #{}: offset_mm must be finite", cp.id);
            }
            let fa_all = body_faces(&cp.body_a, &cp.faces_a)?;
            let fb_all = body_faces(&cp.body_b, &cp.faces_b)?;
            if fa_all.is_empty() || fb_all.is_empty() {
                continue;
            }
            let search = (2.5 * self.h).max(cp.offset_mm.abs() + 2.0 * self.h);
            let ba = face_aabb(&fa_all);
            let bb = face_aabb(&fb_all);
            let fa_cand: Vec<(usize, V3, V3)> = fa_all
                .iter()
                .filter_map(|&fi| {
                    let f = &self.faces[fi];
                    in_box(f.center, &bb, search + self.h).then(|| (fi, f.center, self.face_normal(fi)))
                })
                .collect();
            let fb_cand: Vec<(usize, V3, V3)> = fb_all
                .iter()
                .filter_map(|&fi| {
                    let f = &self.faces[fi];
                    in_box(f.center, &ba, search + self.h).then(|| (fi, f.center, self.face_normal(fi)))
                })
                .collect();
            let has_opp = |c: (usize, V3, V3), others: &[(usize, V3, V3)]| -> bool {
                let lim2 = (search + 1.5 * self.h).powi(2);
                others.iter().any(|o| dot(c.2, o.2) < -0.25 && {
                    let d = sub(c.1, o.1);
                    dot(d, d) <= lim2
                })
            };
            let fa_opp: Vec<(usize, V3, V3)> = fa_cand.iter().copied().filter(|c| has_opp(*c, &fb_cand)).collect();
            let fb_opp: Vec<(usize, V3, V3)> = fb_cand.iter().copied().filter(|c| has_opp(*c, &fa_cand)).collect();
            if fa_opp.is_empty() || fb_opp.is_empty() {
                out_warnings.push(format!("contact #{} ({}) found no opposing face pairs within {search:.2} mm", cp.id, cp.summary()));
                continue;
            }
            let stats = |list: &[(usize, V3, V3)]| -> (f64, bool) {
                let mut tot = 0.0;
                let mut nmean = [0.0; 3];
                for &(fi, _, nrm) in list {
                    let q = self.faces[fi].nodes.map(|n| self.nodes[n as usize].map(|v| v * 1e-3));
                    let a: f64 = quad_shares(&q).1.iter().sum();
                    tot += a;
                    nmean = add(nmean, scale(nrm, a));
                }
                let nm = norm(nmean);
                let flat = if nm > 1e-18 {
                    let u = scale(nmean, 1.0 / nm);
                    list.iter().all(|&(_, _, n)| dot(n, u) >= 0.995)
                } else {
                    false
                };
                (tot, !flat)
            };
            let (area_a, curved_a) = stats(&fa_opp);
            let (area_b, curved_b) = stats(&fb_opp);
            // Put curved side (e.g. Hertz cylinder) or smaller side as contactor onto flatter/larger target quads
            let a_is_src = if curved_a != curved_b { curved_a } else { area_a <= area_b * (1.0 + 1e-6) };
            let (src_faces, tgt_faces) = if a_is_src { (&fa_opp, &fb_opp) } else { (&fb_opp, &fa_opp) };

            let mut src_nodes: std::collections::HashMap<u32, (V3, f64)> = std::collections::HashMap::new();
            for &(fi, _, _) in src_faces {
                let q = self.faces[fi].nodes.map(|n| self.nodes[n as usize].map(|v| v * 1e-3));
                let (sh, sa) = quad_shares(&q);
                for k in 0..4 {
                    let nd = self.faces[fi].nodes[k];
                    let e = src_nodes.entry(nd).or_insert(([0.0; 3], 0.0));
                    e.0 = add(e.0, sh[k]);
                    e.1 += sa[k];
                }
            }
            let mut sorted_src: Vec<(u32, (V3, f64))> = src_nodes.into_iter().collect();
            sorted_src.sort_by_key(|(n, _)| *n);

            for (node_a, (na_vec, area_m2)) in sorted_src {
                if area_m2 <= 0.0 || norm(na_vec) <= 1e-24 {
                    continue;
                }
                let p_a = self.nodes[node_a as usize];
                let na_u = scale(na_vec, 1.0 / norm(na_vec));
                let mut best: Option<(bool, f64, [u32; 4], [f64; 4], u8, V3, f64)> = None;
                for &(tf, _, nb_u) in tgt_faces {
                    if dot(na_u, nb_u) >= -0.25 {
                        continue;
                    }
                    let q_nodes = self.faces[tf].nodes;
                    let q_pts = q_nodes.map(|n| self.nodes[n as usize]);
                    let (p_proj, w) = closest_point_on_quad(p_a, &q_pts);
                    let dv = sub(p_a, p_proj);
                    let dist3 = norm(dv);
                    if dist3 > search {
                        continue;
                    }
                    let g_geom = dot(dv, nb_u);
                    if g_geom < -search {
                        continue;
                    }
                    let dt = norm(sub(dv, scale(nb_u, g_geom)));
                    if dt > 0.45 * self.h {
                        continue;
                    }
                    let out_of_quad = dt > 0.05 * self.h;
                    // Check if coinciding with a single vertex on the quad
                    let (mut nodes_b, mut weights_b, mut n_b) = (q_nodes, w, 4u8);
                    for k in 0..4 {
                        if norm(sub(p_a, q_pts[k])) <= 1e-4 * self.h || w[k] >= 1.0 - 1e-4 {
                            nodes_b = [q_nodes[k], 0, 0, 0];
                            weights_b = [1.0, 0.0, 0.0, 0.0];
                            n_b = 1;
                            break;
                        }
                    }
                    let better = match &best {
                        None => true,
                        Some((prev_out, prev_d, ..)) => (out_of_quad, dist3) < (*prev_out, *prev_d),
                    };
                    if better {
                        best = Some((out_of_quad, dist3, nodes_b, weights_b, n_b, nb_u, g_geom));
                    }
                }
                if let Some((_, _, nodes_b, weights_b, n_b, normal, g_geom)) = best {
                    let gap0_m = (g_geom - cp.offset_mm) * 1e-3;
                    out_contacts.push(ContactConstraint { pair_id: cp.id, kind: cp.kind, friction: cp.friction, node_a, nodes_b, weights_b, n_b, normal, gap0_m, area_m2 });
                }
            }
        }
        self.contacts = out_contacts;
        self.warnings.extend(out_warnings);
        Ok(())
    }

    /// Node ties `(a, b)` for zero-gap contact interfaces and pretension cuts in linear/thermal/field solvers.
    pub fn interface_ties(&self) -> Vec<(u32, u32)> {
        let mut out = Vec::new();
        for ps in &self.pretensions {
            for pr in &ps.pairs {
                out.push((pr.minus, pr.plus));
            }
        }
        let tol = 1e-4 * (self.h * 1e-3) + 1e-9;
        for c in &self.contacts {
            if c.gap0_m.abs() <= tol {
                let mut kmax = 0;
                for k in 1..(c.n_b as usize) {
                    if c.weights_b[k] > c.weights_b[kmax] {
                        kmax = k;
                    }
                }
                out.push((c.node_a, c.nodes_b[kmax]));
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// Consistent bilinear quad shares `(∫ Nᵢ n dA, ∫ Nᵢ dA)` in the vertex array's length² units.
pub fn quad_shares(q: &[V3; 4]) -> ([V3; 4], [f64; 4]) {
    const GP: f64 = 0.577_350_269_189_625_8;
    let mut sh = [[0.0; 3]; 4];
    let mut sa = [0.0; 4];
    for (a, b) in [(-GP, -GP), (GP, -GP), (GP, GP), (-GP, GP)] {
        let nn = [(1.0 - a) * (1.0 - b) / 4.0, (1.0 + a) * (1.0 - b) / 4.0, (1.0 + a) * (1.0 + b) / 4.0, (1.0 - a) * (1.0 + b) / 4.0];
        let da = [-(1.0 - b) / 4.0, (1.0 - b) / 4.0, (1.0 + b) / 4.0, -(1.0 + b) / 4.0];
        let db = [-(1.0 - a) / 4.0, -(1.0 + a) / 4.0, (1.0 + a) / 4.0, (1.0 - a) / 4.0];
        let mut ta = [0.0; 3];
        let mut tb = [0.0; 3];
        for k in 0..4 {
            ta = add(ta, scale(q[k], da[k]));
            tb = add(tb, scale(q[k], db[k]));
        }
        let dav = cross(ta, tb);
        let dan = dot(dav, dav).sqrt();
        for k in 0..4 {
            sh[k] = add(sh[k], scale(dav, nn[k]));
            sa[k] += dan * nn[k];
        }
    }
    (sh, sa)
}

fn closest_on_tri(p: V3, a: V3, b: V3, c: V3) -> (V3, [f64; 3]) {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, [1.0, 0.0, 0.0]);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, [0.0, 1.0, 0.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (add(a, scale(ab, v)), [1.0 - v, v, 0.0]);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, [0.0, 0.0, 1.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (add(a, scale(ac, w)), [1.0 - w, 0.0, w]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (add(b, scale(sub(c, b), w)), [0.0, 1.0 - w, w]);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (add(a, add(scale(ab, v), scale(ac, w))), [1.0 - v - w, v, w])
}

fn closest_point_on_quad(p: V3, q: &[V3; 4]) -> (V3, [f64; 4]) {
    let (p1, w1) = closest_on_tri(p, q[0], q[1], q[2]);
    let (p2, w2) = closest_on_tri(p, q[0], q[2], q[3]);
    let d1 = sub(p, p1);
    let d2 = sub(p, p2);
    if dot(d1, d1) <= dot(d2, d2) {
        (p1, [w1[0], w1[1], w1[2], 0.0])
    } else {
        (p2, [w2[0], 0.0, w2[1], w2[2]])
    }
}
