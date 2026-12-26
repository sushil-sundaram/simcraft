//! Triangles with curved edges for one repeating part of the section.
//!
//! One slot pitch and one pole pitch are meshed and then copied around, so every tooth and every pole has
//! the same mesh and the mesh itself makes no cogging. Rotor and stator meet at a ring in the middle of the
//! air gap whose two circles have equal divisions; the rotor turns by whole divisions.

use super::spec::{Flux, MotorSpec, Quality, Rotor};
use super::winding::{gcd, lcm, sector};
use anyhow::{Context, Result, anyhow, bail};
use spade::{AngleLimit, ConstrainedDelaunayTriangulation, Point2, RefinementParameters, Triangulation};
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Region {
    Air,
    StatorSteel,
    RotorSteel,
    /// Half `h` (0 = first in the direction of increasing angle) of slot `slot`.
    Coil { slot: u16, h: u8 },
    Magnet { pole: u16 },
}

/// Lengths in metres. The rotor's nodes come after the stator's.
pub struct MotorMesh {
    pub nodes: Vec<[f64; 2]>,
    /// Corners, then the middles of edges 0-1, 1-2, 2-0.
    pub tris: Vec<[u32; 6]>,
    pub region: Vec<Region>,
    /// Number of stator nodes, and of stator triangles.
    pub stator_nodes: usize,
    pub stator_tris: usize,
    /// Nodes on the ring's two circles in this part: corner, middle, corner, middle … without the last corner.
    pub ring_stator: Vec<u32>,
    pub ring_rotor: Vec<u32>,
    pub ring_radii: [f64; 2],
    /// Equal divisions of the ring in a full turn, and in this part.
    pub divisions: usize,
    pub part_divisions: usize,
    /// (node on the end side, node on the start side).
    pub pairs: Vec<(u32, u32)>,
    /// Nodes on the far edges of the iron.
    pub edge: Vec<u32>,
    /// The section is this part repeated `repeats` times, with alternating sign if `antiperiodic`.
    pub repeats: u32,
    pub antiperiodic: bool,
    /// Rotor positions per half electrical turn.
    pub steps: usize,
    pub slots: usize,
    pub poles: usize,
}

const TAU: f64 = 2.0 * PI;
/// [mm]
const BEND: f64 = 3e-6;
/// Nodes this close to a line lie on it [mm].
const NEAR: f64 = 2e-5;

/// Radii from a to b with spacing growing from about ha to about hb; both ends included.
fn graded(a: f64, b: f64, ha: f64, hb: f64) -> Vec<f64> {
    let len = (b - a).abs();
    let mut t = vec![0.0];
    let (mut x, limit) = (0.0, 1.35);
    let mut h = ha.min(len);
    while x + 0.5 * h < len {
        x += h;
        t.push(x);
        // grow away from the fine start, shrink towards the fine end
        h = (h * limit).min(hb.max(ha) * 1e3).min(hb + (len - x) * 0.35).max(1e-3 * len).min(ha + x * 0.35);
    }
    if t.len() < 2 {
        t.push(len);
    }
    let last = *t.last().unwrap();
    t.iter().map(|v| a + (b - a) * v / last).collect()
}

/// Outline points and lines of one pitch, in mm.
#[derive(Default)]
struct Outline {
    pts: Vec<[f64; 2]>,
    edges: Vec<[usize; 2]>,
    arc: Vec<bool>,
    seen: HashMap<(i64, i64), usize>,
}

impl Outline {
    fn point(&mut self, p: [f64; 2]) -> usize {
        let k = ((p[0] * 1e5).round() as i64, (p[1] * 1e5).round() as i64);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(&i) = self.seen.get(&(k.0 + dx, k.1 + dy)) {
                    return i;
                }
            }
        }
        self.pts.push(p);
        self.seen.insert(k, self.pts.len() - 1);
        self.pts.len() - 1
    }
    fn path(&mut self, pts: &[[f64; 2]], arc: bool) {
        let ids: Vec<usize> = pts.iter().map(|p| self.point(*p)).collect();
        for w in ids.windows(2) {
            if w[0] != w[1] {
                self.edges.push([w[0], w[1]]);
                self.arc.push(arc);
            }
        }
    }
    fn line(&mut self, a: [f64; 2], b: [f64; 2], h: f64) {
        self.line_graded(a, b, h, h);
    }
    fn line_graded(&mut self, a: [f64; 2], b: [f64; 2], ha: f64, hb: f64) {
        let l = f64::hypot(b[0] - a[0], b[1] - a[1]);
        let p: Vec<[f64; 2]> = graded(0.0, l, ha, hb).iter().map(|t| [a[0] + (b[0] - a[0]) * t / l, a[1] + (b[1] - a[1]) * t / l]).collect();
        self.path(&p, false);
    }
    fn arc(&mut self, r: f64, t0: f64, t1: f64, h: f64) {
        let n = ((t1 - t0).abs() * r / h).ceil().max(1.0) as usize;
        self.arc_n(r, t0, t1, n);
    }
    fn arc_n(&mut self, r: f64, t0: f64, t1: f64, n: usize) {
        let p: Vec<[f64; 2]> = (0..=n).map(|i| polar(r, t0 + (t1 - t0) * i as f64 / n as f64)).collect();
        self.path(&p, true);
    }
    /// A radial line at angle t.
    fn ray(&mut self, t: f64, r: &[f64]) {
        let p: Vec<[f64; 2]> = r.iter().map(|r| polar(*r, t)).collect();
        self.path(&p, false);
    }
    /// One of the two sides of the pitch. It is bent inwards by a few nanometres, so that rounding never
    /// leaves needles between the points and their convex hull.
    fn side(&mut self, t: f64, r: &[f64]) {
        let (a, b) = (r[0], r[r.len() - 1]);
        let p: Vec<[f64; 2]> = r.iter().map(|r| {
            let u = (r - a) / (b - a);
            polar(*r, t - t.signum() * 4.0 * BEND * u * (1.0 - u) / r)
        }).collect();
        self.path(&p, false);
    }
}

fn polar(r: f64, t: f64) -> [f64; 2] {
    [r * t.cos(), r * t.sin()]
}

/// Six-node mesh of one pitch.
struct Cell {
    nodes: Vec<[f64; 2]>,
    tris: Vec<[u32; 6]>,
    region: Vec<Region>,
}

fn triangulate(o: Outline, max_area: f64, min_area: f64, region: impl Fn([f64; 2]) -> Region) -> Result<Cell> {
    let n0 = o.pts.len();
    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::bulk_load_cdt(o.pts.iter().map(|p| Point2::new(p[0], p[1])).collect(), o.edges.clone()).map_err(|e| anyhow!("cannot mesh this shape: {e:?}"))?;
    if cdt.num_vertices() != n0 {
        bail!("cannot mesh this shape: two of its points coincide");
    }
    let done = cdt.refine(RefinementParameters::<f64>::new().keep_constraint_edges().with_angle_limit(AngleLimit::from_deg(28.0)).with_max_allowed_area(max_area).with_min_required_area(min_area).with_max_additional_vertices(60_000));
    if !done.refinement_complete {
        bail!("cannot mesh this shape: some detail is far smaller than the rest");
    }
    // the triangulation fills the convex hull: everything reached from outside without crossing a line goes
    let mut outer = std::collections::HashSet::new();
    let mut todo: Vec<_> = cdt.convex_hull().filter(|e| !e.is_constraint_edge()).filter_map(|e| e.rev().face().as_inner()).collect();
    while let Some(f) = todo.pop() {
        if outer.insert(f.fix()) {
            todo.extend(f.adjacent_edges().into_iter().filter(|e| !e.is_constraint_edge()).filter_map(|e| e.rev().face().as_inner()));
        }
    }
    let mut nodes: Vec<[f64; 2]> = cdt.vertices().map(|v| [v.position().x, v.position().y]).collect();
    let key = |a: [f64; 2]| ((a[0] * 1e7).round() as i64, (a[1] * 1e7).round() as i64);
    // which outline lines are arcs, by the position of their ends
    let arcs: std::collections::HashSet<_> = o.edges.iter().zip(&o.arc).filter(|(_, a)| **a).flat_map(|(e, _)| {
        let (a, b) = (key(o.pts[e[0]]), key(o.pts[e[1]]));
        [(a, b), (b, a)]
    }).collect();
    let mut mids: HashMap<(usize, usize), u32> = HashMap::new();
    let (mut tris, mut reg) = (vec![], vec![]);
    for f in cdt.inner_faces() {
        if outer.contains(&f.fix()) {
            continue;
        }
        let v = f.vertices().map(|v| v.fix().index());
        let p = v.map(|i| nodes[i]);
        let c = [(p[0][0] + p[1][0] + p[2][0]) / 3.0, (p[0][1] + p[1][1] + p[2][1]) / 3.0];
        let mut t = [v[0] as u32, v[1] as u32, v[2] as u32, 0, 0, 0];
        for k in 0..3 {
            let (a, b) = (v[k], v[(k + 1) % 3]);
            t[3 + k] = *mids.entry((a.min(b), a.max(b))).or_insert_with(|| {
                let (pa, pb) = (nodes[a], nodes[b]);
                let mut m = [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1])];
                if arcs.contains(&(key(pa), key(pb))) {
                    let s = pa[0].hypot(pa[1]) / m[0].hypot(m[1]);
                    m = [m[0] * s, m[1] * s];
                }
                nodes.push(m);
                nodes.len() as u32 - 1
            });
        }
        tris.push(t);
        reg.push(region(c));
    }
    // points of the dropped part
    let mut new = vec![u32::MAX; nodes.len()];
    let mut kept = vec![];
    for i in tris.iter_mut().flatten() {
        let o = *i as usize;
        if new[o] == u32::MAX {
            new[o] = kept.len() as u32;
            kept.push(nodes[o]);
        }
        *i = new[o];
    }
    Ok(Cell { nodes: kept, tris, region: reg })
}

/// Copy a cell around `n` times and join the copies.
fn around(c: &Cell, pitch: f64, n: usize, full: bool, renumber: impl Fn(Region, usize) -> Region) -> (Vec<[f64; 2]>, Vec<[u32; 6]>, Vec<Region>) {
    let ang = |p: [f64; 2]| p[1].atan2(p[0]);
    let half = pitch / 2.0;
    let mut start: Vec<(i64, usize)> = vec![];
    let mut end: HashMap<i64, usize> = HashMap::new();
    for (i, p) in c.nodes.iter().enumerate() {
        let r = p[0].hypot(p[1]);
        let k = (r * 1e5).round() as i64;
        if (ang(*p) + half).abs() * r < NEAR {
            start.push((k, i));
        } else if (ang(*p) - half).abs() * r < NEAR {
            end.insert(k, i);
        }
    }
    // start node -> matching end node
    let mate: HashMap<usize, usize> = start.iter().filter_map(|&(k, i)| (-1..=1).find_map(|d| end.get(&(k + d))).map(|&j| (i, j))).collect();
    let (mut nodes, mut tris, mut region) = (vec![], vec![], vec![]);
    let mut maps: Vec<Vec<u32>> = vec![];
    for k in 0..n {
        let (s, co) = ((k as f64 + 0.5) * pitch).sin_cos();
        let mut map = vec![u32::MAX; c.nodes.len()];
        for (i, p) in c.nodes.iter().enumerate() {
            let joined = mate.get(&i).filter(|_| k > 0).map(|&j| maps[k - 1][j]);
            map[i] = joined.unwrap_or(u32::MAX);
            if joined.is_none() {
                map[i] = nodes.len() as u32;
                nodes.push([p[0] * co - p[1] * s, p[0] * s + p[1] * co]);
            }
        }
        maps.push(map);
        for (t, r) in c.tris.iter().zip(&c.region) {
            tris.push(t.map(|i| maps[k][i as usize]));
            region.push(renumber(*r, k));
        }
    }
    if full {
        // close the circle: the last copy's end is the first copy's start
        let mut to: HashMap<u32, u32> = HashMap::new();
        for (i, j) in &mate {
            to.insert(maps[n - 1][*j], maps[0][*i]);
        }
        let mut keep = vec![u32::MAX; nodes.len()];
        let mut out = vec![];
        for (i, p) in nodes.iter().enumerate() {
            if !to.contains_key(&(i as u32)) {
                keep[i] = out.len() as u32;
                out.push(*p);
            }
        }
        for t in &mut tris {
            *t = t.map(|i| keep[*to.get(&i).unwrap_or(&i) as usize]);
        }
        nodes = out;
    }
    (nodes, tris, region)
}

/// Rotor positions per half electrical turn: close to the wish, sharing no factor with the torque's 60° period
/// or the cogging period, so that the positions of one half turn fill both periods evenly.
pub fn suitable_steps(wish: u32, slots: u32, poles: u32) -> u32 {
    let m = 3 * lcm(slots, poles) / poles;
    (0..).flat_map(|d| [wish + d, wish.saturating_sub(d)]).find(|&n| n >= 5 && gcd(n, m) == 1).unwrap_or(wish)
}

/// A flat motor's mesh is that of its middle ring.
pub fn build(s: &MotorSpec) -> Result<MotorMesh> {
    if s.flux == Flux::Axial {
        s.check()?;
        return build_part(&s.ring(s.slices / 2).1, false);
    }
    build_part(s, false)
}

/// `whole`: the full section even if it repeats.
pub fn build_part(s: &MotorSpec, whole: bool) -> Result<MotorMesh> {
    // a ring's limits are those of the motor it belongs to
    if s.slice.is_none() {
        s.check()?;
    }
    let q = match s.mesh_quality {
        Quality::Coarse => 1.5,
        Quality::Normal => 1.0,
        Quality::Fine => 0.6,
    };
    let w = s.winding()?;
    let (repeats, antiperiodic) = if whole { (1, false) } else { sector(&w, s.slots, s.poles) };
    let out = s.outward();
    let [rs, rm, rr, rso, rsh] = s.radii();
    let g = s.air_gap;
    let (r1, r2) = (rm + out * g / 3.0, rm + out * 2.0 * g / 3.0);
    // the ring
    let steps = suitable_steps(s.steps, s.slots, s.poles);
    let base = lcm(s.slots, s.poles * steps) as usize;
    let want = TAU * rm / (0.45 * g * q).min(TAU * rm / (24.0 * s.poles as f64));
    let divisions = base * (want / base as f64).ceil().max(1.0) as usize;
    if divisions / repeats as usize > 20_000 {
        bail!("the air gap is too thin for this diameter to calculate (over 20000 divisions)");
    }
    let d = TAU * r1.min(r2) / divisions as f64;
    let hg = (g / 3.0 * q).max(d);

    // ---- one slot pitch, the slot in the middle
    let slot = s.slot()?;
    let pitch = TAU / s.slots as f64;
    let half = pitch / 2.0;
    let [p1, p2, p3, p4] = slot.p;
    let ry = slot.r_yoke;
    let m = |p: [f64; 2]| [p[0], -p[1]];
    // the narrow teeth near the middle of a flat motor get fewer triangles across, and the slots larger ones
    let wide = if s.slice.is_some() { s.slot_width / 10.0 } else { 0.0 };
    let hs = (s.tooth_width / 5.0).max(wide.min(s.tooth_width / 2.0)).min(s.yoke_thickness / 4.0) * q;
    let inside = hs.max(2.0 * wide * q);
    let hb = hg.min(s.slot_opening / 6.0 * q).min(s.tip_height / 2.0 * q.min(1.0));
    let t1 = p1[1].atan2(p1[0]);
    let t4 = p4[1].atan2(p4[0]);
    let mut o = Outline::default();
    o.arc_n(r2, -half, half, divisions / s.slots as usize);
    let far: Vec<f64> = graded(r2, rs, d, hb).into_iter().chain(graded(rs, rso, hb, hs).into_iter().skip(1)).collect();
    o.side(-half, &far);
    o.side(half, &far);
    o.arc(rs, -half, -t1, hb);
    o.arc(rs, -t1, t1, hb);
    o.arc(rs, t1, half, hb);
    for f in [|p: [f64; 2]| p, m] {
        o.line(f(p1), f(p2), hb);
        o.line_graded(f(p2), f(p3), hb, hs);
        o.line(f(p3), f(p4), hs);
    }
    // front of the coils, and the line between the two halves
    let x3 = [p3[0], 0.0];
    o.line(x3, p3, hs);
    o.line(x3, m(p3), hs);
    o.line(x3, [ry, 0.0], hs);
    o.arc(ry, 0.0, t4, hs);
    o.arc(ry, 0.0, -t4, hs);
    o.arc(rso, -half, half, hs * 1.5);
    let steel = |c: [f64; 2]| {
        let (r, y) = (c[0].hypot(c[1]), c[1].abs());
        if out * (r - rs) < 0.0 {
            return Region::Air;
        }
        if out * (r - ry) > 0.0 {
            return Region::StatorSteel;
        }
        // inside the slot's outline?
        let x = out * c[0];
        let on = |a: [f64; 2], b: [f64; 2]| a[1] + (b[1] - a[1]) * (c[0] - a[0]) / (b[0] - a[0]);
        if x < out * p2[0] {
            return if y < p2[1] { Region::Air } else { Region::StatorSteel };
        }
        if x < out * p3[0] {
            return if y < on(p2, p3) { Region::Air } else { Region::StatorSteel };
        }
        let edge = if (p4[0] - p3[0]).abs() < 1e-9 { f64::INFINITY } else { on(p3, p4) };
        if y < edge { Region::Coil { slot: 0, h: (c[1] > 0.0) as u8 } } else { Region::StatorSteel }
    };
    let cell = triangulate(o, inside * inside * 0.6, d * d * 0.02, steel).context("stator")?;
    let ns = (s.slots / repeats) as usize;
    let (mut nodes, mut tris, mut region) = around(&cell, pitch, ns, repeats == 1, |r, k| match r {
        Region::Coil { h, .. } => Region::Coil { slot: k as u16, h },
        r => r,
    });
    let (stator_nodes, stator_tris) = (nodes.len(), tris.len());

    // ---- one pole pitch, the magnet in the middle
    let pole = TAU / s.poles as f64;
    let hp = pole / 2.0;
    let cell = if s.buried() { buried_pole(s, q, d, divisions / s.poles as usize, r1, hg)? } else {
        let ha = hp * s.magnet_arc;
        let touching = s.magnet_arc >= 1.0;
        let gap = if touching { f64::INFINITY } else { (hp - ha) * rm.min(rr) * 2.0 };
        let hm = (s.magnet_thickness / 4.0 * q).min(rm * pole / 12.0 * q);
        let he = hg.min(gap / 2.0);
        let hr = ((rr - rsh).abs() / 4.0 * q).min(rr * pole / 8.0 * q);
        let hrm = hm.min(gap.max(hm / 6.0));
        let mut o = Outline::default();
        o.arc_n(r1, -hp, hp, divisions / s.poles as usize);
        let radii: Vec<f64> = graded(r1, rm, d, he).into_iter().chain(graded(rm, rr, he, hrm).into_iter().skip(1)).chain(graded(rr, rsh, hrm, hr).into_iter().skip(1)).collect();
        o.side(-hp, &radii);
        o.side(hp, &radii);
        o.arc(rm, -ha, ha, hg);
        if touching {
            o.arc(rr, -hp, hp, hrm);
        } else {
            for f in [-1.0, 1.0] {
                o.ray(f * ha, &graded(rm, rr, he, hrm));
                o.arc(rr, f * ha, f * hp, hrm);
            }
            o.arc(rr, -ha, ha, hrm);
        }
        o.arc(rsh, -hp, hp, hr);
        let iron = |c: [f64; 2]| {
            let (r, t) = (c[0].hypot(c[1]), c[1].atan2(c[0]).abs());
            if out * (r - rr) < 0.0 {
                Region::RotorSteel
            } else if out * (r - rm) < 0.0 && t < ha {
                Region::Magnet { pole: 0 }
            } else {
                Region::Air
            }
        };
        let hc = hr.max(hm);
        triangulate(o, hc * hc * 0.6, d * d * 0.02, iron).context("rotor")?
    };
    let np = (s.poles / repeats) as usize;
    let (rn, rt, rg) = around(&cell, pole, np, repeats == 1, |r, k| match r {
        Region::Magnet { .. } => Region::Magnet { pole: k as u16 },
        r => r,
    });
    nodes.extend(rn);
    tris.extend(rt.iter().map(|t| t.map(|i| i + stator_nodes as u32)));
    region.extend(rg);

    // ---- sides, ring and far edges, found by position
    let part = TAU / repeats as f64;
    let part_divisions = divisions / repeats as usize;
    let (mut ring_stator, mut ring_rotor) = (vec![u32::MAX; 2 * part_divisions], vec![u32::MAX; 2 * part_divisions]);
    let (mut starts, mut ends): (Vec<(i64, u32)>, Vec<(i64, u32)>) = (vec![], vec![]);
    let mut edge = vec![];
    for (i, p) in nodes.iter().enumerate() {
        let (r, mut t, i, stator) = (p[0].hypot(p[1]), p[1].atan2(p[0]), i as u32, i < stator_nodes);
        if t * r < -NEAR {
            t += TAU;
        }
        if repeats > 1 {
            let k = (r * 1e5).round() as i64 * 2 + stator as i64;
            if t.abs() * r < NEAR {
                starts.push((k, i));
            } else if (t - part).abs() * r < NEAR {
                ends.push((k, i));
            }
        }
        let (rc, ring) = if stator { (r2, &mut ring_stator) } else { (r1, &mut ring_rotor) };
        // middles of the ring's edges lie on the arc as well
        if (r - rc).abs() < 1e-6 {
            let k = (t / TAU * (2 * divisions) as f64).round() as usize;
            if k < ring.len() {
                ring[k] = i;
            } else if repeats == 1 {
                ring[0] = i;
            }
        }
        if (r - if stator { rso } else { rsh }).abs() < 1e-6 {
            edge.push(i);
        }
    }
    starts.sort_unstable();
    ends.sort_unstable();
    if starts.len() != ends.len() || starts.iter().zip(&ends).any(|(a, b)| (a.0 - b.0).abs() > 2) || ring_stator.iter().chain(&ring_rotor).any(|i| *i == u32::MAX) {
        bail!("internal error: the sides of the motor's mesh do not match");
    }
    let pairs = starts.iter().zip(&ends).map(|(a, b)| (b.1, a.1)).collect();
    for p in &mut nodes {
        *p = p.map(|x| x * 1e-3);
    }
    let mesh = MotorMesh {
        nodes, tris, region, stator_nodes, stator_tris, ring_stator, ring_rotor,
        ring_radii: [r1 * 1e-3, r2 * 1e-3],
        divisions, part_divisions, pairs, edge, repeats, antiperiodic,
        steps: steps as usize,
        slots: ns,
        poles: np,
    };
    for t in 0..mesh.tris.len() {
        if mesh.gauss(t).iter().any(|g| !(g.w > 0.0)) {
            bail!("cannot mesh this shape: an element is turned inside out");
        }
    }
    debug_assert_eq!(s.rotor == Rotor::Inner, out > 0.0);
    Ok(mesh)
}

/// One pole pitch of a rotor with magnets in pockets inside its iron. `d` and `n`: size and number of the ring's divisions.
fn buried_pole(s: &MotorSpec, q: f64, d: f64, n: usize, r1: f64, hg: f64) -> Result<Cell> {
    let p = s.pocket()?;
    let [_, rm, _, _, rsh] = s.radii();
    let hp = PI / s.poles as f64;
    let t = s.magnet_thickness;
    let bridge = rm - p.top;
    let hm = (t / 4.0).min((p.to - p.from) / 4.0) * q;
    let hb = (bridge / 2.0 * q.min(1.0)).min(hm);
    // points on the pitch's sides and the shaft stay as they are, so they must be as close as the pocket is
    let to_side = |c: [f64; 2]| c[0] * hp.sin() - c[1] * hp.cos();
    let foot = p.at(p.to, t);
    let beside = to_side(p.corner).min(to_side(foot));
    let hr = ((rm - rsh) / 5.0 * q).min(rm * hp / 4.0 * q);
    let hs = hr.min(0.8 * beside).max(d);
    let mut o = Outline::default();
    o.arc_n(r1, -hp, hp, n);
    let radii: Vec<f64> = graded(r1, rm, d, hg).into_iter().chain(graded(rm, rsh, hg, hs).into_iter().skip(1)).collect();
    o.side(-hp, &radii);
    o.side(hp, &radii);
    o.arc(rm, -hp, hp, hg.min(bridge * 0.7));
    o.arc(rsh, -hp, hp, hr.min(0.8 * (p.low[0] - rsh)));
    for f in [|c: [f64; 2]| c, |c: [f64; 2]| [c[0], -c[1]]] {
        o.line(f(p.at(p.from, 0.0)), f(p.at(p.to, 0.0)), hm);
        o.line_graded(f(p.at(p.to, 0.0)), f(p.end), hm, hb);
        if p.corner != p.end {
            let a = |c: [f64; 2]| f(c)[1].atan2(c[0]);
            o.arc(p.top, a(p.end), a(p.corner), hb);
        }
        o.line_graded(f(p.corner), f(foot), hb, hm);
        o.line(f(foot), f(p.at(p.to, 0.0)), hm);
        o.line(f(p.at(p.from, t)), f(foot), hm);
        if p.lean > 0.0 {
            o.line(f(p.at(p.from, 0.0)), f(p.at(p.from, t)), hm);
            o.line(f(p.at(p.from, t)), f(p.low), hm);
            if p.low[1] > 0.0 {
                o.line(f(p.low), f(p.at(p.from, 0.0)), hm);
            }
        }
    }
    let (sin, cos) = p.lean.sin_cos();
    let region = |c: [f64; 2]| {
        let (r, y) = (c[0].hypot(c[1]), c[1].abs());
        if r > rm {
            return Region::Air;
        }
        let along = (c[0] - p.apex) * sin + y * cos;
        let below = -(c[0] - p.apex) * cos + y * sin;
        if below < 0.0 || below > t || y < p.low[1] {
            return Region::RotorSteel;
        }
        if along < p.from {
            return Region::Air;
        }
        if along < p.to {
            return Region::Magnet { pole: 0 };
        }
        // the pocket's end: below the bridge and on the magnet's side of its last line
        let inside = (p.corner[0] - foot[0]) * (y - foot[1]) - (p.corner[1] - foot[1]) * (c[0] - foot[0]) < 0.0;
        if r < p.top && inside { Region::Air } else { Region::RotorSteel }
    };
    let hc = hr.max(hm);
    triangulate(o, hc * hc * 0.6, d * d * 0.02, region).context("rotor")
}

/// Shape functions and their derivatives at an integration point; w includes the area.
pub struct Gauss {
    pub n: [f64; 6],
    pub dx: [f64; 6],
    pub dy: [f64; 6],
    pub w: f64,
    pub at: [f64; 2],
}

pub fn gauss_of(p: &[[f64; 2]; 6]) -> [Gauss; 3] {
    [[2.0 / 3.0, 1.0 / 6.0], [1.0 / 6.0, 2.0 / 3.0], [1.0 / 6.0, 1.0 / 6.0]].map(|[a, b]| {
        let c = 1.0 - a - b;
        let n = [c * (2.0 * c - 1.0), a * (2.0 * a - 1.0), b * (2.0 * b - 1.0), 4.0 * c * a, 4.0 * a * b, 4.0 * b * c];
        let da = [1.0 - 4.0 * c, 4.0 * a - 1.0, 0.0, 4.0 * (c - a), 4.0 * b, -4.0 * b];
        let db = [1.0 - 4.0 * c, 0.0, 4.0 * b - 1.0, -4.0 * a, 4.0 * a, 4.0 * (c - b)];
        let sum = |f: &[f64; 6], k: usize| (0..6).map(|i| f[i] * p[i][k]).sum::<f64>();
        let (xa, ya, xb, yb) = (sum(&da, 0), sum(&da, 1), sum(&db, 0), sum(&db, 1));
        let det = xa * yb - xb * ya;
        let (mut dx, mut dy) = ([0.0; 6], [0.0; 6]);
        for i in 0..6 {
            dx[i] = (yb * da[i] - ya * db[i]) / det;
            dy[i] = (xa * db[i] - xb * da[i]) / det;
        }
        Gauss { n, dx, dy, w: det / 6.0, at: [sum(&n, 0), sum(&n, 1)] }
    })
}

impl MotorMesh {
    pub fn corners(&self, t: usize) -> [[f64; 2]; 6] {
        self.tris[t].map(|i| self.nodes[i as usize])
    }
    pub fn gauss(&self, t: usize) -> [Gauss; 3] {
        gauss_of(&self.corners(t))
    }
    pub fn area(&self, t: usize) -> f64 {
        self.gauss(t).iter().map(|g| g.w).sum()
    }
    /// Smallest corner angle [°] of all triangles.
    pub fn smallest_angle(&self) -> f64 {
        (0..self.tris.len()).flat_map(|t| {
            let p = self.corners(t);
            (0..3).map(move |k| {
                let (a, b, c) = (p[k], p[(k + 1) % 3], p[(k + 2) % 3]);
                let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
                (u[0] * v[1] - u[1] * v[0]).atan2(u[0] * v[0] + u[1] * v[1]).to_degrees()
            })
        }).fold(180.0, f64::min)
    }
}
