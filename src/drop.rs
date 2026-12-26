//! Drop test: a part hits a hard, flat floor. The equations of motion are stepped through time with steps shorter than
//! sound needs through one element, so nothing has to be solved together: accelerations follow from the forces
//! at each node. Elements are eight-node bricks with stress at 2×2×2 points in axes that turn with the element, so large
//! turns and strains are fine; metals and plastics flow when they yield (von Mises, linear hardening) and keep that shape.
//! There is no cracking, and strength does not grow with speed.

use anyhow::{Result, bail};
use rayon::prelude::*;

use crate::dynamics::{principal, von_mises};
use crate::fem::{Prog, dn_dxi, gauss_points, inv3, sgn};
use crate::geometry::{V3, add, cross, dot, norm, scale, sub};
use crate::mesh::Mesh;
use crate::model::{Load, Model};
use crate::results::{Field, Results, TimeFrame, float};

pub const G: f64 = 9.80665;
/// Share of the longest stable step. The floor's springs need room too.
const STEP: f64 = 0.6;
/// Stiffness of the floor under a node: this times its mass over the square of the step its own elements would allow.
const FLOOR: f64 = 1.0;
/// Bulk viscosity, linear and quadratic: calms the ringing behind a wave front.
const VISCOSITY: [f64; 2] = [0.06, 1.2];
/// Steps between two looks at the stresses of the nodes, and at the length of the step.
const LOOK: usize = 4;
const MAX_STEPS: usize = 400_000;
/// The force on the floor is a mean over the time sound needs through this many elements: single nodes land with a jolt that
/// a real, continuous part does not have.
const BLUR: f64 = 6.0;
const FRAMES: usize = 60;
/// Corners that may hit the floor one after another.
const MAX_HITS: usize = 20;

type M3 = [[f64; 3]; 3];

/// What an element remembers.
#[derive(Clone)]
struct State {
    /// Stress at the points in the element's axes [Pa]: xx yy zz xy yz zx.
    stress: [[f64; 6]; 8],
    /// Plastic strain so far.
    flow: [f64; 8],
    /// Corners in the element's axes at the last step.
    corners: [V3; 8],
    yielding: bool,
    /// Time sound needs through the element [s].
    crossing: f64,
}

struct Stuff {
    lame: f64,
    shear: f64,
    yields: f64,
    hardening: f64,
    density: f64,
    sound: f64,
}

/// What an element gives back at each step.
#[derive(Clone)]
struct Push {
    force: [V3; 8],
    /// Work turned into plastic flow and into viscosity in this step [J].
    lost: [f64; 2],
    /// Longest stable step [s].
    step: f64,
    bad: bool,
}

struct Shape {
    /// Slopes of the corner functions at each point, and the signs of the points.
    dn: [[V3; 8]; 8],
    centre: [V3; 8],
    signs: [V3; 8],
}

impl Shape {
    fn new() -> Shape {
        let points = gauss_points();
        Shape {
            dn: std::array::from_fn(|g| std::array::from_fn(|a| dn_dxi(a, points[g]))),
            centre: std::array::from_fn(|a| dn_dxi(a, [0.0; 3])),
            signs: std::array::from_fn(|g| points[g].map(f64::signum)),
        }
    }
}

/// Turn part of a deformation (its polar decomposition); None when it is turned inside out.
fn turn_of(f: M3) -> Option<M3> {
    let mut r = f;
    for _ in 0..40 {
        let (i, det) = inv3(&r);
        if !(det > 0.0) {
            return None;
        }
        let mut change = 0.0f64;
        for a in 0..3 {
            for b in 0..3 {
                let new = 0.5 * (r[a][b] + i[b][a]);
                change = change.max((new - r[a][b]).abs());
                r[a][b] = new;
            }
        }
        if change < 1e-13 {
            break;
        }
    }
    Some(r)
}

fn into_axes(r: &M3, v: V3) -> V3 {
    std::array::from_fn(|j| r[0][j] * v[0] + r[1][j] * v[1] + r[2][j] * v[2])
}
fn out_of_axes(r: &M3, v: V3) -> V3 {
    std::array::from_fn(|i| dot(r[i], v))
}

/// Strain [xx yy zz xy yz zx] of point slopes `d` for corner movements `u`.
fn strain(d: &[V3; 8], u: &[V3; 8]) -> [f64; 6] {
    let mut e = [0.0; 6];
    for a in 0..8 {
        let (g, u) = (d[a], u[a]);
        e[0] += g[0] * u[0];
        e[1] += g[1] * u[1];
        e[2] += g[2] * u[2];
        e[3] += g[1] * u[0] + g[0] * u[1];
        e[4] += g[2] * u[1] + g[1] * u[2];
        e[5] += g[0] * u[2] + g[2] * u[0];
    }
    e
}

/// The two axes of each shear strain, and the shear strains without a given axis.
const SHEARS: [(usize, usize); 3] = [(0, 1), (1, 2), (2, 0)];

/// Plain bricks are far too stiff in bending: they answer it with shear, and cannot thin where they stretch. Here the shear
/// that comes with bending is left out, and the sideways strain that bending needs is added. `share` is how much a
/// stretched fibre thins sideways: ν/(1−ν) while elastic, 1 while flowing. The strains that vary with two directions at once
/// lose their change of volume, or a flowing part could hardly bulge. A uniform strain passes unchanged.
struct Bending {
    /// Per pair of axes and point: the product of the point's signs less its mean over the volume.
    pair: [[f64; 8]; 3],
    /// Per axis and point: the point's sign less its mean over the volume.
    lean: [[f64; 8]; 3],
    share: f64,
}

/// Product of a point's signs along the two axes of pair `q`.
fn both(signs: &[V3; 8], g: usize, q: usize) -> f64 {
    signs[g][SHEARS[q].0] * signs[g][SHEARS[q].1]
}

impl Bending {
    fn new(signs: &[V3; 8], weight: &[f64; 8], share: f64) -> Bending {
        let volume: f64 = weight.iter().sum();
        let lean = std::array::from_fn(|k| {
            let mean = (0..8).map(|g| signs[g][k] * weight[g]).sum::<f64>() / volume;
            std::array::from_fn(|g| signs[g][k] - mean)
        });
        let pair = std::array::from_fn(|q| {
            let mean = (0..8).map(|g| both(signs, g, q) * weight[g]).sum::<f64>() / volume;
            std::array::from_fn(|g| both(signs, g, q) - mean)
        });
        Bending { pair, lean, share }
    }
    fn strains(&self, signs: &[V3; 8], e: &mut [[f64; 6]; 8]) {
        let slope = |e: &[[f64; 6]; 8], k: usize, i: usize| (0..8).map(|g| signs[g][k] * e[g][i]).sum::<f64>() / 8.0;
        let normal: V3 = std::array::from_fn(|k| self.share * (slope(e, k, (k + 1) % 3) + slope(e, k, (k + 2) % 3)));
        let shear: [[f64; 2]; 3] = std::array::from_fn(|s| [slope(e, SHEARS[s].0, 3 + s), slope(e, SHEARS[s].1, 3 + s)]);
        let volume: V3 = std::array::from_fn(|q| (0..8).map(|g| both(signs, g, q) * (e[g][0] + e[g][1] + e[g][2])).sum::<f64>() / 24.0);
        for g in 0..8 {
            let swell: f64 = (0..3).map(|q| self.pair[q][g] * volume[q]).sum();
            for k in 0..3 {
                e[g][k] -= self.lean[k][g] * normal[k] + swell;
                e[g][3 + k] -= self.lean[SHEARS[k].0][g] * shear[k][0] + self.lean[SHEARS[k].1][g] * shear[k][1];
            }
        }
    }
    /// The same rule read backwards for stresses (times volume), so that forces do exactly the work of the strains.
    fn stresses(&self, signs: &[V3; 8], s: &mut [[f64; 6]; 8]) {
        let sum = |s: &[[f64; 6]; 8], k: usize, i: usize| (0..8).map(|g| self.lean[k][g] * s[g][i]).sum::<f64>() / 8.0;
        let normal: V3 = std::array::from_fn(|k| self.share * sum(s, k, k));
        let shear: [[f64; 2]; 3] = std::array::from_fn(|q| [sum(s, SHEARS[q].0, 3 + q), sum(s, SHEARS[q].1, 3 + q)]);
        let volume: V3 = std::array::from_fn(|q| (0..8).map(|g| self.pair[q][g] * (s[g][0] + s[g][1] + s[g][2])).sum::<f64>() / 24.0);
        for g in 0..8 {
            let swell: f64 = (0..3).map(|q| both(signs, g, q) * volume[q]).sum();
            for k in 0..3 {
                s[g][k] -= swell;
                s[g][(k + 1) % 3] -= signs[g][k] * normal[k];
                s[g][(k + 2) % 3] -= signs[g][k] * normal[k];
                s[g][3 + k] -= signs[g][SHEARS[k].0] * shear[k][0] + signs[g][SHEARS[k].1] * shear[k][1];
            }
        }
    }
}

/// Stress after a strain step; returns the new plastic strain.
fn respond(m: &Stuff, stress: &mut [f64; 6], flow: f64, e: &[f64; 6]) -> f64 {
    let tr = m.lame * (e[0] + e[1] + e[2]);
    for i in 0..3 {
        stress[i] += tr + 2.0 * m.shear * e[i];
        stress[3 + i] += m.shear * e[3 + i];
    }
    if m.yields <= 0.0 {
        return flow;
    }
    let vm = von_mises(stress);
    let over = vm - (m.yields + m.hardening * flow);
    if over <= 0.0 {
        return flow;
    }
    let d = over / (3.0 * m.shear + m.hardening);
    let (mean, keep) = ((stress[0] + stress[1] + stress[2]) / 3.0, 1.0 - 3.0 * m.shear * d / vm);
    for i in 0..3 {
        stress[i] = mean + (stress[i] - mean) * keep;
        stress[3 + i] *= keep;
    }
    flow + d
}

/// Forces of one element for corner positions `x`, after its stress has followed the movement.
fn element(shape: &Shape, m: &Stuff, first: &M3, x: &[V3; 8], s: &mut State, dt: f64) -> Push {
    let mut out = Push { force: [[0.0; 3]; 8], lost: [0.0; 2], step: f64::INFINITY, bad: false };
    // deformation at the middle: slopes now times the inverse of the slopes at the start
    let mut now = [[0.0; 3]; 3];
    for a in 0..8 {
        for i in 0..3 {
            for j in 0..3 {
                now[i][j] += x[a][i] * shape.centre[a][j];
            }
        }
    }
    let f: M3 = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| now[i][k] * first[k][j]).sum()));
    let Some(r) = turn_of(f) else {
        out.bad = true;
        return out;
    };
    let y = x.map(|p| into_axes(&r, sub(p, x[0])));
    let moved: [V3; 8] = std::array::from_fn(|a| sub(y[a], s.corners[a]));
    let mut slopes = [[[0.0; 3]; 8]; 8];
    let mut weight = [0.0; 8];
    let mut e = [[0.0; 6]; 8];
    for g in 0..8 {
        let mut j = [[0.0; 3]; 3];
        for a in 0..8 {
            for i in 0..3 {
                for k in 0..3 {
                    j[i][k] += y[a][i] * shape.dn[g][a][k];
                }
            }
        }
        let (inv, det) = inv3(&j);
        if !(det > 0.0) {
            out.bad = true;
            return out;
        }
        weight[g] = det;
        slopes[g] = std::array::from_fn(|a| std::array::from_fn(|i| (0..3).map(|k| shape.dn[g][a][k] * inv[k][i]).sum()));
        e[g] = strain(&slopes[g], &moved);
    }
    let volume: f64 = weight.iter().sum();
    let poisson = m.lame / (2.0 * (m.lame + m.shear));
    let bending = Bending::new(&shape.signs, &weight, if s.yielding { 1.0 } else { poisson / (1.0 - poisson) });
    bending.strains(&shape.signs, &mut e);
    // length of the element: volume over its largest face
    let face = |q: [usize; 4]| 0.5 * norm(cross(sub(y[q[2]], y[q[0]]), sub(y[q[3]], y[q[1]])));
    let largest = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [3, 2, 6, 7], [0, 3, 7, 4], [1, 2, 6, 5]].map(face).into_iter().fold(0.0, f64::max);
    let length = volume / largest;
    out.step = length / m.sound;
    s.crossing = out.step;
    let rate = (0..8).map(|g| weight[g] * (e[g][0] + e[g][1] + e[g][2])).sum::<f64>() / volume / dt;
    let calm = m.density * length * (VISCOSITY[0] * m.sound * rate - if rate < 0.0 { VISCOSITY[1].powi(2) * length * rate * rate } else { 0.0 });
    out.lost[1] = calm * rate * dt * volume;
    let mut pull = [[0.0; 6]; 8];
    let mut yielding = false;
    for g in 0..8 {
        let flow = respond(m, &mut s.stress[g], s.flow[g], &e[g]);
        if flow > s.flow[g] {
            yielding = true;
            out.lost[0] += (m.yields + 0.5 * m.hardening * (flow + s.flow[g])) * (flow - s.flow[g]) * weight[g];
            s.flow[g] = flow;
        }
        for i in 0..6 {
            pull[g][i] = (s.stress[g][i] + if i < 3 { calm } else { 0.0 }) * weight[g];
        }
    }
    bending.stresses(&shape.signs, &mut pull);
    for a in 0..8 {
        let mut f = [0.0; 3];
        for g in 0..8 {
            let (d, p) = (slopes[g][a], &pull[g]);
            f[0] += d[0] * p[0] + d[1] * p[3] + d[2] * p[5];
            f[1] += d[1] * p[1] + d[0] * p[3] + d[2] * p[4];
            f[2] += d[2] * p[2] + d[1] * p[4] + d[0] * p[5];
        }
        out.force[a] = out_of_axes(&r, f);
    }
    s.corners = y;
    s.yielding = yielding;
    out
}

/// Largest distance [m] of the points `x` from the shape `x0` moved and turned as a whole, and the differences.
fn bending(x0: &[V3], x: &[V3], mass: &[f64]) -> (f64, Vec<V3>) {
    let total: f64 = mass.iter().sum();
    let centre = |p: &[V3]| scale(p.iter().zip(mass).fold([0.0; 3], |s, (q, m)| add(s, scale(*q, *m))), 1.0 / total);
    let (c0, c) = (centre(x0), centre(x));
    let mut h = [[0.0; 3]; 3];
    for ((p, q), m) in x0.iter().zip(x).zip(mass) {
        let (p, q) = (sub(*p, c0), sub(*q, c));
        for i in 0..3 {
            for j in 0..3 {
                h[i][j] += m * q[i] * p[j];
            }
        }
    }
    // sizes near 1, so that the search for the turn converges
    let size = h.iter().flatten().fold(0.0f64, |s, v| s.max(v.abs())).max(f64::MIN_POSITIVE);
    let h = h.map(|r| r.map(|v| v / size));
    let r = turn_of(h).unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let d: Vec<V3> = x0.iter().zip(x).map(|(p, q)| sub(into_axes(&r, sub(*q, c)), sub(*p, c0))).collect();
    (d.iter().map(|v| norm(*v)).fold(0.0, f64::max), d)
}

/// Mean of a history over `width` around each time.
fn smooth(line: &[(f64, f64)], width: f64) -> Vec<(f64, f64)> {
    // area under the line up to each time
    let mut area = vec![0.0];
    for w in line.windows(2) {
        area.push(area[area.len() - 1] + 0.5 * (w[0].1 + w[1].1) * (w[1].0 - w[0].0));
    }
    let until = |t: f64| {
        let k = line.partition_point(|p| p.0 < t);
        if k == 0 {
            return 0.0;
        }
        if k == line.len() {
            return area[k - 1];
        }
        let (a, b) = (line[k - 1], line[k]);
        area[k - 1] + (area[k] - area[k - 1]) * (t - a.0) / (b.0 - a.0).max(f64::MIN_POSITIVE)
    };
    line.iter().map(|&(t, _)| (t, (until(t + 0.5 * width) - until(t - 0.5 * width)) / width)).collect()
}

/// How a part that is in the air comes down again.
struct Flight {
    time: f64,
    /// Turn since the start of the flight, and the spin at its end [rad/s].
    turn: M3,
    spin: V3,
    spin_before: V3,
    centre: V3,
    centre_before: V3,
    /// Speed of the centre before and after [m/s].
    speed: V3,
    speed_before: V3,
    /// Speed at which the node that lands comes down [m/s]; 0 when nothing landed in the time allowed.
    landing: f64,
}

fn times(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

/// Turn by the vector `w` [rad].
fn turned_by(w: V3) -> M3 {
    let a = norm(w);
    let k = if a > 0.0 { scale(w, 1.0 / a) } else { [0.0, 0.0, 1.0] };
    let (s, c) = a.sin_cos();
    std::array::from_fn(|i| {
        let e: V3 = std::array::from_fn(|j| (i == j) as u8 as f64);
        let across = cross(e, k); // row i of the cross-product matrix of k
        std::array::from_fn(|j| c * e[j] + (1.0 - c) * k[i] * k[j] + s * across[j])
    })
}

struct Body<'a> {
    mesh: &'a Mesh,
    shape: Shape,
    stuff: Vec<Stuff>,
    /// Inverse slopes at the middle of each element at the start.
    first: Vec<M3>,
    /// Elements around each node, with the corner.
    around: Vec<Vec<(u32, u8)>>,
    /// Mass per node [kg]; nothing on hanging nodes.
    mass: Vec<f64>,
}

struct Motion {
    x: Vec<V3>,
    v: Vec<V3>,
    states: Vec<State>,
    force: Vec<V3>,
    /// What each element gave back last; kept between steps so that no memory is asked for.
    pushes: Vec<Push>,
}

impl Body<'_> {
    fn hanging(&self, v: &mut [V3]) {
        for h in &self.mesh.hanging {
            v[h.node as usize] = h.parents.iter().fold([0.0; 3], |s, &(p, w)| add(s, scale(v[p as usize], w)));
        }
    }
    /// Moves the elements to where the nodes are; returns their forces, losses and the longest stable step.
    fn forces(&self, m: &mut Motion, dt: f64) -> Result<([f64; 2], f64)> {
        let x = &m.x;
        m.states.par_iter_mut().zip(&mut m.pushes).enumerate().with_min_len(64).for_each(|(e, (s, p))| {
            let corners = self.mesh.elems[e].map(|n| x[n as usize]);
            *p = element(&self.shape, &self.stuff[self.mesh.elem_mat[e] as usize], &self.first[e], &corners, s, dt);
        });
        let pushes = &m.pushes;
        if let Some(e) = pushes.iter().position(|p| p.bad) {
            let c = self.mesh.nodes[self.mesh.elems[e][0] as usize];
            bail!("the part is crushed flat near ({:.1}, {:.1}, {:.1}) mm: an element turned inside out. A real part would break or fold there; try a lower drop, or a coarser mesh for large squashing", c[0], c[1], c[2]);
        }
        m.force.par_iter_mut().enumerate().with_min_len(256).for_each(|(n, f)| {
            *f = self.around[n].iter().fold([0.0; 3], |s, &(e, a)| sub(s, pushes[e as usize].force[a as usize]));
        });
        for h in &self.mesh.hanging {
            let f = std::mem::take(&mut m.force[h.node as usize]);
            for &(p, w) in &h.parents {
                m.force[p as usize] = add(m.force[p as usize], scale(f, w));
            }
        }
        Ok(pushes.iter().fold(([0.0; 2], f64::INFINITY), |(l, s), p| ([l[0] + p.lost[0], l[1] + p.lost[1]], s.min(p.step))))
    }
    /// Node stresses [MPa] in axes that turn with the part, so that layers stay layers: the mean of the nearest points.
    fn node_stress(&self, m: &Motion) -> Vec<[f64; 6]> {
        // point nearest to each corner
        let near: [usize; 8] = std::array::from_fn(|a| (0..8).find(|&g| self.shape.signs[g] == sgn(a)).unwrap_or(0));
        self.around.par_iter().with_min_len(256).map(|list| {
            let mut s = [0.0; 6];
            for &(e, a) in list {
                let state = &m.states[e as usize];
                let t = &state.stress[near[a as usize]];
                for i in 0..6 {
                    s[i] += t[i] * 1e-6 / list.len() as f64;
                }
            }
            s
        }).collect()
    }
    fn stored(&self, m: &Motion) -> f64 {
        m.states.par_iter().enumerate().map(|(e, s)| {
            let k = &self.stuff[self.mesh.elem_mat[e] as usize];
            let (young, poisson) = (k.shear * (3.0 * k.lame + 2.0 * k.shear) / (k.lame + k.shear), k.lame / (2.0 * (k.lame + k.shear)));
            (0..8).map(|g| {
                let q = &s.stress[g];
                let j: M3 = std::array::from_fn(|i| std::array::from_fn(|l| (0..8).map(|a| s.corners[a][i] * self.shape.dn[g][a][l]).sum()));
                let density = ((q[0] * q[0] + q[1] * q[1] + q[2] * q[2] - 2.0 * poisson * (q[0] * q[1] + q[1] * q[2] + q[2] * q[0])) / young + (q[3] * q[3] + q[4] * q[4] + q[5] * q[5]) / k.shear) / 2.0;
                density * inv3(&j).1
            }).sum::<f64>()
        }).sum()
    }
    /// Rigid flight from now until a node of the skin is closer to the floor than `near`, for at most `most` seconds.
    fn flight(&self, m: &Motion, skin: &[u32], up: V3, floor: f64, near: f64, most: f64) -> Option<Flight> {
        let (c0, v0) = (self.mean(&m.x), self.mean(&m.v));
        let (mut turning, mut swing) = ([[0.0; 3]; 3], [0.0; 3]);
        for ((x, v), w) in m.x.iter().zip(&m.v).zip(&self.mass) {
            let d = sub(*x, c0);
            swing = add(swing, scale(cross(d, sub(*v, v0)), *w));
            for i in 0..3 {
                for j in 0..3 {
                    turning[i][j] += w * (if i == j { dot(d, d) } else { 0.0 } - d[i] * d[j]);
                }
            }
        }
        let (back, det) = inv3(&turning);
        if !(det > 0.0) {
            return None;
        }
        // the spin follows from the swing, which stays, and from how the part lies
        let spin = |r: &M3| out_of_axes(r, out_of_axes(&back, into_axes(r, swing)));
        let points: Vec<V3> = skin.iter().map(|&n| sub(m.x[n as usize], c0)).collect();
        let far = points.iter().map(|p| norm(*p)).fold(0.0, f64::max);
        let mut turn = turned_by([0.0; 3]);
        let (mut time, mut c, mut v) = (0.0, c0, v0);
        let before = spin(&turn);
        for _ in 0..200_000 {
            let w = spin(&turn);
            let level = into_axes(&turn, up);
            let (gap, lowest) = points.iter().map(|p| (dot(*p, level), *p)).fold((f64::INFINITY, [0.0; 3]), |a, b| if b.0 < a.0 { b } else { a });
            let gap = gap + dot(c, up) - floor;
            let landed = gap <= near;
            if landed || time >= most {
                let down = -dot(add(v, cross(w, out_of_axes(&turn, lowest))), up);
                return Some(Flight { time, turn, spin: w, spin_before: before, centre: c, centre_before: c0, speed: v, speed_before: v0, landing: if landed { down.max(0.0) } else { 0.0 } });
            }
            // no node can come down faster than this, so the step cannot miss the floor
            let fastest = (-dot(v, up)).max(0.0) + norm(w) * far + 1e-3;
            let step = (gap / fastest).min(0.01 / norm(w).max(1e-9)).min(1e-3).min(most - time).max(1e-9);
            // turn with the spin of the middle of the step
            let w = spin(&times(&turned_by(scale(w, 0.5 * step)), &turn));
            turn = times(&turned_by(scale(w, step)), &turn);
            c = add(c, sub(scale(v, step), scale(up, 0.5 * G * step * step)));
            v = sub(v, scale(up, G * step));
            time += step;
        }
        None
    }
    /// Puts the part where the flight ends. What swings inside it goes on afterwards.
    fn land(&self, m: &mut Motion, f: &Flight) {
        m.x.par_iter_mut().zip(&mut m.v).zip(&mut m.force).with_min_len(1024).for_each(|((x, v), force)| {
            let d = sub(*x, f.centre_before);
            let inner = sub(sub(*v, f.speed_before), cross(f.spin_before, d));
            let d = out_of_axes(&f.turn, d);
            *x = add(f.centre, d);
            *v = add(add(f.speed, cross(f.spin, d)), out_of_axes(&f.turn, inner));
            *force = out_of_axes(&f.turn, *force);
        });
    }
    fn mean(&self, v: &[V3]) -> V3 {
        let total: f64 = self.mass.iter().sum();
        scale(v.iter().zip(&self.mass).fold([0.0; 3], |s, (v, m)| add(s, scale(*v, *m))), 1.0 / total)
    }
    fn moving(&self, v: &[V3]) -> f64 {
        v.iter().zip(&self.mass).map(|(v, m)| 0.5 * m * dot(*v, *v)).sum()
    }
}

/// Speed at the floor [m/s].
pub fn impact_speed(a: &crate::model::AnalysisSettings) -> f64 {
    if a.impact_speed > 0.0 { a.impact_speed } else { (2.0 * G * a.drop_height_mm * 1e-3).sqrt() }
}

fn build<'a>(model: &Model, mesh: &'a Mesh, res: &mut Results) -> Result<Body<'a>> {
    if !mesh.shell.quads.is_empty() {
        bail!("a drop test needs solid bodies; model sheet bodies as thin boxes");
    }
    if !mesh.contacts.is_empty() || !mesh.pretensions.is_empty() {
        bail!("a drop test takes all bodies as joined: remove the contacts and bolts first (clear_contacts)");
    }
    if let Some(m) = mesh.used_materials().find(|m| m.hyperelastic.is_some()) {
        bail!("{} is rubber-like, which the drop test does not cover yet", m.name);
    }
    let stuff: Vec<Stuff> = mesh.materials.iter().map(|m| {
        let (e, nu) = (m.youngs_modulus_gpa * 1e9, m.poisson_ratio);
        let (lame, shear) = (e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), e / (2.0 * (1.0 + nu)));
        let tangent = (m.tangent_modulus() * 1e9).min(0.999 * e);
        Stuff { lame, shear, yields: m.yield_strength_mpa * 1e6, hardening: e * tangent / (e - tangent), density: m.density, sound: ((lame + 2.0 * shear) / m.density).sqrt() }
    }).collect();
    if mesh.elem_mat.iter().map(|&k| &stuff[k as usize]).any(|s| !(s.sound.is_finite() && s.sound > 0.0)) {
        bail!("a drop test needs density, youngs_modulus_gpa and poisson_ratio below 0.5 for every material");
    }
    let shape = Shape::new();
    let mut around = vec![vec![]; mesh.nodes.len()];
    let mut mass = vec![0.0; mesh.nodes.len()];
    let mut first = vec![];
    for (e, nodes) in mesh.elems.iter().enumerate() {
        let shares = crate::fem::node_volumes(mesh, e);
        let mut j = [[0.0; 3]; 3];
        for (a, &n) in nodes.iter().enumerate() {
            around[n as usize].push((e as u32, a as u8));
            mass[n as usize] += shares[a] * stuff[mesh.elem_mat[e] as usize].density;
            for i in 0..3 {
                for k in 0..3 {
                    j[i][k] += mesh.nodes[n as usize][i] * 1e-3 * shape.centre[a][k];
                }
            }
        }
        first.push(inv3(&j).0);
    }
    let own: f64 = mass.iter().sum();
    for it in &model.loads {
        if let Load::PointMass { faces, mass_kg, point } = &it.load {
            let spec = crate::fem::surface_spec(mesh, faces)?;
            for (&n, w) in spec.nodes.iter().zip(&spec.weights) {
                mass[n as usize] += mass_kg * w;
            }
            if point.is_some() {
                res.warnings.push(format!("point mass #{} is spread over its faces; the lever arm of its own point is left out", it.id));
            }
        }
    }
    for h in &mesh.hanging {
        let m = std::mem::take(&mut mass[h.node as usize]);
        for &(p, w) in &h.parents {
            mass[p as usize] += m * w;
        }
    }
    // nodes without mass belong to no element
    res.quantity("Mass", mass.iter().sum::<f64>(), "kg");
    if mass.iter().sum::<f64>() > 1.001 * own {
        res.info.solver = "explicit time steps, with point masses".into();
    } else {
        res.info.solver = "explicit time steps".into();
    }
    Ok(Body { mesh, shape, stuff, first, around, mass })
}

pub fn solve(model: &Model, mesh: &Mesh, prog: Prog, res: &mut Results) -> Result<()> {
    prog.report(0.0, "preparing the drop")?;
    let body = build(model, mesh, res)?;
    let set = &model.analysis;
    let speed = impact_speed(set);
    if !(speed > 0.0) {
        bail!("drop_height_mm or impact_speed must be larger than 0");
    }
    let l = norm(set.drop_direction);
    if !(l > 0.0) {
        bail!("drop_direction must point somewhere");
    }
    let down = scale(set.drop_direction, 1.0 / l);
    let up = scale(down, -1.0);
    let friction = set.floor_friction.max(0.0);
    let nodes = mesh.nodes.len();
    let x0: Vec<V3> = mesh.nodes.iter().map(|p| scale(*p, 1e-3)).collect();
    let still: Vec<State> = mesh.elems.iter().map(|n| {
        let o = x0[n[0] as usize];
        State { stress: [[0.0; 6]; 8], flow: [0.0; 8], corners: n.map(|n| sub(x0[n as usize], o)), yielding: false, crossing: 0.0 }
    }).collect();
    let mut m = Motion { x: x0.clone(), v: vec![scale(down, speed); nodes], states: still, force: vec![[0.0; 3]; nodes], pushes: vec![Push { force: [[0.0; 3]; 8], lost: [0.0; 2], step: 0.0, bad: false }; mesh.elems.len()] };
    // the outside, where the floor can touch
    let hangs: std::collections::HashSet<u32> = mesh.hanging.iter().map(|h| h.node).collect();
    let mut skin: Vec<u32> = mesh.faces.iter().flat_map(|f| f.nodes).filter(|n| !hangs.contains(n)).collect();
    skin.sort_unstable();
    skin.dedup();
    let floor = skin.iter().map(|&n| dot(x0[n as usize], up)).fold(f64::INFINITY, f64::min);
    let (_, longest) = body.forces(&mut m, 1.0)?;
    let first = STEP * longest;
    let mut dt = first;
    if !(dt > 0.0 && dt.is_finite()) {
        bail!("no stable time step for this mesh");
    }
    // as stiff as the elements above it, whatever the smallest element of the part is
    let spring: Vec<f64> = skin.iter().map(|&n| {
        let near = body.around[n as usize].iter().map(|&(e, _)| m.states[e as usize].crossing).fold(f64::INFINITY, f64::min);
        FLOOR * body.mass[n as usize] / (STEP * near).powi(2)
    }).collect();
    let mut crossings: Vec<f64> = m.states.iter().map(|s| s.crossing).collect();
    crossings.sort_by(f64::total_cmp);
    let blur = BLUR * crossings[crossings.len() / 2];
    let mut drag = vec![[0.0f64; 3]; skin.len()];
    let total: f64 = body.mass.iter().sum();
    let start = body.moving(&m.v);
    let given = if set.drop_time_ms > 0.0 { Some(set.drop_time_ms * 1e-3) } else { None };

    let (mut t, mut steps) = (0.0, 0usize);
    let (mut rubbed, mut fallen, mut lost) = (0.0, 0.0, [0.0; 2]);
    // the present hit: when it began, when the floor was last touched, when the part turned back
    let (mut push, mut touch_start, mut touch_end, mut turned_back) = (0.0, 0.0, 0.0, None::<f64>);
    let (mut hits, mut flying, mut contact) = (1usize, false, 0.0);
    // time to look on after a hit: sound runs through the part twice
    let size = norm(sub(x0.iter().fold([f64::NEG_INFINITY; 3], |a, b| std::array::from_fn(|i| a[i].max(b[i]))), x0.iter().fold([f64::INFINITY; 3], |a, b| std::array::from_fn(|i| a[i].min(b[i])))));
    let settle = 2.0 * size / mesh.elem_mat.iter().map(|&k| body.stuff[k as usize].sound).fold(f64::INFINITY, f64::min);
    let near = 1e-3 * mesh.h * 1e-3;
    let mut touching;
    let mut vm = vec![0.0f64; nodes];
    let mut s1 = vec![f64::NEG_INFINITY; nodes];
    let mut s3 = vec![f64::INFINITY; nodes];
    let mut worst = vec![[0.0; 6]; nodes];
    let mut safety = vec![15.0f64; nodes];
    let mut line: Vec<(f64, f64)> = vec![(0.0, 0.0)];
    let mut frames: Vec<(f64, Vec<V3>, Vec<f64>)> = vec![(0.0, m.x.clone(), vec![0.0; nodes])];
    // frames grow further apart as the drop goes on, so that their number stays bounded
    let mut every = 8 * LOOK;
    let mut imbalance = 0.0f64;
    let judge = crate::strength::Judge::new(model, mesh, nodes, |m| m.yield_strength_mpa);
    // speed of the whole part away from the floor
    let mut rise = -speed;
    let gravity = scale(down, G);
    let mut note = None;
    loop {
        // the floor pushes back, friction holds
        let mut force = 0.0;
        touching = false;
        let mut held = 0.0;
        for (k, &n) in skin.iter().enumerate() {
            let n = n as usize;
            let deep = floor - dot(m.x[n], up);
            if deep <= 0.0 {
                drag[k] = [0.0; 3];
                continue;
            }
            touching = true;
            let press = spring[k] * deep;
            force += press;
            held += 0.5 * press * deep;
            m.force[n] = add(m.force[n], scale(up, press));
            if friction > 0.0 {
                let v = m.v[n];
                let along = sub(v, scale(up, dot(v, up)));
                let mut f = sub(drag[k], scale(along, dt * spring[k]));
                let size = norm(f);
                if size > friction * press {
                    let kept = scale(f, friction * press / size);
                    rubbed += friction * press * (size - friction * press) / spring[k];
                    f = kept;
                }
                held += 0.5 * dot(f, f) / spring[k];
                drag[k] = f;
                m.force[n] = add(m.force[n], f);
            }
        }
        push += force * dt;
        if touching {
            if flying {
                (flying, touch_start, turned_back) = (false, t, None);
                hits += 1;
            }
            touch_end = t;
        }
        line.push((t, force));
        // look at the state: stresses, energy, whether it is over
        if steps.is_multiple_of(LOOK) {
            let s = body.node_stress(&m);
            let now: Vec<f64> = s.par_iter().map(von_mises).collect();
            let safe = judge.safety(&s, &now, false);
            let p: Vec<(f64, f64)> = s.par_iter().map(principal).collect();
            for n in 0..nodes {
                if now[n] > vm[n] {
                    (vm[n], worst[n]) = (now[n], s[n]);
                }
                (s1[n], s3[n], safety[n]) = (s1[n].max(p[n].0), s3[n].min(p[n].1), safety[n].min(safe[n]));
            }
            if steps.is_multiple_of(every) {
                if frames.len() >= 2 * FRAMES {
                    let mut k = 0;
                    frames.retain(|_| {
                        k += 1;
                        k % 2 == 1
                    });
                    every *= 2;
                }
                if steps.is_multiple_of(every) {
                    frames.push((t, m.x.clone(), now));
                    let left = body.moving(&m.v) + body.stored(&m) + held + rubbed + lost[0] + lost[1] - fallen;
                    imbalance = imbalance.max((left / start - 1.0).abs());
                }
            }
            if turned_back.is_none() && rise >= 0.0 {
                turned_back = Some(t);
            }
            let mut over = given.is_some_and(|end| t >= end);
            if !touching && !over && t - touch_end > settle.max(0.25 * (touch_end - touch_start)) {
                // in the air: nothing happens until the next corner comes down, so go there at once. It is over when the part goes
                // up again as a whole, unless a corner swings down fast before gravity brings the part back
                if !flying {
                    flying = true;
                    contact += touch_end - touch_start;
                }
                match body.flight(&m, &skin, up, floor, near, given.map_or(10.0, |end| end - t)) {
                    Some(f) if given.is_some() || (rise < 0.0 || f.landing > 0.5 * speed && rise > G * f.time) && hits < MAX_HITS => {
                        body.land(&mut m, &f);
                        fallen -= total * dot(sub(f.centre, f.centre_before), up) * G;
                        rise -= G * f.time;
                        line.push((t + 1e-9, 0.0));
                        t += f.time;
                        line.push((t, 0.0));
                        frames.push((t, m.x.clone(), frames.last().map(|f| f.2.clone()).unwrap_or_default()));
                    }
                    Some(f) => {
                        if hits >= MAX_HITS {
                            note = Some(format!("the drop test ended after {hits} hits, with the part still coming down at {:.1} m/s", f.landing));
                        }
                        over = true;
                    }
                    None => over = true,
                }
            } else if touching && given.is_none() && turned_back.is_some_and(|back| t - touch_start > 6.0 * (back - touch_start)) {
                note = Some("the part was still touching the floor when the drop test ended; set drop_time_ms for more".into());
                over = true;
            }
            if over {
                break;
            }
            if steps.is_multiple_of(16 * LOOK) {
                let share = match given {
                    Some(end) => t / end,
                    // how long it takes shows only at the end
                    None => steps as f64 / (steps as f64 + 5000.0),
                };
                prog.report(0.9 * share.min(1.0), &format!("{:.3} ms after the touch, {:.0} N on the floor", t * 1e3, force))?;
            }
        }
        if steps >= MAX_STEPS {
            note = Some(format!("stopped after {MAX_STEPS} steps, {:.2} ms after the touch: a coarser mesh takes longer steps", t * 1e3));
            break;
        }
        // speeds from forces, places from speeds
        let half = if steps == 0 { 0.5 * dt } else { dt };
        m.v.par_iter_mut().zip(&m.force).zip(&body.mass).with_min_len(1024).for_each(|((v, f), w)| {
            if *w > 0.0 {
                *v = std::array::from_fn(|i| v[i] + half * (f[i] / w + gravity[i]));
            }
        });
        body.hanging(&mut m.v);
        // the part as a whole only feels the floor and its weight
        rise += half * (force / total - G);
        fallen -= total * G * dt * rise;
        let v = &m.v;
        m.x.par_iter_mut().zip(v).with_min_len(1024).for_each(|(x, v)| *x = add(*x, scale(*v, dt)));
        let (l, longest) = body.forces(&mut m, dt)?;
        lost = [lost[0] + l[0], lost[1] + l[1]];
        t += dt;
        steps += 1;
        dt = (STEP * longest).min(first).min(1.02 * dt);
    }
    if !flying {
        contact += touch_end - touch_start;
    }
    let line = smooth(&line, blur);
    let hardest = line.iter().copied().fold((0.0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
    let rebound = rise;
    let flow = m.states.iter().flat_map(|s| s.flow).fold(0.0, f64::max);
    // frames show the shape alone: flight and turning would carry the part out of the picture
    frames.push((t, m.x.clone(), body.node_stress(&m).par_iter().map(von_mises).collect()));
    let shapes: Vec<(f64, Vec<V3>)> = frames.par_iter().map(|f| bending(&x0, &f.1, &body.mass)).collect();
    let largest = shapes.iter().map(|s| s.0).fold(0.0, f64::max);

    // the shape that stays: let it swing out in free air, stopping it each time it is fastest
    let mut kept = vec![[0.0; 3]; nodes];
    let mut permanent = 0.0;
    if flow > 1e-4 {
        prog.report(0.9, "letting the bent part come to rest")?;
        let (goal, limit) = (1e-6 * start, steps.max(2000));
        let (mut before, mut stops, mut calm) = (0.0, 0, f64::INFINITY);
        m.v.iter_mut().for_each(|v| *v = [0.0; 3]);
        for k in 0..limit {
            m.v.par_iter_mut().zip(&m.force).zip(&body.mass).with_min_len(1024).for_each(|((v, f), w)| {
                if *w > 0.0 {
                    *v = std::array::from_fn(|i| v[i] + dt * f[i] / w);
                }
            });
            body.hanging(&mut m.v);
            let energy = body.moving(&m.v);
            if energy < before {
                m.v.iter_mut().for_each(|v| *v = [0.0; 3]);
                calm = before;
                stops += 1;
                before = 0.0;
                if calm < goal && stops > 5 {
                    break;
                }
                continue;
            }
            before = energy;
            let v = &m.v;
            m.x.par_iter_mut().zip(v).with_min_len(1024).for_each(|(x, v)| *x = add(*x, scale(*v, dt)));
            body.forces(&mut m, dt)?;
            if k % 200 == 0 {
                prog.report(0.9 + 0.08 * k as f64 / limit as f64, "letting the bent part come to rest")?;
            }
        }
        (permanent, kept) = bending(&x0, &m.x, &body.mass);
        if calm > 1e-3 * start {
            res.warnings.push("the bent part had not quite come to rest, so the permanent bending is approximate".into());
        }
    }
    prog.report(0.99, "collecting results")?;
    // results
    res.info.dofs = 3 * nodes;
    res.info.iterations = steps;
    res.quantity("Impact speed", speed, "m/s");
    res.quantity("Highest force on the floor", hardest.1, "N");
    res.quantity("Average force on the floor", if contact > 0.0 { push / contact } else { 0.0 }, "N");
    res.quantity("Contact time", contact * 1e3, "ms");
    res.quantity("Hits on the floor", hits as f64, "");
    res.quantity("Rebound speed", rebound, "m/s");
    res.quantity("Highest deceleration", hardest.1 / total / G, "g");
    res.quantity("Highest stress", vm.iter().cloned().fold(0.0, f64::max), "MPa");
    res.quantity("Highest plastic strain", flow, "mm/mm");
    res.quantity("Largest bending", largest * 1e3, "mm");
    res.quantity("Permanent bending", permanent * 1e3, "mm");
    res.quantity("Energy taken by bending for good", lost[0], "J");
    res.quantity("Energy balance error", 100.0 * imbalance, "%");
    if imbalance > 0.02 {
        res.warnings.push(format!("energy is off by {:.1} %: refine the mesh before trusting this result", 100.0 * imbalance));
    }
    res.warnings.extend(note);
    // stress that a real part would not survive
    let mut over: Vec<&str> = vec![];
    let mut limit = vec![f64::INFINITY; nodes];
    for (e, n) in mesh.elems.iter().enumerate() {
        let u = mesh.materials[mesh.elem_mat[e] as usize].ultimate_strength_mpa;
        if u > 0.0 {
            n.iter().for_each(|&n| limit[n as usize] = limit[n as usize].min(u));
        }
    }
    for (e, n) in mesh.elems.iter().enumerate() {
        let name = mesh.materials[mesh.elem_mat[e] as usize].name.as_str();
        if !over.contains(&name) && n.iter().any(|&n| s1[n as usize] > limit[n as usize]) {
            over.push(name);
        }
    }
    if flow > 0.1 {
        res.warnings.push(format!("the material flows by up to {:.0} %: many printed plastics and cast metals crack long before that, which this test does not follow", 100.0 * flow));
    }
    if !over.is_empty() {
        res.warnings.push(format!("tension reaches the breaking strength of {}: a real part would probably crack there, which this test does not follow", over.join(", ")));
    }
    let mut flowed = vec![0.0; nodes];
    for (n, list) in body.around.iter().enumerate() {
        flowed[n] = list.iter().map(|&(e, _)| m.states[e as usize].flow.iter().sum::<f64>() / 8.0).sum::<f64>() / list.len().max(1) as f64;
    }
    res.extra.insert(Field::PlasticStrain, flowed);
    let kept: Vec<V3> = kept.iter().map(|v| scale(*v, 1e3)).collect();
    res.frames = frames.into_iter().zip(shapes).map(|((time, _, vm), (_, d))| TimeFrame {
        time,
        disp: Some(d.iter().map(|v| scale(*v, 1e3)).collect()),
        temp: None,
        fields: [(Field::VonMises, vm)].into_iter().collect(),
    }).collect();
    // the last frame is what counts: the highest stress of the whole drop on the shape that stays
    if let Some(f) = res.frames.last_mut() {
        f.disp = Some(kept.clone());
        f.fields.insert(Field::VonMises, vm.clone());
    }
    res.disp = Some(kept);
    res.stress = Some(worst);
    res.safety = Some(safety);
    res.vm = Some(vm);
    res.s1 = Some(s1.iter().map(|v| if v.is_finite() { *v } else { 0.0 }).collect());
    res.s3 = Some(s3.iter().map(|v| if v.is_finite() { *v } else { 0.0 }).collect());
    // at most 600 points, each the highest of its stretch
    let chunk = line.len().div_ceil(600).max(1);
    res.history = line.chunks(chunk).filter_map(|c| c.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1))).map(|(t, f)| (t, float(f))).collect();
    res.history_label = "force on the floor [N]".into();
    res.note = "last frame: highest stress of the whole drop on the shape that stays; other frames: the shape at that time, without flight and turning".into();
    res.true_scale = true;
    prog.report(1.0, "done")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const E: f64 = 1e9;
    const NU: f64 = 0.3;

    fn stuff(nu: f64, yields: f64) -> Stuff {
        let (lame, shear) = (E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu)), E / (2.0 * (1.0 + nu)));
        Stuff { lame, shear, yields, hardening: 0.0, density: 1000.0, sound: ((lame + 2.0 * shear) / 1000.0).sqrt() }
    }
    /// A cube of side 2 (corners at ±1), or a skewed one.
    fn corners(skew: f64) -> [V3; 8] {
        std::array::from_fn(|a| {
            let c = sgn(a);
            [c[0] + skew * c[1] * c[2], c[1] + 0.5 * skew * c[0], c[2] - skew * c[0] * c[1]]
        })
    }
    /// Forces after a slow movement in one step.
    fn pushed(m: &Stuff, x: &[V3; 8], u: impl Fn(V3) -> V3) -> ([V3; 8], State) {
        let shape = Shape::new();
        let mut j = [[0.0; 3]; 3];
        for a in 0..8 {
            for i in 0..3 {
                for k in 0..3 {
                    j[i][k] += x[a][i] * shape.centre[a][k];
                }
            }
        }
        let mut s = State { stress: [[0.0; 6]; 8], flow: [0.0; 8], corners: x.map(|p| sub(p, x[0])), yielding: m.yields > 0.0, crossing: 0.0 };
        let moved = x.map(|p| add(p, u(p)));
        let p = element(&shape, m, &inv3(&j).0, &moved, &mut s, 1e6);
        assert!(!p.bad);
        (p.force, s)
    }
    /// Work of the forces in a linear movement [J].
    fn work(m: &Stuff, x: &[V3; 8], u: impl Fn(V3) -> V3 + Copy) -> f64 {
        pushed(m, x, u).0.iter().zip(x).map(|(f, p)| 0.5 * dot(*f, u(*p))).sum()
    }

    #[test]
    fn a_uniform_strain_gives_a_uniform_stress_in_a_skewed_element() {
        let m = stuff(NU, 0.0);
        let k = 1e-7;
        let (_, s) = pushed(&m, &corners(0.2), |p| [k * p[0] + 0.5 * k * p[1], 0.5 * k * p[0], -k * p[2]]);
        for q in s.stress {
            for (got, want) in q.iter().zip([2.0 * m.shear * k, 0.0, -2.0 * m.shear * k, m.shear * k, 0.0, 0.0]) {
                assert!((got - want).abs() < 1e-5 * m.shear * k, "{q:?}");
            }
        }
    }

    #[test]
    fn one_element_bends_as_easily_as_a_beam() {
        let m = stuff(NU, 0.0);
        let k = 1e-7;
        // a square bar 2 × 2, 2 long: E I κ² L / 2
        let want = E * (2.0 * 8.0 / 12.0) * k * k;
        for axis in 0..3 {
            let got = work(&m, &corners(0.0), |p| {
                let mut u = [0.0; 3];
                let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
                u[axis] = k * p[axis] * p[b];
                u[c] = -NU * k * p[c] * p[b]; // the sides are free to follow
                u
            });
            println!("axis {axis}: {}", got / want);
            assert!((got / want - 1.0).abs() < 1e-4, "axis {axis}: {}", got / want);
        }
    }

    /// No movement of the corners that keeps the volume of the whole element may be stiff in a flowing or rubbery material.
    #[test]
    fn an_element_that_cannot_change_volume_does_not_lock() {
        let k = 1e-7;
        for (name, u) in [
            ("bend", (|p: V3| [1e-7 * p[0] * p[1], 0.0, 0.0]) as fn(V3) -> V3),
            ("twist", |p| [1e-7 * p[1] * p[2], 0.0, 0.0]),
            ("saddle", |p| [1e-7 * p[0] * p[1] * p[2], 0.0, 0.0]),
        ] {
            let m = stuff(0.4999, 0.0);
            let share = work(&m, &corners(0.0), u) / (m.shear * k * k * 8.0);
            println!("{name}: {share}");
            assert!(share < 3.0, "{name}: {share}");
        }
    }

    #[test]
    fn a_turn_by_a_vector_follows_the_right_hand() {
        let r = turned_by([0.0, 0.0, 0.5 * std::f64::consts::PI]);
        let v = out_of_axes(&r, [1.0, 0.0, 0.0]);
        assert!(norm(sub(v, [0.0, 1.0, 0.0])) < 1e-12, "{v:?}");
        assert!(norm(sub(into_axes(&r, v), [1.0, 0.0, 0.0])) < 1e-12);
    }
}
