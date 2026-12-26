//! The magnetic field of the section: one unknown (the vector potential along the shaft) on six-node triangles,
//! with Newton steps for the steel.

use super::mesh::{Gauss, MotorMesh, Region, gauss_of};
use super::sparse2d::Pattern;
use super::steel::Steel;
use crate::fem::Progress;
use crate::fields::MU0;
use anyhow::{Context, Result, bail};
use std::f64::consts::PI;

/// What each triangle is made of and what drives it.
pub struct Material2d {
    pub steel: Option<u8>,
    /// Reluctivity where there is no steel [m/H].
    pub nu: f64,
    /// Remanence [T], in the frame of the triangle's own part.
    pub remanence: [f64; 2],
}

pub struct FieldProblem<'a> {
    pub mesh: &'a MotorMesh,
    pub steels: Vec<Steel>,
    pub mat: Vec<Material2d>,
    /// Given potential on the far edge instead of zero (tests).
    pub edge_value: Option<Box<dyn Fn([f64; 2]) -> f64 + Sync + 'a>>,
    /// Unknown and sign of each node; `NONE` = on the far edge.
    dof: Vec<(u32, f64)>,
    n: usize,
    gauss: Vec<[Gauss; 3]>,
}

pub const NONE: u32 = u32::MAX;
const MAX_NEWTON: usize = 40;
const TOLERANCE: f64 = 1e-7;

/// A solved field at one rotor position.
#[derive(Clone)]
pub struct Field {
    /// Potential at the mesh's nodes [Wb/m], the rotor's in its own frame.
    pub a: Vec<f64>,
    /// Potential at the ring's own nodes.
    ring: Vec<f64>,
    /// Mean radial × tangential stress in the ring, as torque per length for this part of the section [N].
    torque: f64,
    /// Force that pulls rotor and stator together across the gap, per length, for this part [N/m].
    pull: f64,
    pub shift: usize,
    pub newton: usize,
}

struct Ring {
    /// Unknown and sign of the six nodes.
    dof: [(u32, f64); 6],
    p: [[f64; 2]; 6],
}

impl<'a> FieldProblem<'a> {
    pub fn new(mesh: &'a MotorMesh, steels: Vec<Steel>, mat: Vec<Material2d>) -> Self {
        let sign = if mesh.antiperiodic { -1.0 } else { 1.0 };
        let mut dof = vec![(0, 1.0); mesh.nodes.len()];
        for &i in &mesh.edge {
            dof[i as usize] = (NONE, 0.0);
        }
        let mut tied = vec![NONE; mesh.nodes.len()];
        for &(e, s) in &mesh.pairs {
            tied[e as usize] = s;
        }
        let mut n = 0;
        for i in 0..dof.len() {
            if dof[i].0 != NONE && tied[i] == NONE {
                dof[i] = (n, 1.0);
                n += 1;
            }
        }
        for i in 0..dof.len() {
            if dof[i].0 != NONE && tied[i] != NONE {
                dof[i] = (dof[tied[i] as usize].0, sign);
            }
        }
        let gauss = (0..mesh.tris.len()).map(|t| mesh.gauss(t)).collect();
        FieldProblem { mesh, steels, mat, edge_value: None, dof, n: n as usize, gauss }
    }

    /// Triangles of the air-gap ring with the rotor turned by `shift` divisions, in the stator's frame.
    fn ring(&self, shift: usize) -> Vec<Ring> {
        let m = self.mesh;
        let l = 2 * m.part_divisions;
        let sign = if m.antiperiodic { -1.0 } else { 1.0 };
        let step = std::f64::consts::PI / m.divisions as f64;
        let at = |r: f64, k: usize| {
            let (s, c) = (k as f64 * step).sin_cos();
            [r * c, r * s]
        };
        let extra = |k: usize, w: usize| {
            // unknowns of the ring itself: middles of the radial lines (w = 0) and of the diagonals (w = 1)
            let wrap = k == m.part_divisions;
            ((self.n + w * m.part_divisions + if wrap { 0 } else { k }) as u32, if wrap { sign } else { 1.0 })
        };
        let [r1, r2] = m.ring_radii;
        let rm = 0.5 * (r1 + r2);
        let stator = |k: usize| {
            let (i, s) = if k == l { (m.ring_stator[0], sign) } else { (m.ring_stator[k], 1.0) };
            let (d, t) = self.dof[i as usize];
            ((d, s * t), at(r2, k))
        };
        let rotor = |k: usize| {
            let j = k as i64 - 2 * shift as i64;
            let turns = j.div_euclid(l as i64);
            let i = m.ring_rotor[j.rem_euclid(l as i64) as usize];
            let (d, t) = self.dof[i as usize];
            ((d, t * if turns % 2 != 0 { sign } else { 1.0 }), at(r1, k))
        };
        let line = |k: usize| (extra(k, 0), at(rm, 2 * k));
        let mut out = Vec::with_capacity(2 * m.part_divisions);
        for k in 0..m.part_divisions {
            let (a0, a1, a2) = (rotor(2 * k), rotor(2 * k + 1), rotor(2 * k + 2));
            let (b0, b1, b2) = (stator(2 * k), stator(2 * k + 1), stator(2 * k + 2));
            let (l0, l1) = (line(k), line(k + 1));
            let mid = |p: [f64; 2], q: [f64; 2]| [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])];
            // diagonals alternate, so that they favour neither direction
            let pair = if k % 2 == 0 {
                let d = (extra(k, 1), mid(a0.1, b2.1));
                [[a0, b2, b0, d, b1, l0], [a0, a2, b2, a1, l1, d]]
            } else {
                let d = (extra(k, 1), mid(a2.1, b0.1));
                [[a0, a2, b0, a1, d, l0], [a2, b2, b0, l1, b1, d]]
            };
            for mut t in pair {
                let (p, q, r) = (t[0].1, t[1].1, t[2].1);
                if (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]) < 0.0 {
                    t = [t[0], t[2], t[1], t[5], t[4], t[3]];
                }
                out.push(Ring { dof: t.map(|x| x.0), p: t.map(|x| x.1) });
            }
        }
        out
    }

    /// `j`: current density of each triangle [A/m²]; `magnets`: whether they are switched on;
    /// `frozen`: reluctivity at each integration point, instead of solving for the steel;
    /// `start`: a field at the same rotor position to begin from.
    pub fn solve(&self, shift: usize, j: &[f64], magnets: bool, frozen: Option<&[[f64; 3]]>, start: Option<&Field>, prog: Progress) -> Result<Field> {
        let ring = self.ring(shift);
        let n = self.n + 2 * self.mesh.part_divisions;
        let tri_dof = |t: usize| self.mesh.tris[t].map(|i| self.dof[i as usize]);
        // sparsity
        let mut edges = Vec::with_capacity((self.mesh.tris.len() + ring.len()) * 15);
        for d in (0..self.mesh.tris.len()).map(tri_dof).chain(ring.iter().map(|r| r.dof)) {
            for a in 0..6 {
                for b in 0..a {
                    if d[a].0 != NONE && d[b].0 != NONE {
                        edges.push((d[a].0, d[b].0));
                    }
                }
            }
        }
        let mut at = vec![[0.0; 2]; n];
        for (p, d) in self.mesh.nodes[..self.mesh.stator_nodes].iter().zip(&self.dof) {
            if d.0 != NONE && d.1 > 0.0 {
                at[d.0 as usize] = *p;
            }
        }
        // the rotor's points where they are now, back in this part of the section
        let (part, turn) = (2.0 * PI / self.mesh.repeats as f64, 2.0 * PI * shift as f64 / self.mesh.divisions as f64);
        for (p, d) in self.mesh.nodes.iter().zip(&self.dof).skip(self.mesh.stator_nodes) {
            if d.0 != NONE && d.1 > 0.0 {
                let (r, t) = (p[0].hypot(p[1]), (p[1].atan2(p[0]) + turn + 1e-9).rem_euclid(part));
                at[d.0 as usize] = [r * t.cos(), r * t.sin()];
            }
        }
        for e in &ring {
            for i in 3..6 {
                if e.dof[i].0 as usize >= self.n {
                    at[e.dof[i].0 as usize] = e.p[i];
                }
            }
        }
        let pattern = Pattern::new(n, &edges, &at);
        drop(edges);
        let mut k0 = pattern.zeros();
        let mut a = vec![0.0; n];
        let edge: Vec<f64> = match &self.edge_value {
            Some(f) => self.mesh.nodes.iter().map(|p| f(*p)).collect(),
            None => vec![],
        };
        let given = |i: u32| if edge.is_empty() { 0.0 } else { edge[i as usize] };
        let add = |k: &mut Vec<f64>, d: &[(u32, f64); 6], ke: &[[f64; 6]; 6]| {
            for r in 0..6 {
                for c in 0..=r {
                    if d[r].0 != NONE && d[c].0 != NONE {
                        // two nodes of one element can share an unknown across the sides of the part
                        let twice = if r != c && d[r].0 == d[c].0 { 2.0 } else { 1.0 };
                        k[pattern.place(d[r].0, d[c].0)] += twice * ke[r][c] * d[r].1 * d[c].1;
                    }
                }
            }
        };
        // everything that does not depend on the field: ring, air, coils, magnets
        let mut f = vec![0.0; n];
        for r in &ring {
            let mut ke = [[0.0; 6]; 6];
            for g in gauss_of(&r.p) {
                stiffness(&mut ke, &g, g.w / MU0);
            }
            add(&mut k0, &r.dof, &ke);
        }
        let mut steel = vec![];
        for t in 0..self.mesh.tris.len() {
            let (m, d) = (&self.mat[t], tri_dof(t));
            let mut fe = [0.0; 6];
            for g in &self.gauss[t] {
                for i in 0..6 {
                    fe[i] += g.w * j[t] * g.n[i];
                    if magnets {
                        fe[i] += g.w * m.nu * (m.remanence[0] * g.dy[i] - m.remanence[1] * g.dx[i]);
                    }
                }
            }
            if m.steel.is_some() && frozen.is_none() {
                steel.push(t);
            } else {
                let mut ke = [[0.0; 6]; 6];
                for (q, g) in self.gauss[t].iter().enumerate() {
                    stiffness(&mut ke, g, g.w * frozen.map_or(m.nu, |f| f[t][q]));
                }
                add(&mut k0, &d, &ke);
                for i in 0..6 {
                    if d[i].0 == NONE {
                        let v = given(self.mesh.tris[t][i]);
                        (0..6).for_each(|r| fe[r] -= ke[r][i] * v);
                    }
                }
            }
            for i in 0..6 {
                if d[i].0 != NONE {
                    f[d[i].0 as usize] += fe[i] * d[i].1;
                }
            }
        }
        let scale = f.iter().map(|x| x * x).sum::<f64>().sqrt();
        let factor = |k: &[f64]| pattern.factor(k).context("magnetic field");
        let values = |a: &[f64], t: usize| {
            let d = tri_dof(t);
            let mut v = [0.0; 6];
            for i in 0..6 {
                v[i] = if d[i].0 == NONE { given(self.mesh.tris[t][i]) } else { a[d[i].0 as usize] * d[i].1 };
            }
            v
        };
        // out-of-balance of a trial field
        let residual = |a: &[f64]| {
            let mut r = vec![0.0; n];
            pattern.product(&k0, a, &mut r);
            for i in 0..n {
                r[i] = f[i] - r[i];
            }
            for &t in &steel {
                let (d, v, s) = (tri_dof(t), values(a, t), &self.steels[self.mat[t].steel.unwrap() as usize]);
                for g in &self.gauss[t] {
                    let (gx, gy) = gradient(g, &v);
                    let nu = s.nu(gx * gx + gy * gy).0;
                    for i in 0..6 {
                        if d[i].0 != NONE {
                            r[d[i].0 as usize] -= g.w * nu * (g.dx[i] * gx + g.dy[i] * gy) * d[i].1;
                        }
                    }
                }
            }
            let norm = r.iter().map(|x| x * x).sum::<f64>().sqrt();
            (r, norm)
        };
        let mut newton = 0;
        if steel.is_empty() {
            if scale > 0.0 {
                a = factor(&k0)?.solve(&f);
            }
        } else if scale > 0.0 || !edge.is_empty() {
            let scale = scale.max(residual(&a).1);
            if let Some(s) = start.filter(|s| s.shift == shift) {
                for (i, d) in self.dof.iter().enumerate() {
                    if d.0 != NONE {
                        a[d.0 as usize] = s.a[i] * d.1;
                    }
                }
                a[self.n..].copy_from_slice(&s.ring);
            }
            let (mut r, mut norm) = residual(&a);
            while !(norm <= TOLERANCE * scale) {
                prog.check()?;
                newton += 1;
                if newton > MAX_NEWTON || !norm.is_finite() {
                    bail!("the magnetic field did not converge (error {:.1e} after {MAX_NEWTON} steps); the steel may be driven far into saturation: lower the current", norm / scale);
                }
                let mut k = k0.clone();
                for &t in &steel {
                    let (d, v, s) = (tri_dof(t), values(&a, t), &self.steels[self.mat[t].steel.unwrap() as usize]);
                    let mut ke = [[0.0; 6]; 6];
                    for g in &self.gauss[t] {
                        let (gx, gy) = gradient(g, &v);
                        let (nu, dnu) = s.nu(gx * gx + gy * gy);
                        stiffness(&mut ke, g, g.w * nu);
                        let u: [f64; 6] = std::array::from_fn(|i| g.dx[i] * gx + g.dy[i] * gy);
                        for i in 0..6 {
                            for c in 0..6 {
                                ke[i][c] += g.w * 2.0 * dnu * u[i] * u[c];
                            }
                        }
                    }
                    add(&mut k, &d, &ke);
                }
                let da = factor(&k)?.solve(&r);
                let mut step = 1.0;
                loop {
                    let trial: Vec<f64> = a.iter().zip(&da).map(|(x, d)| x + step * d).collect();
                    let (r2, n2) = residual(&trial);
                    if n2 < norm * (1.0 - 0.1 * step) || step < 0.02 {
                        (a, r, norm) = (trial, r2, n2);
                        break;
                    }
                    step *= 0.5;
                }
            }
        }
        if a.iter().any(|x| !x.is_finite()) {
            bail!("the magnetic field has no valid solution");
        }
        // torque from the stress in the ring, averaged over its thickness
        let [r1, r2] = self.mesh.ring_radii;
        let (mut torque, mut pull) = (0.0, 0.0);
        for e in &ring {
            let v: [f64; 6] = std::array::from_fn(|i| if e.dof[i].0 == NONE { 0.0 } else { a[e.dof[i].0 as usize] * e.dof[i].1 });
            for g in gauss_of(&e.p) {
                let (gx, gy) = gradient(&g, &v);
                let (bx, by) = (gy, -gx);
                let r = g.at[0].hypot(g.at[1]);
                let (br, bt) = ((bx * g.at[0] + by * g.at[1]) / r, (by * g.at[0] - bx * g.at[1]) / r);
                torque += g.w * r * br * bt;
                pull += g.w * (br * br - bt * bt);
            }
        }
        let nodal = (0..self.mesh.nodes.len()).map(|i| if self.dof[i].0 == NONE { given(i as u32) } else { a[self.dof[i].0 as usize] * self.dof[i].1 }).collect();
        // (r2 − r1) is negative for an outer rotor, whose torque has the opposite sign
        Ok(Field { a: nodal, ring: a[self.n..].to_vec(), torque: torque / (MU0 * (r2 - r1)), pull: pull / (2.0 * MU0 * (r2 - r1).abs()), shift, newton })
    }

    /// Flux density at the integration points of triangle t, in its own frame.
    pub fn flux(&self, f: &Field, t: usize) -> [[f64; 2]; 3] {
        let v = self.mesh.tris[t].map(|i| f.a[i as usize]);
        std::array::from_fn(|q| {
            let (gx, gy) = gradient(&self.gauss[t][q], &v);
            [gy, -gx]
        })
    }
    /// Reluctivity of the steel (and everything else) in a solved field.
    pub fn reluctivity(&self, f: &Field) -> Vec<[f64; 3]> {
        (0..self.mat.len()).map(|t| match self.mat[t].steel {
            None => [self.mat[t].nu; 3],
            Some(s) => self.flux(f, t).map(|b| self.steels[s as usize].nu(b[0] * b[0] + b[1] * b[1]).0),
        }).collect()
    }
    /// Torque on the rotor per length of the stack [N·m/m], all parts of the section together.
    pub fn torque(&self, f: &Field) -> f64 {
        f.torque * self.mesh.repeats as f64
    }
    /// Sum of the forces across the gap per length of the stack [N/m], all parts of the section together.
    pub fn pull(&self, f: &Field) -> f64 {
        f.pull * self.mesh.repeats as f64
    }
    /// ∫A dS over each half slot of this part [Wb·m].
    pub fn coil_integrals(&self, f: &Field) -> Vec<[f64; 2]> {
        let mut out = vec![[0.0; 2]; self.mesh.slots];
        for (t, r) in self.mesh.region.iter().enumerate() {
            if let Region::Coil { slot, h } = r {
                let v = self.mesh.tris[t].map(|i| f.a[i as usize]);
                out[*slot as usize][*h as usize] += self.gauss[t].iter().map(|g| g.w * (0..6).map(|i| g.n[i] * v[i]).sum::<f64>()).sum::<f64>();
            }
        }
        out
    }
}

/// ∫ k ∇Nᵢ·∇Nⱼ over a triangle.
pub fn gradient_matrix(g: &[Gauss; 3], k: f64) -> [[f64; 6]; 6] {
    let mut ke = [[0.0; 6]; 6];
    g.iter().for_each(|g| stiffness(&mut ke, g, g.w * k));
    ke
}

fn stiffness(ke: &mut [[f64; 6]; 6], g: &Gauss, w: f64) {
    for r in 0..6 {
        for c in 0..6 {
            ke[r][c] += w * (g.dx[r] * g.dx[c] + g.dy[r] * g.dy[c]);
        }
    }
}
fn gradient(g: &Gauss, v: &[f64; 6]) -> (f64, f64) {
    ((0..6).map(|i| g.dx[i] * v[i]).sum(), (0..6).map(|i| g.dy[i] * v[i]).sum())
}
