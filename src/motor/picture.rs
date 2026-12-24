//! Picture of the section: parts by colour, or flux density with flux lines at one rotor position.

use super::mesh::Region;
use super::run::MotorResult;
use super::{MotorMesh, MotorSpec};
use crate::render::{background_mid, band_color, draw_legend, png_bytes};
use anyhow::Result;
use std::f64::consts::PI;

pub struct Picture {
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
    /// Upper end of the colour scale [T]; None without a field.
    pub top: Option<f64>,
}

const PHASES: [[u8; 3]; 3] = [[214, 96, 77], [90, 160, 90], [80, 120, 200]];

/// `field`: result and rotor position (index into its fields); `legend` keeps room on the left for its colour scale.
pub fn draw(spec: &MotorSpec, mesh: &MotorMesh, field: Option<(&MotorResult, usize)>, legend: bool, w: usize, h: usize, dark: bool) -> Picture {
    const SS: usize = 2;
    let (bw, bh) = (w * SS, h * SS);
    let outer = spec.stator_yoke_diameter.max(spec.rotor_yoke_diameter) * 0.5e-3;
    let left = if legend && field.is_some() { SS as f64 * if w >= 900 { 125.0 } else { 80.0 } } else { 0.0 };
    let zoom = 0.48 * (bw as f64 - left).min(bh as f64) / outer;
    let at = |p: [f64; 2]| [(bw as f64 + left) / 2.0 + p[0] * zoom, bh as f64 / 2.0 - p[1] * zoom];
    // what each pixel shows: part number (0 = nothing), flux density and potential
    let mut part = vec![0u32; bw * bh];
    let mut value = vec![0f32; bw * bh];
    let mut pot = vec![0f32; bw * bh];
    let mut fill = |p: [[f64; 2]; 3], id: u32, b: [f64; 3], a: [f64; 3]| {
        let d = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[0][0]);
        if d.abs() < 1e-12 {
            return;
        }
        let lim = |k: usize, n: usize| {
            let (lo, hi) = (0..3).fold((f64::INFINITY, f64::NEG_INFINITY), |a, i| (a.0.min(p[i][k]), a.1.max(p[i][k])));
            ((lo - 0.5).ceil().max(0.0) as usize, ((hi - 0.5).floor() + 1.0).clamp(0.0, n as f64) as usize)
        };
        let ((x0, x1), (y0, y1)) = (lim(0, bw), lim(1, bh));
        for y in y0..y1 {
            for x in x0..x1 {
                let (px, py) = (x as f64 + 0.5 - p[0][0], y as f64 + 0.5 - p[0][1]);
                let u = (px * (p[2][1] - p[0][1]) - py * (p[2][0] - p[0][0])) / d;
                let v = (py * (p[1][0] - p[0][0]) - px * (p[1][1] - p[0][1])) / d;
                if u < -1e-9 || v < -1e-9 || u + v > 1.0 + 1e-9 {
                    continue;
                }
                let k = y * bw + x;
                part[k] = id;
                value[k] = (b[0] + u * (b[1] - b[0]) + v * (b[2] - b[0])) as f32;
                pot[k] = (a[0] + u * (a[1] - a[0]) + v * (a[2] - a[0])) as f32;
            }
        }
    };
    let f = field.map(|(r, k)| &r.fields[k.min(r.fields.len() - 1)]);
    let turn = f.map_or(0.0, |f| f.shift as f64 * 2.0 * PI / mesh.divisions as f64);
    let step = 2.0 * PI / mesh.repeats as f64;
    let mut strong: Vec<f64> = vec![];
    // flux density at the six nodes of a triangle from its potential
    let nodal = |t: usize| -> ([f64; 6], [f64; 6]) {
        let Some(f) = f else { return ([0.0; 6], [0.0; 6]) };
        let (p, a) = (mesh.corners(t), mesh.tris[t].map(|i| f.a[i as usize]));
        let d = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[0][0]);
        let l = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.5, 0.5, 0.0], [0.0, 0.5, 0.5], [0.5, 0.0, 0.5]];
        let b = l.map(|l: [f64; 3]| {
            // derivatives by the triangle's own two coordinates
            let du = -(4.0 * l[0] - 1.0) * a[0] + (4.0 * l[1] - 1.0) * a[1] + 4.0 * (l[0] - l[1]) * a[3] + 4.0 * l[2] * (a[4] - a[5]);
            let dv = -(4.0 * l[0] - 1.0) * a[0] + (4.0 * l[2] - 1.0) * a[2] - 4.0 * l[1] * a[3] + 4.0 * l[1] * a[4] + 4.0 * (l[0] - l[2]) * a[5];
            let gx = (du * (p[2][1] - p[0][1]) - dv * (p[1][1] - p[0][1])) / d;
            let gy = (dv * (p[1][0] - p[0][0]) - du * (p[2][0] - p[0][0])) / d;
            gx.hypot(gy)
        });
        (b, a)
    };
    let winding = spec.winding().ok();
    let phase = |slot: usize, h: usize| winding.as_ref().map_or(0, |w| w.sides[slot][h].phase as usize);
    for t in 0..mesh.tris.len() {
        let (b, a) = nodal(t);
        if f.is_some() {
            strong.push(b[0].max(b[1]).max(b[2]));
        }
        let c = mesh.corners(t);
        for r in 0..mesh.repeats as usize {
            let ang = step * r as f64 + if t >= mesh.stator_tris { turn } else { 0.0 };
            let (s, co) = ang.sin_cos();
            let q = c.map(|p| at([p[0] * co - p[1] * s, p[0] * s + p[1] * co]));
            let sign = if mesh.antiperiodic && r % 2 == 1 { -1.0 } else { 1.0 };
            let id = match mesh.region[t] {
                Region::Air => 1,
                Region::StatorSteel => 2,
                Region::RotorSteel => 3,
                Region::Coil { slot, h } => 100 + 2 * (slot as u32 + (r * mesh.slots) as u32) + h as u32,
                Region::Magnet { pole } => 10_000 + pole as u32 + (r * mesh.poles) as u32,
            };
            for n in [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]] {
                fill(n.map(|i| q[i]), id, n.map(|i| b[i]), n.map(|i| sign * a[i]));
            }
        }
    }
    // the thin ring between the two halves of the air gap
    let n = 2 * mesh.divisions;
    let l = mesh.ring_stator.len();
    let ring = |k: usize, stator: bool| {
        let (list, back) = if stator { (&mesh.ring_stator, 0) } else { (&mesh.ring_rotor, 2 * f.map_or(0, |f| f.shift)) };
        let j = k as i64 - back as i64;
        let sign = if mesh.antiperiodic && j.div_euclid(l as i64) % 2 != 0 { -1.0 } else { 1.0 };
        f.map_or(0.0, |f| sign * f.a[list[j.rem_euclid(l as i64) as usize] as usize])
    };
    for k in 0..n {
        let g = |r: f64, k: usize| {
            let (s, c) = (k as f64 * PI / mesh.divisions as f64).sin_cos();
            [r * c, r * s]
        };
        let [r1, r2] = mesh.ring_radii;
        let a = [ring(k, false), ring(k + 1, false), ring(k + 1, true), ring(k, true)];
        let (dr, dt) = ((a[3] - a[0]) / (r2 - r1), 0.5 * (a[1] - a[0] + a[2] - a[3]) / (0.5 * (r1 + r2) * PI / mesh.divisions as f64));
        let b = [dr.hypot(dt); 3];
        let p = [at(g(r1, k)), at(g(r1, k + 1)), at(g(r2, k + 1)), at(g(r2, k))];
        for q in [[0, 1, 2], [0, 2, 3]] {
            fill(q.map(|i| p[i]), 1, b, q.map(|i| a[i]));
        }
    }
    strong.sort_by(f64::total_cmp);
    // a round number that almost all of the section stays below
    let top = (!strong.is_empty()).then(|| ((strong[strong.len() * 99 / 100] * 5.0).ceil() / 5.0).max(0.2));
    let (lo, hi) = pot.iter().fold((0f32, 0f32), |a, x| (a.0.min(*x), a.1.max(*x)));
    let gap = ((hi - lo) / 24.0).max(1e-12);
    let bg = background_mid(dark);
    let mut big = vec![[0u8; 3]; bw * bh];
    for y in 0..bh {
        for x in 0..bw {
            let k = y * bw + x;
            let mut c = match (part[k], top) {
                (0, _) => bg,
                (_, Some(m)) => band_color(value[k] as f64 / m),
                (1, _) => if dark { [52, 56, 64] } else { [244, 246, 249] },
                (2, _) => [150, 158, 170],
                (3, _) => [128, 136, 148],
                (id, _) if id >= 10_000 => if id % 2 == 0 { [196, 72, 72] } else { [70, 98, 178] },
                (id, _) => PHASES[phase(((id - 100) / 2) as usize, ((id - 100) % 2) as usize)],
            };
            let edge = |j: usize| part[j] != part[k];
            let line = |j: usize| part[j] != 0 && part[k] != 0 && (pot[j] / gap).floor() != (pot[k] / gap).floor();
            let (right, down) = (x + 1 < bw, y + 1 < bh);
            if right && edge(k + 1) || down && edge(k + bw) {
                c = [30, 32, 38];
            } else if top.is_some() && (right && line(k + 1) || down && line(k + bw)) {
                c = c.map(|v| (v as u32 * 45 / 100) as u8);
            }
            big[k] = c;
        }
    }
    let mut rgba = vec![255u8; w * h * 4];
    for y in 0..h {
        for x in 0..w {
            for c in 0..3 {
                let s: usize = (0..SS * SS).map(|i| big[(y * SS + i / SS) * bw + x * SS + i % SS][c] as usize).sum();
                rgba[(y * w + x) * 4 + c] = (s / (SS * SS)) as u8;
            }
        }
    }
    Picture { w, h, rgba, top }
}

impl Picture {
    pub fn with_legend(mut self, dark: bool) -> Self {
        if let Some(top) = self.top {
            draw_legend(&mut self.rgba, self.w, self.h, (0.0, top), false, "T", dark);
        }
        self
    }

    /// With its legend, as a PNG file.
    pub fn png(self, dark: bool) -> Result<Vec<u8>> {
        let p = self.with_legend(dark);
        png_bytes(&p.rgba, p.w, p.h)
    }
}
