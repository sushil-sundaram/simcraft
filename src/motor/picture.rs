//! Picture of the section: parts by colour, or flux density with flux lines at one rotor position. A flat motor is shown
//! as its middle ring, unrolled.

use super::mesh::Region;
use super::run::MotorResult;
use super::spec::{DiscLayout, Flux};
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

/// The unrolled ring of a flat motor: x along the ring, y along the shaft [m].
struct Strip {
    radius: f64,
    /// Lowest and highest y, and half the length shown.
    low: f64,
    high: f64,
    half: f64,
    /// Plane between the two halves of a double motor; what lies beyond is drawn as this half's mirror image.
    mirror: Option<f64>,
}

impl Strip {
    fn new(ring: &MotorSpec, layout: DiscLayout, wide: f64) -> Strip {
        let [rs, _, _, far, back] = ring.radii().map(|r| r * 1e-3);
        let slice = ring.slice.unwrap_or(super::spec::Slice { copies: 1, ideal_yoke: false, ideal_rotor: false });
        let depth = ring.yoke_thickness * 1e-3;
        // ideal iron only stands for the other half
        let (top, bottom) = (if slice.ideal_yoke { far - depth } else { far }, if slice.ideal_rotor { rs - (ring.air_gap + ring.magnet_thickness) * 1e-3 } else { back });
        let (low, high, mirror) = match layout {
            DiscLayout::Single => (bottom, top, None),
            DiscLayout::DoubleRotor => (bottom, 2.0 * top - bottom, Some(top)),
            DiscLayout::DoubleStator => (2.0 * bottom - top, top, Some(bottom)),
        };
        // two pole pairs, or more to fill the picture
        let length = (8.0 * PI * rs / ring.poles as f64).max(wide * (high - low));
        Strip { radius: rs, low, high, half: length / 2.0, mirror }
    }
}

/// Part numbers of magnets start here, above those of the coils.
const MAGNETS: u32 = 1 << 24;
const PHASES: [[u8; 3]; 3] = [[214, 96, 77], [90, 160, 90], [80, 120, 200]];

/// `field`: result and rotor position (index into its fields); `legend` keeps room on the left for its colour scale.
pub fn draw(spec: &MotorSpec, mesh: &MotorMesh, field: Option<(&MotorResult, usize)>, legend: bool, w: usize, h: usize, dark: bool) -> Picture {
    const SS: usize = 2;
    let (bw, bh) = (w * SS, h * SS);
    let ring_spec = (spec.flux == Flux::Axial).then(|| spec.ring(spec.slices / 2).1);
    let outer = spec.stator_yoke_diameter.max(spec.rotor_yoke_diameter) * 0.5e-3;
    let left = if legend && field.is_some() { SS as f64 * if w >= 900 { 125.0 } else { 80.0 } } else { 0.0 };
    let strip = ring_spec.as_ref().map(|r| Strip::new(r, spec.disc_layout, (bw as f64 - left) / bh as f64));
    let zoom = match &strip {
        Some(s) => 0.96 * ((bw as f64 - left) / (2.0 * s.half)).min(bh as f64 / (s.high - s.low)),
        None => 0.48 * (bw as f64 - left).min(bh as f64) / outer,
    };
    let middle = (bw as f64 + left) / 2.0;
    // a point of the mesh turned by an angle, on the picture; `other`: in the mirrored half
    let at = |p: [f64; 2], turn: f64, other: bool| match &strip {
        Some(s) => {
            let y = p[0].hypot(p[1]);
            let y = match s.mirror {
                Some(m) if other => 2.0 * m - y,
                _ => y,
            };
            [middle + (p[1].atan2(p[0]) + turn) * s.radius * zoom, bh as f64 / 2.0 - (y - 0.5 * (s.low + s.high)) * zoom]
        }
        None => {
            let (sin, cos) = turn.sin_cos();
            [middle + (p[0] * cos - p[1] * sin) * zoom, bh as f64 / 2.0 - (p[0] * sin + p[1] * cos) * zoom]
        }
    };
    let halves: &[bool] = if strip.as_ref().is_some_and(|s| s.mirror.is_some()) { &[false, true] } else { &[false] };
    // the part of the picture that may be filled
    let edges = strip.as_ref().map_or((0.0, bw as f64), |s| ((middle - s.half * zoom).max(left), (middle + s.half * zoom).min(bw as f64)));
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
        let (x0, x1) = (x0.max(edges.0.round() as usize), x1.min(edges.1.round() as usize));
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
    let mut strong: Vec<(f64, f64)> = vec![];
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
    let winding = ring_spec.as_ref().unwrap_or(spec).winding().ok();
    let phase = |slot: usize, h: usize| winding.as_ref().map_or(0, |w| w.sides[slot][h].phase as usize);
    for t in 0..mesh.tris.len() {
        let (b, a) = nodal(t);
        let c = mesh.corners(t);
        // beyond the plane between the halves is only the iron that stands for the other one
        if let Some(Strip { mirror: Some(m), .. }) = &strip {
            let y = c[..3].iter().map(|p| p[0].hypot(p[1])).sum::<f64>() / 3.0;
            if (y > *m) == (spec.disc_layout == DiscLayout::DoubleRotor) {
                continue;
            }
        }
        if f.is_some() {
            strong.push((b[0].max(b[1]).max(b[2]), mesh.area(t)));
        }
        let moved = if t >= mesh.stator_tris { turn } else { 0.0 };
        // a strip shows the parts of the ring around angle 0
        let turns = match &strip {
            Some(s) => {
                let reach = s.half / s.radius;
                (((-reach - moved) / step).floor() as i64 - 1)..(((reach - moved) / step).ceil() as i64 + 1)
            }
            None => 0..mesh.repeats as i64,
        };
        for (turn_nr, &other) in turns.flat_map(|r| halves.iter().map(move |o| (r, o))) {
            let r = turn_nr.rem_euclid(mesh.repeats as i64) as usize;
            let ang = step * turn_nr as f64 + moved;
            let q = c.map(|p| at(p, ang, other));
            let sign = if mesh.antiperiodic && r % 2 == 1 { -1.0 } else { 1.0 };
            // magnets that the flux goes straight through on its way to the other half show it their other pole
            let flip = (other && spec.yokeless()) as u32;
            let id = match mesh.region[t] {
                Region::Air => 1,
                Region::StatorSteel => 2,
                Region::RotorSteel => 3,
                Region::Coil { slot, h } => 100 + 2 * (slot as u32 + (r * mesh.slots) as u32) + h as u32,
                Region::Magnet { pole } => MAGNETS + flip + pole as u32 + (r * mesh.poles) as u32,
            };
            for n in [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]] {
                fill(n.map(|i| q[i]), id, n.map(|i| b[i]), n.map(|i| sign * a[i]));
            }
        }
    }
    // the thin ring between the two halves of the air gap
    let n = 2 * mesh.divisions;
    let l = mesh.ring_stator.len();
    let ring = |k: i64, stator: bool| {
        let (list, back) = if stator { (&mesh.ring_stator, 0) } else { (&mesh.ring_rotor, 2 * f.map_or(0, |f| f.shift)) };
        let j = k - back as i64;
        let sign = if mesh.antiperiodic && j.div_euclid(l as i64) % 2 != 0 { -1.0 } else { 1.0 };
        f.map_or(0.0, |f| sign * f.a[list[j.rem_euclid(l as i64) as usize] as usize])
    };
    let all = match &strip {
        Some(s) => {
            let reach = (s.half / s.radius * mesh.divisions as f64 / PI).ceil() as i64 + 1;
            -reach..reach
        }
        None => 0..n as i64,
    };
    for (k, &other) in all.flat_map(|k| halves.iter().map(move |o| (k, o))) {
        let g = |r: f64, k: i64| at([r, 0.0], k as f64 * PI / mesh.divisions as f64, other);
        let [r1, r2] = mesh.ring_radii;
        let a = [ring(k, false), ring(k + 1, false), ring(k + 1, true), ring(k, true)];
        let (dr, dt) = ((a[3] - a[0]) / (r2 - r1), 0.5 * (a[1] - a[0] + a[2] - a[3]) / (0.5 * (r1 + r2) * PI / mesh.divisions as f64));
        let b = [dr.hypot(dt); 3];
        let p = [g(r1, k), g(r1, k + 1), g(r2, k + 1), g(r2, k)];
        for q in [[0, 1, 2], [0, 2, 3]] {
            fill(q.map(|i| p[i]), 1, b, q.map(|i| a[i]));
        }
    }
    strong.sort_by(|a, b| a.0.total_cmp(&b.0));
    // a round number that almost all of the section stays below
    let mut left_over = 0.01 * strong.iter().map(|x| x.1).sum::<f64>();
    let high = strong.iter().rev().find(|x| {
        left_over -= x.1;
        left_over <= 0.0
    });
    let top = high.map(|x| ((x.0 * 5.0).ceil() / 5.0).max(0.2));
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
                (id, _) if id >= MAGNETS => if id % 2 == 0 { [196, 72, 72] } else { [70, 98, 178] },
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
