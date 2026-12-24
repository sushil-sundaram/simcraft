//! Magnetisation of steel: field strength as a smooth function of flux density.

use crate::fields::MU0;
use crate::material::Material;
use anyhow::{Result, bail};

/// H(B), rising everywhere, for the whole stack (steel sheets and the insulation between them).
#[derive(Clone, Debug)]
pub struct Steel {
    /// B [T], H [A/m] and dH/dB at the points.
    pts: Vec<[f64; 3]>,
    pub linear: bool,
    pub stacking: f64,
}

impl Steel {
    pub fn new(m: &Material, stacking: f64) -> Result<Steel> {
        if m.bh_curve.is_empty() {
            let nu = 1.0 / (MU0 * m.relative_permeability.max(1.0));
            let nu = 1.0 / (stacking / nu + (1.0 - stacking) * MU0);
            return Ok(Steel { pts: vec![[0.0, 0.0, nu], [1.0, nu, nu]], linear: true, stacking });
        }
        let mut b_h = vec![[0.0, 0.0]];
        for [h, b] in &m.bh_curve {
            let l = b_h[b_h.len() - 1];
            if *h == 0.0 && *b == 0.0 {
                continue;
            }
            if !(*b > l[0] && *h > l[1] && h.is_finite() && b.is_finite()) {
                bail!("material '{}': both columns of bh_curve must rise", m.name);
            }
            b_h.push([*b, *h]);
        }
        let sheet = Steel { pts: monotone(&b_h), linear: false, stacking: 1.0 };
        // the same H in steel and insulation: B of the stack is their mean
        let top = b_h[b_h.len() - 1][0];
        let n = 240;
        let stack: Vec<[f64; 2]> = (0..=n).map(|i| {
            let b = top * i as f64 / n as f64;
            let h = sheet.h(b).0;
            [stacking * b + (1.0 - stacking) * MU0 * h, h]
        }).collect();
        Ok(Steel { pts: monotone(&stack), linear: false, stacking })
    }

    /// H and dH/dB at a flux density ≥ 0.
    pub fn h(&self, b: f64) -> (f64, f64) {
        let last = self.pts[self.pts.len() - 1];
        if self.linear {
            return (b * last[2], last[2]);
        }
        if b >= last[0] {
            // saturated: like air, joined without a step
            let s = 1.0 / MU0;
            return (last[1] + (b - last[0]) * s, s);
        }
        let i = self.pts.partition_point(|p| p[0] <= b).max(1);
        let (p, q) = (self.pts[i - 1], self.pts[i]);
        let (l, t) = (q[0] - p[0], (b - p[0]) / (q[0] - p[0]));
        let (t2, t3) = (t * t, t * t * t);
        let h = p[1] * (2.0 * t3 - 3.0 * t2 + 1.0) + p[2] * l * (t3 - 2.0 * t2 + t) + q[1] * (3.0 * t2 - 2.0 * t3) + q[2] * l * (t3 - t2);
        let d = (p[1] - q[1]) / l * (6.0 * t2 - 6.0 * t) + p[2] * (3.0 * t2 - 4.0 * t + 1.0) + q[2] * (3.0 * t2 - 2.0 * t);
        (h, d)
    }
    /// Reluctivity ν = H/B and dν/d(B²).
    pub fn nu(&self, b2: f64) -> (f64, f64) {
        if self.linear {
            return (self.pts[0][2], 0.0);
        }
        let b = b2.sqrt();
        if b < 1e-6 {
            return (self.pts[0][2], 0.0);
        }
        let (h, d) = self.h(b);
        (h / b, (d - h / b) / (2.0 * b2))
    }
    /// Flux density in the sheets when the stack carries b.
    pub fn in_sheet(&self, b: f64) -> f64 {
        (b - (1.0 - self.stacking) * MU0 * self.h(b).0) / self.stacking
    }
}

/// Slopes of a monotone cubic through the points (Fritsch–Butland).
fn monotone(p: &[[f64; 2]]) -> Vec<[f64; 3]> {
    let n = p.len();
    let s: Vec<f64> = p.windows(2).map(|w| (w[1][1] - w[0][1]) / (w[1][0] - w[0][0])).collect();
    (0..n).map(|i| {
        let d = match i {
            0 => s[0],
            i if i == n - 1 => s[n - 2],
            i => {
                let (a, b) = (p[i][0] - p[i - 1][0], p[i + 1][0] - p[i][0]);
                let (w1, w2) = (2.0 * b + a, b + 2.0 * a);
                (w1 + w2) / (w1 / s[i - 1] + w2 / s[i])
            }
        };
        [p[i][0], p[i][1], d]
    }).collect()
}
