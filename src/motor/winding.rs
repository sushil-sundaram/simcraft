//! Which phase each coil belongs to (star of slots) and how much of the section repeats.

use anyhow::{Result, bail};

pub fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 { a } else { gcd(b, a % b) }
}
pub fn lcm(a: u32, b: u32) -> u32 {
    a / gcd(a, b) * b
}

/// One side of a coil in a slot: phase 0..3 and the direction of its current (+1 = out of the page).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoilSide {
    pub phase: u8,
    pub sign: i8,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Winding {
    /// For each slot the two halves, in the direction of increasing angle.
    pub sides: Vec<[CoilSide; 2]>,
    /// Winding factor of the first harmonic.
    pub factor: f64,
    pub coils_per_phase: u32,
}

fn balanced(slots: u32, poles: u32, layers: u32) -> bool {
    let coils = if layers == 1 { slots / 2 } else { slots };
    (layers == 2 || slots.is_multiple_of(2)) && coils > 0 && coils.is_multiple_of(3 * gcd(coils, poles / 2))
}

pub fn layout(slots: u32, poles: u32, span: u32, layers: u32) -> Result<Winding> {
    if poles < 2 || !poles.is_multiple_of(2) {
        bail!("poles must be an even number of at least 2");
    }
    if !(1..=2).contains(&layers) {
        bail!("layers must be 1 or 2");
    }
    if slots < 3 {
        bail!("slots must be at least 3");
    }
    if span == 0 || span >= slots {
        bail!("coil_span must be from 1 to slots - 1");
    }
    if !balanced(slots, poles, layers) {
        let near: Vec<String> = (1..slots).rev().find(|&s| s >= 3 && balanced(s, poles, layers)).into_iter().chain((slots + 1..slots * 2 + 12).find(|&s| balanced(s, poles, layers))).map(|s| s.to_string()).collect();
        bail!("{slots} slots with {poles} poles cannot be wound as three equal phases ({layers} layer{}); possible slots: {}", if layers == 1 { "" } else { "s" }, near.join(" or "));
    }
    if layers == 1 && span.is_multiple_of(2) {
        bail!("with 1 layer coil_span must be odd, because every second slot starts a coil");
    }
    let (every, coils) = if layers == 1 { (2, slots / 2) } else { (1, slots) };
    let none = CoilSide { phase: 0, sign: 0 };
    let mut sides = vec![[none; 2]; slots as usize];
    let (mut re, mut im, mut count) = (0.0, 0.0, 0);
    for k in 0..coils {
        // electrical angle of the coil in units of a full turn / coils
        let a = (poles / 2 * k) % coils;
        let (phase, sign) = [(0u8, 1i8), (2, -1), (1, 1), (0, -1), (2, 1), (1, -1)][(6 * a / coils) as usize];
        let (s, e) = ((every * k) as usize, ((every * k + span) % slots) as usize);
        let (go, back) = (CoilSide { phase, sign }, CoilSide { phase, sign: -sign });
        if layers == 1 {
            sides[s] = [go; 2];
            sides[e] = [back; 2];
        } else {
            sides[s][1] = go;
            sides[e][0] = back;
        }
        if phase == 0 {
            let x = 2.0 * std::f64::consts::PI * a as f64 / coils as f64;
            re += sign as f64 * x.cos();
            im += sign as f64 * x.sin();
            count += 1;
        }
    }
    let pitch = (std::f64::consts::PI * (poles / 2 * span) as f64 / slots as f64).sin().abs();
    let factor = f64::hypot(re, im) / count as f64 * pitch;
    if factor < 0.1 {
        bail!("with coil_span {span} the coils of this motor cancel each other (winding factor {factor:.2}); change coil_span, slots or poles");
    }
    Ok(Winding { sides, factor, coils_per_phase: coils / 3 })
}

/// How often the section repeats, and whether the field changes sign from one part to the next.
pub fn sector(w: &Winding, slots: u32, poles: u32) -> (u32, bool) {
    let g = gcd(slots, poles);
    for t in (2..=g).rev().filter(|t| g.is_multiple_of(*t)) {
        let (n, anti) = ((slots / t) as usize, !(poles / t).is_multiple_of(2));
        let f = if anti { -1 } else { 1 };
        // an odd change of sign must also close after a full turn
        if anti && !t.is_multiple_of(2) {
            continue;
        }
        let same = |i: usize| (0..2).all(|h| {
            let (a, b) = (w.sides[i][h], w.sides[(i + n) % slots as usize][h]);
            a.phase == b.phase && a.sign * f == b.sign
        });
        if (0..slots as usize).all(same) {
            return (t, anti);
        }
    }
    (1, false)
}
