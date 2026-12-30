//! A fast signal on its way from one chip to another: a chain of lines, vias, pads and branches with losses, a driver at
//! one end and a receiver at the other, and the eye diagram that comes out.
//!
//! * Each piece is a two-port worked out frequency by frequency. A line has the resistance of the skin on rough copper and
//!   the loss of its insulation, both with the change of speed that belongs to them; branches hang on the way as what they
//!   are at their beginning.
//! * The two halves of a pair are worked out by themselves, each against the middle between them, and subtracted at the end:
//!   that shows a difference in length too.
//! * One bit alone gives the answer of the way to any pattern. The eye is that of the worst pattern: every other bit in
//!   turn takes away what it can ("peak distortion").

use super::supply::C;
use std::f64::consts::{PI, TAU};

pub const MU0: f64 = 1.256_637_062_12e-6;
pub const EPS0: f64 = 8.854_187_812_8e-12;
/// Resistivity of copper at 40 °C [Ω·m].
const RHO: f64 = 1.86e-8;
/// Roughness of the copper on the side of the insulation [m].
const ROUGH: f64 = 1.5e-6;
/// Permittivity and loss are given at this frequency [Hz].
const KNOWN_AT: f64 = 1e9;
/// Fewest samples in one bit.
const PHASES: usize = 64;

/// One metre of a line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line {
    pub l: f64,
    pub c: f64,
    /// Resistance of the skin in squares per metre, and with direct current [Ω/m].
    pub skin: f64,
    pub dc: f64,
    /// Loss tangent, for the share of the field that is in the insulation.
    pub tan: f64,
}
impl Line {
    pub fn z(&self) -> f64 {
        (self.l / self.c).sqrt()
    }
    /// Delay [s/m].
    pub fn slow(&self) -> f64 {
        (self.l * self.c).sqrt()
    }
    pub fn bare(z: f64, slow: f64) -> Line {
        Line { l: z * slow, c: slow / z, skin: 0.0, dc: 0.0, tan: 0.0 }
    }
    /// Series impedance and shunt admittance of a metre.
    fn per_metre(&self, f: f64) -> (C, C) {
        let w = TAU * f;
        let depth = (RHO / (PI * f * MU0)).sqrt();
        let r = RHO / depth * self.skin;
        let high = C(r, r) * rough(depth);
        // that at high frequency, the resistance of the whole copper at low
        let skin = root(C(self.dc * self.dc, 0.0) + high * high);
        // a constant loss goes with a permittivity that falls slowly (Djordjević and Sarkar)
        let c = self.c * (1.0 - 2.0 / PI * self.tan * (f / KNOWN_AT).ln());
        (C(skin.0, skin.1 + w * self.l), C(w * self.c * self.tan, w * c))
    }
}

/// What rough copper adds: up to twice the way, half of it where the current is as deep as Hammerstad's formula has it. In
/// the form of Huray's model that Bracken gave a phase, without which an answer would come before its cause.
fn rough(depth: f64) -> C {
    let u = depth / (2.0 * 1.61 * ROUGH);
    C(1.0, 0.0) + C(1.0 + u, -u).inv()
}
pub fn root(z: C) -> C {
    let r = z.abs();
    C((0.5 * (r + z.0)).max(0.0).sqrt(), (0.5 * (r - z.0)).max(0.0).sqrt().copysign(z.1))
}
fn exp(z: C) -> C {
    C(z.0.exp() * z.1.cos(), z.0.exp() * z.1.sin())
}

/// What a piece of the way belongs to: to see what it costs, it is left out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Of {
    Track,
    Via,
    /// Pads, parts and branches.
    Extra,
}
#[derive(Debug, Clone, PartialEq)]
pub enum Part {
    /// Line and its length [m].
    Run(Of, Line, f64),
    /// In the way: resistance and inductance.
    Series(f64, f64),
    /// To ground: conductance and capacitance.
    Shunt(f64, f64),
    /// A branch with an open end.
    Branch(Of, Vec<Part>),
}

/// What the way would be without some of its faults.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Without {
    pub losses: bool,
    /// Vias, extras and the tracks' own impedance: as if they were not there, or fitted.
    pub vias: bool,
    pub extras: bool,
    pub mismatch: bool,
    pub skew: bool,
}

type Abcd = [C; 4];
const ONE: C = C(1.0, 0.0);
const NIL: C = C(0.0, 0.0);
fn then(a: &Abcd, b: &Abcd) -> Abcd {
    [a[0] * b[0] + a[1] * b[2], a[0] * b[1] + a[1] * b[3], a[2] * b[0] + a[3] * b[2], a[2] * b[1] + a[3] * b[3]]
}
fn shunt(y: C) -> Abcd {
    [ONE, NIL, y, ONE]
}

/// `fit`: impedance of a line without faults.
fn chain(parts: &[Part], f: f64, off: Without, fit: f64) -> Abcd {
    let w = TAU * f;
    let mut all = [ONE, NIL, NIL, ONE];
    for p in parts {
        let m = match p {
            Part::Run(of, line, long) => {
                let mut line = *line;
                if *of == Of::Via && off.vias || *of != Of::Via && off.mismatch {
                    line = Line { l: fit * line.slow(), c: line.slow() / fit, ..line };
                }
                if off.losses {
                    (line.skin, line.dc, line.tan) = (0.0, 0.0, 0.0);
                }
                let (z, y) = line.per_metre(f);
                let (g, zc) = (root(z * y), root(z * y.inv()));
                let (up, down) = (exp(g * C(*long, 0.0)), exp(g * C(-long, 0.0)));
                let (ch, sh) = ((up + down) * C(0.5, 0.0), (up - down) * C(0.5, 0.0));
                [ch, sh * zc, sh * zc.inv(), ch]
            }
            Part::Series(r, l) => [ONE, C(*r, w * l), NIL, ONE],
            Part::Shunt(g, c) => shunt(C(*g, if off.extras { 0.0 } else { w * c })),
            Part::Branch(of, parts) => {
                if match of { Of::Via => off.vias, _ => off.extras } {
                    continue;
                }
                let m = chain(parts, f, off, fit);
                shunt(m[2] * m[0].inv())
            }
        };
        all = then(&all, &m);
    }
    all
}

/// Time that a signal takes through the parts [s].
pub fn delay(parts: &[Part]) -> f64 {
    parts.iter().map(|p| if let Part::Run(_, l, long) = p { l.slow() * long } else { 0.0 }).sum()
}

/// Both ends, for one half of a pair or a single track.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ends {
    /// Resistance and capacitance of the driver.
    pub source: (f64, f64),
    /// Resistance (None: open) and capacitance of the receiver.
    pub load: (Option<f64>, f64),
}

/// Voltage at the receiver for 1 V behind the driver's resistance.
pub fn transfer(parts: &[Part], ends: &Ends, f: f64, off: Without, fit: f64) -> C {
    let w = TAU * f;
    let m = then(&then(&[ONE, C(ends.source.0, 0.0), NIL, ONE], &shunt(C(0.0, w * ends.source.1))), &chain(parts, f, off, fit));
    (m[0] + m[1] * C(ends.load.0.map_or(0.0, |r| 1.0 / r), w * ends.load.1)).inv()
}

/// What is sent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drive {
    /// Swing of one track at the receiver when all is well [V].
    pub volts: f64,
    /// Bits per second; a clock changes at each of them.
    pub rate: f64,
    pub clock: bool,
    /// Edge from 10 to 90 % [s].
    pub rise: f64,
}

/// The answer to one bit: from it, any pattern.
#[derive(Debug, Clone)]
pub struct Pulse {
    /// Voltage, `phases` samples in each bit.
    pub v: Vec<f64>,
    pub phases: usize,
    pub clock: bool,
}

/// In place; the length is a power of two. e^{+jωt}, not scaled.
fn fourier(a: &mut [C]) {
    let n = a.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            a.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let turn: Vec<C> = (0..len / 2).map(|k| TAU * k as f64 / len as f64).map(|x| C(x.cos(), x.sin())).collect();
        for part in a.chunks_mut(len) {
            let (p, q) = part.split_at_mut(len / 2);
            for ((x, y), t) in p.iter_mut().zip(q).zip(&turn) {
                let u = *y * *t;
                (*x, *y) = (*x + u, *x - u);
            }
        }
        len *= 2;
    }
}

/// `halves`: the way of each half of a pair, or the one of a single track.
pub fn pulse(halves: &[Vec<Part>], ends: &Ends, drive: &Drive, off: Without, fit: f64) -> Pulse {
    let bit = 1.0 / drive.rate;
    let top = 2.0 / drive.rise;
    let phases = ((2.2 * top * bit).ceil() as usize).next_power_of_two().clamp(PHASES, 4096);
    let slow = halves.iter().map(|h| delay(h)).fold(0.0, f64::max);
    let rc = ends.source.0.min(1e3) * (ends.source.1 + ends.load.1);
    // long enough for all echoes to die
    let bits = (((40.0 * slow + 10.0 * drive.rise + 20.0 * rc) * drive.rate).ceil() as usize).next_power_of_two().clamp(16, 2048);
    let (n, period) = (bits * phases, bits as f64 * bit);
    // what the ends alone make of the swing
    let level = drive.volts * ends.load.0.map_or(1.0, |r| (r + ends.source.0) / r);
    let sigma = drive.rise / 2.563;
    let mut a = vec![NIL; n];
    for k in 0..n / 2 {
        let f = k as f64 / period;
        if f > top {
            break;
        }
        let x = PI * f * bit;
        let shape = level * bit / period * if k == 0 { 1.0 } else { x.sin() / x } * (-2.0 * (PI * f * sigma).powi(2)).exp();
        let mut h = NIL;
        for p in halves {
            let one = transfer(p, ends, f.max(1e3), off, fit);
            // without the difference in length: all arrive with the slowest
            let late = if off.skew { slow - delay(p) } else { 0.0 };
            h = h + one * C((TAU * f * late).cos(), -(TAU * f * late).sin());
        }
        // both halves of a pair swing: twice the voltage between them; a level is half a swing from the middle
        a[k] = h * C((-x).cos(), (-x).sin()) * C(shape * if k == 0 { 0.5 } else { 1.0 }, 0.0);
    }
    fourier(&mut a);
    Pulse { v: a.into_iter().map(|c| c.0).collect(), phases, clock: drive.clock }
}

/// The eye of the worst pattern.
#[derive(Debug, Clone, PartialEq)]
pub struct Eye {
    /// Least voltage of a 1 above the middle, through one bit, phase by phase; less than 0: closed there. The middle of the
    /// opening lies in the middle of the list.
    pub inner: Vec<f64>,
    /// Height in the middle [V], 1 to 0, and width as a share of the bit.
    pub height: f64,
    pub width: f64,
    /// Sample of the pulse that is the middle of the opening.
    pub at: usize,
}

/// What the neighbours add, on each side [V].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Noise {
    /// Of those that switch when they like.
    pub always: f64,
    /// Of those on the same bus, which switch together with this signal, and how long after that, as a share of the bit.
    pub edges: f64,
    pub lasts: f64,
}

impl Pulse {
    /// `noise`: from the neighbours, on each side; `jitter`: of the driver, all in all, as a share of the bit.
    pub fn eye(&self, noise: Noise, jitter: f64) -> Eye {
        let (n, m) = (self.v.len(), self.phases);
        let bits = n / m;
        // sample t is the bit's own, those whole bits away are its neighbours'
        let mut open: Vec<f64> = (0..n).map(|t| {
            if self.clock {
                return (0..bits).map(|k| if k % 2 == 0 { 1.0 } else { -1.0 } * self.v[(t + k * m) % n]).sum();
            }
            2.0 * self.v[t] - (0..bits).map(|k| self.v[(t + k * m) % n].abs()).sum::<f64>()
        }).collect();
        let most = |v: &[f64]| (0..if self.clock { m } else { n }).max_by(|a, b| v[*a].total_cmp(&v[*b])).unwrap_or(0);
        if self.clock {
            // every bit looks alike: take the first, whichever way it goes
            let k = (0..m).max_by(|a, b| open[*a].abs().total_cmp(&open[*b].abs())).unwrap_or(0);
            if open[k] < 0.0 {
                open.iter_mut().for_each(|v| *v = -*v);
            }
        }
        open.iter_mut().for_each(|v| *v -= noise.always);
        if noise.edges > 0.0 {
            // from where the signal itself changes
            let from = (0..m).map(|i| (most(&open) + n - i) % n).position(|t| open[t] <= 0.0).unwrap_or(m / 2);
            let from = most(&open) + n - from;
            for i in 0..((noise.lasts * m as f64).ceil() as usize).min(m) {
                open[(from + i) % n] -= noise.edges;
                if self.clock {
                    (1..bits).for_each(|k| open[(from + i + k * m) % n] -= noise.edges);
                }
            }
        }
        let best = most(&open);
        let ok = |t: usize| open[t % n] > 0.0;
        let (mut left, mut right) = (0, 0);
        if ok(best) {
            while left < m && ok(best + n - left - 1) {
                left += 1;
            }
            while right + left < m && ok(best + right + 1) {
                right += 1;
            }
        }
        let at = (best + n + (right - left.min(right)) / 2 - (left - right.min(left)) / 2) % n;
        // jitter shifts the whole picture: the opening is what all shifts leave
        let j = (0.5 * jitter * m as f64).round() as usize;
        let inner: Vec<f64> = (0..m).map(|i| at + n + i - m / 2).map(|t| [t - j, t, t + j].iter().map(|t| open[t % n]).fold(f64::INFINITY, f64::min)).collect();
        let wide = if ok(best) { ((left + right + 1) as f64 / m as f64).min(1.0) - jitter } else { 0.0 };
        Eye { height: 2.0 * inner[m / 2], width: wide.max(0.0), inner, at }
    }
    /// Highest voltage of any pattern, above the middle.
    pub fn peak(&self) -> f64 {
        let (n, m) = (self.v.len(), self.phases);
        (0..m).map(|t| (0..n / m).map(|k| self.v[t + k * m]).map(|v| if self.clock { v } else { v.abs() }).enumerate().map(|(k, v)| if self.clock && k % 2 == 1 { -v } else { v }).sum::<f64>().abs()).fold(0.0, f64::max)
    }
    /// The voltage of a pattern of 127 bits that holds every run of seven, from half a bit before to half a bit behind the
    /// bit whose middle is `at`.
    pub fn traces(&self, at: usize) -> Vec<Vec<f64>> {
        let (n, m) = (self.v.len(), self.phases);
        let mut state = 0x7fu32;
        let list: Vec<f64> = (0..127).map(|i| {
            if self.clock {
                return if i % 2 == 0 { 1.0 } else { -1.0 };
            }
            let b = (state >> 6 ^ state >> 5) & 1;
            state = (state << 1 | b) & 0x7f;
            if b == 1 { 1.0 } else { -1.0 }
        }).collect();
        let count = if self.clock { 2 } else { list.len() };
        (0..count).map(|i| {
            (0..=2 * m).map(|p| {
                let t = at + n + p - m;
                (0..n / m).map(|k| {
                    // what the bit sent k bits before still does
                    let j = (i as i64 - k as i64).rem_euclid(if self.clock { 2 } else { 127 }) as usize;
                    list[j] * self.v[(t + k * m) % n]
                }).sum()
            }).collect()
        }).collect()
    }
}

/// What is left of a wave through the parts, between ends of the impedance `z`, against ends joined directly [dB].
pub fn lost(halves: &[Vec<Part>], f: f64, z: f64) -> f64 {
    let ends = Ends { source: (z, 0.0), load: (Some(z), 0.0) };
    let sum = halves.iter().fold(NIL, |s, h| s + transfer(h, &ends, f, Without::default(), z));
    -20.0 * (2.0 * sum.abs() / halves.len() as f64).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    const Z50: Ends = Ends { source: (50.0, 0.0), load: (Some(50.0), 0.0) };
    fn near(what: &str, got: f64, want: f64, tol: f64) {
        println!("{what}: {got:.5}, reference {want:.5}");
        assert!((got - want).abs() <= tol, "{what}: {got} instead of {want}");
    }
    fn drive(rate: f64, rise: f64) -> Drive {
        Drive { volts: 1.0, rate, clock: false, rise }
    }

    /// A fitted line without losses passes all; its eye is as wide as the bit but for the edges.
    #[test]
    fn a_perfect_line_has_a_perfect_eye() {
        let way = vec![Part::Run(Of::Track, Line::bare(50.0, 6e-9), 0.1)];
        let e = pulse(std::slice::from_ref(&way), &Z50, &drive(1e9, 1e-10), Without::default(), 50.0).eye(Noise::default(), 0.0);
        near("height [V]", e.height, 1.0, 1e-3);
        near("peak [V]", pulse(std::slice::from_ref(&way), &Z50, &drive(1e9, 1e-10), Without::default(), 50.0).peak(), 0.5, 1e-3);
        near("width", e.width, 1.0, 0.03);
        let e = pulse(&[way.clone(), way.clone()], &Z50, &drive(1e9, 1e-10), Without::default(), 50.0).eye(Noise { always: 0.05, ..Noise::default() }, 0.2);
        near("pair with noise and jitter [V]", e.height, 2.0 - 0.1, 2e-3);
        near("its width", e.width, 0.8, 0.04);
        // halves that arrive half a bit apart: the opening is as wide as the overlap of both
        let late = vec![Part::Run(Of::Track, Line::bare(50.0, 6e-9), 0.1 + 0.25 / 6.0)];
        let e = pulse(&[way.clone(), late.clone()], &Z50, &drive(1e9, 1e-10), Without::default(), 50.0).eye(Noise::default(), 0.0);
        near("a quarter bit of skew", e.inner.iter().filter(|v| **v > 0.9).count() as f64 / e.inner.len() as f64, 0.66, 0.05);
        let e = pulse(&[way, late], &Z50, &drive(1e9, 1e-10), Without { skew: true, ..Default::default() }, 50.0).eye(Noise::default(), 0.0);
        near("and without it", e.height, 2.0, 2e-3);
    }

    /// Echoes on a line that fits neither end, counted by hand.
    #[test]
    fn echoes_are_those_of_the_lattice() {
        let (z, t) = (80.0, 0.3e-9);
        let ends = Ends { source: (30.0, 0.0), load: (Some(200.0), 0.0) };
        let d = drive(1e9, 4e-11);
        let p = pulse(&[vec![Part::Run(Of::Track, Line::bare(z, t), 1.0)]], &ends, &d, Without::default(), 50.0);
        let level = 0.5 * 230.0 / 200.0;
        let (a, rs, rl) = (z / (z + 30.0), (30.0 - z) / (30.0 + z), (200.0 - z) / (200.0 + z));
        for at in [0.5, 1.1, 1.45, 1.7, 2.05] {
            // the k-th echo arrives after 2k + 1 passes
            let want: f64 = (0..60).filter(|k| { let s = at - (2 * k + 1) as f64 * 0.3; s > 0.0 && s < 1.0 }).map(|k| level * a * (1.0 + rl) * (rs * rl).powi(k)).sum();
            near(&format!("after {at} ns"), p.v[(at * p.phases as f64) as usize], want, 0.004);
        }
    }

    /// A long line loses what its attenuation says, and the eye of the worst pattern lies inside that of any other.
    #[test]
    fn losses_and_the_worst_pattern() {
        let line = Line { l: 50.0 * 6e-9, c: 6e-9 / 50.0, skin: 8000.0, dc: 5.0, tan: 0.02 };
        let f = 2.5e9;
        let depth = (RHO / (PI * f * MU0)).sqrt();
        let want = 8.685_889_6 * 0.3 * (RHO / depth * 8000.0 * (C(1.0, 1.0) * rough(depth)).0 / 100.0 + PI * f * 0.02 * 6e-9);
        let way = [vec![Part::Run(Of::Track, line, 0.3)]];
        for d in [0.3e-6, 1.3e-6, 5e-6, 2e-5] {
            near("rough copper against Hammerstad", (C(1.0, 1.0) * rough(d)).0, 1.0 + 2.0 / PI * (1.4 * (ROUGH / d).powi(2)).atan(), 0.15);
        }
        near("0.3 m at 2.5 GHz [dB]", lost(&way, f, 50.0), want, 0.02 * want);
        let p = pulse(&way, &Z50, &drive(5e9, 5e-11), Without::default(), 50.0);
        let e = p.eye(Noise::default(), 0.0);
        let mid = p.phases;
        let least = p.traces(e.at).iter().map(|t| t[mid].abs()).fold(f64::INFINITY, f64::min);
        println!("worst pattern {:.4} V, of 127 bits {:.4} V", e.height / 2.0, least);
        assert!(e.height / 2.0 <= least + 1e-6 && e.height / 2.0 > 0.8 * least, "{} {least}", e.height);
        // no answer before the wave can be there: loss and speed belong together
        let first = delay(&way[0]) * 5e9 - 0.5;
        let before = p.v[(first * p.phases as f64) as usize].abs();
        assert!(before < 0.005, "{before}");
    }

    /// An open branch swallows the frequency at which it is a quarter wave long.
    #[test]
    fn a_stub_has_its_notch() {
        let (stub, slow) = (6.84e-3, 6.15f64.sqrt() / 299_792_458.0);
        let line = |z| Line::bare(z, slow);
        let way = [vec![Part::Run(Of::Track, line(50.0), 0.02), Part::Branch(Of::Via, vec![Part::Run(Of::Via, line(33.0), stub)]), Part::Run(Of::Track, line(50.0), 0.02)]];
        let notch = (10..100).map(|k| k as f64 * 1e8).max_by(|a, b| lost(&way, *a, 50.0).total_cmp(&lost(&way, *b, 50.0))).unwrap();
        near("notch [GHz]", notch / 1e9, 0.25 / (stub * slow) / 1e9, 0.05);
    }

    /// ngspice 42 on the same circuit: chip, line, open branch, pad, resistor, line, receiver. [ps], [V] for a pulse of 1 V.
    #[test]
    fn a_link_is_that_of_ngspice() {
        let way = [vec![
            Part::Run(Of::Track, Line::bare(50.0, 6e-9), 0.05),
            Part::Branch(Of::Via, vec![Part::Run(Of::Via, Line::bare(35.0, 8e-9), 5e-3)]),
            Part::Shunt(0.0, 1e-12),
            Part::Series(5.0, 0.0),
            Part::Run(Of::Track, Line::bare(62.0, 5e-9), 0.04),
        ]];
        let ends = Ends { source: (50.0, 0.5e-12), load: (Some(50.0), 0.5e-12) };
        let p = pulse(&way, &ends, &drive(5e9, 6e-11), Without::default(), 50.0);
        for (ps, volt) in [(500, 0.02452), (550, 0.16207), (600, 0.28110), (650, 0.40968), (700, 0.42159), (750, 0.29023), (800, 0.19548), (850, 0.05567), (900, 0.03636), (950, 0.04874), (1000, 0.01506), (1050, 0.02463), (1100, -0.00335), (1150, -0.01113)] {
            let at = ps as f64 / 200.0 * p.phases as f64;
            let (k, t) = (at as usize, at.fract());
            near(&format!("after {ps} ps"), p.v[k] * (1.0 - t) + p.v[k + 1] * t, volt, 0.002);
        }
    }
}
