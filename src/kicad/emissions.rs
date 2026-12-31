//! Radiated emissions of a whole board: what its signals send out by themselves and through the cables on it, against the
//! limits, without ports or a field solve.
//!
//! * Each signal's spectrum: harmonics of a clock with finite edges, or for random data what a receiver 120 kHz wide sees.
//!   Voltage and current along the tracks are those of a line without losses.
//! * How much each stretch of track has to do with the outside comes from its cross-section (`section`): the width of bare
//!   plane that would catch as many field lines. Between planes it is nothing. It gives the moments that radiate directly,
//!   and the share of the current of the whole board that flows in the track.
//! * Signals between planes get out by their vias: those drive the space between the planes, whose edges radiate (`cavity`).
//! * That share, by reciprocity, is the voltage with which the track drives board and cable against each other as an antenna:
//!   the "imbalance difference" of Hubing and Su. Its antenna formulas are those of the Clemson University emission
//!   calculators (CVEL-13-045, CVEL-13-051): 37 Ω and the cable as long, and lying, as is worst.
//! * What a net is, how often it switches and what cables there are is estimated (`kinds`, `rates`) unless given.

use super::cavity::{Cavities, Pass};
use super::copper::BoardNets;
use super::power::{Picture, Spot, disc, is_chip, is_ground, letters, other_net};
use super::rates::{self, Cable, Rate};
use super::signals::{Cuts, Own as Known, stroke};
use super::cut::State;
use super::supply::{C, hertz};
use super::*;
use crate::fdtd::{cispr32_class_b_10m, fcc_class_b_3m};
use crate::fem::Progress;
use crate::render::{band_color, draw_legend, draw_line, draw_text};
use crate::results::float;
use rayon::prelude::*;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::{BinaryHeap, HashMap};
use std::f64::consts::{PI, TAU};

/// Band of the limits that is looked at [Hz], in steps of 3 %.
pub const FROM: f64 = 30e6;
pub const TO: f64 = 1e9;
const BANDS: usize = 120;
/// Bandwidth of the measuring receiver [Hz].
const RECEIVER: f64 = 120e3;
const LISTED: usize = 40;
const LONGER: f64 = 1100.0;
const LIGHT: f64 = 299_792_458.0;
const MU0: f64 = 1.256_637_062_12e-6;
const EPS0: f64 = 8.854_187_812_8e-12;
/// Source resistance of a logic output [Ω], capacitance of an input [F].
const DRIVER: f64 = 30.0;
const INPUT: f64 = 5e-12;
/// The halves of a pair are taken to differ by this share, and on a cable's twisted wires by this.
const UNEQUAL: f64 = 0.05;
const TWISTED: f64 = 0.01;
/// Duty cycle of a clock beside one half: what makes its even harmonics.
const DUTY: f64 = 0.02;
/// Least impedance of the antenna that cable and board are [Ω], and of the board alone.
const MONOPOLE: f64 = 37.0;
const DIPOLE: f64 = 73.0;
/// Distance of the way back that is taken where there is none [mm], and longest element [mm].
const NO_RETURN: f64 = 12.0;
const ELEMENT: f64 = 5.0;
/// 10 m against 3 m [dB].
const TEN: f64 = 10.457_575;

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OwnNet {
    /// Frequency of a clock [MHz], or bits of data [Mbit/s]; 0: it does not switch.
    #[serde(default)]
    pub mhz: Option<f64>,
    #[serde(default)]
    pub clock: Option<bool>,
    #[serde(default)]
    pub rise_ns: Option<f64>,
    #[serde(default)]
    pub volts: Option<f64>,
}
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OwnCable {
    #[serde(default)]
    pub attached: Option<bool>,
    #[serde(default)]
    pub length_m: Option<f64>,
    #[serde(default)]
    pub shielded: Option<bool>,
    #[serde(default)]
    pub ferrite_ohm: Option<f64>,
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
pub enum Class {
    A,
    #[default]
    B,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ask {
    #[serde(default)]
    pub nets: BTreeMap<String, OwnNet>,
    #[serde(default)]
    pub cables: BTreeMap<String, OwnCable>,
    /// Edge of ordinary logic.
    #[serde(default = "logic")]
    pub rise_ns: f64,
    #[serde(default)]
    pub class: Class,
    #[serde(default)]
    pub outer_gap_mm: Option<f64>,
}
fn logic() -> f64 {
    super::kinds::LOGIC
}
impl Default for Ask {
    fn default() -> Self {
        Ask { nets: BTreeMap::new(), cables: BTreeMap::new(), rise_ns: logic(), class: Class::B, outer_gap_mm: None }
    }
}

/// The stricter of the FCC's (part 15) and CISPR 32's limit, as a field at 3 m [dBµV/m].
pub fn limit(class: Class, f: f64) -> f64 {
    let mhz = f * 1e-6;
    let (fcc, cispr) = match class {
        Class::B => (fcc_class_b_3m(f), cispr32_class_b_10m(f).map(|v| v + TEN)),
        // 90, 150, 210 and 300 µV/m at 10 m
        Class::A => (TEN + if mhz < 88.0 { 39.1 } else if mhz < 216.0 { 43.5 } else if mhz < 960.0 { 46.4 } else { 49.5 }, Some(TEN + if mhz <= 230.0 { 40.0 } else { 47.0 })),
    };
    cispr.map_or(fcc, |c| c.min(fcc))
}

/// How a signal gets out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Way {
    /// Straight from the tracks.
    Track,
    /// The board as an antenna by itself.
    Board,
    /// Its vias drive the space between two planes, by the layers of those, and the planes' edges radiate.
    Planes(usize, usize),
    /// Board against a cable, by its number.
    Cable(usize),
    /// One cable against another.
    Between(usize, usize),
    /// The signal itself leaves on the cable.
    Out(usize),
    /// It couples onto a net (by its number) that leaves on the cable.
    Onto(usize, usize),
}

/// One line of a spectrum.
#[derive(Debug, Clone, Copy)]
pub struct Tone {
    pub f: f64,
    /// Field at 3 m [dBµV/m].
    pub e: f64,
    pub way: Way,
}

#[derive(Debug, Clone)]
pub struct Row {
    pub name: String,
    pub partner: Option<String>,
    pub what: String,
    pub rate: Rate,
    pub rise: f64,
    pub volts: f64,
    pub swing_from: String,
    /// Given by the user: rate, edge, swing.
    pub given: [bool; 3],
    /// Length of the tracks, and of those that see the outside [mm].
    pub length: f64,
    pub open: f64,
    /// Its spectrum.
    pub tones: Vec<Tone>,
    /// The tone nearest to the limit, or farthest over it, and its distance from the limit [dB], over: more than 0.
    pub worst: Tone,
    pub over: f64,
    /// Place that has most to do with it: position, layer.
    pub at: (P2, usize),
}

/// A piece of track on the map.
#[derive(Debug, Clone)]
pub struct Stretch {
    pub net: usize,
    pub layer: usize,
    pub a: P2,
    pub b: P2,
    pub w: f64,
}

pub struct Emissions {
    pub answer: Value,
    pub path: String,
    pub layers: Vec<String>,
    pub size: P2,
    pub class: Class,
    pub spots: Vec<Spot>,
    /// Row of each spot.
    pub spot_rows: Vec<usize>,
    /// Rows, the loudest against the limit first.
    pub rows: Vec<Row>,
    pub cables: Vec<Cable>,
    /// All nets together: frequency, field at 3 m [dBµV/m].
    pub total: Vec<(f64, f64)>,
    /// Most over the limit, all nets together and by each cable [dB].
    pub over: f64,
    pub cable_over: Vec<Option<f64>>,
    pub stretches: Vec<Stretch>,
    row_of: Vec<Option<usize>>,
    names: Vec<String>,
    w: usize,
    h: usize,
    res: f64,
    inside: Vec<bool>,
    metal: Vec<Vec<bool>>,
}

pub fn check(path: &str, ask: &Ask, prog: Progress) -> Result<Emissions> {
    prog.report(0.0, "reading the board")?;
    check_on(&BoardNets::load(path)?, ask, prog)
}

/// A short piece of track with what it has to do with the outside.
struct Element {
    /// Middle [mm], and the way along it, away from the driver [mm].
    at: P2,
    dr: P2,
    /// Distance from the driver along the tracks [mm].
    s: f64,
    /// Width of plane that sees as much of the outside [mm], and inductance [H/m].
    open: f64,
    l: f64,
    layer: usize,
}
/// A net as a line with a driver and what hangs on it.
struct Net {
    elements: Vec<Element>,
    /// Fills of the net on the outer layers: middle, area.
    fills: Vec<(P2, f64)>,
    z: f64,
    /// Delay [s/mm] and length [mm].
    slow: f64,
    long: f64,
    source: f64,
    /// Capacitance at the end [F]; None: matched.
    load: Option<f64>,
    /// Cables that it leaves on, unshielded: cable, distance from the driver.
    out: Vec<(usize, f64)>,
    /// Where its current passes between planes, how far from the driver, and the place.
    passes: Vec<(Pass, f64, P2)>,
}
impl Net {
    /// Voltage, its change per mm and current at a distance from the driver, for 1 V of the source.
    fn wave(&self, f: f64) -> impl Fn(f64) -> (C, C) {
        let w = TAU * f;
        let turn = |s: f64| C((w * self.slow * s).cos(), -(w * self.slow * s).sin());
        let back = match self.load {
            None => C(0.0, 0.0),
            Some(c) => {
                let l = C(0.0, w * c * self.z);
                // (ZL − Z)/(ZL + Z) with ZL = 1/jωC
                (C(1.0, 0.0) - l) * (C(1.0, 0.0) + l).inv() * turn(2.0 * self.long)
            }
        };
        let (z, slow) = (self.z, self.slow);
        // at the driver: V = A(1 + back), I = A(1 − back)/Z, and V + I·R = 1; a matched source of a matched line keeps its swing
        let r = if self.load.is_none() { 0.0 } else { self.source };
        let a = (C(1.0, 0.0) + back + (C(1.0, 0.0) - back) * C(r / z, 0.0)).inv();
        move |s: f64| {
            let p = w * slow * s;
            let (on, off) = (a * C(p.cos(), -p.sin()), a * back * C(p.cos(), p.sin()));
            (on + off, (on - off) * C(1.0 / z, 0.0))
        }
    }
}

/// An antenna that the board is part of.
struct Antenna {
    way: Way,
    /// Direction of its current on the board, and where that begins and ends along it [mm].
    u: P2,
    from: f64,
    to: f64,
    /// Width of the board across it [mm], and of the board's middle line along the other direction.
    wide: f64,
    middle: f64,
}
impl Antenna {
    /// Its current at a place on the board, of its largest, and how that changes per mm.
    fn share(&self, p: P2, k: f64) -> (f64, f64) {
        let (x, l) = (p[0] * self.u[0] + p[1] * self.u[1] - self.from, self.to - self.from);
        if x < 0.0 || x > l {
            return (0.0, 0.0);
        }
        match self.way {
            Way::Between(..) => (1.0, 0.0),
            Way::Board => {
                let q = k.max(PI / l);
                ((q * x).sin(), q * (q * x).cos())
            }
            // from nothing at the open end of the board
            _ => ((k * x).sin(), k * (k * x).cos()),
        }
    }
    /// Share of the board's current per mm of width at a place, in the face of the board that sees it [1/mm].
    fn density(&self, p: P2) -> f64 {
        let y = (p[1] * self.u[0] - p[0] * self.u[1] - self.middle) / self.wide;
        1.0 / (PI * self.wide * (1.0 - 4.0 * y * y).max(0.1).sqrt())
    }
}

/// How far each piece of a net's tracks is from its driver [mm]: at both ends. Pieces that nothing joins count from where they
/// lie.
fn distances(pieces: &[cut::Piece], from: P2, vias: &[(P2, f64)], pads: &[(P2, f64)]) -> Vec<(f64, f64)> {
    // ends that touch are one place; vias and pads join the layers
    let mut place: Vec<(P2, Option<usize>)> = Vec::new();
    let joint = |p: P2| vias.iter().chain(pads).find(|v| (v.0[0] - p[0]).hypot(v.0[1] - p[1]) <= v.1).map(|v| v.0);
    let mut index: HashMap<(i64, i64, usize), usize> = HashMap::new();
    let mut find = |p: P2, layer: usize, place: &mut Vec<(P2, Option<usize>)>| {
        let (q, l) = joint(p).map_or((p, layer), |j| (j, usize::MAX));
        *index.entry(((q[0] * 1e3).round() as i64, (q[1] * 1e3).round() as i64, l)).or_insert_with(|| {
            place.push((q, (l != usize::MAX).then_some(l)));
            place.len() - 1
        })
    };
    let ends: Vec<(usize, usize)> = pieces.iter().map(|p| (find(p.a, p.layer, &mut place), find(p.b, p.layer, &mut place))).collect();
    let mut next: Vec<Vec<(usize, f64)>> = vec![vec![]; place.len()];
    let mut join = |a: usize, b: usize, d: f64| {
        next[a].push((b, d));
        next[b].push((a, d));
    };
    for (p, e) in pieces.iter().zip(&ends) {
        join(e.0, e.1, p.length());
    }
    // a branch that begins in the middle of a track
    if place.len() < 4000 {
        for (k, (q, l)) in place.iter().enumerate() {
            for (p, e) in pieces.iter().zip(&ends).filter(|(p, e)| l.is_none_or(|l| l == p.layer) && e.0 != k && e.1 != k) {
                let d = [p.b[0] - p.a[0], p.b[1] - p.a[1]];
                let t = ((q[0] - p.a[0]) * d[0] + (q[1] - p.a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]);
                if t > 0.0 && t < 1.0 && (p.a[0] + t * d[0] - q[0]).hypot(p.a[1] + t * d[1] - q[1]) < 0.5 * p.w {
                    join(k, e.0, t * p.length());
                    join(k, e.1, (1.0 - t) * p.length());
                }
            }
        }
    }
    let far = |p: P2| (p[0] - from[0]).hypot(p[1] - from[1]);
    let mut way = vec![f64::INFINITY; place.len()];
    // in µm, for the heap
    let mut heap = BinaryHeap::new();
    let start = |way: &mut Vec<f64>, heap: &mut BinaryHeap<(std::cmp::Reverse<u64>, usize)>| {
        // the nearest place that has not been reached
        if let Some(k) = (0..place.len()).filter(|k| way[*k].is_infinite()).min_by(|a, b| far(place[*a].0).total_cmp(&far(place[*b].0))) {
            way[k] = far(place[k].0);
            heap.push((std::cmp::Reverse((way[k] * 1e3) as u64), k));
        }
    };
    start(&mut way, &mut heap);
    while let Some((d, k)) = heap.pop() {
        if d.0 as f64 <= way[k] * 1e3 + 1.0 {
            for (q, l) in &next[k] {
                if way[k] + l < way[*q] - 1e-9 {
                    way[*q] = way[k] + l;
                    heap.push((std::cmp::Reverse((way[*q] * 1e3) as u64), *q));
                }
            }
        }
        if heap.is_empty() {
            start(&mut way, &mut heap);
        }
    }
    ends.iter().map(|e| (way[e.0], way[e.1])).collect()
}

/// What meets at a via or plated hole: layer, distance from the driver there, and at the other end of what goes on from it.
type Meets = (usize, f64, f64);
/// The way of a signal's current through a via: from what comes from the driver to what leads farthest.
fn through(meets: &[Meets]) -> Option<(usize, usize, f64)> {
    let up = meets.iter().min_by(|a, b| a.2.total_cmp(&b.2))?;
    let down = meets.iter().max_by(|a, b| a.2.total_cmp(&b.2))?;
    (up.0 != down.0).then_some((up.0, down.0, up.1))
}

/// Amplitude of a signal of 1 V at a frequency, as a receiver sees it, but for its edges.
fn strength(r: &Rate, f: f64) -> f64 {
    let rate = r.mega * 1e6;
    if !r.clock {
        // random bits: power spectrum V²T/2·sinc²(fT), its envelope
        return (RECEIVER / rate).min(1.0).sqrt() * (rate / (PI * f)).min(1.0);
    }
    let n = (f / rate).round().max(1.0);
    let odd = n as u64 % 2 == 1;
    // lines closer than the receiver is wide add up
    2.0 / (PI * n) * if odd { 1.0 } else { (PI * n * DUTY).min(PI / 2.0).sin() } * (RECEIVER / rate).max(1.0).sqrt()
}
/// What edges of a duration [s] leave of it.
fn edge(rise: f64, f: f64) -> f64 {
    (1.0 / (PI * rise * f)).min(1.0)
}
/// The frequencies of a signal, one at most in each band.
fn lines(r: &Rate) -> Vec<(usize, f64)> {
    let step = (TO / FROM).powf(1.0 / BANDS as f64);
    let rate = r.mega * 1e6;
    (0..BANDS)
        .filter_map(|i| {
            let (lo, mid) = (FROM * step.powi(i as i32), FROM * step.powf(i as f64 + 0.5));
            if !r.clock {
                return Some((i, mid));
            }
            let (first, last) = ((lo / rate).ceil() as u64, ((lo * step) / rate - 1e-9).floor() as u64);
            if first > last || first == 0 {
                return None;
            }
            // odd ones are stronger
            Some((i, if first.is_multiple_of(2) && first < last { first + 1 } else { first } as f64 * rate))
        })
        .collect()
}

/// Field at 3 m [V/m, effective] by a cable antenna for a voltage in it (amplitude), with the current's share `at` at the
/// place of the ferrite, and `long` metres of cable.
fn by_cable(volts: f64, f: f64, long: f64, ferrite: f64, at: f64) -> f64 {
    let lambda = LIGHT / f;
    let short = if lambda >= 4.0 * long { (TAU * long / lambda).sin() } else { 1.0 };
    let amps = volts * short / (MONOPOLE + ferrite * (at * short).powi(2));
    // the lobes of a long wire, and the floor of the test site
    let lobe = 2.0 / if lambda < 2.0 * long { (lambda / long).sqrt() } else { 2f64.sqrt() }.sin();
    60.0 / 3.0 * amps * lobe / 2f64.sqrt()
}
fn db(e: f64) -> f64 {
    20.0 * (e * 1e6).max(1e-6).log10()
}

/// A signal, ready for `ways`: its halves with their signs, and what it puts on others.
struct Lot<'a> {
    halves: Vec<(&'a Net, f64)>,
    rate: Rate,
    rise: f64,
    volts: f64,
    /// Nets that leave on a cable and take up its noise: net, cable, sum of coefficient times delay [s], largest coefficient.
    onto: Vec<(usize, usize, f64, f64)>,
}

impl Lot<'_> {
    /// Voltage of its driver at a frequency [V].
    fn amplitude(&self, f: f64) -> f64 {
        self.volts * strength(&self.rate, f) * edge(self.rise * 1e-9, f)
    }
}

/// Field of one signal at one frequency by each way out, loudest first.
fn ways(lot: &Lot, f: f64, antennas: &[Antenna], cables: &[Cable], middle: P2) -> Vec<(Way, f64)> {
    let k = TAU * f / LIGHT; // 1/m
    let amp = lot.amplitude(f);
    let mut drive = vec![C(0.0, 0.0); antennas.len()];
    // moments for each direction of view: electric (up), magnetic (x and y)
    let views: Vec<[f64; 3]> = [0.0f64, 30.0, 60.0].iter().flat_map(|up| (0..12).map(move |a| (up.to_radians(), a as f64 * PI / 6.0))).map(|(u, a)| [u.cos() * a.cos(), u.cos() * a.sin(), u.sin()]).collect();
    let mut seen = vec![[C(0.0, 0.0); 3]; views.len()];
    let mut out: Vec<(Way, f64)> = Vec::new();
    for (net, sign) in &lot.halves {
        let wave = net.wave(f);
        let w = TAU * f;
        let mut moment = |at: P2, electric: C, magnetic: [C; 2]| {
            for (v, s) in views.iter().zip(seen.iter_mut()) {
                let p = k * 1e-3 * (v[0] * (at[0] - middle[0]) + v[1] * (at[1] - middle[1]));
                let turn = C(p.cos(), p.sin());
                s[0] = s[0] + electric * turn;
                s[1] = s[1] + magnetic[0] * turn;
                s[2] = s[2] + magnetic[1] * turn;
            }
        };
        for e in net.elements.iter().filter(|e| e.open > 1e-6) {
            let (v, i) = wave(e.s);
            let (v, i) = (v * C(*sign, 0.0), i * C(*sign, 0.0));
            // drop along the track, per mm
            let drop = C(0.0, -w * e.l * 1e-3) * i;
            for (a, d) in antennas.iter().zip(drive.iter_mut()) {
                let along = e.dr[0] * a.u[0] + e.dr[1] * a.u[1];
                let (g, slope) = a.share(e.at, k * 1e-3);
                *d = *d - (v * C(slope, 0.0) + drop * C(g, 0.0)) * C(e.open * a.density(e.at) * along, 0.0);
            }
            let up = if e.layer == 0 { 1.0 } else { -1.0 };
            let long = e.dr[0].hypot(e.dr[1]);
            // [C·m] and [A·m²]; the normal turned by the track's direction
            let m = i * C(up * e.l * e.open * 1e-6 / MU0, 0.0);
            moment(e.at, v * C(up * EPS0 * e.open * long * 1e-6, 0.0), [m * C(-e.dr[1], 0.0), m * C(e.dr[0], 0.0)]);
        }
        for (at, area) in &net.fills {
            let v = wave(0.0).0 * C(*sign, 0.0);
            for (a, d) in antennas.iter().zip(drive.iter_mut()) {
                *d = *d - v * C(a.share(*at, k * 1e-3).1 * a.density(*at) * area, 0.0);
            }
            moment(*at, v * C(EPS0 * area * 1e-6, 0.0), [C(0.0, 0.0); 2]);
        }
        for (c, s) in &net.out {
            // one wire of many carries the signal; the cable's own current is shared by all. A pair's halves nearly cancel
            let cable = &cables[*c];
            let part = if lot.halves.len() > 1 { TWISTED } else { 1.0 };
            let g = antennas.iter().find(|a| a.way == Way::Cable(*c)).map_or(1.0, |a| a.share(cable.at, k * 1e-3).0);
            out.push((Way::Out(*c), by_cable(amp * wave(*s).0.abs() * part * g / cable.wires as f64, f, cable.length, cable.ferrite, g)));
        }
    }
    for (net, c, sum, most) in &lot.onto {
        let cable = &cables[*c];
        let g = antennas.iter().find(|a| a.way == Way::Cable(*c)).map_or(1.0, |a| a.share(cable.at, k * 1e-3).0);
        // a run rings twice its coefficient at most
        let noise = (TAU * f * sum).min(1.0f64.min(*most)) * 2.0;
        out.push((Way::Onto(*net, *c), by_cable(amp * noise * g / cable.wires as f64, f, cable.length, cable.ferrite, g)));
    }
    for (a, d) in antennas.iter().zip(&drive) {
        let v = amp * d.abs();
        out.push((a.way, match a.way {
            Way::Cable(c) => by_cable(v, f, cables[c].length, cables[c].ferrite, a.share(cables[c].at, k * 1e-3).0),
            Way::Between(p, q) => by_cable(v, f, cables[p].length.min(cables[q].length), cables[p].ferrite + cables[q].ferrite, 1.0),
            _ => {
                // a flat dipole of the board's length, short ones held back by their capacitance
                let half = 0.5e-3 * k * (a.to - a.from);
                let hold = if half < PI / 2.0 { (120.0 * ((4.0 * (a.to - a.from) / a.wide).ln() - 1.0)).max(30.0) / half.tan() } else { 0.0 };
                60.0 / 3.0 * v / DIPOLE.hypot(hold) * 2.0 / 2f64.sqrt()
            }
        }));
    }
    // the floor of the test site doubles it at most
    let direct = views.iter().zip(&seen).map(|(v, s)| {
        // (r × p) × r − r × m / c, with p along z
        let p = s[0];
        let m = [s[1], s[2]].map(|m| m * C(1.0 / LIGHT, 0.0));
        let e = [
            p * C(-v[2] * v[0], 0.0) + m[1] * C(v[2], 0.0),
            p * C(-v[2] * v[1], 0.0) - m[0] * C(v[2], 0.0),
            p * C(1.0 - v[2] * v[2], 0.0) - m[1] * C(v[0], 0.0) + m[0] * C(v[1], 0.0),
        ];
        e.iter().map(|c| c.abs().powi(2)).sum::<f64>().sqrt()
    }).fold(0.0, f64::max);
    out.push((Way::Track, amp * 2.0 * k * k / (4.0 * PI * EPS0 * 3.0) * direct / 2f64.sqrt()));
    out.sort_by(|a, b| b.1.total_cmp(&a.1));
    out
}

fn check_on(b: &BoardNets, ask: &Ask, prog: Progress) -> Result<Emissions> {
    let board = &b.board;
    if !(ask.rise_ns.is_finite() && ask.rise_ns > 0.0) {
        bail!("rise_ns must be more than 0");
    }
    let mut all = Cuts::lay(b, ask.outer_gap_mm)?;
    let mut warnings: Vec<String> = board.warnings.iter().cloned().chain(all.stack.notes.iter().cloned()).collect();
    let mut own: HashMap<usize, &OwnNet> = HashMap::new();
    for (n, o) in &ask.nets {
        let i = all.net(n)?;
        if [o.rise_ns, o.volts].into_iter().flatten().any(|v| !(v.is_finite() && v > 0.0)) || o.mhz.is_some_and(|v| !(v.is_finite() && v >= 0.0)) {
            bail!("rise_ns and volts of '{n}' must be more than 0, and mhz at least 0");
        }
        own.insert(i, o);
    }
    for (c, o) in &ask.cables {
        if o.length_m.is_some_and(|v| !(v.is_finite() && v > 0.0)) || o.ferrite_ohm.is_some_and(|v| !(v.is_finite() && v >= 0.0)) {
            bail!("length_m of the cable on '{c}' must be more than 0, and ferrite_ohm at least 0");
        }
    }
    all.solve(prog)?;
    prog.report(0.9, "signals and cables")?;
    let (wiring, samples) = (&all.wiring, &all.samples);
    let (names, nn) = (&wiring.names, wiring.names.len());
    let partner = all.partners();
    let first = |i: usize| all.first(&partner, i);
    let known: HashMap<usize, Known> = own.iter().map(|(i, o)| (*i, Known { target_ohm: None, rise_ns: o.rise_ns, volts: o.volts })).collect();
    let kinds: Vec<_> = all.kinds(b, &partner, &known, ask.rise_ns).into_iter().map(|k| k.map(|k| k.0)).collect();

    // ---- how often each net switches
    let quiet: HashMap<&str, bool> = names.iter().map(|n| n.as_str()).zip(wiring.quiet.iter().copied()).collect();
    let named: Vec<(String, kinds::Kind)> = (0..nn).filter_map(|i| Some((names[i].clone(), kinds[i].as_ref()?.0.clone()))).collect();
    let rates = rates::rates(b, &named, |n| quiet.get(n).copied().unwrap_or_else(|| is_ground(n) || super::power::named(n)));

    // ---- cables
    let mut cables = rates::cables(b, &named.iter().map(|(n, k)| (n.clone(), k.what)).collect());
    for (part, o) in &ask.cables {
        let c = cables.iter_mut().find(|c| c.part.eq_ignore_ascii_case(part)).ok_or_else(|| anyhow!("no connector '{part}' with nets on this board"))?;
        c.given = [o.attached.is_some(), o.length_m.is_some(), o.shielded.is_some(), o.ferrite_ohm.is_some()];
        // who gives its length or shield means that there is one
        c.attached = o.attached.unwrap_or(c.attached || o.length_m.is_some() || o.shielded.is_some() || o.ferrite_ohm.is_some());
        c.length = o.length_m.unwrap_or(c.length);
        c.shielded = o.shielded.unwrap_or(c.shielded);
        c.ferrite = o.ferrite_ohm.unwrap_or(0.0);
    }
    let on: Vec<usize> = (0..cables.len()).filter(|c| cables[*c].attached).collect();
    let size = board.size;
    let middle = [size[0] / 2.0, size[1] / 2.0];
    let antenna = |way: Way, u: P2, ends: Option<(P2, P2)>| {
        let across = [-u[1], u[0]];
        let extent = |d: P2| (size[0] * d[0]).abs() + (size[1] * d[1]).abs();
        let dot = |p: P2, d: P2| p[0] * d[0] + p[1] * d[1];
        let whole = dot(middle, u) - 0.5 * extent(u);
        let (from, to) = ends.map_or((whole, whole + extent(u)), |(a, z)| (if a == z { whole } else { dot(a, u) }, dot(z, u)));
        Antenna { way, u, from, to, wide: extent(across), middle: dot(middle, across) }
    };
    let mut antennas = vec![antenna(Way::Board, [1.0, 0.0], None), antenna(Way::Board, [0.0, 1.0], None)];
    for (n, &c) in on.iter().enumerate() {
        let at = cables[c].at;
        let d = [at[0] - middle[0], at[1] - middle[1]];
        let far = d[0].hypot(d[1]);
        // away from the middle of the board; in the middle, along its longer side
        let u = if far > 0.1 * size[0].hypot(size[1]) { d.map(|v| v / far) } else if size[0] > size[1] { [1.0, 0.0] } else { [0.0, 1.0] };
        antennas.push(antenna(Way::Cable(c), u, Some((at, at))));
        for &q in &on[n + 1..] {
            let d = [cables[q].at[0] - at[0], cables[q].at[1] - at[1]];
            let far = d[0].hypot(d[1]);
            if far > 5.0 {
                antennas.push(antenna(Way::Between(c, q), d.map(|v| v / far), Some((at, cables[q].at))));
            }
        }
    }

    // ---- every net as a line
    let vias: HashMap<String, Vec<(P2, f64)>> = b.root.all("via").filter_map(|v| Some((dc::net_name(v, &b.table)?, (v.xy("at").map(|p| b.to_board([p.0, p.1]))?, 0.5 * v.get("size")?.num(1)?)))).fold(HashMap::new(), |mut m, (n, v)| {
        m.entry(n).or_insert_with(Vec::new).push(v);
        m
    });
    let mut pads_of: HashMap<&str, Vec<usize>> = HashMap::new();
    for (i, p) in b.pads.iter().enumerate() {
        if let Some(n) = p.net.as_deref() {
            pads_of.entry(n).or_default().push(i);
        }
    }
    let mut fills: HashMap<String, Vec<(P2, f64)>> = HashMap::new();
    for z in b.root.all("zone") {
        let Some(n) = dc::net_name(z, &b.table).filter(|n| quiet.get(n.as_str()).is_some_and(|q| !q)) else { continue };
        for f in z.all("filled_polygon") {
            let layer = f.str_of("layer").map(String::from).or_else(|| z.layers().first().cloned()).unwrap_or_default();
            if !b.on(&layer).iter().any(|l| *l == 0 || *l == board.layers.len() - 1) {
                continue;
            }
            let p: Vec<P2> = f.get("pts").map(|p| p.all("xy").filter_map(|q| Some(b.to_board([q.num(1)?, q.num(2)?]))).collect()).unwrap_or_default();
            let (mut twice, mut c) = (0.0, [0.0; 2]);
            for i in 0..p.len() {
                let (a, d) = (p[i], p[(i + 1) % p.len()]);
                let x = a[0] * d[1] - d[0] * a[1];
                twice += x;
                (0..2).for_each(|k| c[k] += x * (a[k] + d[k]) / 3.0);
            }
            if twice.abs() > 1e-9 {
                fills.entry(n.clone()).or_default().push((c.map(|v| v / twice), 0.5 * twice.abs()));
            }
        }
    }
    let pins = b.pads.iter().fold(HashMap::<&str, usize>::new(), |mut m, p| {
        *m.entry(&p.reference).or_default() += 1;
        m
    });
    let rate_of = |i: usize| rates.get(&names[i]);
    let live: Vec<bool> = (0..nn).map(|i| {
        let given = own.get(&i).or_else(|| own.get(&partner[i]?)).and_then(|o| o.mhz);
        given.map_or(rate_of(i).is_some() || partner[i].is_some_and(|q| rate_of(q).is_some()), |v| v > 0.0) && kinds[i].is_some()
    }).collect();
    let cavities = Cavities::find(b, wiring, &all.stack);
    let turned: std::collections::HashSet<&str> = board.footprints.iter().filter(|f| f.bottom).map(|f| f.reference.as_str()).collect();
    let nets: Vec<Option<Net>> = (0..nn).into_par_iter().map(|i| {
        // nets that leave on a cable count too, for what others put on them
        kinds[i].as_ref()?;
        let kind = &kinds[i].as_ref()?.0;
        let own = &all.of_net[i];
        let mut list: Vec<usize> = own.iter().map(|s| samples[*s].piece).collect();
        list.dedup();
        let pieces: Vec<cut::Piece> = list.iter().map(|p| wiring.pieces[*p]).collect();
        let none = vec![];
        let pads = pads_of.get(names[i].as_str()).unwrap_or(&none);
        // the driver: an output, or the largest chip
        let rank = |p: &usize| {
            let p = &b.pads[*p];
            let l = letters(&p.reference);
            (["Y", "X"].contains(&l.as_str()) || is_chip(&p.reference), p.kind.starts_with("output") || p.kind.starts_with("tri_state"), !is_plug(&cables, &p.reference), pins.get(p.reference.as_str()).copied().unwrap_or(0))
        };
        let driver = pads.iter().copied().max_by_key(rank);
        let from = driver.map_or(pieces[0].a, |p| b.to_board(b.pads[p].centre));
        let near: Vec<(P2, f64)> = pads.iter().map(|p| (b.to_board(b.pads[*p].centre), (0.5 * b.area(*p).sqrt()).max(0.05))).collect();
        let way = distances(&pieces, from, vias.get(&names[i]).map_or(&[], |v| v), &near);
        let mut elements: Vec<Element> = Vec::new();
        let mut line = Vec::new();
        let (mut last, mut k) = (usize::MAX, 0);
        for s in own.iter().map(|s| &samples[*s]) {
            k += (list[k] != s.piece) as usize;
            let (p, (sa, sb)) = (&pieces[k], way[k]);
            let (open, l) = match (all.field(s), s.cut.state) {
                (Some(f), _) => {
                    line.push((f.z0(0), f.delay(0) * 1e-3, all.long(s)));
                    (f.open[0].max(0.0), f.l[0][0])
                }
                (None, State::Alone) => {
                    // a wire far from its way back
                    let l = MU0 / TAU * (8.0 * NO_RETURN / p.w).max(2.0).ln();
                    (MU0 * NO_RETURN / l, l)
                }
                _ => (0.0, MU0),
            };
            let (a, z) = (p.at(s.from), p.at(s.to));
            // where both ends are reached from outside, the wave runs towards the middle: taken as from the nearer end
            let sign = if sb >= sa { 1.0 } else { -1.0 };
            let dr = [sign * (z[0] - a[0]), sign * (z[1] - a[1])];
            let t = 0.5 * (s.from + s.to);
            let dist = if sb >= sa { sa + t * p.length() } else { sb + (1.0 - t) * p.length() };
            let e = Element { at: [0.5 * (a[0] + z[0]), 0.5 * (a[1] + z[1])], dr, s: dist, open, l, layer: if p.layer < board.layers.len().div_ceil(2) { 0 } else { 1 } };
            match elements.last_mut() {
                Some(q) if last == s.piece && q.dr[0].hypot(q.dr[1]) < ELEMENT => {
                    let (x, y) = (q.dr[0].hypot(q.dr[1]), dr[0].hypot(dr[1]));
                    let mix = |a: f64, b: f64| (a * x + b * y) / (x + y);
                    *q = Element { at: [mix(q.at[0], e.at[0]), mix(q.at[1], e.at[1])], dr: [q.dr[0] + dr[0], q.dr[1] + dr[1]], s: mix(q.s, e.s), open: mix(q.open, e.open), l: mix(q.l, e.l), layer: e.layer };
                }
                _ => elements.push(e),
            }
            last = s.piece;
        }
        let whole: f64 = line.iter().map(|x| x.2).sum();
        let mean = |k: &dyn Fn(&(f64, f64, f64)) -> f64| line.iter().map(|x| k(x) * x.2).sum::<f64>() / whole;
        let (z, slow) = if whole > 0.0 { (mean(&|x| x.0), mean(&|x| x.1)) } else { (100.0, 6e-12) };
        let long = way.iter().map(|w| w.0.max(w.1)).filter(|v| v.is_finite()).fold(0.0, f64::max);
        let inputs = pads.iter().filter(|p| Some(**p) != driver && is_chip(&b.pads[**p].reference)).count();
        let series = driver.map(|p| &b.pads[p].reference).filter(|r| letters(r) == "R" && other_net(b, r, &names[i]).is_some()).and_then(|r| super::draw::ohms(&board.footprints.iter().find(|f| f.reference == *r)?.value)).filter(|r| *r <= 1000.0).unwrap_or(0.0);
        let plugs = on.iter().filter(|c| !cables[**c].shielded).filter_map(|c| {
            let p = pads.iter().find(|p| b.pads[**p].reference == cables[*c].part)?;
            let at = b.to_board(b.pads[*p].centre);
            let k = (0..pieces.len()).flat_map(|k| [(pieces[k].a, way[k].0), (pieces[k].b, way[k].1)]).min_by(|p, q| (p.0[0] - at[0]).hypot(p.0[1] - at[1]).total_cmp(&(q.0[0] - at[0]).hypot(q.0[1] - at[1])))?;
            Some((*c, k.1))
        }).collect();
        // where it changes layers: tracks, and the pads of parts on their side of the board
        let side = |p: usize| if b.pads[p].drill.is_none() { b.pads[p].layers[0] } else if turned.contains(b.pads[p].reference.as_str()) { board.layers.len() - 1 } else { 0 };
        let holes = pads.iter().zip(&near).filter(|(p, _)| b.pads[**p].drill.is_some()).map(|(_, n)| *n);
        let mut passes = Vec::new();
        for (at, r) in vias.get(&names[i]).into_iter().flatten().copied().chain(holes) {
            let off = |p: P2| (p[0] - at[0]).hypot(p[1] - at[1]);
            let mut meets: Vec<Meets> = Vec::new();
            for (p, w) in pieces.iter().zip(&way) {
                let t = (((at[0] - p.a[0]) * (p.b[0] - p.a[0]) + (at[1] - p.a[1]) * (p.b[1] - p.a[1])) / p.length().powi(2)).clamp(0.0, 1.0);
                if off(p.a) <= r {
                    meets.push((p.layer, w.0, w.1));
                } else if off(p.b) <= r {
                    meets.push((p.layer, w.1, w.0));
                } else if off(p.at(t)) <= 0.5 * p.w {
                    let s = w.0 + t * (w.1 - w.0);
                    meets.extend([(p.layer, s, w.0), (p.layer, s, w.1)]);
                }
            }
            let s = meets.iter().map(|m| m.1).fold(f64::INFINITY, f64::min);
            if !s.is_finite() {
                continue;
            }
            for (p, _) in pads.iter().zip(&near).filter(|(_, n)| off(n.0) <= r.max(n.1)) {
                // the driver's before all, that of another part behind this place, but nearer than tracks that go on
                meets.push((side(*p), s, if Some(*p) == driver { -1.0 } else { s + 1e-3 }));
            }
            if let Some((from, to, s)) = through(&meets) {
                passes.extend(cavities.passes(&all.stack, at, from, to).into_iter().map(|p| (p, s, at)));
            }
        }
        Some(Net { passes, elements, fills: fills.get(&names[i]).cloned().unwrap_or_default(), z, slow, long, source: DRIVER + series, load: kind.target.is_none().then_some(INPUT * inputs.max(1) as f64), out: plugs })
    }).collect();

    // ---- what couples onto the nets that leave on a cable
    let mut runs: HashMap<(usize, usize), Vec<(f64, f64)>> = HashMap::new(); // aggressor, leaving net: coefficient, delay
    for s in samples {
        let v = s.cut.nets[0];
        if nets[v].as_ref().is_none_or(|n| n.out.is_empty()) {
            continue;
        }
        let Some(l) = all.field(s) else { continue };
        for j in 1..s.cut.nets.len() {
            runs.entry((s.cut.nets[j], v)).or_default().push((l.coupling(0, j).0, l.delay(0) * all.long(s) * 1e-3));
        }
    }

    // ---- row by row
    prog.report(0.93, "fields of every signal")?;
    let heads: Vec<usize> = (0..nn).filter(|i| kinds[*i].is_some() && live[*i] && first(*i) == *i).collect();
    let lots: Vec<(usize, Lot, String, [bool; 3])> = heads.par_iter().filter_map(|&i| {
        let (k, volts, swing_from, _) = kinds[i].clone()?;
        let both: Vec<usize> = [Some(i), partner[i]].into_iter().flatten().collect();
        let mine = both.iter().find_map(|n| own.get(n));
        let mut rate = both.iter().find_map(|n| rate_of(*n)).cloned().unwrap_or(Rate { mega: 0.0, clock: true, rise: None, volts: None, sure: true, why: String::new() });
        let given = [mine.is_some_and(|o| o.mhz.is_some()), mine.is_some_and(|o| o.rise_ns.is_some()), mine.is_some_and(|o| o.volts.is_some())];
        if let Some(o) = mine {
            rate.clock = o.clock.unwrap_or(rate.clock);
            if let Some(v) = o.mhz {
                (rate.mega, rate.sure, rate.why) = (v, true, "given".into());
            }
        }
        let rise = if given[1] { k.rise } else { rate.rise.unwrap_or(k.rise) };
        let (volts, swing_from) = match rate.volts {
            Some(v) if !given[2] => (v, rate.why.clone()),
            _ => (volts, swing_from),
        };
        let halves: Vec<(&Net, f64)> = both.iter().enumerate().filter_map(|(n, j)| Some((nets[*j].as_ref()?, if both.len() == 1 { 1.0 } else if n == 0 { 1.0 + UNEQUAL / 2.0 } else { UNEQUAL / 2.0 - 1.0 }))).collect();
        // what reaches a leaving net from both halves of a pair nearly cancels
        let mut onto: Vec<(usize, usize, f64, f64)> = Vec::new();
        for v in runs.keys().filter(|r| both.contains(&r.0) && !both.contains(&r.1)).map(|r| r.1).collect::<std::collections::BTreeSet<_>>() {
            let of = |j: &usize| runs.get(&(*j, v)).map_or((0.0, 0.0), |r| (r.iter().map(|x| x.0 * x.1).sum::<f64>(), r.iter().map(|x| x.0).fold(0.0, f64::max)));
            let (p, q) = (of(&both[0]), both.get(1).map_or((0.0, 0.0), of));
            let other = partner[v].is_some_and(|o| nets[o].as_ref().is_some_and(|n| !n.out.is_empty()));
            let part = if other { TWISTED } else { 1.0 };
            for (c, _) in &nets[v].as_ref()?.out {
                onto.push((v, *c, part * (p.0 - q.0).abs(), part * (p.1 - q.1).abs()));
            }
        }
        Some((i, Lot { halves, rate, rise, volts, onto }, swing_from, given))
    }).collect();

    // ---- by the space between planes: the middle of each band stands for all of it, as resonances shift with the laminate
    let passes = |lot: &Lot| lot.halves.iter().map(|h| h.0.passes.len()).sum::<usize>();
    let deep: Vec<usize> = (0..lots.len()).filter(|i| passes(&lots[*i].1) > 0).collect();
    let ratio = (TO / FROM).powf(1.0 / BANDS as f64);
    let mut between: Vec<HashMap<usize, (f64, usize)>> = vec![HashMap::new(); lots.len()];
    let done = std::sync::atomic::AtomicUsize::new(0);
    let found: Vec<Vec<(usize, usize, f64, usize)>> = (0..BANDS).into_par_iter().map(|band| {
        let n = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        prog.report(0.93 + 0.06 * n as f64 / BANDS as f64, "between the planes")?;
        let here: Vec<(usize, f64)> = deep.iter().filter_map(|i| Some((*i, lines(&lots[*i].1.rate).into_iter().find(|l| l.0 == band)?.1))).collect();
        if here.is_empty() {
            return Ok(vec![]);
        }
        let amps: Vec<Vec<(Pass, C)>> = here.iter().map(|(i, f)| {
            let (lot, f) = (&lots[*i].1, *f);
            lot.halves.iter().flat_map(|(net, sign)| {
                let wave = net.wave(f);
                net.passes.iter().map(move |p| (p.0, wave(p.1).1 * C(sign * lot.amplitude(f), 0.0))).collect::<Vec<_>>()
            }).collect()
        }).collect();
        // the floor of the test site doubles it at most
        Ok(cavities.fields(FROM * ratio.powf(band as f64 + 0.5), &amps).into_iter().zip(&here).map(|((e, k), (i, _))| (*i, band, 2.0 * e / 2f64.sqrt(), k)).collect())
    }).collect::<Result<_>>()?;
    for (i, band, e, k) in found.into_iter().flatten() {
        between[i].insert(band, (e, k));
    }

    let mut rows: Vec<(Row, Vec<usize>)> = lots.par_iter().zip(&between).filter_map(|((i, lot, swing_from, given), between)| {
        let (i, given, rate, rise, volts, swing_from) = (*i, *given, &lot.rate, lot.rise, lot.volts, swing_from.clone());
        let k = &kinds[i].as_ref()?.0;
        let both: Vec<usize> = [Some(i), partner[i]].into_iter().flatten().collect();
        // a pass, by its number among those of both halves
        let pass = |n: usize| lot.halves.iter().flat_map(|h| &h.0.passes).nth(n);
        let mut tones: Vec<Tone> = Vec::new();
        let mut bands = Vec::new();
        for (band, f) in lines(rate) {
            let (mut way, mut e) = ways(lot, f, &antennas, &cables, middle)[0];
            if let Some((p, (v, _))) = between.get(&band).and_then(|b| Some((pass(b.1)?, b))).filter(|b| b.1.0 > e) {
                let c = &cavities.list[p.0.cavity].gaps[p.0.gap];
                (way, e) = (Way::Planes(c.upper, c.lower), *v);
            }
            tones.push(Tone { f, e: db(e), way });
            bands.push(band);
        }
        let over = |t: &Tone| t.e - limit(ask.class, t.f);
        let worst = tones.iter().copied().max_by(|a, b| over(a).total_cmp(&over(b)))?;
        // the stretch that does most of it
        let at = match worst.way {
            Way::Out(c) => (cables[c].at, 0),
            Way::Planes(..) => {
                let band = tones.iter().zip(&bands).find(|t| t.0.f == worst.f).map(|t| *t.1);
                band.and_then(|b| pass(between.get(&b)?.1)).map_or((middle, 0), |p| (p.2, 0))
            }
            way => {
                let a = antennas.iter().find(|a| a.way == way);
                let kk = TAU * worst.f / LIGHT * 1e-3;
                let weight = |net: &Net, e: &Element| {
                    let (v, i) = net.wave(worst.f)(e.s);
                    let i = i * C(TAU * worst.f * e.l * 1e-3, 0.0);
                    match a {
                        Some(a) => {
                            let (g, slope) = a.share(e.at, kk);
                            e.open * a.density(e.at) * (e.dr[0] * a.u[0] + e.dr[1] * a.u[1]).abs() * (v.abs() * slope.abs()).hypot(i.abs() * g)
                        }
                        None => e.open * e.dr[0].hypot(e.dr[1]) * (v.abs() * kk).hypot(i.abs()),
                    }
                };
                let best = lot.halves.iter().flat_map(|(n, _)| n.elements.iter().map(move |e| (weight(n, e), e))).max_by(|a, b| a.0.total_cmp(&b.0));
                best.map_or((middle, 0), |(_, e)| (e.at, if e.layer == 0 { 0 } else { board.layers.len() - 1 }))
            }
        };
        let elements = || lot.halves.iter().flat_map(|n| &n.0.elements).map(|e| (e.dr[0].hypot(e.dr[1]), e.open));
        let share = 1.0 / both.len() as f64;
        Some((Row {
            name: names[i].clone(),
            partner: partner[i].map(|q| names[q].clone()),
            what: k.what.to_string(),
            rise, volts, swing_from, given,
            length: elements().map(|e| e.0).sum::<f64>() * share,
            // a tenth of a millimetre is what a narrow track right over its ground sees
            open: elements().filter(|e| e.1 > 0.02).map(|e| e.0).sum::<f64>() * share,
            over: over(&worst),
            worst,
            tones,
            rate: rate.clone(),
            at,
        }, bands))
    }).collect();
    rows.sort_by(|a, b| b.0.over.total_cmp(&a.0.over).then(a.0.name.cmp(&b.0.name)));

    // ---- all together: the same clock everywhere adds up, different ones stand side by side, data is a carpet under them
    let mut clocks: HashMap<(usize, u64), (f64, f64)> = HashMap::new();
    let mut carpet = vec![0.0; BANDS];
    let step = (TO / FROM).powf(1.0 / BANDS as f64);
    for (r, bands) in &rows {
        for (t, band) in r.tones.iter().zip(bands) {
            let p = 10f64.powf(t.e / 10.0);
            if r.rate.clock {
                let e = clocks.entry((*band, (t.f / 1e3) as u64)).or_insert((t.f, 0.0));
                e.1 += p;
            } else {
                carpet[*band] += p;
            }
        }
    }
    let mut total: Vec<(f64, f64)> = (0..BANDS).filter(|i| carpet[*i] > 0.0).map(|i| (FROM * step.powf(i as f64 + 0.5), 10.0 * carpet[i].log10())).collect();
    let mut peaks: Vec<Option<(f64, f64)>> = vec![None; BANDS];
    for ((band, _), (f, p)) in clocks {
        let e = 10.0 * (p + carpet[band]).log10();
        if peaks[band].is_none_or(|q| e > q.1) {
            peaks[band] = Some((f, e));
        }
    }
    total.extend(peaks.into_iter().flatten());
    total.sort_by(|a, b| a.0.total_cmp(&b.0));
    let worst = total.iter().copied().max_by(|a, b| (a.1 - limit(ask.class, a.0)).total_cmp(&(b.1 - limit(ask.class, b.0))));
    let over = worst.map_or(f64::NEG_INFINITY, |t| t.1 - limit(ask.class, t.0));
    let touches = |w: Way, c: usize| matches!(w, Way::Cable(q) | Way::Out(q) | Way::Onto(_, q) if q == c) || matches!(w, Way::Between(p, q) if p == c || q == c);
    let cable_over: Vec<Option<f64>> = (0..cables.len()).map(|c| rows.iter().flat_map(|r| &r.0.tones).filter(|t| touches(t.way, c)).map(|t| t.e - limit(ask.class, t.f)).max_by(f64::total_cmp)).collect();
    let rows: Vec<Row> = rows.into_iter().map(|r| r.0).collect();

    // ---- weak spots
    let title = |r: &Row| r.partner.as_ref().map_or(r.name.clone(), |q| format!("{} and {q}", r.name));
    let on_cable = |c: usize| format!("{} at {}", if cables[c].what == "unknown connector" { "cable" } else { cables[c].what }, cables[c].part);
    let mut spots = Vec::new();
    let loud = rows.iter().filter(|r| r.over > 0.0).count();
    for r in rows.iter().take_while(|r| r.over > 0.0).take(LISTED) {
        let t = r.worst;
        let how = match t.way {
            Way::Track => "straight from its track".to_string(),
            Way::Board => "with the board as the antenna".to_string(),
            Way::Planes(p, q) => format!("its vias drive the space between the planes on {} and {}, whose edges radiate", board.layers[p].0, board.layers[q].0),
            Way::Cable(c) => format!("its track drives the board against the {}", on_cable(c)),
            Way::Between(c, q) => format!("its track drives a current from the {} to the {}", on_cable(c), on_cable(q)),
            Way::Out(c) => format!("it leaves on the {}, which has no shield", on_cable(c)),
            Way::Onto(n, c) => format!("it couples onto {}, which leaves on the {}", names[n], on_cable(c)),
        };
        let speed = if r.rate.clock { format!("{:.4} MHz clock", float(r.rate.mega)).replace(".0000", "") } else { format!("{} Mbit/s", float(r.rate.mega)) };
        // a cable that may not be there is no reason to change the board
        let certain = match t.way {
            Way::Cable(c) | Way::Out(c) | Way::Onto(_, c) => cables[c].what != "unknown connector" || cables[c].given != [false; 4],
            Way::Between(c, q) => [c, q].iter().all(|c| cables[*c].what != "unknown connector" || cables[*c].given != [false; 4]),
            _ => true,
        };
        let guess = if r.rate.sure { "" } else { ", a guess" };
        let same = |p: usize, q: usize| cavities.gap(p, q).is_some_and(|g| g.one_net());
        let help = remedy(r, ask.class, &cables, same).map_or(String::new(), |h| format!("; {h}"));
        spots.push(Spot { at: r.at.0, layer: if matches!(t.way, Way::Out(_)) { None } else { Some(r.at.1) }, text: format!("{} ({speed}{guess}): {:.0} dB over the limit at {}: {how}{help}", title(r), r.over.max(1.0), hertz(t.f)), hot: r.rate.sure && certain && r.over > 6.0, grade: 10f64.powf(r.over / 20.0), sure: r.rate.sure && certain });
    }
    if loud > LISTED {
        warnings.push(format!("{} more nets over the limit are not listed", loud - LISTED));
    }
    let guessed = rows.iter().filter(|r| !r.rate.sure).count();
    if guessed > 0 {
        warnings.push(format!("how often {guessed} of {} signals switch is a guess from their names, and so are edges and swings: type over what you know better ('nets')", rows.len()));
    }
    if on.iter().any(|c| cables[*c].given == [false; 4]) {
        warnings.push("which connectors have a cable, how long it is and whether it has a shield is taken from the kind of connector: correct it in 'cables'".into());
    }
    if rows.iter().any(|r| r.rate.mega > 1000.0) {
        warnings.push("signals faster than 1 Gbit/s radiate above 1 GHz too, where this check does not look".into());
    }

    // ---- the map's pieces
    let row_index: HashMap<&str, usize> = rows.iter().enumerate().flat_map(|(i, r)| [Some((r.name.as_str(), i)), r.partner.as_ref().map(|q| (q.as_str(), i))]).flatten().collect();
    let row_of: Vec<Option<usize>> = names.iter().map(|n| row_index.get(n.as_str()).copied()).collect();
    let stretches: Vec<Stretch> = wiring.pieces.iter().filter(|p| !wiring.quiet[p.net]).map(|p| Stretch { net: p.net, layer: p.layer, a: p.a, b: p.b, w: p.w }).collect();

    // ---- answer
    let tenth = |v: f64| float((v * 10.0).round() / 10.0);
    let way = |w: Way| match w {
        Way::Track => json!({"by": "track"}),
        Way::Board => json!({"by": "board"}),
        Way::Planes(p, q) => json!({"by": "space between planes", "planes": [board.layers[p].0, board.layers[q].0]}),
        Way::Cable(c) => json!({"by": "cable", "cable": cables[c].part}),
        Way::Between(c, q) => json!({"by": "two cables", "cable": cables[c].part, "against": cables[q].part}),
        Way::Out(c) => json!({"by": "its own wire in a cable", "cable": cables[c].part}),
        Way::Onto(n, c) => json!({"by": "crosstalk to a net that leaves", "cable": cables[c].part, "net": names[n]}),
    };
    let list: Vec<Value> = rows.iter().enumerate().filter(|(i, r)| *i < LISTED || r.given.contains(&true)).map(|(_, r)| {
        let mut v = json!({
            "net": r.name, "what": r.what, "clock": r.rate.clock, "rise_ns": float(r.rise), "volts": r.volts, "swing_from": r.swing_from, "rate_from": r.rate.why,
            "estimated": (["mhz", "rise_ns", "volts"]).iter().zip([r.rate.sure, r.given[1], r.given[2]]).filter(|x| !x.1).map(|x| x.0).collect::<Vec<_>>(),
            "length_mm": tenth(r.length), "open_length_mm": tenth(r.open),
            "worst": {"mhz": tenth(r.worst.f * 1e-6), "dbuv_per_m_at_3m": tenth(r.worst.e), "limit": tenth(limit(ask.class, r.worst.f)), "over_db": tenth(r.over), "way": way(r.worst.way)},
        });
        v["mhz"] = json!(float(r.rate.mega));
        if let Some(q) = &r.partner {
            v["pair_with"] = json!(q);
        }
        v
    }).collect();
    let answer = json!({
        "ok": spots.iter().all(|s| !s.hot),
        "class": if ask.class == Class::A { "A" } else { "B" },
        "signals": rows.len(),
        "nets": list,
        "nets_left_out": rows.len() - list.len(),
        "cables": cables.iter().zip(&cable_over).map(|(c, o)| json!({"part": c.part, "what": c.what, "attached": c.attached, "length_m": c.length, "shielded": c.shielded, "ferrite_ohm": c.ferrite, "wires": c.wires, "estimated": c.given == [false; 4], "over_db": o.map(tenth)})).collect::<Vec<_>>(),
        "weak_spots": spots.iter().enumerate().map(|(i, s)| json!({"nr": i + 1, "at_mm": s.at.map(tenth), "layer": s.layer.map(|l| &board.layers[l].0), "what": s.text, "severity": if s.hot { "fix" } else { "look" }})).collect::<Vec<_>>(),
        "spectrum": total.iter().map(|t| [tenth(t.0 * 1e-6), tenth(t.1)]).collect::<Vec<_>>(),
        "quantities": [
            {"name": "Most over the limit", "value": if over.is_finite() { tenth(over) } else { -100.0 }, "unit": "dB"},
            {"name": "At", "value": worst.map_or(0.0, |w| tenth(w.0 * 1e-6)), "unit": "MHz"},
            {"name": "Nets over the limit", "value": loud, "unit": ""},
            {"name": "Cables", "value": on.len(), "unit": ""},
            {"name": "Weak spots", "value": spots.len(), "unit": ""},
        ],
        "warnings": warnings,
        "note": "An estimate for finding what to look at, not a test: the cable lies and is as long as is worst, and the board has no housing. From 30 MHz to 1 GHz, at 3 m, against the stricter of FCC part 15 and CISPR 32. Signals between planes count by their vias, which drive the space between the planes. Noise of the supplies and of the chips themselves is not in it.",
    });

    let res = (board.size[0].max(board.size[1]) / LONGER).max(0.02);
    let (w, h) = ((board.size[0] / res).ceil().max(1.0) as usize, (board.size[1] / res).ceil().max(1.0) as usize);
    let half = res.max(board.res) / 2.0;
    let place = |k: usize| [((k % w) as f64 + 0.5) * res, board.size[1] - ((k / w) as f64 + 0.5) * res];
    let seen: Vec<(bool, Vec<bool>)> = (0..w * h).into_par_iter().map(|k| {
        let p = place(k);
        (board.inside(p[0], p[1]), board.column(p[0] - half, p[1] - half, p[0] + half, p[1] + half).0.iter().map(|f| *f >= 0.5).collect())
    }).collect();
    let layers: Vec<String> = board.layers.iter().map(|l| l.0.clone()).collect();
    let metal = (0..layers.len()).map(|l| seen.iter().map(|s| s.1.get(l).copied().unwrap_or(false)).collect()).collect();
    Ok(Emissions { answer, path: board.path.clone(), layers, size, class: ask.class, spot_rows: (0..spots.len()).collect(), spots, rows, cables, total, over, cable_over, stretches, row_of, names: names.clone(), w, h, res, inside: seen.iter().map(|s| s.0).collect(), metal })
}

fn is_plug(cables: &[Cable], part: &str) -> bool {
    cables.iter().any(|c| c.part == part)
}

/// A change that would bring a net under the limit.
fn remedy(r: &Row, class: Class, cables: &[Cable], same: impl Fn(usize, usize) -> bool) -> Option<String> {
    // edges as slow as every one of its lines asks for, as long as the signal bears it
    let need = r.tones.iter().map(|t| (t, t.e - limit(class, t.f))).filter(|t| t.1 > 0.0).map(|(t, over)| 1.0 / (PI * t.f * edge(r.rise * 1e-9, t.f) * 10f64.powf(-over / 20.0))).fold(0.0, f64::max) * 1e9;
    if need > r.rise && need <= if r.rate.clock { 200.0 } else { 300.0 } / r.rate.mega {
        return Some(format!("edges of {} ns would do (now {}): a resistor in series at its driver slows them", float((need * 10.0).ceil() / 10.0), float(r.rise)));
    }
    match r.worst.way {
        Way::Out(c) | Way::Onto(_, c) => Some(format!("a shielded cable at {}, or a filter right at the connector", cables[c].part)),
        Way::Cable(_) | Way::Between(..) | Way::Board if r.open > 0.0 => Some("run it between two ground layers, with ground vias around each place where it changes layers, or along the ground's middle and away from the connector".into()),
        Way::Planes(p, q) if same(p, q) => Some("several ground vias close around each place where it changes layers (a single one may only shift the resonance), or no change of layer".into()),
        Way::Planes(..) => Some("a small capacitor between the two planes right beside each place where it changes layers, or no change of layer".into()),
        Way::Track => Some("run it on a layer between ground layers, or closer to its ground".into()),
        _ => None,
    }
}

impl Emissions {
    pub fn scale(&self) -> (f64, f64) {
        (-40.0, 20.0)
    }
    pub fn row_index(&self, net: usize) -> Option<usize> {
        *self.row_of.get(net)?
    }
    /// The row of a net, by its name or that of its other half.
    pub fn row(&self, name: &str) -> Option<usize> {
        self.rows.iter().position(|r| r.name.eq_ignore_ascii_case(name) || r.partner.as_ref().is_some_and(|q| q.eq_ignore_ascii_case(name)))
    }
    pub fn name(&self, net: usize) -> &str {
        &self.names[net]
    }
    pub fn color(&self, s: &Stretch) -> Option<[u8; 3]> {
        let (lo, hi) = self.scale();
        self.row_index(s.net).map(|r| band_color((self.rows[r].over - lo) / (hi - lo)))
    }
    /// The track at a place, or the nearest one within `reach` mm.
    pub fn near(&self, layer: usize, p: P2, reach: f64) -> Option<&Stretch> {
        let off = |s: &Stretch| {
            let d = [s.b[0] - s.a[0], s.b[1] - s.a[1]];
            let t = (((p[0] - s.a[0]) * d[0] + (p[1] - s.a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
            (s.a[0] + t * d[0] - p[0]).hypot(s.a[1] + t * d[1] - p[1]) - 0.5 * s.w
        };
        self.stretches.iter().filter(|s| s.layer == layer).map(|s| (off(s), s)).filter(|s| s.0 <= reach).min_by(|a, b| a.0.total_cmp(&b.0)).map(|s| s.1)
    }
    /// The layer on which most signal tracks lie.
    pub fn busiest_layer(&self) -> usize {
        let len = |l: usize| self.stretches.iter().filter(|s| s.layer == l).map(|s| (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1])).sum::<f64>();
        (0..self.layers.len()).max_by(|a, b| len(*a).total_cmp(&len(*b)).then(b.cmp(a))).unwrap_or(0)
    }

    /// The board and the bare copper of a layer; with `labels` also the tracks by how near their nets are to the limit, the
    /// cables and the numbered weak spots.
    pub fn draw(&self, layer: usize, w: usize, h: usize, labels: bool, dark: bool) -> Picture {
        let layer = layer.min(self.layers.len() - 1);
        let left = if !labels { 0.0 } else if w >= 900 { 130.0 } else { 85.0 };
        let pad = if labels { 14.0 } else { 0.0 };
        let zoom = ((w as f64 - left - 2.0 * pad) / self.size[0]).min((h as f64 - 2.0 * pad) / self.size[1]).max(1e-6);
        let origin = [left + (w as f64 - left - self.size[0] * zoom) / 2.0, (h as f64 - self.size[1] * zoom) / 2.0];
        let bg = crate::render::background_mid(dark);
        let (blank, metal, still) = if dark { ([38, 48, 46], [62, 70, 74], [96, 104, 108]) } else { ([222, 232, 224], [196, 203, 203], [160, 168, 170]) };
        let mut pic = Picture { w, h, rgba: vec![255; w * h * 4], zoom, origin };
        for y in 0..h {
            for x in 0..w {
                let (i, j) = ((x as f64 + 0.5 - origin[0]) / (zoom * self.res), (y as f64 + 0.5 - origin[1]) / (zoom * self.res));
                let k = i.max(0.0) as usize + j.max(0.0) as usize * self.w;
                let c = if i < 0.0 || j < 0.0 || i >= self.w as f64 || j >= self.h as f64 || !self.inside[k] { bg } else if self.metal[layer][k] { metal } else { blank };
                let o = (y * w + x) * 4;
                pic.rgba[o..o + 3].copy_from_slice(&c);
            }
        }
        if labels {
            // the loudest last, so that they show
            let mut order: Vec<&Stretch> = self.stretches.iter().filter(|s| s.layer == layer).collect();
            order.sort_by_key(|s| std::cmp::Reverse(self.row_index(s.net).unwrap_or(usize::MAX)));
            for s in order {
                let (a, b, r) = (pic.place(self.size, s.a), pic.place(self.size, s.b), (0.5 * s.w * zoom).max(0.8));
                stroke(&mut pic, a, b, r, self.color(s).unwrap_or(still));
            }
            for c in self.cables.iter().filter(|c| c.attached) {
                let (a, b) = (pic.place(self.size, c.lo), pic.place(self.size, c.hi));
                (0..2).for_each(|d| super::power::outline(&mut pic, [a[0].min(b[0]) - d as f64, a[1].min(b[1]) - d as f64], [a[0].max(b[0]) + d as f64, a[1].max(b[1]) + d as f64], if dark { [255; 3] } else { [20, 20, 30] }));
            }
            for (i, s) in self.spots.iter().enumerate().filter(|(_, s)| s.layer.is_none_or(|l| l == layer)).rev() {
                let c = pic.place(self.size, s.at);
                let text = (i + 1).to_string();
                let r = 6.0 + 3.0 * text.len() as f64;
                disc(&mut pic, c, r + 1.5, [255; 3]);
                disc(&mut pic, c, r, if s.hot { [205, 35, 55] } else { [205, 120, 0] });
                draw_text(&mut pic.rgba, w, h, (c[0] - 3.0 * text.len() as f64 + 0.5).max(0.0) as usize, (c[1] - 3.5).max(0.0) as usize, &text, 1, [255; 3]);
            }
            draw_legend(&mut pic.rgba, w, h, self.scale(), false, "DB", dark);
        }
        pic
    }

    /// Ends of the field's axis for the spectrum [dBµV/m].
    pub fn ends(&self) -> (f64, f64) {
        let top = self.total.iter().map(|t| t.1).fold(60.0, f64::max);
        (0.0, 10.0 * (top / 10.0).ceil())
    }
    /// Field at 3 m over frequency of all nets together (grey), of one of them (blue), and the limit (red).
    pub fn spectrum(&self, row: Option<usize>, w: usize, h: usize, dark: bool) -> Picture {
        let (bg, ink, grid, all) = if dark { ([24, 27, 34], [225, 228, 235], [58, 64, 76], [140, 146, 158]) } else { ([255; 3], [20, 20, 30], [214, 218, 224], [130, 136, 148]) };
        let mut rgba = vec![255; w * h * 4];
        rgba.chunks_mut(4).for_each(|p| p[..3].copy_from_slice(&bg));
        let (lo, hi) = self.ends();
        let (x0, x1, y0, y1) = (70.0, w as f64 - 20.0, h as f64 - 40.0, 20.0);
        let sx = |f: f64| x0 + (x1 - x0) * (f / FROM).ln() / (TO / FROM).ln();
        let sy = |e: f64| y0 + (y1 - y0) * (e.clamp(lo, hi) - lo) / (hi - lo);
        for f in TICKS {
            draw_line(&mut rgba, w, h, sx(f), y0, sx(f), y1, grid);
            draw_text(&mut rgba, w, h, (sx(f) - 18.0) as usize, y0 as usize + 10, &hertz(f).replace(' ', ""), 1, ink);
        }
        for e in (lo as i32..=hi as i32).step_by(10) {
            draw_line(&mut rgba, w, h, x0, sy(e as f64), x1, sy(e as f64), grid);
            draw_text(&mut rgba, w, h, 40, (sy(e as f64) - 3.0).max(0.0) as usize, &e.to_string(), 1, ink);
        }
        let mut thick = |a: P2, b: P2, c| (-1..=1).for_each(|d| draw_line(&mut rgba, w, h, a[0] + d as f64, a[1], b[0] + d as f64, b[1], c));
        for (f, e) in &self.total {
            thick([sx(*f), y0], [sx(*f), sy(*e)], all);
        }
        for t in row.iter().flat_map(|r| &self.rows[*r].tones).filter(|t| t.e > lo) {
            thick([sx(t.f), y0], [sx(t.f), sy(t.e)], [30, 110, 220]);
        }
        let mut last = [x0, sy(limit(self.class, FROM))];
        for i in 1..=400 {
            let f = FROM * (TO / FROM).powf(i as f64 / 400.0);
            let next = [sx(f), sy(limit(self.class, f))];
            (-1..=1).for_each(|d| draw_line(&mut rgba, w, h, last[0], last[1] + d as f64, next[0], next[1] + d as f64, [205, 35, 55]));
            last = next;
        }
        Picture { w, h, rgba, zoom: 1.0, origin: [0.0; 2] }
    }
}
/// Frequencies marked on the spectrum's axis.
pub const TICKS: [f64; 6] = [30e6, 50e6, 100e6, 200e6, 500e6, 1e9];

#[cfg(test)]
mod tests {
    use super::super::section::{Bar, Section};
    use super::*;

    /// A track over the plane of a board 100 × 40 mm, from x = 20 to 80 mm: 2 mm wide, 1.5 mm above it, open at its end.
    fn track(y: f64) -> Net {
        let s = Section { half: 20.0, bands: vec![(0.035, 1.0), (1.5, 4.4), (0.035, 1.0), (18.0, 1.0)], bars: vec![Bar { x0: -20.0, x1: 20.0, band: 0, line: 0 }, Bar { x0: -1.0, x1: 1.0, band: 2, line: 1 }], coat: vec![(2, true)], mask: (0.0, 1.0) };
        let l = s.solve(super::super::signals::FINE);
        let elements = (0..12).map(|i| Element { at: [22.5 + 5.0 * i as f64, y], dr: [5.0, 0.0], s: 2.5 + 5.0 * i as f64, open: l.open[0], l: l.l[0][0], layer: 0 }).collect();
        Net { elements, fills: vec![], z: l.z0(0), slow: l.delay(0) * 1e-3, long: 60.0, source: 50.0, load: Some(0.0), out: vec![], passes: vec![] }
    }
    fn cable(length: f64) -> Cable {
        Cable { part: "J1".into(), what: "wires", attached: true, length, shielded: true, ferrite: 0.0, wires: 1, at: [100.0, 20.0], lo: [98.0, 15.0], hi: [100.0, 25.0], given: [false; 4] }
    }
    /// Field at 3 m for a sine of 1 V.
    fn field(net: &Net, long: Option<f64>, f: f64) -> f64 {
        let end = Antenna { way: Way::Board, u: [1.0, 0.0], from: 0.0, to: 100.0, wide: 40.0, middle: 20.0 };
        let across = Antenna { way: Way::Board, u: [0.0, 1.0], from: 0.0, to: 40.0, wide: 100.0, middle: -50.0 };
        let mut antennas = vec![Antenna { way: Way::Board, ..end }, across];
        let cables: Vec<Cable> = long.map(cable).into_iter().collect();
        if long.is_some() {
            antennas.push(Antenna { way: Way::Cable(0), ..end });
        }
        let rate = Rate { mega: f * 1e-6, clock: true, rise: None, volts: None, sure: true, why: String::new() };
        let lot = Lot { halves: vec![(net, 1.0)], rate, rise: 1e-9, volts: PI / 2.0, onto: vec![] };
        let w = ways(&lot, f, &antennas, &cables, [50.0, 20.0]);
        db(w[0].1)
    }
    /// SimCraft's broadband field solver on the same board as a model (2 mm cells, 200 mm of air, port of 50 Ω and 1 V, the
    /// cable a bar of 2 × 2 mm at the end of the plane), field at 3 m in free space [dBµV/m]. A test site adds 6 dB by its
    /// floor, and 6 dB more to a cable, whose other half is then the floor (37 instead of 73 Ω).
    #[test]
    fn agrees_with_the_full_field_solver() {
        for (f, e) in [(810e6, 74.3), (905e6, 77.9), (1000e6, 81.1)] {
            let got = field(&track(20.0), None, f);
            assert!((got - e).abs() < 3.0, "board alone at {f}: {got}, field solver {e}");
        }
        // cables at their resonances
        for (y, l, f, e) in [(20.0, 0.3, 335e6, 68.5), (20.0, 0.3, 715e6, 80.3), (4.0, 0.3, 335e6, 76.4), (4.0, 0.3, 715e6, 86.7), (20.0, 0.6, 382e6, 70.8), (20.0, 0.6, 620e6, 78.5), (20.0, 0.6, 858e6, 82.6)] {
            let got = field(&track(y), Some(l), f) - 12.0;
            assert!((got - e).abs() < 3.5, "track at {y}, cable {l} m at {f}: {got}, field solver {e}");
        }
        // and between them it stays on the safe side
        for (f, e) in [(240e6, 64.1), (430e6, 63.7), (525e6, 67.3), (858e6, 76.6)] {
            assert!(field(&track(20.0), Some(0.3), f) - 12.0 > e);
        }
    }

    /// Shim and Hubing, IEEE Trans. EMC 47 (2005): a track 1 mm wide and 50 mm long, 1 mm above a plane of 100 × 40 mm, drives
    /// board against cable with 9.7 mV for each volt.
    #[test]
    fn voltage_on_the_cable_as_published() {
        let s = Section { half: 20.0, bands: vec![(0.035, 1.0), (1.0, 1.0), (0.035, 1.0), (18.0, 1.0)], bars: vec![Bar { x0: -20.0, x1: 20.0, band: 0, line: 0 }, Bar { x0: -0.5, x1: 0.5, band: 2, line: 1 }], coat: vec![(2, true)], mask: (0.0, 1.0) };
        let a = Antenna { way: Way::Cable(0), u: [1.0, 0.0], from: 0.0, to: 100.0, wide: 40.0, middle: 20.0 };
        let mv = 1e3 * s.solve(super::super::signals::FINE).open[0] * a.density([50.0, 20.0]) * (a.share([75.0, 20.0], 1e-6).0 - a.share([25.0, 20.0], 1e-6).0) / a.share([100.0, 20.0], 1e-6).0;
        assert!((20.0 * (mv / 9.7).log10()).abs() < 2.5, "{mv} mV");
    }

    #[test]
    fn spectra() {
        let r = |mega, clock| Rate { mega, clock, rise: None, volts: None, sure: true, why: String::new() };
        // third harmonic of a square wave, and a weak second one
        assert!((strength(&r(20.0, true), 60e6) - 2.0 / (3.0 * PI)).abs() < 1e-12);
        assert!((strength(&r(20.0, true), 40e6) - (TAU * 0.52).sin().abs() / PI).abs() < 1e-12);
        assert_eq!(lines(&r(100.0, true)).iter().map(|l| (l.1 * 1e-6).round()).take(9).collect::<Vec<_>>(), (1..=9).map(|n| 100.0 * n as f64).collect::<Vec<_>>());
        // an edge halves nothing below 1/(π·t), then falls with the frequency
        assert_eq!(edge(1e-9, 100e6), 1.0);
        assert!((edge(1e-9, 1e9) - 1.0 / PI).abs() < 1e-12);
        // FCC part 15 and CISPR 32, class B
        assert!((limit(Class::B, 50e6) - 40.0).abs() < 0.1 && (limit(Class::B, 150e6) - 40.46).abs() < 0.1 && (limit(Class::B, 500e6) - 46.0).abs() < 0.1);
        assert!(limit(Class::A, 50e6) > limit(Class::B, 50e6) + 8.0);
    }
}
