//! Supply noise of a whole board: how steady the capacitors keep the voltage at every chip when its current jumps.
//!
//! * For each supply the inductance and resistance between the pads of its chips, capacitors and the part that feeds it come
//!   from its own copper over the ground (`loops`, `copper`), each as a matrix. The copper's capacitance to ground is added
//!   at the pads by the share that each has in the voltage of a place (Guyan's reduction).
//! * Capacitors are a capacitance, a resistance and an inductance in series (`caps`) with the way from their ground pad to
//!   the ground copper that carries the current back.
//! * The impedance that a chip sees at its pins, from 10 kHz to 1 GHz, times the jump of its current is the noise. The board
//!   answers for it up to some 50 MHz; above, the chip's own package and die do.

use super::caps::{self, Real};
use super::copper::{BoardNets, NetCopper};
use super::cut::Stack;
use super::draw::{How, Parts, UNFAMILIAR, ohms};
use super::loops::{Ground, Loops, via};
use super::power::{Picture, Spot, control, disc, feeder, is_chip, is_connector, is_ground, letters, other_net, outline, passes_on, rail_names, round_up, switches, volts_in_name};
use super::*;
use crate::fem::Progress;
use crate::render::{band_color, draw_legend, draw_line, draw_text};
use crate::results::float;
use rayon::prelude::*;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::{BTreeSet, HashMap, HashSet};

const MAX_PIXELS: usize = 1_500_000;
const LONGER: f64 = 1100.0;
const LISTED: usize = 40;
/// Frequencies [Hz]: from, to, and how many in each decade.
pub const FROM: f64 = 1e4;
const DECADES: usize = 5;
const PER_DECADE: usize = 50;
/// Loss of laminate.
const TAN_D: f64 = 0.02;
const NONE: u8 = u8::MAX;

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OwnCap {
    /// Capacitance that is left under its voltage.
    #[serde(default)]
    pub uf: Option<f64>,
    #[serde(default)]
    pub mohm: Option<f64>,
    #[serde(default)]
    pub nh: Option<f64>,
}
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OwnRail {
    #[serde(default)]
    pub volts: Option<f64>,
    /// Resistance and inductance of what feeds it.
    #[serde(default)]
    pub feed_mohm: Option<f64>,
    #[serde(default)]
    pub feed_nh: Option<f64>,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ask {
    /// Currents that are known better than the estimates: supply, chip, amps.
    #[serde(default)]
    pub amps: BTreeMap<String, BTreeMap<String, f64>>,
    #[serde(default)]
    pub caps: BTreeMap<String, OwnCap>,
    #[serde(default)]
    pub rails: BTreeMap<String, OwnRail>,
    #[serde(default = "five")]
    pub ripple_percent: f64,
    /// Share of a chip's current that comes and goes at once.
    #[serde(default = "half")]
    pub step_percent: f64,
    #[serde(default = "half")]
    pub top_mhz: f64,
    #[serde(default)]
    pub outer_gap_mm: Option<f64>,
}
fn five() -> f64 {
    5.0
}
fn half() -> f64 {
    50.0
}
impl Default for Ask {
    fn default() -> Self {
        Ask { amps: BTreeMap::new(), caps: BTreeMap::new(), rails: BTreeMap::new(), ripple_percent: five(), step_percent: half(), top_mhz: half(), outer_gap_mm: None }
    }
}

// ------------------------------------------------------------------ circuit

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct C(pub f64, pub f64);
impl C {
    pub fn abs(self) -> f64 {
        self.0.hypot(self.1)
    }
    pub fn inv(self) -> C {
        let d = self.0 * self.0 + self.1 * self.1;
        C(self.0 / d, -self.1 / d)
    }
}
impl std::ops::Add for C {
    type Output = C;
    fn add(self, o: C) -> C {
        C(self.0 + o.0, self.1 + o.1)
    }
}
impl std::ops::Sub for C {
    type Output = C;
    fn sub(self, o: C) -> C {
        C(self.0 - o.0, self.1 - o.1)
    }
}
impl std::ops::Mul for C {
    type Output = C;
    fn mul(self, o: C) -> C {
        C(self.0 * o.0 - self.1 * o.1, self.0 * o.1 + self.1 * o.0)
    }
}

/// Solves A·x = b for each column of `b` (n × m, row by row), in place.
fn solve(a: &mut [C], b: &mut [C], n: usize, m: usize) {
    for k in 0..n {
        let p = (k..n).max_by(|i, j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs())).unwrap_or(k);
        if p != k {
            (0..n).for_each(|c| a.swap(k * n + c, p * n + c));
            (0..m).for_each(|c| b.swap(k * m + c, p * m + c));
        }
        let d = a[k * n + k].inv();
        let (up, down) = a.split_at_mut((k + 1) * n);
        let row = &up[k * n..];
        let (bu, bd) = b.split_at_mut((k + 1) * m);
        let brow = &bu[k * m..];
        for (r, br) in down.chunks_mut(n).zip(bd.chunks_mut(m)) {
            let f = r[k] * d;
            if f != C(0.0, 0.0) {
                (k + 1..n).for_each(|c| r[c] = r[c] - f * row[c]);
                (0..m).for_each(|c| br[c] = br[c] - f * brow[c]);
            }
        }
    }
    for k in (0..n).rev() {
        let d = a[k * n + k].inv();
        for c in 0..m {
            let s = (k + 1..n).fold(b[k * m + c], |s, j| s - a[k * n + j] * b[j * m + c]);
            b[k * m + c] = s * d;
        }
    }
}

/// What feeds a supply: resistance [Ω], inductance [H], and what damps it [Ω].
#[derive(Debug, Clone)]
struct Feed {
    ohm: f64,
    h: f64,
    damp: Option<f64>,
    why: String,
}
impl Feed {
    fn y(&self, w: f64) -> C {
        let l = C(0.0, w * self.h);
        let l = self.damp.map_or(l, |r| (l.inv() + C(1.0 / r, 0.0)).inv());
        (l + C(self.ohm, 0.0)).inv()
    }
}
/// Capacitance, resistance and inductance in series [F, Ω, H].
fn series(f: f64, ohm: f64, h: f64, w: f64) -> C {
    C(ohm, w * h - 1.0 / (w * f)).inv()
}

/// A supply reduced to its pads. Port 0 is the reference of the matrices.
struct Net {
    /// Ports less one, and their matrices: resistance [Ω], inductance [H].
    k: usize,
    r: Vec<f64>,
    l: Vec<f64>,
    /// Capacitance to ground between all ports [F].
    c: Vec<f64>,
}
impl Net {
    /// Impedance to ground at the ports `at` with `shunt` at each port.
    fn seen(&self, w: f64, shunt: &[C], at: &[usize]) -> Vec<C> {
        let (k, n, m) = (self.k, self.k + 1, at.len());
        let mut z: Vec<C> = self.r.iter().zip(&self.l).map(|(r, l)| C(*r, w * l)).collect();
        let mut b = vec![C(0.0, 0.0); k * k];
        (0..k).for_each(|i| b[i * k + i] = C(1.0, 0.0));
        solve(&mut z, &mut b, k, k);
        let mut y = vec![C(0.0, 0.0); n * n];
        for i in 0..k {
            for j in 0..k {
                let v = b[i * k + j];
                let at = [(i + 1, j + 1, 1.0), (i + 1, 0, -1.0), (0, j + 1, -1.0), (0, 0, 1.0)];
                at.iter().for_each(|(p, q, s)| y[p * n + q] = y[p * n + q] + C(s * v.0, s * v.1));
            }
        }
        for (y, c) in y.iter_mut().zip(&self.c) {
            *y = *y + C(w * c * TAN_D, w * c);
        }
        (0..n).for_each(|i| y[i * n + i] = y[i * n + i] + shunt[i]);
        let mut x = vec![C(0.0, 0.0); n * m];
        at.iter().enumerate().for_each(|(q, p)| x[p * m + q] = C(1.0, 0.0));
        solve(&mut y, &mut x, n, m);
        at.iter().enumerate().map(|(q, p)| x[p * m + q]).collect()
    }
    /// Inductance of the way from one port to another [H].
    fn between(&self, p: usize, q: usize) -> f64 {
        let l = |p: usize, q: usize| if p == 0 || q == 0 { 0.0 } else { self.l[(p - 1) * self.k + q - 1] };
        l(p, p) + l(q, q) - 2.0 * l(p, q)
    }
}

// ------------------------------------------------------------------ answer

/// A capacitor between a supply and ground.
#[derive(Debug, Clone)]
pub struct Cap {
    pub part: String,
    pub net: String,
    pub real: Real,
    /// Typed over: capacitance, resistance, inductance.
    pub given: [bool; 3],
    /// Inductance from its ground pad to the ground copper that carries the current back [nH].
    pub mount: f64,
    pub at: P2,
    pub lo: P2,
    pub hi: P2,
}

/// A supply as one chip sees it.
#[derive(Debug, Clone)]
pub struct Row {
    pub part: String,
    pub net: String,
    pub volts: Option<f64>,
    /// Where a voltage comes from that neither the net's name nor you told.
    pub volts_why: Option<String>,
    /// Current, and where it comes from; None: not known.
    pub amps: Option<f64>,
    pub why: String,
    pub given: bool,
    /// Impedance that keeps the noise within the limit [Ω].
    pub target: Option<f64>,
    /// Up to here the board counts [Hz].
    pub top: f64,
    /// Impedance at each of `Supply::freq` [Ω].
    pub z: Vec<f64>,
    /// Where it is worst up to `top`: frequency [Hz], impedance [Ω].
    pub worst: (f64, f64),
    /// Largest noise [V].
    pub noise: Option<f64>,
    /// Capacitors on this supply by the inductance of the loop to them, all in all [nH]; the nearest first.
    pub caps: Vec<(usize, f64)>,
    /// What feeds the supply, and its resistance [Ω] and inductance [H].
    pub feed: String,
    pub feed_z: (f64, f64),
    pub at: P2,
    pub lo: P2,
    pub hi: P2,
}
impl Row {
    pub fn percent(&self) -> Option<f64> {
        Some(100.0 * self.noise? / self.volts?)
    }
}

pub struct Supply {
    pub answer: Value,
    pub path: String,
    pub layers: Vec<String>,
    pub size: P2,
    pub freq: Vec<f64>,
    /// The noisiest first.
    pub rows: Vec<Row>,
    pub caps: Vec<Cap>,
    pub spots: Vec<Spot>,
    /// Row of each weak spot.
    pub spot_rows: Vec<usize>,
    pub ripple: f64,
    nets: Vec<String>,
    w: usize,
    h: usize,
    res: f64,
    inside: Vec<bool>,
    /// On each layer: the supply (index into `nets`), and whether there is any copper.
    copper: Vec<Vec<(u8, bool)>>,
}

/// Whether a part counts as a chip here: what a connector gives away is no load to keep steady.
pub fn draws(part: &str) -> bool {
    is_chip(part) && letters(part) != "Q"
}

pub fn check(path: &str, ask: &Ask, prog: Progress) -> Result<Supply> {
    prog.report(0.0, "reading the board")?;
    check_on(&BoardNets::load(path)?, ask, prog)
}

struct Rail {
    net: String,
    volts: Option<f64>,
    /// Where the voltage comes from; None: from the net's name, or typed.
    guess: Option<String>,
    source: Option<String>,
    regulator: Option<String>,
}

/// The supplies of the board: those that `power` finds, and the quiet nets behind their filters.
fn rails(b: &BoardNets, own: &HashMap<String, &OwnRail>) -> Vec<Rail> {
    let mut names = rail_names(b);
    let mut feeds: HashSet<&str> = HashSet::new();
    let earthed: HashSet<&str> = b.pads.iter().filter(|p| p.net.as_deref().is_some_and(is_ground) && letters(&p.reference) == "C").map(|p| p.reference.as_str()).collect();
    let mut held: HashSet<&str> = HashSet::new();
    for p in &b.pads {
        let Some(n) = p.net.as_deref().filter(|n| !n.is_empty()) else { continue };
        if p.kind.starts_with("power_in") && is_chip(&p.reference) {
            feeds.insert(n);
        }
        if earthed.contains(p.reference.as_str()) {
            held.insert(n);
        }
    }
    let known: HashSet<&str> = names.iter().copied().collect();
    let mut more: Vec<&str> = feeds.intersection(&held).copied().filter(|n| !known.contains(n) && !is_ground(n) && !switches(n) && !control(n)).collect();
    more.sort_unstable();
    names.extend(&more);
    let mut out: Vec<Rail> = names.iter().map(|n| {
        let (source, regulator) = feeder(b, n, &names);
        Rail { net: n.to_string(), volts: own.get(*n).and_then(|o| o.volts).or_else(|| volts_in_name(n)), guess: None, source, regulator }
    }).collect();
    behind_filters(b, &mut out);
    // a net without a name or a feeder is a chip's own business
    out.retain(|r| !more.contains(&r.net.as_str()) || r.source.is_some() && r.volts.is_some());
    // what the regulator is called, or else the most common voltage
    for r in out.iter_mut().filter(|r| r.volts.is_none()) {
        let told = [&r.regulator, &r.source].into_iter().flatten().find_map(|p| {
            let value = b.board.footprints.iter().find(|f| f.reference == *p).filter(|f| is_chip(&f.reference))?.value.as_str();
            Some((regulated(value)?, format!("from {p}, {value}")))
        });
        if let Some((v, why)) = told {
            (r.volts, r.guess) = (Some(v), Some(why));
        }
    }
    behind_filters(b, &mut out);
    for r in out.iter_mut().filter(|r| r.volts.is_none()) {
        let old = b.parts_on(&r.net).into_iter().filter_map(|p| b.board.footprints.iter().find(|f| f.reference == p)).any(|f| f.value.to_uppercase().split_once("74").is_some_and(|k| k.1.starts_with("LS") || k.1.starts_with("HCT")));
        let cell = r.net.to_uppercase().contains("BAT");
        (r.volts, r.guess) = if cell { (Some(3.7), Some("a guess from its name: one lithium cell".into())) } else if old { (Some(5.0), Some("a guess from its 5 V logic chips".into())) } else { (Some(3.3), Some("a guess, as neither its name nor its regulator tells".into())) };
    }
    out
}

/// Behind a filter the voltage is the same.
fn behind_filters(b: &BoardNets, all: &mut [Rail]) {
    for _ in 0..4 {
        for i in 0..all.len() {
            if all[i].volts.is_none() {
                let links = b.parts_on(&all[i].net).into_iter().filter(|p| passes_on(b, p)).filter_map(|p| other_net(b, p, &all[i].net));
                if let Some((v, g)) = links.filter_map(|n| all.iter().find(|r| r.net == n).and_then(|r| Some((r.volts?, r.guess.clone())))).next() {
                    (all[i].volts, all[i].guess) = (Some(v), g);
                }
            }
        }
    }
}

/// Output voltage in the name of a regulator: "AMS1117-3.3", "AP2112K-3V3", "LM7805".
fn regulated(value: &str) -> Option<f64> {
    let fine = |v: &f64| (0.5..=48.0).contains(v);
    if let Some(v) = value.split(['-', '_', ' ', '/']).skip(1).find_map(|t| volts_in_name(t).or_else(|| t.contains('.').then(|| t.parse().ok())?)).filter(fine) {
        return Some(v);
    }
    let digits: String = value.chars().skip_while(|c| !c.is_ascii_digit()).filter(|c| !matches!(c, 'L' | 'M')).take_while(|c| c.is_ascii_digit()).collect();
    (digits.len() == 4 && digits.starts_with("78")).then(|| digits[2..].parse().ok())?.filter(fine)
}

/// Henries of "10uH" or "2.2 µH".
fn henries(value: &str) -> Option<f64> {
    let t = value.to_uppercase();
    let end = t.find('H')?;
    caps::microfarads(&t[..end].trim().replace(' ', "").to_lowercase()).map(|v| v * 1e-6)
}

fn feed(b: &BoardNets, r: &Rail, own: Option<&OwnRail>) -> Feed {
    let source = r.source.as_deref();
    let value = source.and_then(|s| b.board.footprints.iter().find(|f| f.reference == s)).map_or("", |f| f.value.as_str());
    // a regulator answers up to about 100 kHz and has 0.1 Ω there; beyond, its output stage has about an ohm
    let mut f = Feed { ohm: 0.01, h: 160e-9, damp: Some(1.0), why: String::new() };
    let kind = source.map(letters).unwrap_or_default();
    let name = source.unwrap_or("");
    f.why = match kind.as_str() {
        "FB" => {
            let z = value.split(['@', ' ', '/']).find_map(ohms).filter(|z| (5.0..5000.0).contains(z)).unwrap_or(600.0);
            // resistive at 100 MHz, a coil below some 20 MHz
            (f.ohm, f.h, f.damp) = (0.1, z / (std::f64::consts::TAU * 20e6), Some(z));
            format!("ferrite {name}, {z:.0} Ω at 100 MHz")
        }
        "L" if r.regulator.is_none() => {
            let h = henries(value).unwrap_or(10e-6);
            (f.ohm, f.h, f.damp) = (0.1, h, Some(1000.0));
            format!("filter coil {name}, {} µH", float(h * 1e6))
        }
        _ if source.is_some_and(is_connector) => {
            (f.ohm, f.h, f.damp) = (0.05, 500e-9, None);
            format!("a cable of half a metre at {name}")
        }
        _ if source.is_some() => format!("regulator {}, taken as 0.1 Ω at 100 kHz", r.regulator.as_ref().filter(|g| *g != name).map_or(name.to_string(), |g| format!("{g} through {name}"))),
        _ => "nothing found that feeds it, taken as a regulator with 0.1 Ω at 100 kHz".into(),
    };
    if let Some(o) = own {
        f.ohm = o.feed_mohm.map_or(f.ohm, |v| v * 1e-3);
        if let Some(h) = o.feed_nh {
            (f.h, f.damp) = (h * 1e-9, None);
        }
        if o.feed_mohm.is_some() || o.feed_nh.is_some() {
            f.why = format!("{}, with your values", f.why);
        }
    }
    f
}

/// Inductance of a chip's own leads for `n` supply pins [H].
fn package(b: &BoardNets, part: &str, n: usize) -> f64 {
    let name = b.board.footprints.iter().find(|f| f.reference == part).map_or(String::new(), |f| f.footprint.to_uppercase());
    let short = ["BGA", "QFN", "DFN", "SON", "CSP", "LGA", "WLP"].iter().any(|k| name.contains(k));
    // there and back
    2.0 * if short { 0.8e-9 } else { 3e-9 } / n.max(1) as f64
}

/// Weighted pads that count as one place.
struct Port {
    pads: Vec<(usize, f64)>,
}
impl Port {
    fn new(b: &BoardNets, pads: Vec<usize>) -> Port {
        let all: f64 = pads.iter().map(|p| b.area(*p)).sum();
        Port { pads: pads.iter().map(|p| (*p, b.area(*p) / all)).collect() }
    }
}

/// The matrix between ports of copper with one kind of conductance, and the voltages at the nodes `keep`.
fn matrix(b: &BoardNets, cu: &NetCopper, ports: &[Port], keep: &[usize]) -> Result<(Vec<f64>, Vec<Vec<f32>>)> {
    let pads: Vec<usize> = ports[1..].iter().flat_map(|p| p.pads.iter().map(|q| q.0)).collect();
    let zero: Vec<usize> = ports[0].pads.iter().map(|p| p.0).collect();
    let k = ports.len() - 1;
    if k == 0 {
        return Ok((vec![], vec![]));
    }
    let w = cu.wire(b, &zero, &pads)?;
    let mut start = vec![0];
    ports[1..].iter().for_each(|p| start.push(start[start.len() - 1] + p.pads.len()));
    let sets: Vec<Vec<f64>> = (0..k)
        .map(|i| {
            let mut amps = vec![0.0; pads.len()];
            ports[i + 1].pads.iter().enumerate().for_each(|(n, p)| amps[start[i] + n] = p.1);
            amps
        })
        .collect();
    let done: Vec<(Vec<f64>, Vec<f32>)> = w.each(&sets, |v| {
        let at = (0..k).map(|j| ports[j + 1].pads.iter().enumerate().map(|(n, p)| p.1 * w.at_pad(&v, start[j] + n).unwrap_or(0.0)).sum()).collect();
        (at, keep.iter().map(|n| v[*n] as f32).collect())
    })?;
    let (mut m, mut fields) = (vec![0.0; k * k], Vec::with_capacity(k));
    for (i, (at, f)) in done.into_iter().enumerate() {
        // the same both ways
        for (j, v) in at.iter().enumerate() {
            m[i * k + j] += 0.5 * v;
            m[j * k + i] += 0.5 * v;
        }
        fields.push(f);
    }
    Ok((m, fields))
}

/// The copper's capacitance to ground, shared out to the ports by their part in the voltage of each place.
fn shares(l: &[f64], fields: &[Vec<f32>], nf: &[f64]) -> Vec<f64> {
    let k = fields.len();
    let n = k + 1;
    let all: f64 = nf.iter().sum();
    let mut out = vec![0.0; n * n];
    out[0] = all;
    if k == 0 {
        return out;
    }
    let mut a: Vec<C> = l.iter().map(|v| C(*v, 0.0)).collect();
    let mut inv = vec![C(0.0, 0.0); k * k];
    (0..k).for_each(|i| inv[i * k + i] = C(1.0, 0.0));
    solve(&mut a, &mut inv, k, k);
    let one: Vec<f64> = fields.par_iter().map(|f| f.iter().zip(nf).map(|(x, c)| *x as f64 * c).sum()).collect();
    let two: Vec<f64> = (0..k * k).into_par_iter().map(|q| if q / k > q % k { 0.0 } else { fields[q / k].iter().zip(&fields[q % k]).zip(nf).map(|((x, y), c)| *x as f64 * *y as f64 * c).sum() }).collect();
    let m = |i: usize, j: usize| two[i.min(j) * k + i.max(j)];
    let b = |i: usize, j: usize| inv[i * k + j].0;
    let mb: Vec<f64> = (0..k * k).map(|q| (0..k).map(|j| m(q / k, j) * b(j, q % k)).sum()).collect();
    let mut rest = all;
    for i in 0..k {
        let whole: f64 = (0..k).map(|j| b(i, j) * one[j]).sum();
        let mut row = 0.0;
        for j in 0..k {
            let v: f64 = (0..k).map(|q| b(i, q) * mb[q * k + j]).sum();
            out[(i + 1) * n + j + 1] = v;
            row += v;
        }
        out[(i + 1) * n] = whole - row;
        out[i + 1] = whole - row;
        rest -= whole + (whole - row);
    }
    out[0] = rest;
    out
}

pub fn hertz(f: f64) -> String {
    let (v, u) = if f >= 0.9995e9 { (f * 1e-9, "GHz") } else if f >= 0.9995e6 { (f * 1e-6, "MHz") } else { (f * 1e-3, "kHz") };
    format!("{} {u}", if v >= 9.95 { format!("{v:.0}") } else { format!("{v:.1}").trim_end_matches(".0").to_string() })
}
pub fn ohm(z: f64) -> String {
    let short = |v: f64| if v >= 9.95 { format!("{v:.0}") } else { format!("{v:.1}").trim_end_matches(".0").to_string() };
    if z >= 0.9995 { format!("{} Ω", short(z)) } else { format!("{} mΩ", short(z * 1e3)) }
}

/// The capacitor that, set right at the pins, brings the impedance down most: what it is, and the new worst value.
fn remedy(freq: &[f64], z: &[C], top: f64, now: f64, target: f64) -> Option<(String, f64)> {
    let tries = [("100 nF 0402", 0.095, 25.0, 0.6), ("1 µF 0402", 0.65, 10.0, 0.6), ("4.7 µF 0603", 3.0, 6.0, 0.87), ("10 µF 0805", 7.0, 5.0, 1.05), ("100 µF", 100.0, 100.0, 3.0)];
    let with = |c: &(&str, f64, f64, f64), n: usize| {
        // two short vias bring it to the copper
        let h = (c.3 + 0.5) * 1e-9;
        freq.iter().zip(z).filter(|x| *x.0 <= top).map(|(f, z)| {
            let y = series(c.1 * 1e-6, c.2 * 1e-3, h, std::f64::consts::TAU * f);
            (z.inv() + C(y.0 * n as f64, y.1 * n as f64)).inv().abs()
        }).fold(0.0, f64::max)
    };
    // the smallest that does, or else the best
    for n in 1..=4 {
        for c in &tries {
            let v = with(c, n);
            if v <= target {
                return Some((if n == 1 { format!("{} right at the pins", c.0) } else { format!("{n} × {} right at the pins", c.0) }, v));
            }
        }
    }
    let best = tries.iter().map(|c| (c, with(c, 4))).min_by(|a, b| a.1.total_cmp(&b.1))?;
    (best.1 < 0.7 * now).then(|| (format!("4 × {} right at the pins", best.0.0), best.1))
}

fn check_on(b: &BoardNets, ask: &Ask, prog: Progress) -> Result<Supply> {
    let board = &b.board;
    let sizes = [(ask.ripple_percent, "ripple_percent"), (ask.step_percent, "step_percent"), (ask.top_mhz, "top_mhz")];
    for (v, what) in sizes.into_iter().chain(ask.outer_gap_mm.map(|v| (v, "outer_gap_mm"))) {
        if !(v.is_finite() && v > 0.0) {
            bail!("{what} must be more than 0");
        }
    }
    if ask.step_percent > 100.0 {
        bail!("step_percent is the share of a chip's current that jumps: at most 100");
    }
    if ask.outer_gap_mm.is_some_and(|g| g * if board.layers.len() > 2 { 2.0 } else { 1.0 } >= board.thickness) {
        bail!("outer_gap_mm does not fit into a board of {} mm", board.thickness);
    }
    let stack = Stack::read(b, ask.outer_gap_mm);
    let mut warnings: Vec<String> = board.warnings.iter().cloned().chain(stack.notes.iter().cloned()).collect();
    if !b.pads.iter().any(|p| p.net.as_deref().is_some_and(is_ground)) {
        bail!("no ground net found by its name on this board");
    }
    // ---- what was typed
    let net_of = |n: &str| b.pads.iter().filter_map(|p| p.net.as_deref()).find(|x| x.eq_ignore_ascii_case(n)).map(String::from).ok_or_else(|| anyhow!("no net '{n}' with pads on this board (see pcb_rails)"));
    let fine = |v: Option<f64>, zero: bool| v.is_none_or(|v| v.is_finite() && (v > 0.0 || zero && v == 0.0));
    let mut own_rails: HashMap<String, &OwnRail> = HashMap::new();
    for (n, o) in &ask.rails {
        if !(fine(o.volts, false) && fine(o.feed_mohm, true) && fine(o.feed_nh, false)) {
            bail!("volts and feed_nh of '{n}' must be more than 0, and feed_mohm 0 or more");
        }
        own_rails.insert(net_of(n)?, o);
    }
    let mut own_caps: HashMap<String, &OwnCap> = HashMap::new();
    for (c, o) in &ask.caps {
        if !(fine(o.uf, false) && fine(o.mohm, true) && fine(o.nh, true)) {
            bail!("uf of {c} must be more than 0, and mohm and nh 0 or more");
        }
        own_caps.insert(b.part_of(c).ok_or_else(|| anyhow!("no part '{c}' on this board"))?, o);
    }
    let mut own_amps: HashMap<(String, String), f64> = HashMap::new();
    for (n, parts) in &ask.amps {
        let net = net_of(n)?;
        for (p, a) in parts {
            if !fine(Some(*a), true) {
                bail!("the current of {p} on '{n}' must be 0 A or more");
            }
            let part = b.part_of(p).filter(|q| !b.pads_of(q, &net).is_empty()).ok_or_else(|| anyhow!("no part '{p}' on net '{net}'"))?;
            own_amps.insert((net.clone(), part), *a);
        }
    }
    // ---- supplies and what hangs on them
    let mut rails = rails(b, &own_rails);
    for n in own_rails.keys().chain(own_amps.keys().map(|k| &k.0)) {
        if !rails.iter().any(|r| r.net == *n) {
            rails.push(Rail { net: n.clone(), volts: own_rails.get(n).and_then(|o| o.volts).or_else(|| volts_in_name(n)), guess: None, source: None, regulator: None });
        }
    }
    let feeds: HashSet<String> = rails.iter().flat_map(|r| [r.source.clone(), r.regulator.clone()]).flatten().collect();
    let known = Parts::new(b, rails.iter().map(|r| (r.net.clone(), r.volts)).collect());
    let foot: HashMap<&str, &Footprint> = board.footprints.iter().map(|f| (f.reference.as_str(), f)).collect();
    let ground = Ground::new(b);
    let freq: Vec<f64> = (0..=DECADES * PER_DECADE).map(|i| FROM * 10f64.powf(i as f64 / PER_DECADE as f64)).collect();
    let middle = |pads: &[usize]| pads.iter().map(|p| b.to_board(b.pads[*p].centre)).fold([0.0; 2], |s, p| [s[0] + p[0] / pads.len() as f64, s[1] + p[1] / pads.len() as f64]);
    let place = |part: &str, at: P2| foot.get(part).map_or((at, at), |f| (f.lo, f.hi));
    let earth = |part: &str| -> Vec<usize> { (0..b.pads.len()).filter(|i| b.pads[*i].reference == part && b.pads[*i].net.as_deref().is_some_and(is_ground)).collect() };

    let mut caps: Vec<Cap> = Vec::new();
    let mut rows: Vec<Row> = Vec::new();
    let mut cures: Vec<Option<(String, f64)>> = Vec::new();
    let mut nets: Vec<String> = Vec::new();
    let mut painted: Vec<NetCopper> = Vec::new();
    let (mut unread, mut open, mut coarse) = (Vec::new(), Vec::new(), Vec::new());
    for (ri, r) in rails.iter().enumerate() {
        prog.report(0.02 + 0.9 * ri as f64 / rails.len() as f64, &format!("noise on {}", r.net))?;
        // chips that draw from it
        struct Chip {
            part: String,
            pads: Vec<usize>,
            amps: Option<f64>,
            why: String,
            given: bool,
        }
        let mut chips: Vec<Chip> = Vec::new();
        for part in b.parts_on(&r.net) {
            let typed = own_amps.get(&(r.net.clone(), part.to_string())).copied();
            let fitted = foot.get(part).is_none_or(|f| f.fitted);
            if typed.is_none() && (!draws(part) || !fitted || [&r.source, &r.regulator].into_iter().flatten().any(|s| s == part)) {
                continue;
            }
            let (amps, why) = match typed {
                Some(a) => (Some(a), "given".to_string()),
                None => {
                    let e = known.of(part, &r.net);
                    // a small part that feeds another supply and that nobody knows is a regulator
                    if feeds.contains(part) && (e.how == How::Unknown || e.why.starts_with(UNFAMILIAR) && b.pads.iter().filter(|p| p.reference == part).count() <= 16) {
                        continue;
                    }
                    (if e.how == How::Unknown { None } else { Some(e.amps) }, format!("{}: {}", e.how.name(), e.why))
                }
            };
            if amps == Some(0.0) {
                continue;
            }
            // by its supply pins, where the file tells them
            let mut pads = b.pads_of(part, &r.net);
            if pads.iter().any(|p| b.pads[*p].kind.starts_with("power_in")) {
                pads.retain(|p| b.pads[*p].kind.starts_with("power_in"));
            }
            chips.push(Chip { part: part.to_string(), pads, amps, why, given: typed.is_some() });
        }
        if chips.is_empty() {
            continue;
        }
        let mut cu = match NetCopper::build(b, &r.net, &[], 25.0, MAX_PIXELS) {
            Ok(c) => c,
            Err(_) => continue,
        };
        // ---- places on the copper: what feeds it, or else the largest pad, then all that it reaches
        let from: Vec<usize> = r.source.as_ref().map(|s| b.pads_of(s, &r.net)).unwrap_or_default();
        let holds: Vec<(String, Vec<usize>, Vec<usize>)> = b
            .parts_on(&r.net)
            .into_iter()
            .filter(|p| letters(p) == "C" && foot.get(p).is_none_or(|f| f.fitted))
            .map(|p| (p.to_string(), b.pads_of(p, &r.net), earth(p)))
            .filter(|c| !c.2.is_empty())
            .collect();
        let all: Vec<&Vec<usize>> = holds.iter().map(|c| &c.1).chain(chips.iter().map(|c| &c.pads)).collect();
        let zero = if !from.is_empty() { from.clone() } else { all.iter().max_by(|p, q| p.iter().map(|i| b.area(*i)).sum::<f64>().total_cmp(&q.iter().map(|i| b.area(*i)).sum())).map(|p| p.to_vec()).unwrap_or_default() };
        let flat: Vec<usize> = all.iter().flat_map(|p| p.iter().copied()).collect();
        let joined: HashSet<usize> = flat.iter().zip(cu.reaches(b, &zero, &flat)).filter(|x| x.1).map(|x| *x.0).collect();
        let mut ports = vec![Port::new(b, zero.clone())];
        // number of the port of a part, if the copper reaches it
        let mut port = |pads: &[usize]| -> Option<usize> {
            let on: Vec<usize> = pads.iter().copied().filter(|p| joined.contains(p)).collect();
            if on.is_empty() {
                return None;
            }
            if from.is_empty() && pads == zero {
                return Some(0);
            }
            ports.push(Port::new(b, on));
            Some(ports.len() - 1)
        };
        let cap_ports: Vec<Option<usize>> = holds.iter().map(|c| port(&c.1)).collect();
        let chip_ports: Vec<Option<usize>> = chips.iter().map(|c| port(&c.pads)).collect();
        for (c, _) in chips.iter().zip(&chip_ports).filter(|c| c.1.is_none()) {
            open.push(format!("{} on {}", c.part, r.net));
        }
        if chip_ports.iter().all(|p| p.is_none()) {
            continue;
        }
        // ---- its copper: resistance, then inductance and capacitance
        let (res, _) = matrix(b, &cu, &ports, &[])?;
        let loops = Loops::new(b, &ground, &cu, &stack);
        cu.reweigh(b, &loops.square.iter().map(|l| 1.0 / l).collect::<Vec<_>>(), |drill, length| 1.0 / via(drill, length));
        let live = cu.wire(b, &zero, &[])?.live;
        let keep: Vec<usize> = (0..cu.nodes.len()).filter(|n| live[*n] && loops.nf[*n] > 0.0).collect();
        let (mut ind, fields) = matrix(b, &cu, &ports, &keep)?;
        // a picohenry keeps places apart whose pads lie on each other
        (0..ports.len() - 1).for_each(|i| ind[i * (ports.len() - 1) + i] += 1e-3);
        let share = shares(&ind, &fields, &keep.iter().map(|n| loops.nf[*n]).collect::<Vec<_>>());
        let net = Net { k: ports.len() - 1, r: res, l: ind.iter().map(|l| l * 1e-9).collect(), c: share.iter().map(|c| c * 1e-9).collect() };
        if cu.res > cu.narrowest / 1.5 {
            coarse.push(r.net.clone());
        }
        // ---- capacitors
        let down = |pads: &[usize], hot: &[usize]| -> f64 {
            // the layer that the current returns in, where the part sits
            let back = hot.iter().flat_map(|p| cu.pad_nodes(b, *p)).next().map_or(0, |n| loops.back[n as usize] as usize);
            1.0 / pads.iter().map(|p| 1.0 / loops.to_ground(b, &ground, &cu, *p, back).max(1e-3)).sum::<f64>()
        };
        let mut at_port: Vec<(usize, usize)> = Vec::new();
        for ((part, hot, cold), p) in holds.iter().zip(&cap_ports) {
            let Some(p) = p else { continue };
            let (a, z) = (b.pads[hot[0]].centre, b.pads[cold[0]].centre);
            let mut real = caps::real(foot.get(part.as_str()).copied(), r.volts, (a[0] - z[0]).hypot(a[1] - z[1]), b.pads[hot[0]].drill.is_some());
            let mut given = [false; 3];
            if let Some(o) = own_caps.get(part) {
                given = [o.uf.is_some(), o.mohm.is_some(), o.nh.is_some()];
                (real.uf, real.mohm, real.nh) = (o.uf.unwrap_or(real.uf), o.mohm.unwrap_or(real.mohm), o.nh.unwrap_or(real.nh));
            }
            if real.nominal.is_none() && !given[0] {
                unread.push(part.clone());
            }
            at_port.push((*p, caps.len()));
            let at = middle(&[hot[0], cold[0]]);
            let (lo, hi) = place(part, at);
            caps.push(Cap { part: part.clone(), net: r.net.clone(), real, given, mount: down(cold, hot), at, lo, hi });
        }
        // ---- over frequency
        let feed = feed(b, r, own_rails.get(&r.net).copied());
        let seen: Vec<(usize, usize)> = chip_ports.iter().enumerate().filter_map(|(i, p)| Some((i, (*p)?))).collect();
        let at: Vec<usize> = seen.iter().map(|s| s.1).collect();
        let table: Vec<Vec<C>> = freq
            .par_iter()
            .map(|f| {
                let w = std::f64::consts::TAU * f;
                let mut shunt = vec![C(0.0, 0.0); ports.len()];
                shunt[0] = feed.y(w);
                for (p, c) in &at_port {
                    let c = &caps[*c];
                    shunt[*p] = shunt[*p] + series(c.real.uf * 1e-6, c.real.mohm * 1e-3, (c.real.nh + c.mount) * 1e-9, w);
                }
                // a chip that draws current also damps
                for (i, p) in &seen {
                    if let (Some(a), Some(v)) = (chips[*i].amps, r.volts) {
                        shunt[*p] = shunt[*p] + C(a / v, 0.0);
                    }
                }
                net.seen(w, &shunt, &at)
            })
            .collect();
        for (q, (i, p)) in seen.iter().enumerate() {
            let c = &chips[*i];
            let own = down(&earth(&c.part), &c.pads);
            let own = if own.is_finite() { own * 1e-9 } else { 0.0 };
            let z: Vec<C> = freq.iter().zip(&table).map(|(f, t)| t[q] + C(0.0, std::f64::consts::TAU * f * own)).collect();
            let step = c.amps.map(|a| a * ask.step_percent / 100.0);
            let target = step.zip(r.volts).map(|(s, v)| v * ask.ripple_percent / 100.0 / s);
            // where the chip's leads alone have more, the board cannot help
            let top = target.map_or(f64::INFINITY, |t| t / (std::f64::consts::TAU * package(b, &c.part, c.pads.len()))).clamp(1e6, 1e9).min(ask.top_mhz * 1e6);
            let worst = freq.iter().zip(&z).filter(|x| *x.0 <= top * 1.0001).map(|(f, z)| (*f, z.abs())).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((FROM, z[0].abs()));
            let mut near: Vec<(usize, f64)> = at_port.iter().map(|(cp, k)| (*k, (net.between(*p, *cp) + own) * 1e9 + caps[*k].real.nh + caps[*k].mount)).collect();
            near.sort_by(|a, b| a.1.total_cmp(&b.1));
            cures.push(target.filter(|t| worst.1 > *t).and_then(|t| remedy(&freq, &z, top, worst.1, t)));
            let at = middle(&c.pads);
            let (lo, hi) = place(&c.part, at);
            rows.push(Row { part: c.part.clone(), net: r.net.clone(), volts: r.volts, volts_why: r.guess.clone(), amps: c.amps, why: c.why.clone(), given: c.given, target, top, z: z.iter().map(|z| z.abs()).collect(), worst, noise: step.map(|s| s * worst.1), caps: near, feed: feed.why.clone(), feed_z: (feed.ohm, feed.h), at, lo, hi });
        }
        nets.push(r.net.clone());
        painted.push(cu);
    }
    if rows.is_empty() {
        bail!("no chip with a supply found on this board{}: give 'amps', as {{\"+3V3\": {{\"U1\": 0.1}}}}", if open.is_empty() { String::new() } else { format!(" (not joined by copper: {})", open.join(", ")) });
    }
    prog.report(0.93, "weak spots")?;
    // ---- the noisiest first
    let rank = |r: &Row| r.target.map_or(-1.0, |t| r.worst.1 / t);
    let mut order: Vec<usize> = (0..rows.len()).collect();
    order.sort_by(|a, b| rank(&rows[*b]).total_cmp(&rank(&rows[*a])));
    let rows: Vec<Row> = order.iter().map(|i| rows[*i].clone()).collect();
    let cures: Vec<Option<(String, f64)>> = order.iter().map(|i| cures[*i].clone()).collect();
    let (mut spots, mut spot_rows) = (Vec::new(), Vec::new());
    for (i, (r, cure)) in rows.iter().zip(&cures).enumerate().take_while(|(_, x)| rank(x.0) > 1.0) {
        let (Some(t), Some(noise), Some(percent)) = (r.target, r.noise, r.percent()) else { continue };
        let near = match r.caps.first() {
            None => ". No capacitor to ground on this supply".to_string(),
            Some((c, nh)) => format!(". Its nearest capacitor is {} ({}), a loop of {nh:.1} nH", caps[*c].part, caps::name(caps[*c].real.nominal.unwrap_or(caps[*c].real.uf))),
        };
        let cure = cure.as_ref().map_or(String::new(), |(what, z)| format!("; {what} would bring it to {}", ohm(*z)));
        // a guess alone is no reason to change a board
        let sure = r.volts_why.is_none() && (r.given || r.why.starts_with(How::Datasheet.name()) || r.why.starts_with(How::Circuit.name()));
        spots.push(Spot { at: r.at, layer: None, text: format!("{} on {}: up to {:.0} mV of noise ({percent:.0} % of the supply). It sees {} at {}, and {} or less keeps to {} %{near}{cure}", r.part, r.net, noise * 1e3, ohm(r.worst.1), hertz(r.worst.0), ohm(t), float(ask.ripple_percent)), hot: sure && rank(r) > 1.5, grade: rank(r), sure });
        spot_rows.push(i);
    }
    // ---- answer
    let guessed: Vec<&str> = rows.iter().filter(|r| r.why.starts_with(How::Guess.name())).map(|r| r.part.as_str()).collect();
    if !guessed.is_empty() {
        warnings.push(format!("the currents of {} of {} chips are guesses, and the noise grows with them; correct them in 'amps': {}{}", guessed.len(), rows.len(), guessed[..guessed.len().min(12)].join(", "), if guessed.len() > 12 { " and more" } else { "" }));
    }
    let assumed: BTreeSet<String> = rows.iter().filter_map(|r| Some(format!("{} at {} V ({})", r.net, float(r.volts?), r.volts_why.as_ref()?))).collect();
    let assumed: Vec<String> = assumed.into_iter().collect();
    let blind: Vec<String> = rows.iter().filter(|r| r.target.is_none()).map(|r| format!("{} on {} ({})", r.part, r.net, if r.amps.is_none() { r.why.trim_start_matches("unknown: ") } else { "voltage not known" })).collect();
    for (list, text) in [
        (&assumed, "voltages that the nets' names do not tell (correct them in 'rails')"),
        (&blind, "not judged, as their current or voltage is not known"),
        (&open, "left out, as no copper joins them to the rest of their supply (check unfilled zones or missing tracks)"),
        (&unread, "capacitors without a readable value, taken as 100 nF (give 'caps')"),
        (&coarse, "supplies with tracks finer than the raster, which are approximate"),
    ] {
        if !list.is_empty() {
            warnings.push(format!("{text}: {}{}", list[..list.len().min(12)].join(", "), if list.len() > 12 { " and more" } else { "" }));
        }
    }
    let two = |p: P2| p.map(|v| float((v * 1e3).round() / 1e3));
    let r3 = |v: f64| if v == 0.0 { 0.0 } else { let d = 10f64.powi(2 - v.abs().log10().floor() as i32); float((v * d).round() / d) };
    let list: Vec<Value> = rows.iter().take(LISTED).map(|r| json!({
        "part": r.part, "net": r.net, "volts": r.volts, "volts_from": r.volts_why, "amps": r.amps.map(r3), "amps_from": r.why, "judged_up_to_mhz": r3(r.top * 1e-6),
        "worst_ohm": r3(r.worst.1), "at_mhz": r3(r.worst.0 * 1e-6), "wanted_ohm": r.target.map(r3), "noise_mv": r.noise.map(|n| r3(n * 1e3)), "noise_percent": r.percent().map(r3),
        "within_limit": r.target.map(|t| r.worst.1 <= t), "fed_by": r.feed,
        "ohm_at_mhz": ([0.01, 0.1, 1.0, 10.0, 30.0, 100.0]).iter().map(|f| (f.to_string(), json!(r3(at(&freq, &r.z, f * 1e6))))).collect::<serde_json::Map<_, _>>(),
        "nearest_capacitors": r.caps.iter().take(4).map(|(c, nh)| json!({"part": caps[*c].part, "loop_nh": r3(*nh)})).collect::<Vec<_>>(),
    })).collect();
    let judged = rows.iter().filter(|r| r.target.is_some()).count();
    let most = rows.iter().filter_map(|r| r.percent()).fold(0.0, f64::max);
    let answer = json!({
        "ok": spots.iter().all(|s: &Spot| !s.hot),
        "chips": list,
        "chips_left_out": rows.len().saturating_sub(LISTED),
        "capacitors": caps.iter().take(4 * LISTED).map(|c| json!({"part": c.part, "net": c.net, "marked_uf": c.real.nominal.map(r3), "uf": r3(c.real.uf), "mohm": r3(c.real.mohm), "nh": r3(c.real.nh), "to_ground_nh": r3(c.mount), "from": c.real.why,
            "estimated": (["uf", "mohm", "nh"]).iter().zip(c.given).filter(|x| !x.1).map(|x| x.0).collect::<Vec<_>>()})).collect::<Vec<_>>(),
        "weak_spots": spots.iter().enumerate().map(|(i, s)| json!({"nr": i + 1, "at_mm": two(s.at), "what": s.text, "severity": if s.hot { "fix" } else { "look" }})).collect::<Vec<_>>(),
        "stack_up": {"from_file": stack.from_file && ask.outer_gap_mm.is_none(), "insulation": stack.gaps.iter().enumerate().map(|(i, g)| json!({"below": board.layers[i].0, "mm": float(g.0), "permittivity": float(g.1)})).collect::<Vec<_>>()},
        "quantities": [
            {"name": "Largest noise", "value": r3(most), "unit": "%"},
            {"name": "Chips with too much noise", "value": spots.len(), "unit": ""},
            {"name": "Chips judged", "value": judged, "unit": ""},
            {"name": "Capacitors", "value": caps.len(), "unit": ""},
            {"name": "Weak spots", "value": spots.len(), "unit": ""},
        ],
        "warnings": warnings,
        "note": format!("Noise is the largest impedance up to the frequency where the chip's own package takes over (at most {} MHz) times a jump of {} % of its current: the worst case, when the chip keeps switching at just that frequency. Way back through the nearest ground copper; slits in the ground, chips' packages and the noise that regulators make are not in it.", float(ask.top_mhz), float(ask.step_percent)),
    });

    // ---- map
    let res = (board.size[0].max(board.size[1]) / LONGER).max(0.02);
    let (w, h) = ((board.size[0] / res).ceil().max(1.0) as usize, (board.size[1] / res).ceil().max(1.0) as usize);
    let half = res.max(board.res) / 2.0;
    let spot = |k: usize| [((k % w) as f64 + 0.5) * res, board.size[1] - ((k / w) as f64 + 0.5) * res];
    let layers: Vec<String> = board.layers.iter().map(|l| l.0.clone()).collect();
    let seen: Vec<(bool, Vec<bool>)> = (0..w * h).into_par_iter().map(|k| {
        let p = spot(k);
        (board.inside(p[0], p[1]), board.column(p[0] - half, p[1] - half, p[0] + half, p[1] + half).0.iter().map(|f| *f >= 0.5).collect())
    }).collect();
    let copper = (0..layers.len()).into_par_iter().map(|l| (0..w * h).map(|k| {
        let p = spot(k);
        let file = [p[0] + board.frame[0], board.frame[1] - p[1]];
        let on = painted.iter().take(NONE as usize).position(|cu| cu.node_at(l, file).is_some());
        (on.map_or(NONE, |i| i as u8), on.is_some() || seen[k].1.get(l).copied().unwrap_or(false))
    }).collect()).collect();
    Ok(Supply { answer, path: board.path.clone(), layers, size: board.size, freq, rows, caps, spots, spot_rows, ripple: ask.ripple_percent, nets, w, h, res, inside: seen.iter().map(|s| s.0).collect(), copper })
}

/// Value of a curve at a frequency.
fn at(freq: &[f64], z: &[f64], f: f64) -> f64 {
    let i = freq.iter().position(|x| *x >= f * 0.9999).unwrap_or(freq.len() - 1);
    z[i]
}

impl Supply {
    /// Noise [% of the supply] at the ends of the colours.
    pub fn scale(&self) -> (f64, f64) {
        (0.0, round_up(2.0 * self.ripple))
    }
    pub fn row(&self, part: &str, net: Option<&str>) -> Option<usize> {
        self.rows.iter().position(|r| r.part.eq_ignore_ascii_case(part) && net.is_none_or(|n| r.net.eq_ignore_ascii_case(n)))
    }
    pub fn color(&self, r: &Row) -> [u8; 3] {
        r.percent().map_or([150, 150, 160], |p| band_color(p / self.scale().1))
    }
    /// Colour of a capacitor by the loop to a chip: up to 2 nH good, 10 nH and more poor.
    pub fn loop_color(nh: f64) -> [u8; 3] {
        band_color((nh - 1.0) / 9.0)
    }
    /// The layer with most of the supplies' copper.
    pub fn busiest_layer(&self) -> usize {
        let sum = |l: &usize| self.copper[*l].iter().filter(|c| c.0 != NONE).count();
        (0..self.layers.len()).max_by(|a, b| sum(a).cmp(&sum(b)).then(b.cmp(a))).unwrap_or(0)
    }

    /// The board with the supplies' copper, or only that of `net`, brighter than the rest; with `labels` also the chips coloured
    /// by their noise, the capacitors and the numbered weak spots.
    pub fn draw(&self, layer: usize, net: Option<&str>, w: usize, h: usize, labels: bool, dark: bool) -> Picture {
        let sheet = &self.copper[layer.min(self.layers.len() - 1)];
        let only = net.and_then(|n| self.nets.iter().position(|x| x == n));
        let left = if !labels { 0.0 } else if w >= 900 { 130.0 } else { 85.0 };
        let pad = if labels { 14.0 } else { 0.0 };
        let zoom = ((w as f64 - left - 2.0 * pad) / self.size[0]).min((h as f64 - 2.0 * pad) / self.size[1]).max(1e-6);
        let origin = [left + (w as f64 - left - self.size[0] * zoom) / 2.0, (h as f64 - self.size[1] * zoom) / 2.0];
        let bg = crate::render::background_mid(dark);
        let (blank, metal, hot) = if dark { ([38, 48, 46], [62, 70, 74], [150, 104, 62]) } else { ([222, 232, 224], [196, 203, 203], [226, 176, 124]) };
        let mut pic = Picture { w, h, rgba: vec![255; w * h * 4], zoom, origin };
        for y in 0..h {
            for x in 0..w {
                let (i, j) = ((x as f64 + 0.5 - origin[0]) / (zoom * self.res), (y as f64 + 0.5 - origin[1]) / (zoom * self.res));
                let k = i.max(0.0) as usize + j.max(0.0) as usize * self.w;
                let c = if i < 0.0 || j < 0.0 || i >= self.w as f64 || j >= self.h as f64 || !self.inside[k] {
                    bg
                } else {
                    match sheet[k] {
                        (n, _) if n != NONE && only.is_none_or(|o| o == n as usize) => hot,
                        (_, true) => metal,
                        _ => blank,
                    }
                };
                let o = (y * w + x) * 4;
                pic.rgba[o..o + 3].copy_from_slice(&c);
            }
        }
        if labels {
            let ink = if dark { [235, 238, 245] } else { [20, 22, 30] };
            for c in self.caps.iter().filter(|c| net.is_none_or(|n| n == c.net)) {
                let (p, q) = (pic.place(self.size, [c.lo[0], c.hi[1]]), pic.place(self.size, [c.hi[0], c.lo[1]]));
                fill(&mut pic, p, q, [245, 245, 250]);
                outline(&mut pic, p, q, ink);
            }
            // the noisiest supply of a chip last, so that it shows
            for r in self.rows.iter().rev().filter(|r| net.is_none_or(|n| n == r.net)) {
                let (p, q) = (pic.place(self.size, [r.lo[0], r.hi[1]]), pic.place(self.size, [r.hi[0], r.lo[1]]));
                fill(&mut pic, p, q, self.color(r));
                outline(&mut pic, p, q, ink);
            }
            for (i, s) in self.spots.iter().enumerate().filter(|(i, _)| net.is_none_or(|n| self.rows[self.spot_rows[*i]].net == n)).rev() {
                let c = pic.place(self.size, s.at);
                let text = (i + 1).to_string();
                let r = 6.0 + 3.0 * text.len() as f64;
                disc(&mut pic, c, r + 1.5, [255; 3]);
                disc(&mut pic, c, r, if s.hot { [205, 35, 55] } else { [205, 120, 0] });
                draw_text(&mut pic.rgba, w, h, (c[0] - 3.0 * text.len() as f64 + 0.5).max(0.0) as usize, (c[1] - 3.5).max(0.0) as usize, &text, 1, [255; 3]);
            }
            draw_legend(&mut pic.rgba, w, h, self.scale(), false, "%", dark);
        }
        pic
    }

    /// Impedance over frequency of one row, both in decades, with what is wanted.
    pub fn curve(&self, row: usize, w: usize, h: usize, dark: bool) -> Picture {
        let r = &self.rows[row];
        let (bg, ink, grid) = if dark { ([24, 27, 34], [225, 228, 235], [58, 64, 76]) } else { ([255; 3], [20, 20, 30], [214, 218, 224]) };
        let mut rgba = vec![255; w * h * 4];
        rgba.chunks_mut(4).for_each(|p| p[..3].copy_from_slice(&bg));
        let (lo, hi) = self.decades(row);
        let (x0, x1, y0, y1) = (70.0, w as f64 - 20.0, h as f64 - 40.0, 20.0);
        let sx = |f: f64| x0 + (x1 - x0) * (f / FROM).log10() / DECADES as f64;
        let sy = |z: f64| y0 + (y1 - y0) * (z.log10() - lo as f64) / (hi - lo) as f64;
        for d in 0..=DECADES {
            let f = FROM * 10f64.powi(d as i32);
            draw_line(&mut rgba, w, h, sx(f), y0, sx(f), y1, grid);
            draw_text(&mut rgba, w, h, (sx(f) - 18.0) as usize, y0 as usize + 10, &hertz(f).replace(' ', ""), 1, ink);
        }
        for d in lo..=hi {
            let z = 10f64.powi(d);
            draw_line(&mut rgba, w, h, x0, sy(z), x1, sy(z), grid);
            draw_text(&mut rgba, w, h, 10, (sy(z) - 3.0).max(0.0) as usize, &ohm(z), 1, ink);
        }
        let mut thick = |a: P2, b: P2, c| (-1..=1).for_each(|d| draw_line(&mut rgba, w, h, a[0], a[1] + d as f64, b[0], b[1] + d as f64, c));
        if let Some(t) = r.target {
            thick([x0, sy(t)], [sx(r.top), sy(t)], [205, 35, 55]);
        }
        for i in 1..self.freq.len() {
            thick([sx(self.freq[i - 1]), sy(r.z[i - 1])], [sx(self.freq[i]), sy(r.z[i])], [30, 110, 220]);
        }
        Picture { w, h, rgba, zoom: 1.0, origin: [0.0; 2] }
    }
    /// Powers of ten that hold a row's curve and what it wants.
    pub fn decades(&self, row: usize) -> (i32, i32) {
        let r = &self.rows[row];
        let all = || r.z.iter().copied().chain(r.target);
        let lo = all().fold(f64::INFINITY, f64::min).max(1e-6).log10().floor() as i32;
        (lo, (all().fold(0.0, f64::max).log10().ceil() as i32).max(lo + 1))
    }
}

fn fill(p: &mut Picture, a: P2, b: P2, c: [u8; 3]) {
    for y in a[1].max(0.0) as usize..(b[1].max(0.0) as usize + 1).min(p.h) {
        for x in a[0].max(0.0) as usize..(b[0].max(0.0) as usize + 1).min(p.w) {
            let o = (y * p.w + x) * 4;
            p.rgba[o..o + 3].copy_from_slice(&c);
        }
    }
}
