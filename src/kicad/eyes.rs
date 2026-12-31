//! Eye diagrams of a whole board: does each fast signal arrive open at the far end of its tracks?
//!
//! * Each fast net or pair is followed from the chip that drives it to the chip or connector at its other end (`route`),
//!   also through capacitors, small resistors and chokes in series.
//! * On the way, every track is what its cross-sections say (`section`), with losses; every via a short line between its
//!   layers, with what sticks out beyond as an open branch; pads, protection parts and forks hang on it as they are.
//! * `channel` works out what one bit becomes and from it the eye of the worst pattern. Noise of the neighbours and jitter
//!   of the driver close it further.
//! * What the signal is, how fast, and what driver and receiver are like is estimated (`kinds`, `rates`, `usual`) unless
//!   given.

use super::channel::{self, Drive, EPS0, Ends, Eye, Line, MU0, Noise, Of, Part, Pulse, Without};
use super::copper::BoardNets;
use super::cut::{Key, State};
use super::kinds::Kind;
use super::power::{Picture, Spot, disc, is_chip, is_connector, is_ground, letters, named};
use super::rates::{self, Rate};
use super::route::{Step, Tree, Ways, Web};
use super::section::Lines;
use super::signals::{Cuts, Own as Known, Stretch, Taken, stroke};
use super::*;
use crate::fem::Progress;
use crate::render::{band_color, draw_legend, draw_line, draw_text};
use crate::results::float;
use rayon::prelude::*;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::{BTreeSet, HashMap, HashSet};
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

/// Slower signals are not looked at unless asked for [bit/s].
const FAST: f64 = 40e6;
/// Jitter of a driver, all in all, as a share of the bit; a USB 2 transceiver has less, next to its long bit.
const JITTER: f64 = 0.1;
const JITTER_USB: f64 = 0.05;
/// A capacitor to ground of this size holds a net still [µF].
const HOLDS: f64 = 1e-3;
/// The least height is asked for over this share of the bit around its middle.
const FLAT: f64 = 0.25;
/// Driver and input of ordinary logic [Ω], [F], and capacitance of a fast link's chip and of a protection part [F].
const LOGIC: f64 = 30.0;
const INPUT: f64 = 5e-12;
const CHIP: f64 = 0.5e-12;
const GUARD: f64 = 0.5e-12;
/// Farthest hole that takes back a via's current [mm].
const MATE: f64 = 5.0;
/// Copper on a via's wall [mm].
const PLATING: f64 = 0.025;
/// From this supply on, a memory is of the old, slow sort [V].
const OLD: f64 = 2.9;
const LISTED: usize = 40;
/// Voltage beyond the swing that an input should not see, as a share of the swing.
const BEYOND: f64 = 0.3;
const LONGER: f64 = 1100.0;

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OwnNet {
    /// Bits per second [Mbit/s]; 0: do not look at it.
    #[serde(default)]
    pub mbps: Option<f64>,
    /// From 10 to 90 %.
    #[serde(default)]
    pub rise_ns: Option<f64>,
    /// Swing of one track.
    #[serde(default)]
    pub volts: Option<f64>,
    /// Of each track.
    #[serde(default)]
    pub driver_ohm: Option<f64>,
    /// Of each track to ground; 0: none.
    #[serde(default)]
    pub receiver_ohm: Option<f64>,
    #[serde(default)]
    pub receiver_pf: Option<f64>,
    /// What the receiver needs: height, top to bottom, and width as a share of the bit.
    #[serde(default)]
    pub need_mv: Option<f64>,
    #[serde(default)]
    pub need_ui: Option<f64>,
    #[serde(default)]
    pub jitter_ui: Option<f64>,
    /// Parts at its ends.
    #[serde(default)]
    pub from: Option<String>,
    #[serde(default)]
    pub to: Option<String>,
}
impl OwnNet {
    fn numbers(&self) -> [(&'static str, Option<f64>); 9] {
        [("mbps", self.mbps), ("rise_ns", self.rise_ns), ("volts", self.volts), ("driver_ohm", self.driver_ohm), ("receiver_ohm", self.receiver_ohm), ("receiver_pf", self.receiver_pf), ("need_mv", self.need_mv), ("need_ui", self.need_ui), ("jitter_ui", self.jitter_ui)]
    }
}
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ask {
    #[serde(default)]
    pub nets: BTreeMap<String, OwnNet>,
    /// Edge of ordinary logic.
    #[serde(default)]
    pub rise_ns: Option<f64>,
    #[serde(default)]
    pub outer_gap_mm: Option<f64>,
    /// Loss tangent of the insulation, in place of the file's.
    #[serde(default)]
    pub loss_tangent: Option<f64>,
}

/// What closes an eye.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cause {
    Losses,
    Impedance,
    Vias,
    Extras,
    Skew,
    Noise,
    Jitter,
}
impl Cause {
    pub fn name(self) -> &'static str {
        match self {
            Cause::Losses => "losses",
            Cause::Impedance => "impedance of the tracks",
            Cause::Vias => "vias",
            Cause::Extras => "pads, parts and branches",
            Cause::Skew => "different length of the two tracks",
            Cause::Noise => "crosstalk",
            Cause::Jitter => "jitter of the driver",
        }
    }
}

/// A signal from one end to the other.
#[derive(Debug, Clone)]
pub struct Row {
    pub name: String,
    pub partner: Option<String>,
    /// All nets that carry it.
    pub nets: Vec<String>,
    pub what: String,
    pub from: String,
    pub to: String,
    /// All parts that could be its ends.
    pub parts: Vec<String>,
    /// It leaves the board there.
    pub to_plug: bool,
    pub rate: Rate,
    /// Bits per second.
    pub bits: f64,
    pub rise: f64,
    pub volts: f64,
    pub swing_from: String,
    /// Driver [Ω], receiver [Ω] (None: open) and [pF], of one track.
    pub driver: f64,
    pub receiver: Option<f64>,
    pub farad: f64,
    /// Height that is asked for [mV] and width [bit], and who asks.
    pub need: (f64, f64),
    pub need_from: &'static str,
    pub jitter: f64,
    /// In the order of `OwnNet::numbers`.
    pub given: [bool; 9],
    /// Length [mm] and delay [ps], and how much later one track of a pair arrives [mm], [ps].
    pub length: f64,
    pub delay: f64,
    pub skew: (f64, f64),
    /// Lost at half the bit rate [dB].
    pub loss: f64,
    pub vias: usize,
    /// Longest open end of a via, and longest branch [mm].
    pub stub: f64,
    pub branch: f64,
    pub noise: f64,
    pub eye: Eye,
    pub pulse: Pulse,
    /// Height [mV] and width [bit] that are gained without each fault, the worst first.
    pub causes: Vec<(Cause, f64, f64)>,
    /// How far the voltage goes beyond the swing at worst, as a share of the swing; only at an open input.
    pub over: f64,
    /// Least of height and width against what is asked for; 1: just enough.
    pub margin: f64,
    /// Voltage of a clean 1 above the middle [V].
    pub level: f64,
}
impl Row {
    pub fn ok(&self) -> bool {
        self.margin >= 1.0
    }
    /// Too small, or its voltage goes too far.
    pub fn weak(&self) -> bool {
        !self.ok() || self.over > BEYOND
    }
}

pub struct Eyes {
    pub answer: Value,
    pub path: String,
    pub layers: Vec<String>,
    pub size: P2,
    pub spots: Vec<Spot>,
    /// Row of each spot.
    pub spot_rows: Vec<usize>,
    /// The tightest first.
    pub rows: Vec<Row>,
    /// Fast signals that could not be followed, and why.
    pub skipped: Vec<(String, String)>,
    pub stretches: Vec<Stretch>,
    row_of: Vec<Option<usize>>,
    names: Vec<String>,
    w: usize,
    h: usize,
    res: f64,
    inside: Vec<bool>,
    metal: Vec<Vec<bool>>,
}

pub fn check(path: &str, ask: &Ask, prog: Progress) -> Result<Eyes> {
    prog.report(0.0, "reading the board")?;
    check_on(&BoardNets::load(path)?, ask, prog)
}

/// What a receiver of this kind asks for: height between the levels [mV], width [bit], and who says so. `plug`: measured
/// where the signal leaves the board. None: no eye of two levels, or too slow for one to matter.
fn usual(kind: &Kind, plug: bool, volts: f64) -> Option<(f64, f64, &'static str)> {
    Some(match kind.what {
        "USB 2" if plug => (600.0, 0.85, "USB 2.0, eye at the connector (template 1)"),
        "USB 2" => (300.0, 0.7, "USB 2.0, eye at a receiver (template 4)"),
        "HDMI" if plug => (400.0, 0.7, "HDMI 1.4, eye at the source's connector"),
        "HDMI" => (150.0, 0.4, "usual for an HDMI receiver"),
        "PCI Express" => (175.0, 0.4, "PCI Express, eye at a receiver"),
        "USB 3" => (100.0, 0.34, "usual for a USB 3 receiver"),
        "DisplayPort" => (150.0, 0.4, "usual for a DisplayPort receiver"),
        "MIPI" => (140.0, 0.3, "MIPI D-PHY thresholds of ±70 mV"),
        "memory clock" | "memory" if volts < OLD => (300.0, 0.5, "usual for memory"),
        "fast pair" | "pair by its names" => (200.0, 0.5, "LVDS thresholds of ±100 mV"),
        "Ethernet" | "CAN bus" | "RS-485" | "antenna or radio" | "slow or steady signal" | "crystal" | "I²C" => return None,
        _ => (400.0 * volts, 0.5, "logic levels at 30 and 70 % of the supply"),
    })
}

/// Words of parts that protect a line against static.
const GUARDS: [&str; 14] = ["ESD", "TVS", "USBLC", "TPD", "PRTR", "RCLAMP", "SP05", "SP30", "PESD", "IP42", "ECMF", "HSP0", "SRV05", "PUSB"];

/// A cut of a track as part of a line: its cross-section and the line of its partner in it.
type Shape = (Key, Option<usize>);

/// All that is needed to turn the copper on a way into parts of a channel.
struct Maker<'a> {
    ways: &'a Ways<'a>,
    cuts: &'a Cuts,
    partner: &'a [Option<usize>],
    lines: HashMap<Shape, Line>,
    /// Samples of each piece of track.
    on: HashMap<usize, Vec<usize>>,
    tan: Vec<f64>,
    guards: HashSet<&'a str>,
}
impl<'a> Maker<'a> {
    fn shape(cuts: &Cuts, partner: &[Option<usize>], sample: usize) -> Option<Shape> {
        let s = &cuts.samples[sample];
        cuts.field(s)?;
        let mate = partner[s.cut.nets[0]].and_then(|q| s.cut.nets.iter().position(|n| *n == q));
        Some((s.cut.key.clone(), mate))
    }
    /// The line of a cross-section; with a partner that of one half, against the middle between both.
    fn line(cuts: &Cuts, (key, mate): &Shape, m: &Lines, tan: &[f64]) -> Line {
        let stack = &cuts.stack;
        let half = |v: &[Vec<f64>]| mate.map_or(v[0][0], |j| 0.5 * (v[0][0] + v[j][j] - v[0][j] - v[j][0]));
        let skin = cuts.skins.get(key).map_or(0.0, |v| half(v));
        let (l, c) = (half(&m.l), half(&m.c));
        let own = key.own;
        // how much of the field runs in the insulation next to the track
        let near: Vec<usize> = [own.checked_sub(1), Some(own)].into_iter().flatten().filter(|g| *g < stack.gaps.len()).collect();
        let mean = |v: &dyn Fn(usize) -> f64| near.iter().map(|g| v(*g)).sum::<f64>() / near.len().max(1) as f64;
        let (er, loss) = (mean(&|g| stack.gaps[g].1), mean(&|g| tan[g]));
        let ee = l * c / (MU0 * EPS0);
        let fill = if er > 1.01 { (er / ee * (ee - 1.0) / (er - 1.0)).clamp(0.0, 1.0) } else { 1.0 };
        let w = key.bars.iter().filter(|b| b.3 == 1).map(|b| (b.2 - b.1) as f64 * 1e-3).fold(0.0, f64::max);
        Line { l, c, skin: skin.max(0.0), dc: 1.86e-8 / (w * stack.copper[own] * 1e-6), tan: loss * fill }
    }
    /// A piece of track as lines, `t0` to `t1` along it. `fit`: impedance to take where the cut says nothing.
    fn track(&self, piece: usize, t0: f64, t1: f64, fit: f64) -> Vec<Part> {
        let p = &self.cuts.wiring.pieces[piece];
        let (a, b) = (t0.min(t1), t0.max(t1));
        let mut out: Vec<Part> = Vec::new();
        for s in self.on.get(&piece).into_iter().flatten() {
            let q = &self.cuts.samples[*s];
            let long = (q.to.min(b) - q.from.max(a)) * p.length() * 1e-3;
            if long <= 1e-9 {
                continue;
            }
            let line = Self::shape(self.cuts, self.partner, *s).and_then(|k| self.lines.get(&k).copied()).unwrap_or_else(|| {
                // no ground near: a wire far from its way back; in a fill: as if it fitted
                let z = if q.cut.state == State::Alone { 150.0f64.max(fit) } else { fit };
                Line { skin: 0.5e3 / p.w, ..Line::bare(z, 6e-9) }
            });
            match out.last_mut() {
                Some(Part::Run(_, l, x)) if *l == line => *x += long,
                _ => out.push(Part::Run(Of::Track, line, long)),
            }
        }
        if t1 < t0 {
            out.reverse();
        }
        out
    }
    /// A stretch of a via or plated hole between two layers.
    fn barrel(&self, at: P2, drill: f64, layer: usize, long: f64, others: &[P2]) -> Part {
        let stack = &self.cuts.stack;
        let (er, tan) = (stack.gaps[layer].1, self.tan[layer]);
        let far = |q: &P2| (q[0] - at[0]).hypot(q[1] - at[1]);
        // two wires that carry the current there and back: the partner's via, or the nearest one of the ground
        let mate = others.iter().map(far).filter(|d| *d > drill).fold(f64::INFINITY, f64::min);
        let k = MU0 / TAU;
        let l = if mate < MATE { k * (mate / drill).max(1.02).acosh() } else {
            let g = self.ways.grounds().filter(|h| h.from <= layer && h.to > layer).map(|h| far(&h.at)).filter(|d| *d > drill).fold(MATE, f64::min);
            k * (2.0 * g / drill).ln()
        };
        let least = MU0 * EPS0 * er / l;
        // the edge of the hole in each plane that it goes through: a coaxial line, if not equally wide all around
        let near = others.iter().copied().filter(|q| far(q) == mate && mate < MATE).map(|q| [q[0] - at[0], q[1] - at[1]]).next();
        let plane = |l: usize| -> Option<(f64, f64)> {
            const FAR: f64 = 1.5;
            let (mut found, mut sum) = (0, [0.0; 2]);
            for t in [[1.0, 0.0], [FRAC_1_SQRT_2, FRAC_1_SQRT_2], [0.0, 1.0], [-FRAC_1_SQRT_2, FRAC_1_SQRT_2]] {
                let s = self.cuts.wiring.spans(l, at, t, FAR);
                let quiet: Vec<_> = s.iter().filter(|s| self.cuts.wiring.quiet[s.2]).collect();
                for (edge, side) in [(quiet.iter().filter(|s| s.0 > 0.0).map(|s| s.0).min_by(f64::total_cmp), 1.0), (quiet.iter().filter(|s| s.1 < 0.0).map(|s| -s.1).min_by(f64::total_cmp), -1.0)] {
                    found += edge.is_some() as usize;
                    // halfway to the partner there is no voltage either
                    let half = near.map_or(FAR, |q| { let c = side * (q[0] * t[0] + q[1] * t[1]); if c > 1e-6 { 0.5 * mate * mate / c } else { FAR } });
                    let edge = edge.unwrap_or(FAR).min(half);
                    sum = [sum[0] + edge / 8.0, sum[1] + 0.125 / (2.0 * edge / drill).max(1.05).ln()];
                }
            }
            (found >= 5).then_some((sum[0], TAU * EPS0 * er * sum[1]))
        };
        let mut c = least;
        for (edge, round) in [layer, layer + 1].into_iter().filter_map(plane) {
            let gap = (edge - 0.5 * drill).max(0.05);
            // each plane gathers the field over its thickness and as far as the hole is wide; half of it on either side
            let cover = (0.5 * (0.035 + 2.0 * gap) / long).min(0.5);
            c += cover * (round - least).max(0.0);
        }
        Part::Run(Of::Via, Line { l, c, skin: 1e3 / (PI * drill), dc: 1.86e-8 / (PI * drill * PLATING * 1e-6), tan }, long * 1e-3)
    }
    /// What a pad and its part do to the signal that passes. `ends`: the parts at both ends, which `channel` knows.
    fn pad(&self, pad: usize, mate: bool, ends: [&str; 2], out: &mut Vec<Part>) {
        let (b, stack) = (self.ways.b, &self.cuts.stack);
        let p = &b.pads[pad];
        let at = b.to_board(p.centre);
        let l = p.layers[0];
        if p.drill.is_none() {
            // the nearest plane under it
            let covers = |k: &usize| self.cuts.wiring.spans(*k, at, [1.0, 0.0], 0.05).iter().any(|s| self.cuts.wiring.quiet[s.2] && s.0 <= 0.0 && s.1 >= 0.0);
            let n = stack.copper.len();
            let under = if l == 0 { (1..n).find(covers) } else { (0..l).rev().find(covers) };
            if let Some(k) = under {
                let h = stack.between(l, k);
                let er = stack.gaps[l.min(k)..l.max(k)].iter().map(|g| g.1).sum::<f64>() / l.abs_diff(k) as f64;
                let area = b.area(pad);
                // its edges reach 0.44 h further
                out.push(Part::Shunt(0.0, EPS0 * er * (area + 1.76 * h * area.sqrt() + 0.774 * h * h) / h * 1e-3));
            }
        }
        let name = p.reference.as_str();
        let letter = letters(name);
        if ends.contains(&name) {
            return;
        }
        if self.guards.contains(name) || letter == "D" {
            out.push(Part::Shunt(0.0, GUARD));
        } else if letter == "R" || letter == "C" {
            // to ground, a supply or the partner
            let net = p.net.as_deref().unwrap_or("");
            let other = b.pads.iter().find(|q| q.reference == name && q.net.as_deref() != Some(net)).and_then(|q| q.net.as_deref());
            let Some(other) = other.filter(|_| b.pads.iter().filter(|q| q.reference == name).count() == 2) else { return };
            let across = mate && self.partner_name(net) == Some(other);
            if !(across || is_ground(other) || named(other)) {
                return;
            }
            let twice = if across { 2.0 } else { 1.0 };
            let value = self.ways.value(name).unwrap_or("");
            if letter == "R" {
                if let Some(r) = super::draw::ohms(value).filter(|r| *r > 1.0) {
                    out.push(Part::Shunt(twice / r, 0.0));
                }
            } else if let Some(c) = super::caps::microfarads(value) {
                out.push(Part::Shunt(0.0, twice * c * 1e-6));
            }
        } else if is_chip(name) {
            out.push(Part::Shunt(0.0, if mate { CHIP } else { INPUT }));
        }
    }
    fn partner_name(&self, net: &str) -> Option<&str> {
        let names = &self.cuts.wiring.names;
        self.partner[names.iter().position(|n| n == net)?].map(|q| names[q].as_str())
    }
    fn step(&self, web: &Web, edge: usize, forward: bool, others: &[P2], fit: f64, out: &mut Vec<Part>) {
        let (step, long) = &web.edges[edge];
        match step {
            Step::Track(p, a, b) => out.extend(if forward { self.track(*p, *a, *b, fit) } else { self.track(*p, *b, *a, fit) }),
            Step::Barrel(at, drill, l) => out.push(self.barrel(*at, *drill, *l, *long, others)),
            Step::Part(_, r) => out.push(Part::Series(*r, 0.0)),
        }
    }
    /// The way of one half, from the root of `tree` to `to`.
    fn way(&self, web: &Web, tree: &Tree, to: usize, others: &[P2], fit: f64, mate: bool, ends: [&str; 2]) -> Way {
        let path = tree.path(to);
        let kids = tree.children();
        let on: HashSet<usize> = path.iter().map(|p| p.0).collect();
        let mut pads: HashMap<usize, Vec<usize>> = HashMap::new();
        web.pads.iter().for_each(|(p, n)| pads.entry(*n).or_default().push(*p));
        let mut way = Way { parts: vec![], length: 0.0, vias: vec![], stub: 0.0, branch: 0.0, pieces: vec![] };
        let hang = |n: usize, out: &mut Vec<Part>| pads.get(&n).into_iter().flatten().for_each(|p| self.pad(*p, mate, ends, out));
        // a branch with all that hangs on it, and its length: of vias alone, or with tracks
        fn grow(m: &Maker, web: &Web, kids: &[Vec<(usize, usize)>], hang: &dyn Fn(usize, &mut Vec<Part>), others: &[P2], fit: f64, node: usize, edge: usize) -> (Vec<Part>, f64, bool) {
            let mut out = vec![];
            m.step(web, edge, true, others, fit, &mut out);
            let (mut long, mut track) = (web.edges[edge].1, matches!(web.edges[edge].0, Step::Track(..)));
            hang(node, &mut out);
            let mut more = 0.0f64;
            for (k, e) in &kids[node] {
                let (parts, l, t) = grow(m, web, kids, hang, others, fit, *k, *e);
                more = more.max(l);
                track |= t;
                if kids[node].len() == 1 { out.extend(parts) } else { out.push(Part::Branch(if t { Of::Extra } else { Of::Via }, parts)) }
            }
            long += more;
            (out, long, track)
        }
        let mut last_hole: Option<P2> = None;
        for (n, edge) in &path {
            if let Some(e) = edge {
                self.step(web, *e, self.forward(web, *e, *n), others, fit, &mut way.parts);
                way.length += web.edges[*e].1;
                match &web.edges[*e].0 {
                    Step::Barrel(at, ..) if last_hole != Some(*at) => {
                        way.vias.push(*at);
                        last_hole = Some(*at);
                    }
                    Step::Track(p, ..) => way.pieces.push(*p),
                    _ => {}
                }
            }
            hang(*n, &mut way.parts);
            for (k, e) in kids[*n].iter().filter(|k| !on.contains(&k.0)) {
                let (parts, long, track) = grow(self, web, &kids, &hang, others, fit, *k, *e);
                // the end of a track inside a pad is no branch
                if long < 0.15 && !parts.iter().any(|p| matches!(p, Part::Shunt(..))) {
                    continue;
                }
                if track { way.branch = way.branch.max(long) } else { way.stub = way.stub.max(long) }
                way.parts.push(Part::Branch(if track { Of::Extra } else { Of::Via }, parts));
            }
        }
        way
    }
    /// Whether a way goes along a piece of track as the file draws it.
    fn forward(&self, web: &Web, edge: usize, to: usize) -> bool {
        let Step::Track(p, a, b) = &web.edges[edge].0 else { return true };
        let piece = &self.cuts.wiring.pieces[*p];
        let q = web.nodes[to].0;
        let d = |t: f64| { let e = piece.at(t); (e[0] - q[0]).hypot(e[1] - q[1]) };
        d(*b) <= d(*a)
    }
}

/// One half of a link.
struct Way {
    parts: Vec<Part>,
    length: f64,
    vias: Vec<P2>,
    stub: f64,
    branch: f64,
    pieces: Vec<usize>,
}

/// A link found on the board, before anything is computed.
struct Link {
    head: usize,
    /// Nets of each half.
    halves: Vec<Vec<usize>>,
    parts: Vec<Vec<(String, f64)>>,
    kind: Taken,
    rate: Rate,
    own: OwnNet,
}

/// The fast links of a board, what every net is taken for, that by name, and how many pairs of Ethernet
/// and of slow USB are left out.
type Found = (Vec<Link>, Vec<Option<Taken>>, Vec<(String, Kind)>, [usize; 2]);

/// Fast signals from their names and the chips on them: nets joined by parts in series, once each.
fn links(b: &BoardNets, all: &Cuts, partner: &[Option<usize>], own: &HashMap<usize, &OwnNet>, ask: &Ask) -> Found {
    let (names, nn) = (&all.wiring.names, all.wiring.names.len());
    let first = |i: usize| all.first(partner, i);
    let known: HashMap<usize, Known> = own.iter().map(|(i, o)| (*i, Known { target_ohm: None, rise_ns: o.rise_ns, volts: o.volts })).collect();
    let mut kinds: Vec<Option<Taken>> = all.kinds(b, partner, &known, ask.rise_ns.unwrap_or(super::kinds::LOGIC)).into_iter().map(|k| k.map(|k| k.0)).collect();
    for k in kinds.iter_mut().flatten().filter(|k| k.0.what == "memory" && k.1 >= OLD && !k.3[1]) {
        k.0.rise = super::kinds::LOGIC;
    }
    let quiet: HashMap<&str, bool> = names.iter().map(|n| n.as_str()).zip(all.wiring.quiet.iter().copied()).collect();
    let listed: Vec<(String, Kind)> = (0..nn).filter_map(|i| Some((names[i].clone(), kinds[i].as_ref()?.0.clone()))).collect();
    let rates = rates::rates(b, &listed, |n| quiet.get(n).copied().unwrap_or_else(|| is_ground(n) || named(n)));

    let ways = Ways::new(b, all);
    let mut links: Vec<Link> = Vec::new();
    let mut used = vec![false; nn];
    let (mut many, mut plain) = (0, 0);
    for i in (0..nn).filter(|i| kinds[*i].is_some() && first(*i) == *i) {
        if used[i] {
            continue;
        }
        let both: Vec<usize> = [Some(i), partner[i]].into_iter().flatten().collect();
        let (halves, parts): (Vec<Vec<usize>>, Vec<_>) = both.iter().map(|n| ways.chain(*n, partner)).unzip();
        let on: Vec<usize> = halves.concat();
        // the best known of its nets speaks for all
        let mine = on.iter().find_map(|n| own.get(n)).map(|o| (*o).clone()).unwrap_or_default();
        let speed = |n: usize| rates.get(&names[n]).map_or(0.0, |r| r.mega * if r.clock { 2e6 } else { 1e6 });
        let head = halves[0].iter().copied().filter(|n| kinds[*n].is_some()).max_by(|p, q| {
            let v = |n: usize| (own.contains_key(&n) || partner[n].is_some_and(|m| own.contains_key(&m)), kinds[n].as_ref().is_some_and(|k| k.0.sure), speed(n));
            let (p, q) = (v(*p), v(*q));
            p.0.cmp(&q.0).then(p.1.cmp(&q.1)).then(p.2.total_cmp(&q.2))
        }).unwrap_or(i);
        let Some(kind) = kinds[head].clone() else { continue };
        let mut rate = [Some(head), partner[head]].into_iter().flatten().find_map(|n| rates.get(&names[n])).cloned().unwrap_or(Rate { mega: 0.0, clock: false, rise: None, volts: None, sure: false, why: String::new() });
        if let Some(v) = mine.mbps {
            rate = Rate { mega: if rate.clock { 0.5 * v } else { v }, sure: true, why: "given".into(), ..rate };
        }
        if mine.mbps.is_none() && kind.0.what == "USB 2" && let Some(r) = on.iter().filter_map(|n| rates.get(&names[*n])).find(|r| r.mega <= 12.0) {
            rate = r.clone();
            plain += 1;
        }
        // the memory of 3.3 V and more sends one bit in each cycle of at most 133 MHz
        if mine.mbps.is_none() && !rate.sure && kind.0.what.starts_with("memory") && kind.1 >= OLD {
            rate = Rate { mega: 133.0, why: format!("usual for a memory of {} V", float(kind.1)), ..rate };
        }
        let bits = rate.mega * if rate.clock { 2e6 } else { 1e6 };
        if bits <= 0.0 || bits < FAST && mine.mbps.is_none() {
            continue;
        }
        on.iter().for_each(|n| used[*n] = true);
        // a filter's output, or a reference: it has its frequency from the clock that it steers
        let still = |n: &usize| b.parts_on(&names[*n]).into_iter().filter(|p| letters(p) == "C").any(|p| {
            b.pads.iter().filter(|q| q.reference == p).filter_map(|q| q.net.as_deref()).any(|m| is_ground(m) || quiet.get(m).copied().unwrap_or(false)) && ways.value(p).and_then(super::caps::microfarads).is_some_and(|c| c >= HOLDS)
        });
        if mine.mbps.is_none() && on.iter().any(still) {
            continue;
        }
        if usual(&kind.0, false, 1.0).is_none() && mine.mbps.is_none() {
            if kind.0.what == "Ethernet" {
                many += 1;
            }
            continue;
        }
        links.push(Link { head, halves, parts, kind, rate, own: mine });
    }
    (links, kinds, listed, [many, plain])
}

fn check_on(b: &BoardNets, ask: &Ask, prog: Progress) -> Result<Eyes> {
    let board = &b.board;
    let bad = |v: Option<f64>| v.is_some_and(|v| !(v.is_finite() && v > 0.0));
    if bad(ask.rise_ns) || ask.loss_tangent.is_some_and(|v| !(0.0..0.5).contains(&v)) {
        bail!("rise_ns must be more than 0, and loss_tangent between 0 and 0.5");
    }
    let mut all = Cuts::lay(b, ask.outer_gap_mm)?;
    let mut warnings: Vec<String> = board.warnings.iter().cloned().chain(all.stack.notes.iter().cloned()).collect();
    let mut own: HashMap<usize, &OwnNet> = HashMap::new();
    for (n, o) in &ask.nets {
        let i = all.net(n)?;
        for (k, v) in o.numbers() {
            let zero = ["mbps", "receiver_ohm", "receiver_pf", "need_mv", "need_ui", "jitter_ui"].contains(&k);
            if v.is_some_and(|v| !(v.is_finite() && (v > 0.0 || zero && v == 0.0))) || ["need_ui", "jitter_ui"].contains(&k) && v.is_some_and(|v| v >= 1.0) {
                bail!("{k} of '{n}' must be {}", if ["need_ui", "jitter_ui"].contains(&k) { "from 0 to less than 1" } else if zero { "at least 0" } else { "more than 0" });
            }
        }
        for p in [&o.from, &o.to].into_iter().flatten() {
            if b.part_of(p).is_none() {
                bail!("no part '{p}' on this board");
            }
        }
        own.insert(i, o);
    }
    all.cut(prog)?;
    prog.report(0.28, "following the fast signals")?;
    let partner = all.partners();
    let (links, kinds, listed, [many, plain]) = links(b, &all, &partner, &own, ask);
    // the fields around the tracks of these links only
    let mut fast: Vec<usize> = links.iter().flat_map(|l| l.halves.concat()).collect();
    fast.sort_unstable();
    fast.dedup();
    all.fields(prog, Some(&fast))?;
    prog.report(0.92, "impedance and losses of the fast signals")?;
    let (names, nn) = (&all.wiring.names, all.wiring.names.len());
    let ways = Ways::new(b, &all);
    let mut skipped: Vec<(String, String)> = Vec::new();
    let tan: Vec<f64> = ask.loss_tangent.map_or(all.stack.tan.clone(), |t| vec![t; all.stack.tan.len()]);
    let mut on: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut lines: HashMap<Shape, Line> = HashMap::new();
    for s in fast.iter().flat_map(|n| &all.of_net[*n]) {
        on.entry(all.samples[*s].piece).or_default().push(*s);
        if let (Some(k), Some(m)) = (Maker::shape(&all, &partner, *s), all.field(&all.samples[*s])) {
            lines.entry(k).or_insert_with_key(|k| Maker::line(&all, k, m, &tan));
        }
    }
    let guards = board.footprints.iter().filter(|f| {
        let t = format!("{} {} {} {}", f.value, f.number, f.footprint, f.description).to_uppercase();
        f.fitted && GUARDS.iter().any(|w| t.contains(w))
    }).map(|f| f.reference.as_str()).collect();
    let maker = Maker { ways: &ways, cuts: &all, partner: &partner, lines, on, tan, guards };
    let cables: HashSet<String> = rates::cables(b, &listed.iter().map(|(n, k)| (n.clone(), k.what)).collect()).into_iter().map(|c| c.part).collect();
    let near_by = all.neighbours();

    // ---- eye by eye
    prog.report(0.96, "eye diagrams")?;
    let done: Vec<(String, Result<(Row, Spot), String>)> = links.par_iter().map(|l| {
        let title = names[l.head].clone();
        (title, eye_of(l, &maker, &cables, &near_by, &kinds))
    }).collect();
    let mut rows: Vec<(Row, Spot, usize)> = Vec::new();
    for (l, (title, r)) in links.iter().zip(done) {
        match r {
            Ok((r, s)) => rows.push((r, s, l.head)),
            Err(e) => skipped.push((title, e)),
        }
    }
    rows.sort_by(|a, b| a.0.margin.total_cmp(&b.0.margin).then(a.0.name.cmp(&b.0.name)));

    // ---- who is who on the map
    let index: HashMap<&str, usize> = names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
    let mut row_of = vec![None; nn];
    for (i, (r, ..)) in rows.iter().enumerate() {
        r.nets.iter().filter_map(|n| index.get(n.as_str())).for_each(|n| row_of[*n] = Some(i));
    }
    let stretches: Vec<Stretch> = all.wiring.pieces.iter().filter(|p| !all.wiring.quiet[p.net]).map(|p| Stretch { net: p.net, layer: p.layer, a: p.a, b: p.b, w: p.w, z: f64::NAN, zdiff: None }).collect();
    let closed = rows.iter().filter(|r| !r.0.ok()).count();
    let weak = rows.iter().filter(|r| r.0.weak()).count();
    let spot_rows: Vec<usize> = (0..rows.len()).filter(|i| rows[*i].0.weak()).take(LISTED).collect();
    let spots: Vec<Spot> = spot_rows.iter().map(|i| rows[*i].1.clone()).collect();
    let rows: Vec<Row> = rows.into_iter().map(|r| r.0).collect();

    // ---- answer
    if weak > LISTED {
        warnings.push(format!("{} more weak spots are not listed", weak - LISTED));
    }
    if rows.iter().any(|r| r.given.contains(&false)) {
        warnings.push("rates, edges, swings, drivers, receivers and what they need are the usual ones for what the names say: type over what you know better ('nets')".into());
    }
    if !maker.cuts.stack.tan_known && ask.loss_tangent.is_none() {
        warnings.push("the board file does not say how much its insulation loses: 0.02 is taken, as for ordinary FR-4 ('loss_tangent')".into());
    }
    if many > 0 {
        warnings.push(format!("{many} Ethernet pairs are left out: they use more than two levels, and their magnetics and cable decide"));
    }
    if plain > 0 {
        warnings.push(format!("{plain} USB pairs are left out: by their chips they run at 12 Mbit/s, where tracks of this length do no harm"));
    }
    if rows.is_empty() {
        warnings.push(format!("no signal with two ends and at least {:.0} Mbit/s was found; give one its rate in 'nets'", FAST * 1e-6));
    }
    let tenth = |v: f64| float((v * 10.0).round() / 10.0);
    let cent = |v: f64| float((v * 100.0).round() / 100.0);
    let list: Vec<Value> = rows.iter().enumerate().filter(|(i, r)| *i < LISTED || r.given.contains(&true)).map(|(_, r)| {
        let mut v = json!({
            "net": r.name, "what": r.what, "nets": r.nets, "from": r.from, "to": r.to, "leaves_the_board": r.to_plug,
            "mbps": float(r.bits * 1e-6), "clock": r.rate.clock, "rate_from": r.rate.why, "rise_ns": float(r.rise), "volts": float(r.volts), "swing_from": r.swing_from,
            "driver_ohm": tenth(r.driver), "receiver_ohm": r.receiver.map_or(json!("open"), |v| json!(tenth(v))), "receiver_pf": cent(r.farad * 1e12), "jitter_ui": cent(r.jitter),
            "estimated": OwnNet::default().numbers().iter().zip(r.given).filter(|x| !x.1).map(|x| x.0.0).collect::<Vec<_>>(),
            "length_mm": tenth(r.length), "delay_ps": float(r.delay.round()), "loss_db": cent(r.loss), "vias": r.vias, "longest_via_stub_mm": cent(r.stub), "longest_branch_mm": cent(r.branch), "crosstalk_mv": tenth(r.noise * 1e3),
            "eye": {"height_mv": tenth(r.eye.height * 1e3), "width_ui": cent(r.eye.width), "width_ps": tenth(r.eye.width / r.bits * 1e12)},
            "needs": {"height_mv": tenth(r.need.0), "width_ui": cent(r.need.1), "from": r.need_from},
            "ok": r.ok(), "margin": cent(r.margin),
            "closed_by": r.causes.iter().filter(|c| c.1 >= 0.5 || c.2 >= 0.005).map(|c| json!({"cause": c.0.name(), "mv": tenth(c.1), "ui": cent(c.2)})).collect::<Vec<_>>(),
        });
        if r.receiver.is_none() {
            v["beyond_the_swing_percent"] = json!(tenth(100.0 * r.over));
        }
        if let Some(q) = &r.partner {
            v["pair_with"] = json!(q);
            v["skew"] = json!({"mm": cent(r.skew.0), "ps": tenth(r.skew.1)});
        }
        v
    }).collect();
    let tight = rows.first().map_or(0.0, |r| r.margin);
    let answer = json!({
        "ok": spots.iter().all(|s| !s.hot),
        "signals": rows.len(),
        "nets_left_out": rows.len() - list.len(),
        "nets": list,
        "not_followed": skipped.iter().take(LISTED).map(|s| json!({"net": s.0, "why": s.1})).collect::<Vec<_>>(),
        "weak_spots": spots.iter().enumerate().map(|(i, s)| json!({"nr": i + 1, "at_mm": s.at.map(tenth), "layer": s.layer.map(|l| &board.layers[l].0), "what": s.text, "severity": if s.hot { "fix" } else { "look" }})).collect::<Vec<_>>(),
        "quantities": [
            {"name": "Fast signals", "value": rows.len(), "unit": ""},
            {"name": "Eyes too small", "value": closed, "unit": ""},
            {"name": "Tightest eye against its need", "value": float((tight * 100.0).round()), "unit": "%"},
            {"name": "Not followed", "value": skipped.len(), "unit": ""},
            {"name": "Weak spots", "value": spots.len(), "unit": ""},
        ],
        "warnings": warnings,
        "note": "The eye of the worst pattern, from the driver's pins to the last pad on this board: no cable, no chip packages, no equaliser and no pre-emphasis. Vias and pads are formulas, tracks are computed from their cross-sections.",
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
    Ok(Eyes { answer, path: board.path.clone(), layers, size: board.size, spots, spot_rows, rows, skipped, stretches, row_of, names: names.clone(), w, h, res, inside: seen.iter().map(|s| s.0).collect(), metal })
}

/// The parts at both ends of a link: driver and receiver, and whether the receiver is where the signal leaves the board.
fn ends_of(l: &Link, m: &Maker, web: &Web, cables: &HashSet<String>) -> Result<(String, String, Vec<String>), String> {
    let b = m.ways.b;
    let mut refs: Vec<&str> = Vec::new();
    for (p, _) in &web.pads {
        let r = b.pads[*p].reference.as_str();
        let small = ["R", "RN", "RR", "RP", "RA", "C", "L", "FB", "FL", "D", "TP", "F", "H", "NT", "JP", "SJ", "RV"].contains(&letters(r).as_str());
        if !small && !m.guards.contains(r) && m.ways.value(r).is_some() && !refs.contains(&r) {
            refs.push(r);
        }
    }
    let plug = |r: &str| cables.contains(r) || is_connector(r);
    let pins = |r: &str| b.pads.iter().filter(|p| p.reference == r).count();
    let says = |r: &str, what: &[&str]| web.pads.iter().any(|(p, _)| b.pads[*p].reference == r && what.iter().any(|w| b.pads[*p].kind.starts_with(w)));
    let given = |p: &Option<String>| -> Result<Option<String>, String> {
        let Some(p) = p.as_ref().and_then(|p| b.part_of(p)) else { return Ok(None) };
        if refs.contains(&p.as_str()) { Ok(Some(p)) } else { Err(format!("{p} is not on it")) }
    };
    let (from, to) = (given(&l.own.from)?, given(&l.own.to)?);
    if refs.len() < 2 {
        return Err(refs.first().map_or("nothing drives it on this board".to_string(), |r| format!("it has only one end on this board, {r}")));
    }
    let from = from.unwrap_or_else(|| refs.iter().copied().rev().filter(|r| to.as_deref() != Some(*r)).max_by_key(|r| (says(r, &["output", "tri_state"]), !says(r, &["input"]), !plug(r), pins(r))).unwrap_or(refs[0]).to_string());
    let start = web.pads.iter().find(|(p, _)| b.pads[*p].reference == from).map_or(0, |p| p.1);
    let far = web.tree(start).far;
    let to = to.or_else(|| {
        let way = |r: &str| web.pads.iter().filter(|(p, _)| b.pads[*p].reference == r).map(|p| far[p.1]).fold(f64::INFINITY, f64::min);
        refs.iter().copied().filter(|r| *r != from && way(r).is_finite()).max_by(|p, q| says(p, &["input"]).cmp(&says(q, &["input"])).then(way(p).total_cmp(&way(q)))).map(String::from)
    }).ok_or_else(|| format!("no tracks lead from {from} to another chip or connector; a filled area may carry it"))?;
    if from == to {
        return Err(format!("both ends are {from}"));
    }
    Ok((from, to, refs.into_iter().map(String::from).collect()))
}

fn eye_of(l: &Link, m: &Maker, cables: &HashSet<String>, near_by: &super::signals::Neighbours, kinds: &[Option<Taken>]) -> Result<(Row, Spot), String> {
    let (b, all) = (m.ways.b, m.cuts);
    let names = &all.wiring.names;
    let (kind, volts, swing_from, _) = &l.kind;
    let pair = l.halves.len() == 2;
    let webs: Vec<Web> = l.halves.iter().zip(&l.parts).map(|(n, p)| m.ways.web(n, p)).collect();
    let (from, to, all_ends) = ends_of(l, m, &webs[0], cables)?;
    let to_plug = cables.contains(&to) || is_connector(&to);
    let o = &l.own;
    let fit = if pair { 0.5 * kind.target.unwrap_or(100.0) } else { kind.target.unwrap_or(50.0) };
    // fast links fit both ends; ordinary logic has a stronger driver and an open input
    let logic = !pair && !kind.what.starts_with("memory") && kind.what != "antenna or radio";
    let ends = Ends {
        source: (o.driver_ohm.unwrap_or(if logic { LOGIC } else { fit }), if logic { 0.0 } else { CHIP }),
        load: (
            o.receiver_ohm.map_or((!logic).then_some(fit), |r| (r > 0.0).then_some(r)),
            // where it leaves the board, an instrument takes the place of the rest
            o.receiver_pf.map_or(if logic { INPUT } else if to_plug { 0.0 } else { CHIP }, |c| c * 1e-12),
        ),
    };
    // ---- both halves, from the same part to the same part
    let holes: Vec<Vec<P2>> = l.halves.iter().map(|n| n.iter().flat_map(|n| m.ways.holes(*n)).map(|h| h.at).collect()).collect();
    let mut ways: Vec<Way> = Vec::new();
    for (k, w) in webs.iter().enumerate() {
        let on = |r: &str| w.pads.iter().filter(|(p, _)| b.pads[*p].reference == r).map(|p| p.1).collect::<BTreeSet<_>>();
        let (starts, stops) = (on(&from), on(&to));
        let best = starts.iter().map(|s| (*s, w.tree(*s))).filter_map(|(s, t)| {
            let e = stops.iter().copied().min_by(|p, q| t.far[*p].total_cmp(&t.far[*q]))?;
            t.far[e].is_finite().then_some((t.far[e], s, e, t))
        }).min_by(|p, q| p.0.total_cmp(&q.0));
        let Some((_, _, e, t)) = best else {
            return Err(format!("no tracks lead {}from {from} to {to}; a filled area may carry it", if k == 1 { "its other half " } else { "" }));
        };
        let others: &[P2] = if pair { &holes[1 - k] } else { &[] };
        ways.push(m.way(w, &t, e, others, fit, pair, [&from, &to]));
    }
    let parts: Vec<Vec<Part>> = ways.iter().map(|w| w.parts.clone()).collect();
    let late: Vec<f64> = parts.iter().map(|p| channel::delay(p) * 1e12).collect();
    let bits = l.rate.mega * if l.rate.clock { 2e6 } else { 1e6 };
    let rise = if o.rise_ns.is_some() { kind.rise } else { l.rate.rise.unwrap_or(kind.rise) }.min(0.6e9 / bits);
    let drive = Drive { volts: *volts, rate: bits, clock: l.rate.clock, rise: rise * 1e-9 };
    let (need_mv, need_ui, need_from) = usual(kind, to_plug, *volts).unwrap_or((400.0 * volts, 0.5, "logic levels at 30 and 70 % of the supply"));
    let need = (o.need_mv.unwrap_or(need_mv), o.need_ui.unwrap_or(need_ui));
    let jitter = o.jitter_ui.unwrap_or(if kind.what == "USB 2" { JITTER_USB } else { JITTER });
    // ---- noise: all nets of the link listen
    let first = |i: usize| all.first(m.partner, i);
    let (mut always, mut edges, mut lasts) = (0.0, 0.0, 0.0f64);
    for n in &l.halves[0] {
        let both: Vec<usize> = [Some(*n), m.partner[*n]].into_iter().flatten().collect();
        for (share, j, ps) in near_by.noise(&both, *volts, kinds, m.partner, &first) {
            if l.halves.iter().any(|h| h.contains(&j)) {
                continue;
            }
            // tracks of one bus change together, and are still again when the signal is read
            let mate = !pair && kinds[j].as_ref().is_some_and(|k| k.0.what == kind.what) && b.parts_on(&names[j]).iter().any(|p| *p == from || *p == to);
            if mate { (edges, lasts) = (edges + share, lasts.max(ps * 1e-12 * bits)) } else { always += share }
        }
    }
    let volt = |share: f64| (share / 100.0).min(1.0) * volts;
    let heard = Noise { always: volt(always), edges: volt(edges), lasts };
    let noise = volt(always + edges);
    // ---- as it is, and without each of its faults
    let run = |off: Without| channel::pulse(&parts, &ends, &drive, off, fit);
    let pulse = run(Without::default());
    let eye = pulse.eye(heard, jitter);
    let now = eye.height;
    let no = Without::default();
    let gain = |e: Eye| (1e3 * (e.height - now), e.width - eye.width);
    let mut causes: Vec<(Cause, f64, f64)> = [
        (Cause::Losses, Without { losses: true, ..no }),
        (Cause::Impedance, Without { mismatch: true, ..no }),
        (Cause::Vias, Without { vias: true, ..no }),
        (Cause::Extras, Without { extras: true, ..no }),
        (Cause::Skew, Without { skew: true, ..no }),
    ].into_iter().filter(|c| pair || c.0 != Cause::Skew).map(|(c, off)| (c, gain(run(off).eye(heard, jitter)))).chain([
        (Cause::Noise, gain(pulse.eye(Noise::default(), jitter))),
        (Cause::Jitter, gain(pulse.eye(heard, 0.0))),
    ]).map(|(c, g)| (c, g.0, g.1)).collect();
    // the least height over the flat part of what is asked for
    let n = eye.inner.len();
    let side = (0.5 * FLAT * n as f64) as usize;
    let least = 2e3 * eye.inner[n / 2 - side..=n / 2 + side].iter().copied().fold(f64::INFINITY, f64::min);
    let share = |got: f64, want: f64| if want > 0.0 { (got / want).clamp(0.0, 10.0) } else { 10.0 };
    let (high, wide) = (share(least, need.0), share(eye.width, need.1));
    let margin = high.min(wide);
    // what helps most where the eye is tighter
    let score = |c: &(Cause, f64, f64)| if high < wide { c.1 / need.0.max(1.0) } else { c.2 / need.1.max(0.05) };
    causes.sort_by(|a, b| score(b).total_cmp(&score(a)));
    let pulse_peak = pulse.peak();
    let level = volts * if pair { 1.0 } else { 0.5 };
    let (longer, shorter) = if late.len() == 2 && late[0] < late[1] { (1, 0) } else { (0, late.len() - 1) };
    let skew = (ways[longer].length - ways[shorter].length, late[longer] - late[shorter]);
    let row = Row {
        name: names[l.head].clone(),
        partner: m.partner[l.head].map(|q| names[q].clone()),
        nets: l.halves.iter().flatten().map(|n| names[*n].clone()).collect(),
        what: kind.what.to_string(),
        from: from.clone(),
        to: to.clone(),
        parts: all_ends,
        to_plug,
        rate: l.rate.clone(),
        bits,
        rise,
        volts: *volts,
        swing_from: swing_from.clone(),
        driver: ends.source.0,
        receiver: ends.load.0,
        farad: ends.load.1,
        need,
        need_from: if o.need_mv.is_some() || o.need_ui.is_some() { "given" } else { need_from },
        jitter,
        given: o.numbers().map(|n| n.1.is_some()),
        length: ways.iter().map(|w| w.length).fold(0.0, f64::max),
        delay: late[longer],
        skew,
        loss: channel::lost(&parts, 0.5 * bits, fit),
        vias: ways.iter().map(|w| w.vias.len()).max().unwrap_or(0),
        stub: ways.iter().map(|w| w.stub).fold(0.0, f64::max),
        branch: ways.iter().map(|w| w.branch).fold(0.0, f64::max),
        noise,
        eye,
        pulse,
        causes,
        over: if ends.load.0.is_none() { (0.5 * (pulse_peak / level - 1.0)).max(0.0) } else { 0.0 },
        margin,
        level,
    };
    // ---- where to look, and what would help
    let end = webs[0].pads.iter().find(|(p, _)| b.pads[*p].reference == to).map(|(p, _)| (b.to_board(b.pads[*p].centre), b.pads[*p].layers[0]));
    let (mut at, mut layer) = end.map_or(([0.0; 2], None), |e| (e.0, Some(e.1)));
    let cause = row.causes.iter().find(|c| c.0 != Cause::Jitter).map_or(Cause::Jitter, |c| c.0);
    let slower = |w: &Way| w.pieces.iter().map(|p| &all.wiring.pieces[*p]).max_by(|p, q| p.length().total_cmp(&q.length())).map(|p| (p.at(0.5), Some(p.layer)));
    let help = match cause {
        Cause::Vias => {
            if let Some(v) = ways.iter().flat_map(|w| &w.vias).next() {
                (at, layer) = (*v, None);
            }
            if row.stub > 0.5 { format!("its vias go on for {:.1} mm behind the layer where the track leaves: use a layer farther down, or have them drilled out", row.stub) } else { "use fewer vias, with larger holes in the planes around them".into() }
        }
        Cause::Impedance => {
            // the piece that is off most, by how long it is
            let worst = ways.iter().flat_map(|w| &w.pieces).map(|p| {
                let q = &all.wiring.pieces[*p];
                let off: f64 = m.track(*p, 0.0, 1.0, fit).iter().map(|x| if let Part::Run(_, l, long) = x { ((l.z() - fit) / (l.z() + fit)).abs() * long } else { 0.0 }).sum();
                (off, q)
            }).max_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, p)) = worst {
                (at, layer) = (p.at(0.5), Some(p.layer));
            }
            if ends.load.0.is_none() { String::new() } else { "bring its tracks nearer to their impedance (the signal check says which width does it)".into() }
        }
        Cause::Skew => {
            if let Some((p, q)) = slower(&ways[shorter]) {
                (at, layer) = (p, q);
            }
            format!("make {} {:.1} mm longer", names[l.halves[shorter][0]], row.skew.0.max(row.skew.1 / 7.0))
        }
        Cause::Losses => "a shorter way, wider tracks or an insulation with less loss".into(),
        Cause::Extras => {
            if row.branch > 1.0 { format!("shorten the branch of {:.1} mm on it", row.branch) } else { "use smaller pads or parts with less capacitance on it".into() }
        }
        Cause::Noise => "keep its neighbours farther away".into(),
        Cause::Jitter => String::new(),
    };
    // an open end sends everything back: a resistor at the driver takes it up
    let help = if ends.load.0.is_none() {
        let long: f64 = parts[0].iter().map(|p| if let Part::Run(_, _, x) = p { *x } else { 0.0 }).sum();
        let z = parts[0].iter().map(|p| if let Part::Run(_, l, x) = p { l.z() * x } else { 0.0 }).sum::<f64>() / long.max(1e-9);
        let more = z - ends.source.0 - l.parts[0].iter().map(|p| p.1).sum::<f64>();
        let better = channel::pulse(&parts, &Ends { source: (ends.source.0 + more.max(0.0), 0.0), ..ends }, &drive, no, fit).eye(heard, jitter);
        if more > 5.0 && (better.height > now + 0.05 * volts || row.over > BEYOND) { format!("a resistor of {more:.0} Ω in series right at {from} takes that away") } else { help }
    } else {
        help
    };
    let who = row.partner.as_ref().map_or(row.name.clone(), |q| format!("{} and {q}", row.name));
    let main: Vec<String> = row.causes.iter().filter(|c| score(c) >= 0.02).take(2).map(|c| format!("{} ({:.0} mV, {:.0} % of a bit)", c.0.name(), c.1, 100.0 * c.2)).collect();
    let guess = if row.rate.sure { "" } else { ", a guess" };
    let text = if row.ok() {
        format!("{who} ({}, {} Mbit/s{guess}): its voltage at {to} goes {:.0} mV beyond the supply and the ground, {:.0} % of the swing{}", row.what, float(bits * 1e-6), 1e3 * row.over * volts, 100.0 * row.over, if help.is_empty() { String::new() } else { format!("; {help}") })
    } else { format!(
        "{who} ({}, {} Mbit/s{guess}): the eye at {to} is {} high and {:.0} % of a bit wide and needs {:.0} mV and {:.0} %{}{}",
        row.what, float(bits * 1e-6), if now > 0.0 { format!("{:.0} mV", 1e3 * now) } else { "0 mV".into() }, 100.0 * row.eye.width, need.0, 100.0 * need.1,
        if main.is_empty() { String::new() } else { format!("; closed most by {}", main.join(" and ")) },
        if help.is_empty() { String::new() } else { format!("; {help}") },
    ) };
    // a guess alone is no reason to change a board
    let sure = kind.sure || l.rate.sure;
    let grade = if row.ok() { row.over / BEYOND } else { 1.0 / margin.max(0.0) };
    Ok((row, Spot { at, layer, text, hot: margin < 0.8 && sure, grade, sure }))
}

impl Eyes {
    /// Colours of the map: opening against what is needed [%].
    pub fn scale(&self) -> (f64, f64) {
        (0.0, 300.0)
    }
    pub fn row_index(&self, net: usize) -> Option<usize> {
        *self.row_of.get(net)?
    }
    /// The row that a net belongs to, by any of its names.
    pub fn row(&self, name: &str) -> Option<usize> {
        self.rows.iter().position(|r| r.nets.iter().any(|n| n.eq_ignore_ascii_case(name)))
    }
    pub fn name(&self, net: usize) -> &str {
        &self.names[net]
    }
    pub fn color(&self, s: &Stretch) -> Option<[u8; 3]> {
        let (lo, hi) = self.scale();
        // red is tight, as everywhere
        self.row_index(s.net).map(|r| band_color(1.0 - (100.0 * self.rows[r].margin - lo) / (hi - lo)))
    }
    /// The track at a place, or the nearest one within `reach` mm.
    pub fn near(&self, layer: usize, p: P2, reach: f64) -> Option<&Stretch> {
        self.stretches.iter().filter(|s| s.layer == layer).map(|s| (super::route::apart(p, s.a, s.b).0 - 0.5 * s.w, s)).filter(|s| s.0 <= reach).min_by(|a, b| a.0.total_cmp(&b.0)).map(|s| s.1)
    }
    /// The layer on which most of the fast tracks lie.
    pub fn busiest_layer(&self) -> usize {
        let len = |l: usize| self.stretches.iter().filter(|s| s.layer == l).map(|s| (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]) * if self.row_index(s.net).is_some() { 1.0 } else { 1e-6 }).sum::<f64>();
        (0..self.layers.len()).max_by(|a, b| len(*a).total_cmp(&len(*b)).then(b.cmp(a))).unwrap_or(0)
    }
    /// The longest piece of a row's tracks.
    pub fn longest(&self, row: usize) -> Option<&Stretch> {
        let len = |s: &Stretch| (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]);
        self.stretches.iter().filter(|s| self.row_index(s.net) == Some(row)).max_by(|a, b| len(a).total_cmp(&len(b)))
    }

    /// The board and the bare copper of a layer; with `labels` also the tracks by how open their eyes are, and the numbered
    /// weak spots.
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
            let mut order: Vec<&Stretch> = self.stretches.iter().filter(|s| s.layer == layer).collect();
            order.sort_by_key(|s| std::cmp::Reverse(self.row_index(s.net).unwrap_or(usize::MAX)));
            for s in order {
                let (a, b, r) = (pic.place(self.size, s.a), pic.place(self.size, s.b), (0.5 * s.w * zoom).max(0.8));
                stroke(&mut pic, a, b, r, self.color(s).unwrap_or(still));
            }
            for (i, s) in self.spots.iter().enumerate().filter(|(_, s)| s.layer.is_none_or(|l| l == layer)).rev() {
                let c = pic.place(self.size, s.at);
                let text = (i + 1).to_string();
                let r = 6.0 + 3.0 * text.len() as f64;
                disc(&mut pic, c, r + 1.5, [255; 3]);
                disc(&mut pic, c, r, if s.hot { [205, 35, 55] } else { [205, 120, 0] });
                draw_text(&mut pic.rgba, w, h, (c[0] - 3.0 * text.len() as f64 + 0.5).max(0.0) as usize, (c[1] - 3.5).max(0.0) as usize, &text, 1, [255; 3]);
            }
            // the scale runs from open to closed, as the colours do
            let (lo, hi) = self.scale();
            draw_legend(&mut pic.rgba, w, h, (hi, lo), false, "%", dark);
        }
        pic
    }

    /// The eye of one signal with its axes: voltage over two bits.
    pub fn diagram(&self, row: usize, w: usize, h: usize, dark: bool) -> Picture {
        let r = &self.rows[row];
        let (bg, ink, grid) = if dark { ([24, 27, 34], [225, 228, 235], [58, 64, 76]) } else { ([255; 3], [20, 20, 30], [214, 218, 224]) };
        let mut rgba = vec![255; w * h * 4];
        rgba.chunks_mut(4).for_each(|p| p[..3].copy_from_slice(&bg));
        let (x0, x1, y0, y1) = (70usize, w.max(140) - 20, h.max(110) - 40, 20usize);
        let (pw, ph) = (x1 - x0, y0 - y1);
        let inner = r.density(pw, ph, dark);
        for y in 0..ph {
            for x in 0..pw {
                let (o, i) = (((y + y1) * w + x + x0) * 4, (y * pw + x) * 4);
                let a = inner[i + 3] as f64 / 255.0;
                (0..3).for_each(|c| rgba[o + c] = (rgba[o + c] as f64 * (1.0 - a) + inner[i + c] as f64 * a) as u8);
            }
        }
        let top = r.top();
        let sx = |b: f64| x0 as f64 + pw as f64 * (b + 1.0) / 2.0;
        let sy = |v: f64| (y0 + y1) as f64 / 2.0 - ph as f64 / 2.0 * v / top;
        let ps = 1e12 / r.bits;
        for b in [-1.0, -0.5, 0.0, 0.5, 1.0] {
            draw_line(&mut rgba, w, h, sx(b), y0 as f64, sx(b), y1 as f64, grid);
            draw_text(&mut rgba, w, h, (sx(b) - 14.0) as usize, y0 + 10, &format!("{:.0}ps", b * ps), 1, ink);
        }
        let step = tick(top);
        for k in -10..=10 {
            let v = k as f64 * step;
            if v.abs() <= top {
                draw_line(&mut rgba, w, h, x0 as f64, sy(v), x1 as f64, sy(v), grid);
                draw_text(&mut rgba, w, h, 20, (sy(v) - 3.0) as usize, &format!("{:.0}", v * 1e3), 1, ink);
            }
        }
        draw_text(&mut rgba, w, h, 20, 6, "mV", 1, ink);
        let mut path = |p: &[P2], c| p.windows(2).for_each(|s| (0..2).for_each(|d| draw_line(&mut rgba, w, h, sx(s[0][0]), sy(s[0][1]) + d as f64, sx(s[1][0]), sy(s[1][1]) + d as f64, c)));
        path(&r.worst(1.0), [240, 150, 20]);
        path(&r.worst(-1.0), [240, 150, 20]);
        path(&r.mask(), [205, 35, 55]);
        Picture { w, h, rgba, zoom: 1.0, origin: [0.0; 2] }
    }
}

/// A round step for an axis from the middle to `top`.
pub fn tick(top: f64) -> f64 {
    let p = 10f64.powf((top / 2.0).log10().floor());
    [5.0, 2.0, 1.0].iter().map(|k| k * p).find(|s| top / s >= 2.0).unwrap_or(p)
}

impl Row {
    /// End of the voltage axis [V].
    pub fn top(&self) -> f64 {
        let peak: f64 = self.pulse.v.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        1.35 * self.level.max(peak).max(0.5e-3 * self.need.0)
    }
    /// What the receiver needs, as a shape that the eye must leave free: bits from the middle, volts.
    pub fn mask(&self) -> Vec<P2> {
        let (v, x, f) = (0.5e-3 * self.need.0, 0.5 * self.need.1, 0.5 * FLAT.min(self.need.1));
        vec![[-x, 0.0], [-f, v], [f, v], [x, 0.0], [f, -v], [-f, -v], [-x, 0.0]]
    }
    /// The edge of the eye of the worst pattern, with noise and jitter.
    pub fn worst(&self, sign: f64) -> Vec<P2> {
        let n = self.eye.inner.len() as f64;
        self.eye.inner.iter().enumerate().map(|(i, v)| [(i as f64 - (n / 2.0).floor()) / n, sign * v.max(0.0)]).collect()
    }
    /// All bits of a pattern of 127 laid over each other: colours with their cover, from a bit before the middle to one
    /// behind it.
    pub fn density(&self, w: usize, h: usize, dark: bool) -> Vec<u8> {
        let mut sum = vec![0f32; w * h];
        let top = self.top();
        let y = |v: f64| h as f64 / 2.0 * (1.0 - v / top) - 0.5;
        for t in self.pulse.traces(self.eye.at) {
            for x in 0..w {
                let at = |x: f64| {
                    let p = (x / w as f64 * (t.len() - 1) as f64).clamp(0.0, (t.len() - 1) as f64);
                    let k = (p as usize).min(t.len() - 2);
                    y(t[k] + (p - k as f64) * (t[k + 1] - t[k]))
                };
                let (a, b) = (at(x as f64), at(x as f64 + 1.0));
                let (lo, hi) = (a.min(b) - 0.8, a.max(b) + 0.8);
                // a steep line spreads its ink
                let ink = 1.0 / (hi - lo - 0.6).max(1.0).sqrt();
                for q in lo.ceil().max(0.0) as usize..=(hi.floor().max(0.0) as usize).min(h - 1) {
                    sum[q * w + x] += ink as f32;
                }
            }
        }
        let most = sum.iter().copied().fold(0.0, f32::max).max(1e-6);
        let ends = if dark { ([40.0, 90.0, 190.0], [170.0, 225.0, 255.0]) } else { ([130.0, 175.0, 235.0], [10.0, 50.0, 140.0]) };
        sum.iter().flat_map(|s| {
            let k = (1.0 + 30.0 * s / most).ln() / 31f32.ln();
            let c = |i: usize| (ends.0[i] + (ends.1[i] - ends.0[i]) * k) as u8;
            [c(0), c(1), c(2), (255.0 * (3.0 * k).min(1.0)) as u8]
        }).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// L. Simonovich, "A Practical Method of Modeling Differential Vias": 0.71 mm drills 1.5 mm apart through many planes
    /// with a hole of 1.35 by 1.85 mm around each, Dk 3.96. Odd mode 32.8 Ω, and signals as slow as in Dk 6.15.
    #[test]
    fn a_pair_of_vias_as_published() {
        let n = 12;
        let layer = |i: usize| if i == 0 { "F.Cu".to_string() } else if i == n - 1 { "B.Cu".into() } else { format!("In{i}.Cu") };
        let list: String = (0..n).map(|i| format!(r#"({i} "{}" signal)"#, layer(i))).collect();
        let stack: String = (0..n).map(|i| format!(r#"(layer "{}" (type "copper") (thickness 0.03)){}"#, layer(i), if i + 1 < n { r#"(layer "d" (type "core") (thickness 0.25) (epsilon_r 3.96) (loss_tangent 0.01))"# } else { "" })).collect();
        // an oval hole for each, joined to the edge of the plane by a slit
        let (x, y, r) = (0.7493, 0.254, 0.673);
        let oval = |cx: f64| {
            let at = |deg: f64| [cx + r * deg.to_radians().cos(), 10.0 + r * deg.to_radians().sin() + if (0.0..180.0).contains(&deg.rem_euclid(360.0)) { y } else { -y }];
            let all: String = (0..=36).map(|k| at(65.0 - 10.0 * k as f64)).map(|p| format!("(xy {:.5} {:.5})", p[0], p[1])).collect();
            format!("(xy {0:.5} 20) {all} (xy {0:.5} 20)", at(65.0)[0])
        };
        let planes: String = (1..n - 1).map(layer).map(|l| format!(r#"(zone (net_name "GND") (layer "{l}") (filled_polygon (layer "{l}") (pts (xy 0 0) (xy 20 0) (xy 20 20) {} {} (xy 0 20))))"#, oval(10.0 + x), oval(10.0 - x))).collect();
        let via = |x: f64, n: &str| format!(r#"(via (at {x} 10) (size 0.9) (drill 0.711) (layers "F.Cu" "B.Cu") (net_name "{n}")) (segment (start {x} 10) (end {x} 2) (width 0.2) (layer "F.Cu") (net_name "{n}"))"#);
        let text = format!(r#"(kicad_pcb (version 20240108) (generator "test") (general (thickness 3.11)) (layers {list} (44 "Edge.Cuts" user)) (setup (stackup {stack})) (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (width 0.1)) {planes} {} {})"#, via(10.0 - 0.7493, "/A_P"), via(10.0 + 0.7493, "/A_N"));
        let file = std::env::temp_dir().join(format!("simcraft-via-{}.kicad_pcb", std::process::id()));
        std::fs::write(&file, text).unwrap();
        let b = BoardNets::load(&file.to_string_lossy()).unwrap();
        std::fs::remove_file(&file).unwrap();
        let mut all = Cuts::lay(&b, None).unwrap();
        all.cut(Progress::noop()).unwrap();
        let (ways, partner) = (Ways::new(&b, &all), all.partners());
        let maker = Maker { ways: &ways, cuts: &all, partner: &partner, lines: HashMap::new(), on: HashMap::new(), tan: all.stack.tan.clone(), guards: HashSet::new() };
        let Part::Run(_, line, _) = maker.barrel([10.0 - 0.7493, 10.0], 0.711, 5, 0.28, &[[10.0 + 0.7493, 10.0]]) else { panic!() };
        let (z, dk) = (line.z(), line.l * line.c / (MU0 * EPS0));
        println!("odd mode {z:.1} Ω, published 32.8; as slow as in Dk {dk:.2}, published 6.15");
        assert!((z / 32.8 - 1.0).abs() < 0.08 && (dk / 6.15 - 1.0).abs() < 0.15, "{z} {dk}");
    }
}
