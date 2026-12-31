//! Signal check of a whole board: the impedance of every track and the crosstalk between neighbours, without ports.
//!
//! * Every track that is no ground or supply is cut across at short distances. The copper in the cut (ground and supply
//!   fills, the tracks beside, above and below) makes a cross-section that `section` solves; equal cuts are solved once.
//! * Two tracks named as a pair that run side by side are a differential pair.
//! * Crosstalk is that of weakly coupled lines with matched ends: the backward part grows with the length until the run is
//!   half as long as the edge, the forward part is the difference of electric and magnetic coupling times the length.
//! * What a net wants, how fast its edges are and how far it swings is estimated (`kinds`) unless given.

use super::copper::BoardNets;
use super::cut::{Cut, Key, Piece, Stack, State, Wiring};
use super::kinds::{self, Classes, Kind};
use super::power::{Picture, Spot, control, disc, is_ground, letters, named, round_up, switches};
use super::section::Lines;
use super::*;
use crate::fem::Progress;
use crate::render::{band_color, draw_legend, draw_text};
use crate::results::float;
use rayon::prelude::*;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, PoisonError};

/// Cells across the smallest measure of a track, at its edges.
pub(super) const FINE: f64 = 12.0;
/// Distance between cuts [mm], and the most cuts on a board.
const STEP: f64 = 0.5;
const MOST: f64 = 60_000.0;
/// Nets in the answer; the window shows all.
const LISTED: usize = 40;
const LONGER: f64 = 1100.0;

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Own {
    #[serde(default)]
    pub target_ohm: Option<f64>,
    #[serde(default)]
    pub rise_ns: Option<f64>,
    #[serde(default)]
    pub volts: Option<f64>,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ask {
    /// What is known better than the estimate, by net.
    #[serde(default)]
    pub nets: BTreeMap<String, Own>,
    /// Edge of ordinary logic.
    #[serde(default = "logic")]
    pub rise_ns: f64,
    #[serde(default = "ten")]
    pub max_noise_percent: f64,
    #[serde(default = "ten")]
    pub tolerance_percent: f64,
    /// Insulation under the outer layers [mm], in place of the file's.
    #[serde(default)]
    pub outer_gap_mm: Option<f64>,
}
fn logic() -> f64 {
    kinds::LOGIC
}
fn ten() -> f64 {
    10.0
}
impl Default for Ask {
    fn default() -> Self {
        Ask { nets: BTreeMap::new(), rise_ns: logic(), max_noise_percent: ten(), tolerance_percent: ten(), outer_gap_mm: None }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Show {
    Impedance,
    Crosstalk,
}
impl Show {
    pub fn parse(s: &str) -> Option<Show> {
        Some(match s {
            "impedance" => Show::Impedance,
            "crosstalk" => Show::Crosstalk,
            _ => return None,
        })
    }
    pub fn unit(self) -> &'static str {
        ["Ω", "%"][self as usize]
    }
}

/// A piece of track on the map.
#[derive(Debug, Clone)]
pub struct Stretch {
    pub net: usize,
    pub layer: usize,
    pub a: P2,
    pub b: P2,
    pub w: f64,
    /// Impedance of the track alone, and with its partner [Ω]; NaN: no way back near, or in a fill.
    pub z: f64,
    pub zdiff: Option<f64>,
}

/// One signal, or two that are a pair.
#[derive(Debug, Clone)]
pub struct Row {
    pub name: String,
    pub partner: Option<String>,
    pub what: String,
    /// Length of the tracks [mm] and their delay [ps].
    pub length: f64,
    pub delay: f64,
    /// Impedance: usual, lowest and highest over nearly all of the length [Ω]; of a pair between its tracks.
    pub z: Option<[f64; 3]>,
    pub target: Option<f64>,
    /// Net class that asks for it.
    pub class: Option<String>,
    pub off_target: bool,
    pub rise: f64,
    pub volts: f64,
    /// Given by the user: impedance, edge, swing.
    pub given: [bool; 3],
    /// Where the swing comes from.
    pub swing_from: String,
    /// Peak of the noise that all neighbours together make [% of the swing], and the strongest of them.
    pub noise: f64,
    pub from: Vec<(String, f64)>,
    /// Longer than its edge can hide.
    pub long: bool,
}

pub struct Signals {
    pub answer: Value,
    pub path: String,
    pub layers: Vec<String>,
    pub size: P2,
    pub spots: Vec<Spot>,
    pub rows: Vec<Row>,
    /// Rows, the most telling first.
    pub order: Vec<usize>,
    pub stretches: Vec<Stretch>,
    /// Row of each net, if it is a signal.
    row_of: Vec<Option<usize>>,
    names: Vec<String>,
    w: usize,
    h: usize,
    res: f64,
    inside: Vec<bool>,
    metal: Vec<Vec<bool>>,
    scales: [(f64, f64); 2],
}

pub fn check(path: &str, ask: &Ask, prog: Progress) -> Result<Signals> {
    prog.report(0.0, "reading the board")?;
    check_on(&BoardNets::load(path)?, ask, prog)
}

/// Inductance that no line with a way back in reach has [H/m].
const NO_GROUND: f64 = 1e-5;

/// A cut that stands for a length of track.
pub(super) struct Sample {
    pub piece: usize,
    pub from: f64,
    pub to: f64,
    pub cut: Cut,
}

/// Every signal track of a board, cut across, with the fields in the cuts.
pub(super) struct Cuts {
    pub stack: Stack,
    pub wiring: Wiring,
    pub samples: Vec<Sample>,
    /// Samples of each net.
    pub of_net: Vec<Vec<usize>>,
    solved: Arc<HashMap<Key, Lines>>,
    /// Squares of skin per metre of the lines in a cut, where losses were asked for.
    pub skins: HashMap<Key, Vec<Vec<f64>>>,
    /// Length of all signal tracks, and the distance between cuts [mm].
    total: f64,
    step: f64,
}
/// The fields that were solved last, for the stack-up they belong to: the emissions check needs the same cuts as the signal
/// check, and so does a second look with other edges.
static LAST: Mutex<Option<(Vec<u64>, Arc<HashMap<Key, Lines>>)>> = Mutex::new(None);
/// All of a stack-up that a field depends on.
fn mark(s: &Stack) -> Vec<u64> {
    let gaps = s.gaps.iter().flat_map(|g| [g.0, g.1]);
    [s.gaps.len() as f64].into_iter().chain(gaps).chain(s.copper.iter().copied()).chain([s.mask.0, s.mask.1]).map(f64::to_bits).collect()
}

/// What a net is taken for: kind, swing and where that comes from, and which of impedance, edge and swing were given.
pub(super) type Taken = (Kind, f64, String, [bool; 3]);

impl Cuts {
    /// Nothing cut yet.
    pub fn lay(b: &BoardNets, outer_gap: Option<f64>) -> Result<Cuts> {
        if outer_gap.is_some_and(|g| !(g.is_finite() && g > 0.0)) {
            bail!("outer_gap_mm must be more than 0");
        }
        if outer_gap.is_some_and(|g| g * if b.board.layers.len() > 2 { 2.0 } else { 1.0 } >= b.board.thickness) {
            bail!("outer_gap_mm does not fit into a board of {} mm", b.board.thickness);
        }
        // ground and supplies: a way back for every signal
        let supply = supplies(b);
        let wiring = Wiring::new(b, |n| is_ground(n) || supply(n));
        Ok(Cuts { stack: Stack::read(b, outer_gap), of_net: vec![vec![]; wiring.names.len()], wiring, samples: vec![], solved: Arc::default(), skins: HashMap::new(), total: 0.0, step: STEP })
    }
    /// The number of a net that the user names.
    pub fn net(&self, n: &str) -> Result<usize> {
        let names = &self.wiring.names;
        let i = names.iter().position(|x| x == n).or_else(|| names.iter().position(|x| x.eq_ignore_ascii_case(n))).ok_or_else(|| anyhow!("no net '{n}' with tracks on this board (see pcb_nets)"))?;
        if self.wiring.quiet[i] {
            bail!("'{n}' is a ground or supply, not a signal");
        }
        Ok(i)
    }
    /// Cut all signal tracks and solve the fields, once for each different cut.
    pub fn solve(&mut self, prog: Progress) -> Result<()> {
        self.cut(prog)?;
        self.fields(prog, None)
    }
    /// Cut all signal tracks: who runs beside whom.
    pub fn cut(&mut self, prog: Progress) -> Result<()> {
        let Cuts { stack, wiring, .. } = &*self;
        let signal: Vec<usize> = (0..wiring.pieces.len()).filter(|&i| !wiring.quiet[wiring.pieces[i].net]).collect();
        if signal.is_empty() {
            bail!("this board has no signal tracks");
        }
        prog.report(0.05, "cutting through the tracks")?;
        let total: f64 = signal.iter().map(|i| wiring.pieces[*i].length()).sum();
        let step = STEP.max(total / MOST);
        let mut samples: Vec<Sample> = Vec::new();
        for part in signal.chunks(2048) {
            prog.report(0.05 + 0.25 * samples.len() as f64 / (total / step + signal.len() as f64), "cutting through the tracks")?;
            samples.extend(part.par_iter().flat_map_iter(|&i| {
                let p: &Piece = &wiring.pieces[i];
                let n = (p.length() / step).ceil().max(1.0) as usize;
                (0..n).map(move |k| Sample { piece: i, from: k as f64 / n as f64, to: (k + 1) as f64 / n as f64, cut: wiring.cut(p, (k as f64 + 0.5) / n as f64, stack) })
            }).collect::<Vec<_>>());
        }
        let mut of_net: Vec<Vec<usize>> = vec![vec![]; wiring.names.len()];
        for (i, s) in samples.iter().enumerate() {
            of_net[wiring.pieces[s.piece].net].push(i);
        }
        (self.samples, self.of_net, self.total, self.step) = (samples, of_net, total, step);
        Ok(())
    }
    /// The fields in the cuts, once for each different one; with `only`, those of some nets, and what their skin costs.
    pub fn fields(&mut self, prog: Progress, only: Option<&[usize]>) -> Result<()> {
        let Cuts { stack, samples, of_net, .. } = &*self;
        let asked: Vec<usize> = only.map_or_else(|| (0..samples.len()).collect(), |nets| nets.iter().flat_map(|n| &of_net[*n]).copied().collect());
        let mut keys: Vec<&Key> = asked.iter().map(|i| &samples[*i]).filter(|s| s.cut.state == State::Line).map(|s| &s.cut.key).collect();
        keys.sort_unstable();
        keys.dedup();
        let stamp = mark(stack);
        let last = LAST.lock().unwrap_or_else(PoisonError::into_inner).clone().filter(|l| only.is_none() && l.0 == stamp).map(|l| l.1);
        let mut solved: HashMap<Key, Lines> = keys.iter().filter_map(|k| Some(((*k).clone(), last.as_ref()?.get(*k)?.clone()))).collect();
        keys.retain(|k| !solved.contains_key(k));
        let ready = solved.len();
        let mut skins: HashMap<Key, Vec<Vec<f64>>> = HashMap::new();
        for part in keys.chunks(256) {
            prog.report(0.3 + 0.6 * (solved.len() - ready) as f64 / keys.len() as f64, &format!("fields in {} of {} cross-sections", solved.len(), ready + keys.len()))?;
            let done: Vec<(Lines, Vec<Vec<f64>>)> = part.par_iter().map(|k| if only.is_some() { k.section(stack).solve_lossy(FINE) } else { (k.section(stack).solve(FINE), vec![]) }).collect();
            for (k, (l, m)) in part.iter().zip(done) {
                if only.is_some() {
                    skins.insert((*k).clone(), m);
                }
                solved.insert((*k).clone(), l);
            }
        }
        // ground that is thinner than the grid is no way back
        for i in asked {
            let s = &mut self.samples[i];
            if s.cut.state == State::Line && !solved.get(&s.cut.key).is_some_and(|l| l.l[0][0] < NO_GROUND) {
                s.cut.state = State::Alone;
            }
        }
        let solved = Arc::new(solved);
        if only.is_none() {
            *LAST.lock().unwrap_or_else(PoisonError::into_inner) = Some((stamp, solved.clone()));
        }
        (self.solved, self.skins) = (solved, skins);
        Ok(())
    }
    pub fn field(&self, s: &Sample) -> Option<&Lines> {
        if s.cut.state == State::Line { self.solved.get(&s.cut.key) } else { None }
    }
    /// Length that a sample stands for [mm].
    pub fn long(&self, s: &Sample) -> f64 {
        (s.to - s.from) * self.wiring.pieces[s.piece].length()
    }
    /// The other half of each net: named as such and side by side over a good part of the length.
    pub fn partners(&self) -> Vec<Option<usize>> {
        let (names, of_net) = (&self.wiring.names, &self.of_net);
        let index: HashMap<&str, usize> = names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
        let mut partner: Vec<Option<usize>> = vec![None; names.len()];
        for i in (0..names.len()).filter(|i| !of_net[*i].is_empty()) {
            for q in kinds::partners(&names[i]).iter().filter_map(|n| index.get(n.as_str()).copied()) {
                let own = || of_net[i].iter().map(|s| &self.samples[*s]);
                let beside: f64 = own().filter(|s| s.cut.nets.contains(&q)).map(|s| self.long(s)).sum();
                if partner[q].is_none() && beside > 0.3 * own().map(|s| self.long(s)).sum::<f64>() {
                    (partner[i], partner[q]) = (Some(q), Some(i));
                    break;
                }
            }
        }
        partner
    }
    /// The half that a pair is named after: the positive one. A net alone is its own.
    pub fn first(&self, partner: &[Option<usize>], i: usize) -> usize {
        match partner[i] {
            Some(q) if !kinds::partners(&self.wiring.names[i]).contains(&self.wiring.names[q]) => q,
            _ => i,
        }
    }
    /// What each net is taken for, and the net class that asks for its impedance. `rise`: edge of ordinary logic [ns].
    pub fn kinds(&self, b: &BoardNets, partner: &[Option<usize>], own: &HashMap<usize, Own>, rise: f64) -> Vec<Option<(Taken, Option<String>)>> {
        let names = &self.wiring.names;
        let swings = kinds::swings(b);
        let classes = Classes::beside(&b.board.path);
        (0..names.len())
            .map(|i| {
                if self.of_net[i].is_empty() {
                    return None;
                }
                let mut class = None;
                let mut k = if partner[i].is_some() { kinds::pair(&names[self.first(partner, i)]) } else { kinds::single(&names[i]) };
                if k.rise == kinds::LOGIC {
                    k.rise = rise;
                }
                if let Some((c, z)) = classes.target(&names[i], partner[i].is_some()) {
                    (k.target, k.sure, class) = (Some(z), true, Some(c));
                }
                let known = own.get(&i).or_else(|| own.get(&partner[i]?));
                let given = known.map_or([false; 3], |o| [o.target_ohm.is_some(), o.rise_ns.is_some(), o.volts.is_some()]);
                let (volts, from) = match (known.and_then(|o| o.volts), k.volts, swings.get(&names[i])) {
                    (Some(v), ..) => (v, "given".to_string()),
                    (_, Some(v), _) => (v, format!("usual for {}", k.what)),
                    (_, _, Some((v, chip))) => (*v, format!("supply of {chip}")),
                    _ => (3.3, "taken as 3.3 V logic".to_string()),
                };
                if let Some(o) = known {
                    k.target = o.target_ohm.or(k.target);
                    k.rise = o.rise_ns.unwrap_or(k.rise);
                }
                Some(((k, volts, from, given), class))
            })
            .collect()
    }
}

/// Coupling of one track to another over the board.
#[derive(Default, Clone)]
struct Run {
    /// Backward coefficient, delay [ps] and length [mm] of each stretch side by side.
    back: Vec<(f64, f64, f64)>,
    /// Forward coefficient times delay [ps].
    ahead: f64,
    /// Strongest stretch: coefficient times delay, sample.
    worst: (f64, usize),
}
impl Run {
    /// Peaks of the backward and forward noise for an edge of `rise` ps, as shares of the swing.
    fn peaks(&self, rise: f64) -> (f64, f64) {
        // the edge covers a run half as long as itself: at worst the strongest stretches
        let mut left = rise;
        let mut near = 0.0;
        for (k, d, _) in &self.back {
            let t = (2.0 * d).min(left);
            near += k * t / rise;
            left -= t;
            if left <= 0.0 {
                break;
            }
        }
        (near, (self.ahead / rise).clamp(-0.5, 0.5))
    }
}

/// The coupling between all signals that run side by side.
pub(super) struct Neighbours {
    runs: HashMap<(usize, usize), Run>,
    around: Vec<Vec<usize>>,
}
impl Cuts {
    pub fn neighbours(&self) -> Neighbours {
        let mut runs: HashMap<(usize, usize), Run> = HashMap::new();
        for (n, s) in self.samples.iter().enumerate() {
            let Some(l) = self.field(s) else { continue };
            let d = l.delay(0) * self.long(s) * 1e-3 * 1e12;
            for j in 1..s.cut.nets.len() {
                let (kb, kf) = l.coupling(0, j);
                let r = runs.entry((s.cut.nets[0], s.cut.nets[j])).or_default();
                r.back.push((kb, d, self.long(s)));
                r.ahead += kf * d;
                if kb * d > r.worst.0 {
                    r.worst = (kb * d, n);
                }
            }
        }
        runs.values_mut().for_each(|r| r.back.sort_by(|a, b| b.0.total_cmp(&a.0)));
        let mut around: Vec<Vec<usize>> = vec![vec![]; self.wiring.names.len()];
        for &(i, j) in runs.keys() {
            around[i].push(j);
        }
        Neighbours { runs, around }
    }
}
impl Neighbours {
    /// Noise that each neighbour makes on a net or a pair [% of `volts`], the strongest first, and how long an edge of it
    /// makes noise [ps].
    pub fn noise(&self, both: &[usize], volts: f64, kind: &[Option<Taken>], partner: &[Option<usize>], first: &dyn Fn(usize) -> usize) -> Vec<(f64, usize, f64)> {
        let mut makers: Vec<usize> = both.iter().flat_map(|n| &self.around[*n]).map(|j| first(*j)).filter(|j| *j != both[0]).collect();
        makers.sort_unstable();
        makers.dedup();
        let mut from: Vec<(f64, usize, f64)> = makers
            .into_iter()
            .filter_map(|j| {
                let (kj, vj, ..) = kind[j].as_ref()?;
                let (mut near, mut far, mut long) = (0.0, 0.0, 0.0f64);
                for (a, &x) in both.iter().enumerate() {
                    for (c, y) in [Some(j), partner[j]].into_iter().flatten().enumerate() {
                        if let Some(r) = self.runs.get(&(x, y)) {
                            let (n, f) = r.peaks(kj.rise * 1e3);
                            let sign = if (a + c) % 2 == 0 { 1.0 } else { -1.0 };
                            near += sign * n;
                            far += sign * f;
                            long = long.max(2.0 * r.back.iter().map(|b| b.1).sum::<f64>());
                        }
                    }
                }
                Some((100.0 * (near.abs().max(far.abs())) * vj / volts, j, long + kj.rise * 1e3))
            })
            .collect();
        from.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        from
    }
}

/// Tells nets that hold still: those with a poured area of 1 cm² or more or a part's power output, and those named as
/// supplies. A voltage at the end of a name can also be a signal's level ("SCL_1V8"): then a capacitor to ground or a
/// power pin decides.
pub(super) fn supplies(b: &BoardNets) -> impl Fn(&str) -> bool + '_ {
    let mut area: HashMap<String, f64> = HashMap::new();
    for z in b.root.all("zone") {
        let Some(n) = super::dc::net_name(z, &b.table) else { continue };
        for f in z.all("filled_polygon") {
            let p: Vec<P2> = f.get("pts").map(|p| p.all("xy").filter_map(|q| Some([q.num(1)?, q.num(2)?])).collect()).unwrap_or_default();
            let twice: f64 = (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).map(|(a, c)| a[0] * c[1] - a[1] * c[0]).sum();
            *area.entry(n.clone()).or_default() += 0.5 * twice.abs();
        }
    }
    let earthed: HashSet<&str> = b.pads.iter().filter(|p| p.net.as_deref().is_some_and(is_ground)).map(|p| p.reference.as_str()).collect();
    let mut fed: HashSet<&str> = HashSet::new();
    let mut out: HashSet<&str> = HashSet::new();
    for p in &b.pads {
        let Some(n) = p.net.as_deref() else { continue };
        if p.kind.starts_with("power_") || letters(&p.reference) == "C" && earthed.contains(p.reference.as_str()) {
            fed.insert(n);
        }
        if p.kind.starts_with("power_out") {
            out.insert(n);
        }
    }
    move |n| {
        if switches(n) || control(n) {
            return false;
        }
        let last = n.rsplit('/').next().unwrap_or(n).to_uppercase();
        let first = last.trim_start_matches(['P', 'V']).starts_with(|c: char| c.is_ascii_digit());
        let word = || (!n.starts_with("Net-(") || fed.contains(n)) && last.split(|c: char| !c.is_ascii_alphanumeric()).any(|w| SUPPLY.contains(&w.trim_end_matches(|c: char| c.is_ascii_digit())));
        area.get(n).is_some_and(|a| *a >= 100.0) || out.contains(n) || last.starts_with('+') || word() || named(n) && (fed.contains(n) || first)
    }
}
const SUPPLY: [&str; 16] = ["VIN", "VOUT", "VCC", "VDD", "VBAT", "VBUS", "VSYS", "AVDD", "DVDD", "AVCC", "DVCC", "VDDA", "VDDIO", "VCCIO", "VCORE", "VPP"];

/// Value below which `share` of the length lies.
fn quantile(sorted: &[(f64, f64)], share: f64) -> f64 {
    let all: f64 = sorted.iter().map(|x| x.1).sum();
    let mut sum = 0.0;
    for (v, l) in sorted {
        sum += l;
        if sum >= share * all {
            return *v;
        }
    }
    sorted.last().map_or(f64::NAN, |x| x.0)
}

fn check_on(b: &BoardNets, ask: &Ask, prog: Progress) -> Result<Signals> {
    let board = &b.board;
    for (v, what) in [(ask.rise_ns, "rise_ns"), (ask.max_noise_percent, "max_noise_percent"), (ask.tolerance_percent, "tolerance_percent")] {
        if !(v.is_finite() && v > 0.0) {
            bail!("{what} must be more than 0");
        }
    }
    let mut all = Cuts::lay(b, ask.outer_gap_mm)?;
    let mut warnings: Vec<String> = board.warnings.iter().cloned().chain(all.stack.notes.iter().cloned()).collect();
    let mut own: HashMap<usize, Own> = HashMap::new();
    for (n, o) in &ask.nets {
        let i = all.net(n)?;
        if [o.target_ohm, o.rise_ns, o.volts].into_iter().flatten().any(|v| !(v.is_finite() && v > 0.0)) {
            bail!("target_ohm, rise_ns and volts of '{n}' must be more than 0");
        }
        own.insert(i, o.clone());
    }
    all.solve(prog)?;
    prog.report(0.9, "impedance and crosstalk")?;
    let Cuts { stack, wiring, samples, of_net, solved, total, step, .. } = &all;
    let (total, step, names, nn) = (*total, *step, &wiring.names, wiring.names.len());
    let cuts = samples.iter().filter(|s| s.cut.state == State::Line).count();
    let field = |s: &Sample| all.field(s);
    let long = |s: &Sample| all.long(s);
    let ps = |s: &Sample, l: &Lines| l.delay(0) * long(s) * 1e-3 * 1e12;
    let partner = all.partners();
    let first = |i: usize| all.first(&partner, i);
    let (kind, class): (Vec<Option<Taken>>, Vec<Option<String>>) = all.kinds(b, &partner, &own, ask.rise_ns).into_iter().map(|k| k.map_or((None, None), |k| (Some(k.0), k.1))).unzip();

    // ---- coupling, net by net
    let near_by = all.neighbours();
    let runs = &near_by.runs;

    // ---- row by row
    let mut rows: Vec<Row> = Vec::new();
    let mut heads: Vec<usize> = Vec::new();
    let mut row_of: Vec<Option<usize>> = vec![None; nn];
    let mut spots: Vec<(f64, Spot, Option<Remedy>)> = Vec::new();
    let tol = ask.tolerance_percent / 100.0;
    let middle = |n: usize| wiring.pieces[samples[n].piece].at(0.5 * (samples[n].from + samples[n].to));
    let mm_near = |n: usize| -> String { let p = &wiring.pieces[samples[n].piece]; board.layers[p.layer].0.trim_end_matches(".Cu").to_string() };
    for i in (0..nn).filter(|i| kind[*i].is_some() && first(*i) == *i) {
        let (k, volts, swing_from, given) = kind[i].clone().unwrap_or_else(|| unreachable!());
        let both: Vec<usize> = [Some(i), partner[i]].into_iter().flatten().collect();
        let title = match partner[i] {
            Some(q) => format!("{} and {}", names[i], names[q]),
            None => names[i].clone(),
        };
        let rise = k.rise * 1e3;
        // impedance: of a pair where its tracks run together
        let mut z: Vec<(f64, f64, usize)> = Vec::new();
        let (mut length, mut delay, mut alone, mut alone_ps) = (0.0, vec![0.0; both.len()], 0.0, 0.0);
        let mut lonely = 0;
        for (m, &net) in both.iter().enumerate() {
            for &n in &of_net[net] {
                let s = &samples[n];
                length += long(s);
                let Some(l) = field(s) else {
                    // some 6 ps/mm in laminate
                    delay[m] += 6.0 * long(s);
                    if s.cut.state == State::Alone {
                        (alone, alone_ps, lonely) = (alone + long(s), alone_ps + 6.0 * long(s), n);
                    }
                    continue;
                };
                delay[m] += ps(s, l);
                match partner[net] {
                    Some(q) => {
                        if let Some(j) = s.cut.nets.iter().position(|x| *x == q) {
                            z.push((l.zdiff(0, j), long(s), n));
                        }
                    }
                    None => z.push((l.z0(0), long(s), n)),
                }
            }
        }
        z.sort_by(|a, b| a.0.total_cmp(&b.0));
        let lengths: Vec<(f64, f64)> = z.iter().map(|x| (x.0, x.1)).collect();
        let usual = (!z.is_empty()).then(|| [0.5, 0.05, 0.95].map(|q| quantile(&lengths, q)));
        let slowest = delay.iter().copied().fold(0.0, f64::max);
        // what lies wrong matters as far as the edge is short enough to see it
        let seen = |bad: &dyn Fn(f64) -> bool, to: f64| -> (f64, f64, Option<usize>) {
            let part: Vec<&(f64, f64, usize)> = z.iter().filter(|x| bad(x.0)).collect();
            let len: f64 = part.iter().map(|x| x.1).sum::<f64>() / both.len() as f64;
            let mean = part.iter().map(|x| ((x.0 - to) / (x.0 + to)).abs() * x.1).sum::<f64>() / part.iter().map(|x| x.1).sum::<f64>().max(1e-12);
            let time = 2.0 * len * slowest / (length / both.len() as f64).max(1e-9);
            (mean * (time / rise).min(1.0), len, part.iter().max_by(|p, q| p.1.total_cmp(&q.1)).map(|x| x.2))
        };
        let is_long = 2.0 * slowest > rise;
        let mut off_target = false;
        if let (Some(t), Some(u)) = (k.target, usual) {
            let (echo, len, at) = seen(&|x| (x / t - 1.0).abs() > tol, t);
            if let Some(at) = at.filter(|_| echo > tol / 2.0) {
                off_target = true;
                // the cut that is most like the usual one
                let typical = z.iter().filter(|x| (x.0 / t - 1.0).abs() > tol).min_by(|p, q| (p.0 - u[0]).abs().total_cmp(&(q.0 - u[0]).abs())).map_or(at, |x| x.2);
                let s = &samples[typical];
                let w = wiring.pieces[s.piece].w;
                let value = field(s).map_or(u[0], |l| match partner[s.cut.nets[0]].and_then(|q| s.cut.nets.iter().position(|x| *x == q)) {
                    Some(j) => l.zdiff(0, j),
                    None => l.z0(0),
                });
                let mate = partner[s.cut.nets[0]].and_then(|q| s.cut.nets.iter().position(|x| *x == q)).map(|j| j + 1);
                let remedy = (mate.is_some() == partner[i].is_some()).then(|| Remedy::Width { key: s.cut.key.clone(), mate, target: t, now: w });
                let guess = if given[0] { String::new() } else if let Some(c) = &class[i] { format!(" of its net class {c}") } else { format!(", taking it for {}", k.what) };
                spots.push((echo / (tol / 2.0), Spot { at: middle(typical), layer: Some(wiring.pieces[s.piece].layer), text: format!("{title}: {value:.0} Ω on {} over {len:.0} mm instead of {t:.0} Ω{guess}", mm_near(typical)), hot: echo > 0.75 * tol && (given[0] || k.sure), grade: echo / (tol / 2.0), sure: given[0] || k.sure }, remedy));
            }
        } else if let (Some(u), true) = (usual, is_long && partner[i].is_none()) {
            // without a target, only a change on the way counts
            let (echo, len, at) = seen(&|x| (x / u[0] - 1.0).abs() > 0.3, u[0]);
            if let Some(at) = at.filter(|_| echo > 0.1) {
                let there = z.iter().find(|x| x.2 == at).map_or(0.0, |x| x.0);
                spots.push((echo / 0.1, Spot { at: middle(at), layer: Some(wiring.pieces[samples[at].piece].layer), text: format!("{title}: impedance changes from {:.0} to {there:.0} Ω over {len:.0} mm; look for a gap or a change of the ground beside, above or below it", u[0]), hot: false, grade: echo / 0.1, sure: given[1] || k.sure }, None));
            }
        }
        if 2.0 * alone_ps > 0.5 * rise * both.len() as f64 {
            spots.push((2.0 * alone_ps / rise, Spot { at: middle(lonely), layer: Some(wiring.pieces[samples[lonely].piece].layer), text: format!("{title}: {alone:.0} mm run without any ground or supply copper within 12 mm; its return current has to take a detour, which radiates"), hot: false, grade: 2.0 * alone_ps / (0.5 * rise * both.len() as f64), sure: given[1] || k.sure }, None));
        }
        // noise from each neighbour, a pair counting as one; what reaches both tracks of a pair alike cancels
        let from = near_by.noise(&both, volts, &kind, &partner, &first);
        // weak coupling added up: beyond the whole swing the sum says no more than that
        let noise: f64 = from.iter().map(|x| x.0).sum::<f64>().clamp(0.0, 100.0);
        if let (true, Some(&(most, j, _))) = (noise > ask.max_noise_percent, from.first()) {
            let near: Vec<(&Run, usize)> = both.iter().flat_map(|x| [Some(j), partner[j]].into_iter().flatten().filter_map(|y| Some((runs.get(&(*x, y))?, y)))).collect();
            if let Some((r, y)) = near.iter().max_by(|p, q| p.0.worst.0.total_cmp(&q.0.worst.0)) {
                let s = &samples[r.worst.1];
                let mm: f64 = r.back.iter().map(|x| x.2).sum();
                let gap = s.cut.gap(*y);
                let others = if from.len() > 1 && most < 0.9 * noise { format!(", {:.0} % from all neighbours at once", noise) } else { String::new() };
                let place = match gap {
                    Some(g) if g.0 == s.cut.key.own => format!("{:.2} mm beside it", g.1),
                    Some(g) => format!("on {}", board.layers[g.0].0.trim_end_matches(".Cu")),
                    None => "beside it".into(),
                };
                let remedy = gap.filter(|g| g.0 == s.cut.key.own).and_then(|g| {
                    let line = s.cut.nets.iter().position(|x| x == y)? + 1;
                    Some(Remedy::Gap { key: s.cut.key.clone(), line, share: 0.98 * ask.max_noise_percent / noise, now: g.1 })
                });
                spots.push((noise / ask.max_noise_percent, Spot { at: middle(r.worst.1), layer: Some(s.cut.key.own), text: format!("{title}: noise of {most:.0} % of its swing from {}, {mm:.0} mm long {place}{others}", names[*y]), hot: noise > 1.5 * ask.max_noise_percent && k.rise < 10.0, grade: noise / ask.max_noise_percent, sure: given[1] || k.sure }, remedy));
            }
        }
        both.iter().for_each(|n| row_of[*n] = Some(rows.len()));
        heads.push(i);
        rows.push(Row {
            name: names[i].clone(),
            partner: partner[i].map(|q| names[q].clone()),
            what: k.what.to_string(),
            length: length / both.len() as f64,
            delay: slowest,
            z: usual,
            target: k.target,
            class: class[i].clone().filter(|_| !given[0]),
            off_target,
            rise: k.rise,
            volts,
            given,
            swing_from,
            noise,
            from: from.iter().take(4).filter(|x| x.0 >= 0.1).map(|x| (names[x.1].clone(), x.0)).collect(),
            long: is_long,
        });
    }
    spots.sort_by(|a, b| b.1.hot.cmp(&a.1.hot).then(b.0.total_cmp(&a.0)));
    let more = spots.len().saturating_sub(LISTED);
    spots.truncate(LISTED);
    if more > 0 {
        warnings.push(format!("{more} weaker spots are not listed"));
    }
    prog.report(0.92, "looking for widths and distances that would do")?;
    let spots: Vec<Spot> = spots
        .into_par_iter()
        .map(|(_, mut s, remedy)| {
            if let Some(t) = remedy.and_then(|r| r.text(stack)) {
                s.text.push_str("; ");
                s.text.push_str(&t);
            }
            s
        })
        .collect();

    // ---- the map's pieces: neighbours with nearly the same value are one
    let mut stretches: Vec<Stretch> = Vec::new();
    let mut last = usize::MAX;
    for s in samples {
        let p = &wiring.pieces[s.piece];
        let l = field(s);
        let z = l.map_or(f64::NAN, |l| l.z0(0));
        let zdiff = l.and_then(|l| Some(l.zdiff(0, s.cut.nets.iter().position(|x| Some(*x) == partner[p.net])?)));
        if last == s.piece
            && let Some(q) = stretches.last_mut()
            && (q.z.is_nan() && z.is_nan() || (q.z / z - 1.0).abs() < 0.005)
            && q.zdiff.is_some() == zdiff.is_some()
        {
            q.b = p.at(s.to);
            continue;
        }
        last = s.piece;
        stretches.push(Stretch { net: p.net, layer: p.layer, a: p.at(s.from), b: p.at(s.to), w: p.w, z, zdiff });
    }
    let mut zs: Vec<(f64, f64)> = samples.iter().filter_map(|s| Some((field(s)?.z0(0), long(s)))).collect();
    zs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let ends = if zs.is_empty() { (0.0, 100.0) } else { ((quantile(&zs, 0.02) / 10.0).floor() * 10.0, (quantile(&zs, 0.98) / 10.0).ceil() * 10.0) };
    let ends = (ends.0, ends.1.max(ends.0 + 20.0));

    // ---- answer
    let off = rows.iter().filter(|r| r.off_target).count();
    let judged = rows.iter().filter(|r| r.target.is_some()).count();
    let noisy = rows.iter().filter(|r| r.noise > ask.max_noise_percent).count();
    let loudest = rows.iter().map(|r| r.noise).fold(0.0, f64::max);
    let mut order: Vec<usize> = (0..rows.len()).collect();
    let weight = |r: &Row| (own.keys().any(|n| names[*n] == r.name || Some(&names[*n]) == r.partner.as_ref()), r.off_target, r.noise > ask.max_noise_percent, r.target.is_some());
    order.sort_by(|p, q| weight(&rows[*q]).cmp(&weight(&rows[*p])).then(rows[*q].noise.total_cmp(&rows[*p].noise)));
    let two = |p: P2| p.map(|v| float((v * 1e3).round() / 1e3));
    let list: Vec<Value> = order.iter().take(LISTED.max(own.len())).map(|r| {
        let r = &rows[*r];
        let mut v = json!({
            "net": r.name, "what": r.what, "length_mm": float(r.length), "delay_ps": float(r.delay.round()), "rise_ns": r.rise, "volts": r.volts, "swing_from": r.swing_from,
            "estimated": (["target_ohm", "rise_ns", "volts"]).iter().zip([r.given[0] || r.class.is_some(), r.given[1], r.given[2]]).filter(|x| !x.1).map(|x| x.0).collect::<Vec<_>>(),
            "crosstalk_percent": float((r.noise * 100.0).round() / 100.0), "crosstalk_from": r.from.iter().map(|f| json!({"net": f.0, "percent": float((f.1 * 100.0).round() / 100.0)})).collect::<Vec<_>>(),
            "long_for_its_edge": r.long,
        });
        if let Some(q) = &r.partner {
            v["pair_with"] = json!(q);
        }
        if let Some(z) = r.z {
            let z = z.map(|x| float((x * 10.0).round() / 10.0));
            v[if r.partner.is_some() { "differential_ohm" } else { "impedance_ohm" }] = json!({"usual": z[0], "lowest": z[1], "highest": z[2]});
        }
        if let Some(t) = r.target {
            v["target_ohm"] = json!(t);
            v["target_from"] = json!(if r.given[0] { "given".into() } else { r.class.as_ref().map_or(format!("usual for {}", r.what), |c| format!("net class {c}")) });
            v["on_target"] = json!(!r.off_target);
        }
        v
    }).collect();
    let guessed_targets = rows.iter().filter(|r| r.target.is_some() && !r.given[0] && r.class.is_none()).count();
    if guessed_targets > 0 || rows.iter().any(|r| !r.given[1]) {
        let targets = if guessed_targets > 0 { format!(", and so are the target impedances of {guessed_targets} nets") } else { String::new() };
        warnings.push(format!("edge times and swings are estimates from the names of nets and the supplies of chips{targets}; type over what you know better ('nets')"));
    }
    if step > STEP {
        warnings.push(format!("this board has {:.0} m of signal tracks: they are looked at every {step:.1} mm", total * 1e-3));
    }
    let answer = json!({
        "ok": spots.iter().all(|s| !s.hot),
        "signals": rows.len(),
        "nets": list,
        "nets_left_out": rows.len().saturating_sub(LISTED.max(own.len())),
        "weak_spots": spots.iter().enumerate().map(|(i, s)| json!({"nr": i + 1, "at_mm": two(s.at), "layer": s.layer.map(|l| &board.layers[l].0), "what": s.text, "severity": if s.hot { "fix" } else { "look" }})).collect::<Vec<_>>(),
        "stack_up": {"from_file": stack.from_file && ask.outer_gap_mm.is_none(), "insulation": stack.gaps.iter().enumerate().map(|(i, g)| json!({"below": board.layers[i].0, "mm": float(g.0), "permittivity": float(g.1)})).collect::<Vec<_>>()},
        "cross_sections": {"cuts": cuts, "solved": solved.len()},
        "quantities": [
            {"name": "Nets off their target impedance", "value": off, "unit": ""},
            {"name": "Nets with a target impedance", "value": judged, "unit": ""},
            {"name": "Largest crosstalk", "value": float((loudest * 100.0).round() / 100.0), "unit": "%"},
            {"name": "Nets with too much crosstalk", "value": noisy, "unit": ""},
            {"name": "Weak spots", "value": spots.len(), "unit": ""},
        ],
        "warnings": warnings,
        "note": "From the cross-section of the tracks: no vias, pads, connectors or losses. Crosstalk is the peak at matched ends when all neighbours switch at once; open ends can double it.",
    });

    // ---- map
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
    Ok(Signals {
        answer,
        path: board.path.clone(),
        layers,
        size: board.size,
        spots,
        stretches,
        order,
        row_of,
        w,
        h,
        res,
        inside: seen.iter().map(|s| s.0).collect(),
        metal,
        scales: [ends, (0.0, round_up(loudest.clamp(1.0, 2.0 * ask.max_noise_percent)))],
        rows,
        names: names.clone(),
    })
}

impl Cut {
    /// Layer of a neighbour and its distance from the track, edge to edge [mm].
    fn gap(&self, net: usize) -> Option<(usize, f64)> {
        let line = self.nets.iter().position(|n| *n == net)? + 1;
        let me = self.key.bars.iter().find(|b| b.3 == 1)?;
        self.key.bars.iter().filter(|b| b.3 == line).map(|b| (b.0, (b.1 - me.2).max(me.1 - b.2).max(0) as f64 * 1e-3)).min_by(|a, b| (a.0 != self.key.own).cmp(&(b.0 != self.key.own)).then(a.1.total_cmp(&b.1)))
    }
}

/// A change that would mend a weak spot, looked for only when the spot is listed.
enum Remedy {
    Width { key: Key, mate: Option<usize>, target: f64, now: f64 },
    Gap { key: Key, line: usize, share: f64, now: f64 },
}
impl Remedy {
    fn text(&self, stack: &Stack) -> Option<String> {
        Some(match self {
            Remedy::Width { key, mate, target, now } => format!("{} {:.2} mm wide would have {target:.0} Ω here (now {now:.2} mm)", if mate.is_some() { "tracks" } else { "a track" }, width_for(key, *mate, *target, stack)?),
            Remedy::Gap { key, line, share, now } => format!("keeping its neighbours {:.2} mm away would do", now + gap_for(key, *line, *share, stack)?),
        })
    }
}

/// Width of the track (or of both tracks of a pair, the gap between them kept) that has an impedance of `target` [mm].
fn width_for(key: &Key, mate: Option<usize>, target: f64, stack: &Stack) -> Option<f64> {
    let now = key.bars.iter().find(|b| b.3 == 1).map(|b| b.2 - b.1)?;
    let at = |w: i32| -> Option<f64> {
        let mut k = key.clone();
        let more = w - now;
        let side = mate.and_then(|m| key.bars.iter().find(|b| b.3 == m && b.0 == key.own)).map(|b| (b.1 > 0) as i32 * 2 - 1);
        if mate.is_some() && side.is_none() {
            return None;
        }
        for b in k.bars.iter_mut().filter(|b| b.0 == key.own) {
            // outwards: away from the partner, or to both sides
            let mine = b.3 == 1;
            match side {
                None if mine => (b.1, b.2) = (b.1 - more / 2, b.2 + more / 2),
                Some(s) if mine && s > 0 => b.1 -= more,
                Some(s) if mine && s < 0 => b.2 += more,
                Some(s) if Some(b.3) == mate => if s > 0 { b.2 += more } else { b.1 -= more },
                // copper beside it makes room and keeps its distance
                _ => {
                    let (l, r) = match side { None => (more / 2, more / 2), Some(_) => (more, more) };
                    if b.2 <= 0 { (b.1, b.2) = (b.1.min(b.2 - l - 50), b.2 - l) } else { (b.1, b.2) = (b.1 + r, b.2.max(b.1 + r + 50)) }
                }
            }
        }
        k.bars.iter_mut().for_each(|b| (b.1, b.2) = (b.1.max(-k.half), b.2.min(k.half)));
        k.bars.retain(|b| b.2 > b.1);
        if k.bars.iter().map(|b| b.3).max() != key.bars.iter().map(|b| b.3).max() {
            return None;
        }
        let l = k.section(stack).solve(FINE);
        Some(match mate { Some(m) => l.zdiff(0, m - 1), None => l.z0(0) })
    };
    let (mut lo, mut hi) = (60i32.min(now), (6 * now).min(key.half / 2));
    if !(at(lo)? > target && at(hi)? < target) {
        return None;
    }
    while hi - lo > 4 {
        let mid = (lo + hi) / 2;
        if at(mid)? > target { lo = mid } else { hi = mid }
    }
    Some(0.5 * (lo + hi) as f64 * 1e-3)
}

/// How much farther away a neighbour couples only `share` as much [mm].
fn gap_for(key: &Key, line: usize, share: f64, stack: &Stack) -> Option<f64> {
    let far = |more: i32| -> Option<f64> {
        let mut k = key.clone();
        let side = key.bars.iter().find(|b| b.3 == line && b.0 == key.own)?.1 > 0;
        for b in k.bars.iter_mut().filter(|b| b.0 == key.own && b.3 != 1 && (b.1 > 0) == side) {
            (b.1, b.2) = if side { (b.1 + more, b.2 + more) } else { (b.1 - more, b.2 - more) };
        }
        k.bars.iter_mut().for_each(|b| (b.1, b.2) = (b.1.max(-k.half), b.2.min(k.half)));
        k.bars.retain(|b| b.2 > b.1);
        // others may have left the cut
        (1..=line).all(|l| k.bars.iter().any(|b| b.3 == l)).then(|| k.section(stack).solve(FINE).coupling(0, line - 1).0)
    };
    let now = far(0)?;
    let (mut lo, mut hi) = (0, 50);
    while far(hi)? > share * now {
        (lo, hi) = (hi, hi * 2);
        if hi > key.half {
            return None;
        }
    }
    while hi - lo > 10 {
        let mid = (lo + hi) / 2;
        if far(mid)? > share * now { lo = mid } else { hi = mid }
    }
    Some(hi as f64 * 1e-3)
}

impl Signals {
    pub fn scale(&self, show: Show) -> (f64, f64) {
        self.scales[show as usize]
    }
    pub fn row(&self, net: usize) -> Option<&Row> {
        self.rows.get((*self.row_of.get(net)?)?)
    }
    pub fn row_index(&self, net: usize) -> Option<usize> {
        *self.row_of.get(net)?
    }
    pub fn name(&self, net: usize) -> &str {
        &self.names[net]
    }
    /// Value that colours a stretch.
    pub fn value(&self, show: Show, s: &Stretch) -> f64 {
        match show {
            Show::Impedance => s.z,
            Show::Crosstalk => self.row(s.net).map_or(f64::NAN, |r| r.noise),
        }
    }
    pub fn color(&self, show: Show, s: &Stretch) -> [u8; 3] {
        let (v, (lo, hi)) = (self.value(show, s), self.scale(show));
        if v.is_nan() { [150, 90, 170] } else { band_color((v - lo) / (hi - lo)) }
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
    /// The longest straight piece of a row.
    pub fn longest(&self, row: usize) -> Option<&Stretch> {
        let len = |s: &Stretch| (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]);
        self.stretches.iter().filter(|s| self.row_of[s.net] == Some(row)).max_by(|a, b| len(a).total_cmp(&len(b)))
    }
    /// The layer with the most signal tracks.
    pub fn busiest_layer(&self) -> usize {
        let len = |l: usize| self.stretches.iter().filter(|s| s.layer == l).map(|s| (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1])).sum::<f64>();
        (0..self.layers.len()).max_by(|a, b| len(*a).total_cmp(&len(*b)).then(b.cmp(a))).unwrap_or(0)
    }

    /// The board and the bare copper of a layer; with `labels` also a legend and the numbered weak spots.
    pub fn draw(&self, show: Show, layer: usize, w: usize, h: usize, labels: bool, dark: bool) -> Picture {
        let layer = layer.min(self.layers.len() - 1);
        let left = if !labels { 0.0 } else if w >= 900 { 130.0 } else { 85.0 };
        let pad = if labels { 14.0 } else { 0.0 };
        let zoom = ((w as f64 - left - 2.0 * pad) / self.size[0]).min((h as f64 - 2.0 * pad) / self.size[1]).max(1e-6);
        let origin = [left + (w as f64 - left - self.size[0] * zoom) / 2.0, (h as f64 - self.size[1] * zoom) / 2.0];
        let bg = crate::render::background_mid(dark);
        let (blank, metal) = if dark { ([38, 48, 46], [62, 70, 74]) } else { ([222, 232, 224], [196, 203, 203]) };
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
            for s in self.stretches.iter().filter(|s| s.layer == layer) {
                let (a, b, r) = (pic.place(self.size, s.a), pic.place(self.size, s.b), (0.5 * s.w * zoom).max(0.8));
                stroke(&mut pic, a, b, r, self.color(show, s));
            }
            for (i, s) in self.spots.iter().enumerate().filter(|(_, s)| s.layer.is_none_or(|l| l == layer)).rev() {
                let c = pic.place(self.size, s.at);
                let text = (i + 1).to_string();
                let r = 6.0 + 3.0 * text.len() as f64;
                disc(&mut pic, c, r + 1.5, [255; 3]);
                disc(&mut pic, c, r, if s.hot { [205, 35, 55] } else { [205, 120, 0] });
                draw_text(&mut pic.rgba, w, h, (c[0] - 3.0 * text.len() as f64 + 0.5).max(0.0) as usize, (c[1] - 3.5).max(0.0) as usize, &text, 1, [255; 3]);
            }
            draw_legend(&mut pic.rgba, w, h, self.scale(show), false, show.unit(), dark);
        }
        pic
    }
}

/// A line with round ends and soft edges.
pub(super) fn stroke(p: &mut Picture, a: P2, b: P2, r: f64, c: [u8; 3]) {
    let range = |lo: f64, hi: f64, n: usize| (lo.floor().max(0.0) as usize)..((hi.ceil().max(0.0) as usize + 1).min(n));
    let d = [b[0] - a[0], b[1] - a[1]];
    let l2 = (d[0] * d[0] + d[1] * d[1]).max(1e-18);
    for y in range(a[1].min(b[1]) - r - 1.0, a[1].max(b[1]) + r + 1.0, p.h) {
        for x in range(a[0].min(b[0]) - r - 1.0, a[0].max(b[0]) + r + 1.0, p.w) {
            let q = [x as f64 + 0.5, y as f64 + 0.5];
            let t = (((q[0] - a[0]) * d[0] + (q[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0);
            let f = (r + 0.5 - (a[0] + t * d[0] - q[0]).hypot(a[1] + t * d[1] - q[1])).clamp(0.0, 1.0);
            if f > 0.0 {
                let o = (y * p.w + x) * 4;
                (0..3).for_each(|k| p.rgba[o + k] = (p.rgba[o + k] as f64 * (1.0 - f) + c[k] as f64 * f).round() as u8);
            }
        }
    }
}
