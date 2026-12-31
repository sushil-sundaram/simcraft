//! Power check of a whole board: every rail with all its loads at once, the ground they return through, and the heat.
//!
//! * A rail runs from one part (`source`) to its loads. A chip's current is shared between its pins by their copper area:
//!   a large pad under the chip takes more than a thin pin.
//! * The ground is solved once for all rails. Each load puts its current in, each regulator takes back what it gives out,
//!   so a regulator between two rails only leaves the difference in the ground. The part that takes back most is 0 V.
//! * Heat: one sheet for each copper layer and a few more through thick laminate, joined through the laminate and the via barrels, with air on both faces. The
//!   I²R loss goes in where it arises, and the power that the parts turn into heat on their side of the board.

use super::copper::{BoardNets, Flow, NetCopper};
use super::dc::{SHORT_MM, ipc2221_rise, ipc2221_width};
use super::draw::{How, Parts};
use super::*;
use crate::fem::Progress;
use crate::render::{band_color, draw_legend, draw_text, png_bytes};
use crate::results::float;
use crate::sparse::NodeSparse;
use serde::Deserialize;
use serde_json::{Value, json};

const MAX_PIXELS: usize = 3_000_000;
/// Temperature rise [°C] above which a track or via is marked, and marked as hot.
pub const WARM: f64 = 10.0;
pub const HOT: f64 = 20.0;
/// Longer side of the maps [pixels].
const MAP: f64 = 1100.0;
/// Most laminate between two sheets of the heat model [mm].
const LAMINATE: f64 = 0.2;
const NONE: u8 = u8::MAX;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ask {
    /// Said again among the warnings: what an automatic check left out.
    #[serde(default)]
    pub notes: Vec<String>,
    pub rails: Vec<Rail>,
    /// Net that the current returns through; found by its name when left out.
    #[serde(default)]
    pub ground: Option<String>,
    #[serde(default = "room")]
    pub ambient_c: f64,
    /// Copper temperature for its resistance; the surroundings when left out.
    #[serde(default)]
    pub copper_c: Option<f64>,
    /// Heat taken off each side by air and radiation [W/m²K].
    #[serde(default = "still_air")]
    pub film: f64,
    #[serde(default = "five")]
    pub max_drop_percent: f64,
    /// Heat of parts [W], in place of the one worked out from their voltage and current.
    #[serde(default)]
    pub heat_w: BTreeMap<String, f64>,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rail {
    pub net: String,
    /// Read from the net's name ("+3V3") when left out.
    #[serde(default)]
    pub volts: Option<f64>,
    /// Part (or part and pad, "J1.1") that feeds the rail.
    pub source: String,
    /// The part that the ground current returns to, when the source has no ground pad: the regulator behind an inductor, the
    /// connector behind a fuse.
    #[serde(default)]
    pub regulator: Option<String>,
    /// Of a switching regulator, 0 to 1; without it the regulator draws the current it gives, as a linear one does.
    #[serde(default)]
    pub efficiency: Option<f64>,
    pub loads: Vec<Load>,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Load {
    pub part: String,
    /// Left out: worked out from the rail that the part feeds, or else estimated.
    #[serde(default)]
    pub amps: Option<f64>,
    /// `amps` is an estimate, with this reason.
    #[serde(default)]
    pub estimate: Option<String>,
}
fn room() -> f64 {
    25.0
}
fn still_air() -> f64 {
    10.0
}
fn five() -> f64 {
    5.0
}

/// Voltage in a net's name: "+3V3" 3.3, "VDD_1V8" 1.8, "12V" 12, "+3.3V" 3.3, "VBUS" 5.
pub fn volts_in_name(net: &str) -> Option<f64> {
    let s: Vec<char> = net.rsplit('/').next().unwrap_or(net).to_uppercase().chars().collect();
    for (i, _) in s.iter().enumerate().filter(|(i, c)| **c == 'V' && *i > 0 && s[i - 1].is_ascii_digit()) {
        let from = s[..i].iter().rposition(|c| !c.is_ascii_digit() && *c != '.').map_or(0, |k| k + 1);
        let mut t: String = s[from..i].iter().collect();
        let after: String = s[i + 1..].iter().take_while(|c| c.is_ascii_digit()).collect();
        if !after.is_empty() && !t.contains('.') {
            t = format!("{t}.{after}");
        }
        if let Some(v) = t.parse::<f64>().ok().filter(|v| *v > 0.0 && *v <= 1000.0) {
            return Some(v);
        }
    }
    (s.iter().collect::<String>() == "VBUS").then_some(5.0)
}

pub(super) fn is_ground(net: &str) -> bool {
    let n = net.rsplit('/').next().unwrap_or(net).to_uppercase();
    n.contains("GND") || ["VSS", "0V", "GROUND", "EARTH"].contains(&n.as_str())
}

/// Letters that a reference starts with: "U12" → "U".
pub(super) fn letters(reference: &str) -> String {
    reference.chars().take_while(|c| c.is_ascii_alphabetic()).collect::<String>().to_uppercase()
}
pub(super) fn is_connector(r: &str) -> bool {
    ["J", "P", "CN", "CON", "X", "BT", "USB", "TP", "K", "SW", "BUS"].contains(&letters(r).as_str())
}
pub(super) fn is_chip(r: &str) -> bool {
    ["U", "IC", "Q", "M", "A", "MOD", "VR", "REG"].contains(&letters(r).as_str())
}

impl BoardNets {
    /// Pads of "U3" or "U3.4" on a net.
    pub(super) fn pads_of(&self, spec: &str, net: &str) -> Vec<usize> {
        let on = |p: &super::copper::Pad| p.net.as_deref() == Some(net);
        let whole: Vec<usize> = (0..self.pads.len()).filter(|&i| on(&self.pads[i]) && self.pads[i].reference.eq_ignore_ascii_case(spec)).collect();
        if !whole.is_empty() {
            return whole;
        }
        let Some((r, n)) = spec.rsplit_once('.') else { return vec![] };
        (0..self.pads.len()).filter(|&i| on(&self.pads[i]) && self.pads[i].reference.eq_ignore_ascii_case(r) && self.pads[i].number == n).collect()
    }
    /// The part of "U3" or "U3.4", as the board writes it.
    pub(super) fn part_of(&self, spec: &str) -> Option<String> {
        let find = |r: &str| self.pads.iter().find(|p| p.reference.eq_ignore_ascii_case(r)).map(|p| p.reference.clone());
        find(spec).or_else(|| find(spec.rsplit_once('.')?.0))
    }
    /// Parts on a net, in the order of the file, each once.
    pub(super) fn parts_on(&self, net: &str) -> Vec<&str> {
        let mut v: Vec<&str> = Vec::new();
        for p in self.pads.iter().filter(|p| p.net.as_deref() == Some(net)) {
            if !v.contains(&p.reference.as_str()) {
                v.push(&p.reference);
            }
        }
        v
    }
    pub(super) fn ground(&self) -> Option<String> {
        let mut count: BTreeMap<&str, usize> = BTreeMap::new();
        for n in self.pads.iter().filter_map(|p| p.net.as_deref()).filter(|n| is_ground(n)) {
            *count.entry(n).or_default() += 1;
        }
        count.into_iter().max_by_key(|x| x.1).map(|x| x.0.to_string())
    }
    pub(super) fn area(&self, pad: usize) -> f64 {
        match &self.pads[pad].geo {
            PadGeo::Poly(p) => 0.5 * (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>().abs(),
            PadGeo::Capsule(a, b, w) => std::f64::consts::PI * w * w / 4.0 + w * (b[0] - a[0]).hypot(b[1] - a[1]),
        }
    }
}

/// The rails of a board with a likely source and the parts that may draw current, to fill `Ask` from.
pub fn suggest(path: &str) -> Result<Value> {
    Ok(suggest_for(&BoardNets::load(path)?))
}

/// The switching side of a regulator, as "5V_SW" or "Net-(U1-LX)".
pub(super) fn switches(net: &str) -> bool {
    net.to_uppercase().split(|c: char| !c.is_ascii_alphanumeric()).any(|t| ["SW", "LX", "PH", "PHASE", "SW1", "SW2"].contains(&t))
}
/// A control signal named after a supply, as "5V_EN" or "3V3_FB".
pub(super) fn control(net: &str) -> bool {
    let last = net.rsplit('/').next().unwrap_or(net).to_uppercase();
    last.split(|c: char| !c.is_ascii_alphanumeric()).skip(1).any(|t| ["FB", "EN", "MODE", "ISET", "ILIM", "SENSE", "PG", "PGOOD", "SS", "BST", "BOOT", "COMP", "SEL", "DET", "INT", "RST", "FAULT", "FLT"].contains(&t.trim_end_matches(|c: char| c.is_ascii_digit())))
}
/// "Net-(U20-VCC)": a net named after a supply pin.
fn supply_pin(net: &str) -> bool {
    net.strip_prefix("Net-(").and_then(|n| n.trim_end_matches(')').rsplit_once('-')).is_some_and(|(_, pin)| pin.to_uppercase().starts_with('V') || pin.to_uppercase().starts_with("AV"))
}
/// The one other net of a part with two.
pub(super) fn other_net<'a>(b: &'a BoardNets, part: &str, net: &str) -> Option<&'a str> {
    let mut far = b.pads.iter().filter(|p| p.reference == part).filter_map(|p| p.net.as_deref()).filter(|n| *n != net && !n.is_empty());
    let first = far.next()?;
    (!is_ground(first) && far.all(|n| n == first)).then_some(first)
}
/// Fuse, ferrite, jumper, net tie, filter coil or a resistor of a few milliohms.
pub(super) fn passes_on(b: &BoardNets, part: &str) -> bool {
    let l = letters(part);
    let value = || b.board.footprints.iter().find(|f| f.reference == part && f.fitted).map(|f| f.value.as_str());
    ["F", "FB", "JP", "NT", "L"].contains(&l.as_str()) && value().is_some() || l == "R" && value().and_then(super::draw::ohms).is_some_and(|r| r <= 0.1)
}
/// The chip that makes a rail: by its power output, or behind a coil (then with the chip as the second).
pub(super) fn driver(b: &BoardNets, net: &str) -> Option<(Option<String>, Option<String>)> {
    let on = || b.pads.iter().filter(|p| p.net.as_deref() == Some(net));
    if let Some(p) = on().find(|p| p.kind.starts_with("power_out")) {
        return Some((Some(p.reference.clone()), None));
    }
    // between two rails, or at a supply pin, a coil is only a filter
    on().filter(|p| letters(&p.reference) == "L").find_map(|l| {
        let far = other_net(b, &l.reference, net).filter(|n| switches(n) || !named(n) && !supply_pin(n))?;
        let chip = b.parts_on(far).into_iter().find(|r| is_chip(r))?;
        let takes = b.pads.iter().any(|p| p.reference == chip && p.net.as_deref() == Some(far) && (p.kind.starts_with("power_in") || p.kind == "input"));
        (!takes).then(|| (Some(l.reference.clone()), Some(chip.to_string())))
    })
}

/// The net's name says that it is a supply.
pub(super) fn named(net: &str) -> bool {
    let last = net.rsplit('/').next().unwrap_or(net).to_uppercase();
    last.starts_with('+') || volts_in_name(net).is_some() || ["VCC", "VDD", "VIN", "VBAT", "VBUS", "VSYS", "PWR"].iter().any(|k| last.starts_with(k))
}

/// Nets that look like supplies, by name or by a part's power output, and join two parts or more.
pub(super) fn rail_names(b: &BoardNets) -> Vec<&str> {
    let mut parts: BTreeMap<&str, (std::collections::BTreeSet<&str>, bool)> = BTreeMap::new();
    for p in &b.pads {
        if let Some(n) = p.net.as_deref().filter(|n| !n.is_empty() && !is_ground(n)) {
            let e = parts.entry(n).or_default();
            e.0.insert(&p.reference);
            e.1 |= p.kind.starts_with("power_out");
        }
    }
    parts.into_iter().filter(|(n, (on, out))| on.len() > 1 && !switches(n) && !control(n) && (*out || named(n))).map(|x| x.0).collect()
}

/// The part that likely feeds a rail, and the one its current returns to when that is another. `names`: all rails.
pub(super) fn feeder(b: &BoardNets, net: &str, names: &[&str]) -> (Option<String>, Option<String>) {
    let parts = b.parts_on(net);
    let pick = |f: &dyn Fn(&str) -> bool| parts.iter().find(|r| f(r)).map(|r| r.to_string());
    let plug = |r: &str| is_connector(r) && !["TP", "SW", "K"].contains(&letters(r).as_str());
    // parts that only pass the current on, and the net behind them
    let links: Vec<(String, &str)> = parts.iter().filter(|r| passes_on(b, r)).filter_map(|r| Some((r.to_string(), other_net(b, r, net)?))).collect();
    let behind = |f: &dyn Fn(&str) -> bool| links.iter().find(|l| f(l.1)).map(|l| l.0.clone());
    match (driver(b, net), behind(&|far| driver(b, far).is_some())) {
        (Some(d), _) => d,
        (None, Some(link)) => (Some(link), None),
        _ => match pick(&plug) {
            Some(j) => (Some(j), None),
            None => match links.iter().find_map(|l| Some((l, b.parts_on(l.1).into_iter().find(|r| plug(r))?))) {
                // the current returns to the connector, unless the net behind is a rail that is checked itself
                Some((l, j)) => (Some(l.0.clone()), (!names.contains(&l.1)).then(|| j.to_string())),
                None => (behind(&|far| !names.contains(&far)), None),
            },
        },
    }
}

/// Efficiency taken for a switching regulator until you give it.
const SWITCHING: f64 = 0.85;

fn suggest_for(b: &BoardNets) -> Value {
    let mut rails: Vec<Value> = Vec::new();
    let names = rail_names(b);
    for &net in &names {
        let on = || b.pads.iter().filter(move |p| p.net.as_deref() == Some(net));
        let parts = b.parts_on(net);
        let (source, regulator) = feeder(b, net, &names);
        let draws = |r: &str| Some(r) != source.as_deref() && Some(r) != regulator.as_deref() && (is_chip(r) || is_connector(r) || ["F", "FB", "L"].contains(&letters(r).as_str()) || on().any(|p| p.reference == r && p.kind.starts_with("power_in")));
        let loads: Vec<&&str> = parts.iter().filter(|r| draws(r) && letters(r) != "TP").collect();
        // behind an inductor sits a switching regulator
        let efficiency = (regulator.is_some() && driver(b, net).is_some()).then_some(SWITCHING);
        rails.push(json!({"net": net, "volts": volts_in_name(net), "source": source, "regulator": regulator, "efficiency": efficiency, "parts": parts, "loads": loads, "pads": on().count()}));
    }
    rails.sort_by_key(|r| std::cmp::Reverse(r["pads"].as_u64()));
    // a regulator that is a load here and feeds another rail needs no current of its own
    let feeders: Vec<String> = rails.iter().flat_map(|r| [r["source"].as_str(), r["regulator"].as_str()]).flatten().map(String::from).collect();
    let known = Parts::new(b, rails.iter().map(|r| (r["net"].as_str().unwrap_or("").to_string(), r["volts"].as_f64())).collect());
    for r in &mut rails {
        let net = r["net"].as_str().unwrap_or("").to_string();
        let mut names: Vec<String> = r["loads"].as_array().into_iter().flatten().filter_map(|p| p.as_str().map(String::from)).collect();
        // links to other rails
        names.extend(b.parts_on(&net).into_iter().filter(|p| feeders.iter().any(|f| f == p) && Some(*p) != r["source"].as_str() && Some(*p) != r["regulator"].as_str()).map(String::from));
        // resistors and LEDs that take a current from the rail
        names.extend(known.small(&net).into_iter().map(|e| e.0).filter(|p| Some(p.as_str()) != r["source"].as_str()));
        let mut loads: Vec<Value> = Vec::new();
        for p in names.iter().enumerate().filter(|(i, p)| !names[..*i].contains(p)).map(|x| x.1) {
            let feeds = feeders.contains(p);
            let f = b.board.footprints.iter().find(|f| f.reference == *p);
            if f.is_some_and(|f| !f.fitted) {
                continue;
            }
            let mut v = json!({"part": p, "feeds_another_rail": feeds});
            for (k, t) in [("value", f.map(|f| &f.value)), ("datasheet", f.map(|f| &f.datasheet))] {
                if let Some(t) = t.filter(|t| !t.is_empty()) {
                    v[k] = json!(t);
                }
            }
            if !feeds {
                let e = known.of(p, &net);
                (v["from"], v["why"]) = (json!(e.how.name()), json!(e.why));
                if e.how != How::Unknown {
                    if e.amps == 0.0 {
                        continue;
                    }
                    v["amps"] = json!(float(e.amps));
                }
            }
            loads.push(v);
        }
        // what draws most first, what nothing is known about last
        loads.sort_by(|p, q| q["amps"].as_f64().unwrap_or(-1.0).total_cmp(&p["amps"].as_f64().unwrap_or(-1.0)));
        r["loads"] = json!(loads);
    }
    json!({"ground": b.ground(), "rails": rails})
}

/// A check with nothing given: the suggested rails and estimated currents, as `Ask` takes them, and what was left out.
pub fn automatic(path: &str) -> Result<(Value, Vec<String>)> {
    let found = suggest(path)?;
    let mut left = Vec::new();
    let rails: Vec<&Value> = found["rails"].as_array().into_iter().flatten().collect();
    let feeds = |part: &Value, r: &Value| r["source"] == *part || r["regulator"] == *part;
    let loads = |r: &Value| r["loads"].as_array().cloned().unwrap_or_default();
    let mut on: Vec<bool> = rails.iter().map(|r| loads(r).iter().any(|l| l["amps"].as_f64().is_some_and(|a| a > 0.0))).collect();
    for (r, on) in rails.iter().zip(&mut on).filter(|(r, on)| **on && r["source"].is_null()) {
        left.push(format!("{} is left out: nothing on the board tells what feeds it (give it in 'rails')", r["net"].as_str().unwrap_or("")));
        *on = false;
    }
    for _ in 0..rails.len() {
        for i in 0..rails.len() {
            on[i] |= !rails[i]["source"].is_null() && loads(rails[i]).iter().any(|l| (0..rails.len()).any(|q| q != i && on[q] && feeds(&l["part"], rails[q])));
        }
    }
    let mut out = Vec::new();
    for (i, r) in rails.iter().enumerate().filter(|(i, _)| on[*i]) {
        let mut take = Vec::new();
        let mut open = Vec::new();
        for l in loads(r) {
            if (0..rails.len()).any(|q| q != i && on[q] && feeds(&l["part"], rails[q])) {
                take.push(json!({"part": l["part"]}));
            } else if l["amps"].as_f64().is_some_and(|a| a > 0.0) {
                take.push(json!({"part": l["part"], "amps": l["amps"], "estimate": format!("{}: {}", l["from"].as_str().unwrap_or(""), l["why"].as_str().unwrap_or(""))}));
            } else if l["from"] == "unknown" && l["feeds_another_rail"] != json!(true) {
                open.push(l["part"].as_str().unwrap_or("").to_string());
            }
        }
        if !open.is_empty() {
            left.push(format!("not counted on {}, as the board does not tell their current: {}", r["net"].as_str().unwrap_or(""), open.join(", ")));
        }
        let mut v = json!({"net": r["net"], "source": r["source"], "loads": take});
        for k in ["volts", "regulator", "efficiency"] {
            if !r[k].is_null() {
                v[k] = r[k].clone();
            }
        }
        out.push(v);
    }
    if out.is_empty() {
        bail!("no rail can be checked without your help: give 'rails' with their sources and loads (see pcb_rails)");
    }
    // the current into a switching regulator needs the voltages on both sides
    let unknown: Vec<bool> = out.iter().map(|r| r["volts"].is_null()).collect();
    for i in 0..out.len() {
        let fed_from = (0..out.len()).find(|&q| q != i && loads(&out[q]).iter().any(|l| feeds(&l["part"], &out[i])));
        if out[i]["efficiency"].is_number() && fed_from.is_some_and(|q| unknown[q] || unknown[i]) {
            left.push(format!("the regulator of {} is taken to draw the current it gives, as a voltage is not known (give 'volts')", out[i]["net"].as_str().unwrap_or("")));
            out[i].as_object_mut().map(|r| r.remove("efficiency"));
        }
    }
    Ok((json!(out), left))
}

struct Track {
    net: usize,
    layer: usize,
    width: f64,
    length: f64,
    amps: f64,
    rise: f64,
    /// Middle of its longest piece, board coordinates.
    at: P2,
}

/// Weak spot marked on the maps.
#[derive(Debug, Clone)]
pub struct Spot {
    /// Board coordinates [mm].
    pub at: P2,
    /// None: goes through the layers.
    pub layer: Option<usize>,
    pub text: String,
    pub hot: bool,
    /// How far past its limit, as a factor: 1 is just at it. So the spots of different checks can be put in one order.
    pub grade: f64,
    /// It does not rest on a mere guess of an input.
    pub sure: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Show {
    Drop,
    Current,
    Heat,
}
impl Show {
    pub fn parse(s: &str) -> Option<Show> {
        Some(match s {
            "voltage" => Show::Drop,
            "current" => Show::Current,
            "heat" => Show::Heat,
            _ => return None,
        })
    }
    pub fn unit(self) -> &'static str {
        ["mV", "A/mm²", "°C"][self as usize]
    }
}

/// One layer of the maps, row by row from the top of the board.
struct Sheet {
    net: Vec<u8>,
    /// Copper that is in no solved net.
    other: Vec<bool>,
    mv: Vec<f32>,
    density: Vec<f32>,
}

/// A finished check: the answer in numbers and what its maps are drawn from.
pub struct Power {
    pub answer: Value,
    pub path: String,
    /// Names of the solved nets; the ground comes last if there is one.
    pub nets: Vec<String>,
    pub layers: Vec<String>,
    pub size: P2,
    pub spots: Vec<Spot>,
    w: usize,
    h: usize,
    res: f64,
    inside: Vec<bool>,
    sheets: Vec<Sheet>,
    heat: Heat,
    /// Temperature of each cell of `heat`, sheet after sheet [°C].
    temp: Vec<f64>,
    /// Upper ends of the colour scales: drop, current, and lowest and highest temperature.
    top: [f64; 2],
    range: (f64, f64),
    parts: Vec<(String, P2, P2)>,
}

struct Heat {
    nx: usize,
    ny: usize,
    cell: P2,
    /// Cells of the board, from the bottom row up. Unknowns are numbered cell by cell, sheet after sheet.
    id: Vec<u32>,
    at: Vec<[u32; 2]>,
    /// Sheet of each copper layer.
    sheet: Vec<usize>,
    mg: crate::multigrid::Multigrid,
}

impl Heat {
    fn new(d: &PcbData, laminate_k: f64, film: f64) -> Result<Heat> {
        let h = (d.size[0].max(d.size[1]) / 180.0).clamp(0.25, 2.0).min(d.size[0].min(d.size[1]) / 4.0);
        let (nx, ny) = ((d.size[0] / h).ceil() as usize, (d.size[1] / h).ceil() as usize);
        let cell = [d.size[0] / nx as f64, d.size[1] / ny as f64];
        // sheets from the top: copper layers, with bare laminate between them where they lie far apart
        let mut z = vec![d.heights[0]];
        let mut sheet = vec![0];
        for w in d.heights.windows(2) {
            let steps = ((w[0] - w[1]) / LAMINATE).ceil().clamp(1.0, 12.0);
            z.extend((1..=steps as usize).map(|i| w[0] + (w[1] - w[0]) * i as f64 / steps));
            sheet.push(z.len() - 1);
        }
        let nz = z.len();
        let gap: Vec<f64> = z.windows(2).map(|w| (w[0] - w[1]).max(1e-3)).collect();
        let plastic: Vec<f64> = (0..nz).map(|l| if nz == 1 { d.thickness } else { 0.5 * (if l > 0 { gap[l - 1] } else { 0.0 } + gap.get(l).copied().unwrap_or(0.0)) }).collect();
        let mut id = vec![u32::MAX; nx * ny];
        let mut at = Vec::new();
        // conductivity times thickness of each sheet [W/K], and copper share of the cell in barrels
        let mut kt: Vec<f64> = Vec::new();
        let mut barrel = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                let (x, y) = (i as f64 * cell[0], j as f64 * cell[1]);
                if d.inside(x + cell[0] / 2.0, y + cell[1] / 2.0) {
                    id[i + j * nx] = at.len() as u32;
                    at.push([i as u32, j as u32]);
                    let (cover, via) = d.column(x, y, x + cell[0], y + cell[1]);
                    let first = kt.len();
                    kt.extend(plastic.iter().map(|t| 1e-3 * laminate_k * t));
                    for ((l, f), (_, t)) in sheet.iter().zip(&cover).zip(&d.layers) {
                        kt[first + l] += 1e-3 * f * K_CU * t;
                    }
                    barrel.push(via);
                }
            }
        }
        let n = at.len();
        if n == 0 {
            bail!("the board outline holds no area");
        }
        let area = cell[0] * cell[1] * 1e-6;
        let (mut ptr, mut adj, mut vals) = (vec![0usize], Vec::new(), Vec::new());
        let mut coords = Vec::with_capacity(n * nz);
        for l in 0..nz {
            let faces = (l == 0) as u8 + (l + 1 == nz) as u8;
            for (r, c) in at.iter().enumerate() {
                let (i, j) = (c[0] as usize, c[1] as usize);
                coords.push([c[0], c[1], l as u32]);
                let k = i + j * nx;
                let mut row = vec![((r + l * n) as u32, faces as f64 * film * area)];
                let mut join = |q: usize, g: f64| {
                    row[0].1 += g;
                    row.push((q as u32, -g));
                };
                for (ok, q, aspect) in [(i > 0, k.wrapping_sub(1), cell[1] / cell[0]), (i + 1 < nx, k + 1, cell[1] / cell[0]), (j > 0, k.wrapping_sub(nx), cell[0] / cell[1]), (j + 1 < ny, k + nx, cell[0] / cell[1])] {
                    if ok && id[q] != u32::MAX {
                        let q = id[q] as usize;
                        let (a, b) = (kt[r * nz + l], kt[q * nz + l]);
                        join(q + l * n, 2.0 * a * b / (a + b) * aspect);
                    }
                }
                let through = |g: usize| (laminate_k * (1.0 - barrel[r]) + K_CU * barrel[r]) * area / (gap[g] * 1e-3);
                if l > 0 {
                    join(r + (l - 1) * n, through(l - 1));
                }
                if l + 1 < nz {
                    join(r + (l + 1) * n, through(l));
                }
                row.sort_unstable_by_key(|e| e.0);
                for (c, v) in row {
                    adj.push(c);
                    vals.push(v);
                }
                ptr.push(adj.len());
            }
        }
        let mg = crate::multigrid::Multigrid::new(&NodeSparse { bs: 1, ptr, adj, vals, hang: None, condensed: false }, &coords)?;
        Ok(Heat { nx, ny, cell, id, at, sheet, mg })
    }

    /// Cell at a place on the board; the nearest one beside it.
    fn cell_at(&self, p: P2) -> usize {
        let i = ((p[0] / self.cell[0]).max(0.0) as usize).min(self.nx - 1);
        let j = ((p[1] / self.cell[1]).max(0.0) as usize).min(self.ny - 1);
        match self.id[i + j * self.nx] {
            u32::MAX => (0..self.at.len()).min_by_key(|&k| (self.at[k][0] as i64 - i as i64).pow(2) + (self.at[k][1] as i64 - j as i64).pow(2)).unwrap_or(0),
            k => k as usize,
        }
    }
    /// Cells under a part.
    fn under(&self, lo: P2, hi: P2) -> Vec<usize> {
        let v: Vec<usize> = (0..self.at.len()).filter(|&k| (0..2).all(|a| { let x = (self.at[k][a] as f64 + 0.5) * self.cell[a]; x >= lo[a] && x <= hi[a] })).collect();
        if v.is_empty() { vec![self.cell_at([0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])])] } else { v }
    }
    fn centre(&self, k: usize) -> P2 {
        [(self.at[k][0] as f64 + 0.5) * self.cell[0], (self.at[k][1] as f64 + 0.5) * self.cell[1]]
    }
    fn rise(&self, watts: &[f64]) -> Result<Vec<f64>> {
        let mut t = vec![0.0; watts.len()];
        if watts.iter().any(|w| *w != 0.0) {
            self.mg.solve(watts, &mut t, 1e-9, 2000)?;
        }
        Ok(t)
    }
}

/// A smooth upper end for a colour scale.
pub(super) fn round_up(x: f64) -> f64 {
    if !(x > 0.0) {
        return 1.0;
    }
    let p = 10f64.powf(x.log10().floor());
    [1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0].iter().map(|m| m * p).find(|v| *v >= x * (1.0 - 1e-9)).unwrap_or(x)
}

pub fn check(path: &str, ask: &Ask, laminate_k: f64, prog: Progress) -> Result<Power> {
    check_on(&BoardNets::load(path)?, ask, laminate_k, prog)
}

fn check_on(b: &BoardNets, ask: &Ask, laminate_k: f64, prog: Progress) -> Result<Power> {
    let board = &b.board;
    let nl = board.layers.len();
    if ask.rails.is_empty() {
        bail!("give at least one rail with its source and loads");
    }
    for (v, what) in [(ask.film, "film"), (ask.max_drop_percent, "max_drop_percent"), (laminate_k, "the laminate's conductivity")] {
        if !(v.is_finite() && v > 0.0) {
            bail!("{what} must be more than 0");
        }
    }
    let copper_c = ask.copper_c.unwrap_or(ask.ambient_c);
    if !ask.ambient_c.is_finite() || !(-200.0..=400.0).contains(&copper_c) {
        bail!("temperatures must be numbers, and the copper's between -200 and 400 °C");
    }
    let mut warnings = board.warnings.clone();
    warnings.extend(ask.notes.iter().cloned());
    // ---- who feeds and who draws
    struct R {
        net: String,
        volts: Option<f64>,
        regulator: String,
        source: Vec<usize>,
        loads: Vec<(String, Vec<usize>, Option<f64>)>,
        /// Where an estimated current comes from, for each load.
        why: Vec<Option<String>>,
    }
    let mut rails: Vec<R> = Vec::new();
    for r in &ask.rails {
        let Some(net) = b.pads.iter().filter_map(|p| p.net.as_deref()).find(|n| n.eq_ignore_ascii_case(&r.net)).map(String::from) else {
            bail!("no net '{}' with pads on this board (see pcb_rails)", r.net);
        };
        if rails.iter().any(|q| q.net == net) {
            bail!("rail '{net}' is given twice: put all its loads in one entry");
        }
        if r.volts.is_some_and(|v| !v.is_finite() || v == 0.0) {
            bail!("volts of '{net}' must be a number other than 0");
        }
        if r.efficiency.is_some_and(|e| !(e > 0.0 && e <= 1.0)) {
            bail!("efficiency of '{net}' must be more than 0 and at most 1");
        }
        let pads = |spec: &str| -> Result<Vec<usize>> {
            let v = b.pads_of(spec, &net);
            if v.is_empty() {
                let mut on = b.parts_on(&net);
                on.truncate(30);
                bail!("'{spec}' has no pad on net '{net}'; parts on it: {}", on.join(", "));
            }
            Ok(v)
        };
        let source = pads(&r.source)?;
        let regulator = match &r.regulator {
            Some(u) => b.part_of(u).ok_or_else(|| anyhow!("no part '{u}' on this board (regulator of '{net}')"))?,
            None => b.pads[source[0]].reference.clone(),
        };
        let mut loads: Vec<(String, Vec<usize>, Option<f64>)> = Vec::new();
        let mut why = Vec::new();
        for l in &r.loads {
            let p = pads(&l.part)?;
            if p.iter().any(|i| source.contains(i)) {
                bail!("{} feeds '{net}' and is also a load on it", l.part);
            }
            if loads.iter().any(|(_, q, _)| q.iter().any(|i| p.contains(i))) {
                bail!("{} is given twice on '{net}'", l.part);
            }
            if l.amps.is_some_and(|a| !a.is_finite() || a < 0.0) {
                bail!("the current of {} on '{net}' must be 0 A or more", l.part);
            }
            loads.push((b.pads[p[0]].reference.clone(), p, l.amps));
            why.push(l.estimate.clone());
        }
        rails.push(R { volts: r.volts.map(f64::abs).or_else(|| volts_in_name(&net)), net, regulator, source, loads, why });
    }
    // loads without a current that feed no other rail: estimated
    let mut known: Option<Parts> = None;
    for i in 0..rails.len() {
        for k in 0..rails[i].loads.len() {
            let part = rails[i].loads[k].0.clone();
            if rails[i].loads[k].2.is_some() || (0..rails.len()).any(|q| q != i && (rails[q].regulator == part || b.pads[rails[q].source[0]].reference == part)) {
                continue;
            }
            let all = known.get_or_insert_with(|| {
                let mut names: BTreeMap<String, Option<f64>> = rail_names(b).into_iter().map(|n| (n.to_string(), volts_in_name(n))).collect();
                names.extend(rails.iter().map(|r| (r.net.clone(), r.volts)));
                Parts::new(b, names)
            });
            let e = all.of(&part, &rails[i].net);
            if e.how == How::Unknown {
                bail!("give the current ('amps') of {part} on '{}': it cannot be estimated ({})", rails[i].net, e.why);
            }
            rails[i].loads[k].2 = Some(e.amps);
            rails[i].why[k] = Some(format!("{}: {}", e.how.name(), e.why));
        }
    }
    let guessed: Vec<&str> = rails.iter().flat_map(|r| r.loads.iter().zip(&r.why)).filter(|(_, w)| w.as_deref().is_some_and(|w| w.starts_with(How::Guess.name()))).map(|(l, _)| l.0.as_str()).collect();
    let estimated = rails.iter().flat_map(|r| &r.why).flatten().count();
    if estimated > 0 {
        let more = if guessed.is_empty() { String::new() } else { format!("; only guessed, so check these first: {}{}", guessed[..guessed.len().min(12)].join(", "), if guessed.len() > 12 { " and more" } else { "" }) };
        warnings.push(format!("{estimated} of {} currents are estimates{more}", rails.iter().map(|r| r.loads.len()).sum::<usize>()));
    }
    // current of regulators that are loads, from the rails they feed
    let mut amps: Vec<Vec<Option<f64>>> = rails.iter().map(|r| r.loads.iter().map(|l| l.2).collect()).collect();
    while amps.iter().flatten().any(|a| a.is_none()) {
        let mut found = false;
        for i in 0..rails.len() {
            for k in 0..rails[i].loads.len() {
                if amps[i][k].is_some() {
                    continue;
                }
                let part = &rails[i].loads[k].0;
                let feeds: Vec<usize> = (0..rails.len()).filter(|&q| q != i && (rails[q].regulator == *part || b.pads[rails[q].source[0]].reference == *part)).collect();
                let mut sum = 0.0;
                let mut all = true;
                for q in feeds {
                    if amps[q].iter().any(|a| a.is_none()) {
                        all = false;
                        break;
                    }
                    let out: f64 = amps[q].iter().flatten().sum();
                    sum += match ask.rails[q].efficiency {
                        None => out,
                        Some(e) => match (rails[q].volts, rails[i].volts) {
                            (Some(o), Some(v)) => out * o / (v * e),
                            _ => bail!("give 'volts' of '{}' and '{}': the current into a switching regulator depends on them", rails[q].net, rails[i].net),
                        },
                    };
                }
                if all {
                    amps[i][k] = Some(sum);
                    found = true;
                }
            }
        }
        if !found {
            bail!("the rails feed each other in a circle: give 'amps' of one of the regulators");
        }
    }
    let amps: Vec<Vec<f64>> = amps.into_iter().map(|v| v.into_iter().flatten().collect()).collect();
    if amps.iter().flatten().all(|a| *a == 0.0) {
        bail!("all currents are 0 A: give the current of at least one load");
    }

    // a fuse, shunt or filter between two rails: what enters it on one leaves on the other
    let link: Vec<Option<usize>> = rails.iter().enumerate().map(|(i, r)| {
        let part = &b.pads[r.source[0]].reference;
        (0..rails.len()).find(|&q| q != i && rails[q].loads.iter().any(|l| l.0 == *part))
    }).collect();
    let giver = |i: usize| if link[i].is_some() { &b.pads[rails[i].source[0]].reference } else { &rails[i].regulator };

    // ---- the rails
    let steps = rails.len() as f64 + 2.0;
    // a part's current goes in by those of its pads that copper joins to the reference, by their area
    let split = |cu: &NetCopper, reference: &[usize], pads: &[usize], total: f64| -> (Vec<(usize, f64)>, usize) {
        let ok = cu.reaches(b, reference, pads);
        let joined: Vec<usize> = pads.iter().zip(&ok).filter(|(_, o)| **o).map(|(p, _)| *p).collect();
        let area: f64 = joined.iter().map(|p| b.area(*p)).sum();
        (joined.iter().map(|p| (*p, total * b.area(*p) / area)).collect(), pads.len() - joined.len())
    };
    let mean = |flow: &Flow, range: std::ops::Range<usize>, enter: &[(usize, f64)]| -> Option<f64> {
        let area: f64 = enter[range.clone()].iter().map(|e| b.area(e.0)).sum();
        (!range.is_empty()).then(|| range.map(|k| flow.pad_volts[k].unwrap_or(0.0) * b.area(enter[k].0) / area).sum())
    };
    let mut solved: Vec<(String, NetCopper, Flow)> = Vec::new();
    let mut drops: Vec<Vec<Option<f64>>> = Vec::new();
    for (i, r) in rails.iter().enumerate() {
        prog.report(i as f64 / steps, &format!("current in {}", r.net))?;
        let cu = NetCopper::build(b, &r.net, &[], copper_c, MAX_PIXELS)?;
        let mut enter: Vec<(usize, f64)> = Vec::new();
        let mut ranges = Vec::new();
        for ((part, pads, _), a) in r.loads.iter().zip(&amps[i]) {
            let (e, lost) = split(&cu, &r.source, pads, -a);
            if e.is_empty() {
                warnings.push(format!("{part} is not joined to {} by the copper of '{}': its current is left out (check unfilled zones or missing tracks)", ask.rails[i].source, r.net));
            } else if lost > 0 {
                warnings.push(format!("{lost} of the pads of {part} on '{}' are not joined to {}: the others carry its current", r.net, ask.rails[i].source));
            }
            ranges.push(enter.len()..enter.len() + e.len());
            enter.extend(e);
        }
        let flow = cu.solve(b, &r.source, &enter)?;
        drops.push(ranges.into_iter().map(|q| mean(&flow, q, &enter).map(|v| -v)).collect());
        solved.push((r.net.clone(), cu, flow));
    }

    // ---- the ground, once for all rails
    let ground = match &ask.ground {
        Some(g) => Some(b.pads.iter().filter_map(|p| p.net.as_deref()).find(|n| n.eq_ignore_ascii_case(g)).map(String::from).ok_or_else(|| anyhow!("no net '{g}' with pads on this board"))?),
        None => b.ground(),
    };
    let mut rise: BTreeMap<String, f64> = BTreeMap::new();
    let mut reference = None;
    if let Some(g) = &ground {
        if rails.iter().any(|r| r.net == *g) {
            bail!("'{g}' is given as a rail and as the ground");
        }
        prog.report(rails.len() as f64 / steps, &format!("current in {g}"))?;
        // what each part puts into the ground
        let mut into: BTreeMap<String, f64> = BTreeMap::new();
        for (i, r) in rails.iter().enumerate() {
            for (((part, ..), a), d) in r.loads.iter().zip(&amps[i]).zip(&drops[i]) {
                if d.is_some() {
                    *into.entry(part.clone()).or_default() += a;
                    *into.entry(giver(i).clone()).or_default() -= a;
                }
            }
        }
        let most = into.values().fold(0.0, |m: f64, v| m.max(v.abs()));
        into.retain(|part, a| {
            let on = !b.pads_of(part, g).is_empty();
            if !on && a.abs() > 1e-9 * most {
                warnings.push(format!("{part} has no pad on '{g}': its {} A of return current is left out of the ground (for a part that feeds a rail, give 'regulator': the part the current returns to)", float(a.abs())));
            }
            on
        });
        if let Some(home) = into.iter().filter(|x| *x.1 < 0.0).min_by(|a, b| a.1.total_cmp(b.1)).map(|x| x.0.clone()) {
            let cu = NetCopper::build(b, g, &[], copper_c, MAX_PIXELS)?;
            let zero = b.pads_of(&home, g);
            let mut enter = Vec::new();
            let mut ranges = Vec::new();
            for (part, a) in into.iter().filter(|x| *x.0 != home) {
                let (e, _) = split(&cu, &zero, &b.pads_of(part, g), *a);
                if e.is_empty() {
                    warnings.push(format!("the ground pads of {part} are not joined to those of {home}: its return current is left out"));
                }
                ranges.push((part.clone(), enter.len()..enter.len() + e.len()));
                enter.extend(e);
            }
            let flow = cu.solve(b, &zero, &enter)?;
            rise.insert(home.clone(), 0.0);
            for (part, q) in ranges {
                if let Some(v) = mean(&flow, q, &enter) {
                    rise.insert(part, v);
                }
            }
            solved.push((g.clone(), cu, flow));
            reference = Some(home);
        }
    } else {
        warnings.push("no ground net found by its name: the return current is left out (give 'ground')".into());
    }

    // ---- tracks, vias and loss
    prog.report((rails.len() as f64 + 1.0) / steps, "heat of the board")?;
    let outer = |l: usize| l == 0 || l + 1 == nl;
    let mut tracks: Vec<Track> = Vec::new();
    let mut vias: Vec<(usize, P2, f64, f64, f64)> = Vec::new(); // net, place, drill, amps, rise
    let mut sources: Vec<([f64; 3], f64)> = Vec::new();
    let mut loss = Vec::new();
    for (n, (name, cu, flow)) in solved.iter().enumerate() {
        tracks.extend(track_runs(b, cu, flow, n));
        for (v, a) in cu.barrels.iter().zip(cu.barrel_currents(flow)) {
            vias.push((n, b.to_board(v.at), v.drill, a, ipc2221_rise(a, std::f64::consts::PI * v.drill * PLATING, false)));
        }
        let h = cu.heat(b, flow);
        loss.push(h.iter().map(|x| x.1).sum::<f64>());
        sources.extend(h);
        if cu.res > cu.narrowest / 2.5 {
            warnings.push(format!("'{name}' is solved on {:.2} mm pixels, coarse for its narrowest copper ({:.2} mm): thin tracks are approximate", cu.res, cu.narrowest));
        }
    }
    for t in &mut tracks {
        t.rise = ipc2221_rise(t.amps, t.width * board.layers[t.layer].1, outer(t.layer));
    }
    tracks.sort_by(|p, q| q.rise.total_cmp(&p.rise));
    vias.sort_by(|p, q| q.4.total_cmp(&p.4));

    // ---- heat of the parts: what goes in less what goes out
    let mut watts: BTreeMap<String, f64> = BTreeMap::new();
    for (i, (r, a)) in rails.iter().zip(&amps).enumerate() {
        let Some(v) = r.volts else {
            warnings.push(format!("the voltage of '{}' is not known from its name: drops in % and the heat of its parts are left out (give 'volts')", r.net));
            continue;
        };
        for ((part, ..), a) in r.loads.iter().zip(a) {
            *watts.entry(part.clone()).or_default() += v * a;
            *watts.entry(giver(i).clone()).or_default() -= v * a;
        }
    }
    // through a connector the power leaves the board, and a coil or fuse passes it on
    watts.retain(|part, w| *w > 1e-9 && !is_connector(part));
    for (part, w) in &ask.heat_w {
        if !(w.is_finite() && *w >= 0.0) {
            bail!("heat_w of {part} must be 0 W or more");
        }
        watts.insert(b.part_of(part).ok_or_else(|| anyhow!("no part '{part}' on this board (heat_w)"))?, *w);
    }
    let heat = Heat::new(board, laminate_k, ask.film)?;
    let cells = heat.at.len();
    let sheets = heat.sheet[nl - 1] + 1;
    let mut q = vec![0.0; cells * sheets];
    // the pixels outnumber the cells: find each cell once
    let mut known: std::collections::HashMap<(i64, i64), usize> = Default::default();
    for (p, w) in &sources {
        let key = ((p[0] / heat.cell[0]).floor() as i64, (p[1] / heat.cell[1]).floor() as i64);
        let l = (0..nl).min_by(|a, b| (board.heights[*a] - p[2]).abs().total_cmp(&(board.heights[*b] - p[2]).abs())).unwrap_or(0);
        q[*known.entry(key).or_insert_with(|| heat.cell_at([p[0], p[1]])) + heat.sheet[l] * cells] += w;
    }
    let copper_rise = heat.rise(&q)?;
    let side = |f: &Footprint| if f.bottom { (sheets - 1) * cells } else { 0 };
    let foot = |part: &str| board.footprints.iter().find(|f| f.reference == part);
    for (part, w) in &watts {
        if let Some(f) = foot(part) {
            let under = heat.under(f.lo, f.hi);
            under.iter().for_each(|&k| q[k + side(f)] += w / under.len() as f64);
        }
    }
    let total_rise = heat.rise(&q)?;
    // on the copper layers
    let hottest = heat.sheet.iter().flat_map(|l| l * cells..(l + 1) * cells).max_by(|a, b| total_rise[*a].total_cmp(&total_rise[*b])).unwrap_or(0);
    let hot_layer = heat.sheet.iter().position(|l| *l == hottest / cells).unwrap_or(0);
    let copper_max = copper_rise.iter().copied().fold(0.0, f64::max);

    // ---- answer
    let two = |p: P2| p.map(|v| float((v * 1e3).round() / 1e3));
    let mut spots: Vec<Spot> = Vec::new();
    let mut ok = true;
    let mut worst: Option<(f64, String, String)> = None;
    let mut worst_mv = 0.0f64;
    let mut out_rails = Vec::new();
    // rails whose current is a guess in part, their own or that of a rail they feed
    let mut shaky: Vec<bool> = rails.iter().map(|r| r.why.iter().flatten().any(|w| w.starts_with(How::Guess.name()))).collect();
    for _ in 0..rails.len() {
        for i in 0..rails.len() {
            shaky[i] = shaky[i] || rails[i].loads.iter().filter(|l| l.2.is_none()).any(|l| (0..rails.len()).any(|q| q != i && shaky[q] && (rails[q].regulator == l.0 || b.pads[rails[q].source[0]].reference == l.0)));
        }
    }
    let sure = |net: usize| shaky.get(net).map_or(!shaky.contains(&true), |s| !s);
    let centre = |pads: &[usize]| pads.iter().map(|p| b.to_board(b.pads[*p].centre)).fold([0.0; 2], |s, p| [s[0] + p[0] / pads.len() as f64, s[1] + p[1] / pads.len() as f64]);
    for (i, r) in rails.iter().enumerate() {
        // the ground that the rail's voltage is measured from: behind links, that of the part that makes it
        let mut maker = i;
        for _ in 0..rails.len() {
            maker = link[maker].filter(|_| !rise.contains_key(&rails[maker].regulator)).unwrap_or(maker);
        }
        let home = rise.get(&rails[maker].regulator).copied().unwrap_or(0.0);
        let mut loads = Vec::new();
        for ((((part, pads, given), a), d), why) in r.loads.iter().zip(&amps[i]).zip(&drops[i]).zip(&r.why) {
            let Some(d) = d else {
                ok = false;
                spots.push(Spot { at: centre(pads), layer: None, text: format!("{part} on {}: no copper joins it to {}, which feeds it (a missing track, or a zone that is not filled)", r.net, b.pads[r.source[0]].reference), hot: true, grade: f64::INFINITY, sure: true });
                loads.push(json!({"part": part, "amps": float(*a), "estimate": why, "joined": false}));
                continue;
            };
            let back = rise.get(part).map(|v| v - home);
            let all = d + back.unwrap_or(0.0);
            worst_mv = worst_mv.max(all * 1e3);
            let percent = r.volts.map(|v| 100.0 * all / v);
            let fine = percent.map(|p| p <= ask.max_drop_percent);
            if let Some(p) = percent
                && worst.as_ref().is_none_or(|w| p > w.0)
            {
                worst = Some((p, part.clone(), r.net.clone()));
            }
            if fine == Some(false) {
                ok = false;
                spots.push(Spot { at: centre(pads), layer: None, text: format!("{part} gets {:.3} V of {} V on {}", r.volts.unwrap_or(0.0) - all, float(r.volts.unwrap_or(0.0)), r.net), hot: true, grade: percent.unwrap_or(0.0) / ask.max_drop_percent, sure: sure(i) });
            }
            loads.push(json!({
                "part": part, "amps": float(*a), "amps_worked_out": given.is_none(), "estimate": why, "joined": true, "pads": pads.len(),
                "rail_drop_mv": float(d * 1e3), "ground_rise_mv": back.map(|v| float(v * 1e3)), "total_drop_mv": float(all * 1e3),
                "drop_percent": percent.map(float), "volts_at_part": r.volts.map(|v| float(v - all)), "within_limit": fine,
            }));
        }
        out_rails.push(json!({"net": r.net, "volts": r.volts, "source": ask.rails[i].source, "regulator": r.regulator, "amps": float(amps[i].iter().sum()), "copper_loss_w": float(loss[i]), "loads": loads}));
    }
    let long = |t: &&Track| t.length >= SHORT_MM;
    for t in tracks.iter().filter(long).filter(|t| t.rise > WARM).take(12) {
        spots.push(Spot { at: t.at, layer: Some(t.layer), text: format!("{}: {:.2} A in a {:.2} mm track, about {:.0} °C hotter; {:.2} mm wide keeps it to 10 °C", solved[t.net].0, t.amps, t.width, t.rise, ipc2221_width(t.amps, board.layers[t.layer].1, WARM, outer(t.layer))), hot: t.rise > HOT, grade: t.rise / WARM, sure: sure(t.net) });
    }
    for v in vias.iter().filter(|v| v.4 > WARM).take(8) {
        spots.push(Spot { at: v.1, layer: None, text: format!("{}: {:.2} A in one via or hole ({:.2} mm drill), about {:.0} °C hotter; add more beside it", solved[v.0].0, v.3, v.2, v.4), hot: v.4 > HOT, grade: v.4 / WARM, sure: sure(v.0) });
    }
    if spots.iter().any(|s| s.hot) {
        ok = false;
    }
    let peak = solved.iter().map(|(n, cu, f)| (cu.peak_density(f), n)).max_by(|a, b| a.0.0.total_cmp(&b.0.0));
    let mut quantities = vec![json!({"name": "Largest drop", "value": float(worst_mv), "unit": "mV"})];
    if let Some(w) = &worst {
        quantities.push(json!({"name": "Largest drop of the rail's voltage", "value": float(w.0), "unit": "%"}));
    }
    let track_top = tracks.iter().find(long).map_or(0.0, |t| t.rise);
    let via_top = vias.first().map_or((0.0, 0.0), |v| (v.3, v.4));
    let copper_loss: f64 = loss.iter().sum();
    for (name, value, unit) in [
        ("Copper loss", copper_loss, "W"),
        ("Hottest place on the board", ask.ambient_c + total_rise[hottest], "°C"),
        ("Warming by the copper loss alone", copper_max, "°C"),
        ("Largest warming of a track (IPC-2221)", track_top, "°C"),
        ("Largest warming of a via", via_top.1, "°C"),
        ("Weak spots", spots.len() as f64, ""),
    ] {
        quantities.push(json!({"name": name, "value": float(value), "unit": unit}));
    }
    let used: Vec<&str> = rails.iter().flat_map(|r| r.loads.iter().map(|l| l.0.as_str()).chain([r.regulator.as_str(), b.pads[r.source[0]].reference.as_str()])).collect();
    let mut warm_parts: Vec<(f64, Value)> = watts
        .iter()
        .filter_map(|(part, w)| {
            let f = foot(part)?;
            let t = heat.under(f.lo, f.hi).into_iter().map(|k| total_rise[k + side(f)]).fold(0.0, f64::max) + ask.ambient_c;
            Some((t, json!({"part": part, "heat_w": float(*w), "board_under_it_c": float(t)})))
        })
        .collect();
    warm_parts.sort_by(|a, b| b.0.total_cmp(&a.0));
    let answer = json!({
        "ok": ok,
        "rails": out_rails,
        "ground": reference.as_ref().map(|r| json!({"net": ground, "zero_at": r, "highest_mv": float(rise.values().copied().fold(0.0, f64::max) * 1e3), "copper_loss_w": loss.last().map(|v| float(*v))})),
        "worst_drop": worst.map(|(p, part, net)| json!({"percent": float(p), "part": part, "net": net, "limit_percent": ask.max_drop_percent})),
        "weak_spots": spots.iter().enumerate().map(|(i, s)| json!({"nr": i + 1, "at_mm": two(s.at), "layer": s.layer.map(|l| &board.layers[l].0), "what": s.text, "severity": if s.hot { "fix" } else { "look" }})).collect::<Vec<_>>(),
        "tracks": tracks.iter().filter(long).take(10).map(|t| json!({"net": solved[t.net].0, "layer": board.layers[t.layer].0, "at_mm": two(t.at), "width_mm": float(t.width), "length_mm": float(t.length), "amps": float(t.amps), "ipc2221_rise_c": float(t.rise), "width_for_10c_mm": float(ipc2221_width(t.amps, board.layers[t.layer].1, WARM, outer(t.layer)))})).collect::<Vec<_>>(),
        "vias": vias.iter().filter(|v| v.3 > 0.0).take(5).map(|v| json!({"net": solved[v.0].0, "at_mm": two(v.1), "drill_mm": float(v.2), "amps": float(v.3), "rise_c": float(v.4)})).collect::<Vec<_>>(),
        "peak_current_density": peak.map(|((d, l, p), n)| json!({"a_per_mm2": float(d), "net": n, "layer": board.layers[l].0, "at_mm": two(b.to_board(p))})),
        "copper_loss_w": float(copper_loss),
        "temperature": {"ambient_c": ask.ambient_c, "hottest_c": float(ask.ambient_c + total_rise[hottest]), "at_mm": two(heat.centre(hottest % cells)), "layer": board.layers[hot_layer].0, "copper_alone_adds_c": float(copper_max), "parts": warm_parts.into_iter().map(|p| p.1).collect::<Vec<_>>()},
        "quantities": quantities,
        "warnings": warnings,
        "note": "Direct current only. Drops include the way back through the ground. Track and via warming is IPC-2221's for a long conductor alone; the board temperature is an estimate for a flat board in air, below the parts, not at their junctions.",
    });

    // ---- maps
    let res = (board.size[0].max(board.size[1]) / MAP).max(0.02);
    let (w, h) = ((board.size[0] / res).ceil().max(1.0) as usize, (board.size[1] / res).ceil().max(1.0) as usize);
    let place = |x: usize, y: usize| [(x as f64 + 0.5) * res, board.size[1] - (y as f64 + 0.5) * res];
    let inside: Vec<bool> = (0..w * h).map(|k| place(k % w, k / w)).map(|p| board.inside(p[0], p[1])).collect();
    let mut sheets: Vec<Sheet> = (0..nl).map(|_| Sheet { net: vec![NONE; w * h], other: vec![false; w * h], mv: vec![0.0; w * h], density: vec![0.0; w * h] }).collect();
    let half = res.max(board.res) / 2.0;
    for k in 0..w * h {
        let p = place(k % w, k / w);
        for (s, f) in sheets.iter_mut().zip(board.column(p[0] - half, p[1] - half, p[0] + half, p[1] + half).0) {
            s.other[k] = f >= 0.5;
        }
    }
    let mut strong: Vec<f32> = Vec::new();
    let mut top_mv = 0.0f64;
    for (n, (_, cu, flow)) in solved.iter().enumerate() {
        let density: Vec<f32> = (0..cu.nodes.len()).map(|k| if flow.live[k] { cu.density(flow, k) as f32 } else { 0.0 }).collect();
        top_mv = flow.v.iter().fold(top_mv, |m, v| m.max(v.abs() * 1e3));
        strong.extend(density.iter().filter(|d| **d > 0.0));
        // every pixel of the map that lies on this copper, then the strongest current that falls into each
        for k in 0..w * h {
            let p = place(k % w, k / w);
            let file = [p[0] + board.frame[0], board.frame[1] - p[1]];
            for (l, s) in sheets.iter_mut().enumerate() {
                if let Some(q) = cu.node_at(l, file) {
                    (s.net[k], s.mv[k], s.density[k]) = (if flow.live[q] { n as u8 } else { NONE }, (flow.v[q].abs() * 1e3) as f32, density[q]);
                    s.other[k] = true;
                }
            }
        }
        for (q, c) in cu.nodes.iter().enumerate().filter(|(q, _)| flow.live[*q]) {
            let p = b.to_board(cu.centre(q));
            let (x, y) = ((p[0] / res) as usize, ((board.size[1] - p[1]).max(0.0) / res) as usize);
            if x < w && y < h {
                let (s, k) = (&mut sheets[c[2] as usize], x + y * w);
                if s.net[k] == NONE {
                    (s.net[k], s.mv[k]) = (n as u8, (flow.v[q].abs() * 1e3) as f32);
                }
                if s.net[k] == n as u8 {
                    s.density[k] = s.density[k].max(density[q]);
                }
            }
        }
    }
    // a few pixels at sharp corners would squeeze all the rest into one colour
    strong.sort_by(f32::total_cmp);
    let high = strong.get(strong.len().saturating_sub(1) * 995 / 1000).copied().unwrap_or(1.0) as f64;
    let lowest = total_rise.iter().copied().fold(f64::INFINITY, f64::min);
    let parts = board.footprints.iter().filter(|f| used.contains(&f.reference.as_str())).map(|f| (f.reference.clone(), f.lo, f.hi)).collect();
    let mut power = Power {
        answer,
        path: board.path.clone(),
        nets: solved.into_iter().map(|s| s.0).collect(),
        layers: board.layers.iter().map(|l| l.0.clone()).collect(),
        size: board.size,
        spots,
        w,
        h,
        res,
        inside,
        sheets,
        temp: vec![],
        heat,
        top: [round_up(top_mv), round_up(high)],
        range: (ask.ambient_c + lowest, ask.ambient_c + total_rise[hottest].max(lowest + 0.1)),
        parts,
    };
    power.temp = total_rise.into_iter().map(|t| t + ask.ambient_c).collect();
    Ok(power)
}

/// Tracks of a net as they run: pieces that follow each other with the same width and current are one.
fn track_runs(b: &BoardNets, cu: &NetCopper, flow: &Flow, net: usize) -> Vec<Track> {
    let len = |t: &(usize, P2, P2, f64)| (t.2[0] - t.1[0]).hypot(t.2[1] - t.1[1]);
    let amps: Vec<f64> = cu.tracks.iter().map(|t| if len(t) < 2.0 * cu.res { f64::NAN } else { cu.through(flow, t.0, t.1, t.2, t.3) }).collect();
    let mut head: Vec<usize> = (0..cu.tracks.len()).collect();
    fn root(h: &mut [usize], mut i: usize) -> usize {
        while h[i] != i {
            h[i] = h[h[i]];
            i = h[i];
        }
        i
    }
    let key = |l: usize, p: P2| (l, (p[0] * 1e4).round() as i64, (p[1] * 1e4).round() as i64);
    let mut ends: std::collections::HashMap<(usize, i64, i64), Vec<usize>> = Default::default();
    for (i, t) in cu.tracks.iter().enumerate() {
        for p in [t.1, t.2] {
            ends.entry(key(t.0, p)).or_default().push(i);
        }
    }
    for at in ends.values() {
        for (n, &i) in at.iter().enumerate() {
            for &j in &at[n + 1..] {
                let same = amps[i].is_nan() || amps[j].is_nan() || (amps[i] - amps[j]).abs() <= 0.05 * amps[i].max(amps[j]);
                if at.len() == 2 && same && (cu.tracks[i].3 - cu.tracks[j].3).abs() < 1e-6 {
                    let (p, q) = (root(&mut head, i), root(&mut head, j));
                    head[p] = q;
                }
            }
        }
    }
    let mut runs: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..cu.tracks.len() {
        runs.entry(root(&mut head, i)).or_default().push(i);
    }
    runs.into_values()
        .filter_map(|r| {
            let long = *r.iter().filter(|i| !amps[**i].is_nan()).max_by(|p, q| len(&cu.tracks[**p]).total_cmp(&len(&cu.tracks[**q])))?;
            let t = &cu.tracks[long];
            let length = r.iter().map(|i| len(&cu.tracks[*i])).sum::<f64>();
            // pieces shorter than their width carry no meaningful "track current"
            (length >= t.3 && amps[long] > 0.0).then(|| Track { net, layer: t.0, width: t.3, length, amps: amps[long], rise: 0.0, at: b.to_board([(t.1[0] + t.2[0]) / 2.0, (t.1[1] + t.2[1]) / 2.0]) })
        })
        .collect()
}

/// A map as a picture, and where the board lies on it.
pub struct Picture {
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
    /// Pixels per mm, and the picture's place of the board's upper left corner.
    pub zoom: f64,
    pub origin: P2,
}

impl Picture {
    pub fn place(&self, size: P2, p: P2) -> P2 {
        [self.origin[0] + p[0] * self.zoom, self.origin[1] + (size[1] - p[1]) * self.zoom]
    }
    pub fn png(&self) -> Result<Vec<u8>> {
        png_bytes(&self.rgba, self.w, self.h)
    }
}

impl Power {
    /// Parts that feed or draw: name, lower left and upper right corner.
    pub fn parts(&self) -> &[(String, P2, P2)] {
        &self.parts
    }

    /// The colour scale of a map: lowest and highest value.
    pub fn scale(&self, show: Show) -> (f64, f64) {
        match show {
            Show::Drop => (0.0, self.top[0]),
            Show::Current => (0.0, self.top[1]),
            Show::Heat => self.range,
        }
    }

    /// Net (None on the heat map) and value at a place on the board.
    pub fn value(&self, show: Show, layer: usize, p: P2) -> Option<(Option<&str>, f64)> {
        let (x, y) = ((p[0] / self.res).floor(), ((self.size[1] - p[1]) / self.res).floor());
        if x < 0.0 || y < 0.0 || x >= self.w as f64 || y >= self.h as f64 {
            return None;
        }
        let k = x as usize + y as usize * self.w;
        if show == Show::Heat {
            return self.inside[k].then(|| (None, self.temp[self.heat.cell_at(p) + self.heat.sheet[layer.min(self.sheets.len() - 1)] * self.heat.at.len()]));
        }
        let s = self.sheets.get(layer)?;
        let name = self.nets.get(s.net[k] as usize)?;
        Some((Some(name.as_str()), if show == Show::Drop { s.mv[k] } else { s.density[k] } as f64))
    }

    /// The layer with the most loss-making current: a good one to show first.
    pub fn busiest_layer(&self) -> usize {
        let sum = |s: &Sheet| s.density.iter().map(|d| *d as f64).sum::<f64>();
        (0..self.sheets.len()).max_by(|a, b| sum(&self.sheets[*a]).total_cmp(&sum(&self.sheets[*b]))).unwrap_or(0)
    }

    /// `labels`: with a legend, part outlines and names, and numbered weak spots; without them only the board.
    pub fn draw(&self, show: Show, layer: usize, w: usize, h: usize, labels: bool, dark: bool) -> Picture {
        let left = if !labels { 0.0 } else if w >= 900 { 130.0 } else { 85.0 };
        let pad = if labels { 14.0 } else { 0.0 };
        let zoom = ((w as f64 - left - 2.0 * pad) / self.size[0]).min((h as f64 - 2.0 * pad) / self.size[1]).max(1e-6);
        let origin = [left + (w as f64 - left - self.size[0] * zoom) / 2.0, (h as f64 - self.size[1] * zoom) / 2.0];
        let bg = crate::render::background_mid(dark);
        let (blank, metal) = if dark { ([38, 48, 46], [84, 92, 96]) } else { ([222, 232, 224], [176, 184, 184]) };
        let (lo, hi) = self.scale(show);
        let sheet = &self.sheets[layer.min(self.sheets.len() - 1)];
        let mut pic = Picture { w, h, rgba: vec![255; w * h * 4], zoom, origin };
        const SS: usize = 2;
        for y in 0..h {
            for x in 0..w {
                let mut sum = [0u32; 3];
                for s in 0..SS * SS {
                    let q = [x as f64 + ((s % SS) as f64 + 0.5) / SS as f64, y as f64 + ((s / SS) as f64 + 0.5) / SS as f64];
                    let (i, j) = ((q[0] - origin[0]) / (zoom * self.res), (q[1] - origin[1]) / (zoom * self.res));
                    let c = if i < 0.0 || j < 0.0 || i >= self.w as f64 || j >= self.h as f64 || !self.inside[i as usize + j as usize * self.w] {
                        bg
                    } else {
                        let k = i as usize + j as usize * self.w;
                        match show {
                            Show::Heat => {
                                let c = band_color((self.smooth(layer.min(self.sheets.len() - 1), [i * self.res, self.size[1] - j * self.res]) - lo) / (hi - lo));
                                // copper shows through a little
                                if sheet.other[k] { c } else { c.map(|v| (v as u32 * 82 / 100) as u8) }
                            }
                            _ if sheet.net[k] == NONE => if sheet.other[k] { metal } else { blank },
                            Show::Drop => band_color(sheet.mv[k] as f64 / hi),
                            Show::Current => band_color(sheet.density[k] as f64 / hi),
                        }
                    };
                    (0..3).for_each(|a| sum[a] += c[a] as u32);
                }
                let o = (y * w + x) * 4;
                (0..3).for_each(|a| pic.rgba[o + a] = (sum[a] / (SS * SS) as u32) as u8);
            }
        }
        if labels {
            let ink = if dark { [235, 238, 245] } else { [20, 22, 30] };
            for (name, a, b) in &self.parts {
                let (p, q) = (pic.place(self.size, [a[0], b[1]]), pic.place(self.size, [b[0], a[1]]));
                outline(&mut pic, p, q, ink);
                let at = [((p[0] + q[0]) / 2.0 - 3.0 * name.len() as f64).max(0.0) as usize, ((p[1] + q[1]) / 2.0 - 4.0).max(0.0) as usize];
                let (w, h) = (pic.w, pic.h);
                let halo = if dark { [20, 22, 30] } else { [250; 3] };
                for (dx, dy) in [(0, 1), (2, 1), (1, 0), (1, 2)] {
                    draw_text(&mut pic.rgba, w, h, (at[0] + dx).saturating_sub(1), (at[1] + dy).saturating_sub(1), name, 1, halo);
                }
                draw_text(&mut pic.rgba, w, h, at[0], at[1], name, 1, ink);
            }
            for (i, s) in self.spots.iter().enumerate().filter(|(_, s)| s.layer.is_none_or(|l| l == layer)) {
                let c = pic.place(self.size, s.at);
                let text = (i + 1).to_string();
                let r = 6.0 + 3.0 * text.len() as f64;
                disc(&mut pic, c, r + 1.5, [255; 3]);
                disc(&mut pic, c, r, if s.hot { [205, 35, 55] } else { [205, 120, 0] });
                let (w, h) = (pic.w, pic.h);
                draw_text(&mut pic.rgba, w, h, (c[0] - 3.0 * text.len() as f64 + 0.5).max(0.0) as usize, (c[1] - 3.5).max(0.0) as usize, &text, 1, [255; 3]);
            }
            draw_legend(&mut pic.rgba, w, h, (lo, hi), false, show.unit(), dark);
        }
        pic
    }

    /// Temperature between the middles of the cells.
    fn smooth(&self, layer: usize, p: P2) -> f64 {
        let h = &self.heat;
        let (u, v) = (p[0] / h.cell[0] - 0.5, p[1] / h.cell[1] - 0.5);
        let (i, j) = (u.floor(), v.floor());
        let (mut sum, mut weight) = (0.0, 0.0);
        for (di, dj) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
            let (a, b) = (i + di, j + dj);
            if a < 0.0 || b < 0.0 || a >= h.nx as f64 || b >= h.ny as f64 {
                continue;
            }
            let k = h.id[a as usize + b as usize * h.nx];
            if k != u32::MAX {
                let w = (1.0 - (u - a).abs()) * (1.0 - (v - b).abs()) + 1e-9;
                sum += w * self.temp[k as usize + h.sheet[layer] * h.at.len()];
                weight += w;
            }
        }
        if weight > 0.0 { sum / weight } else { self.range.0 }
    }
}

fn dot(p: &mut Picture, x: f64, y: f64, c: [u8; 3]) {
    if x >= 0.0 && y >= 0.0 && x < p.w as f64 && y < p.h as f64 {
        let o = (y as usize * p.w + x as usize) * 4;
        p.rgba[o..o + 3].copy_from_slice(&c);
    }
}
pub(super) fn outline(p: &mut Picture, a: P2, b: P2, c: [u8; 3]) {
    for x in a[0] as i64..=b[0] as i64 {
        dot(p, x as f64, a[1], c);
        dot(p, x as f64, b[1], c);
    }
    for y in a[1] as i64..=b[1] as i64 {
        dot(p, a[0], y as f64, c);
        dot(p, b[0], y as f64, c);
    }
}
pub(super) fn disc(p: &mut Picture, at: P2, r: f64, c: [u8; 3]) {
    let n = r.ceil() as i64;
    for y in -n..=n {
        for x in -n..=n {
            if ((x * x + y * y) as f64) <= r * r {
                dot(p, at[0] + x as f64, at[1] + y as f64, c);
            }
        }
    }
}
