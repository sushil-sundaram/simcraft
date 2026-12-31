//! All checks of a board together: what the five of them found, in one order.
//!
//! Every weak spot carries how far it is past its own limit, as a factor (`Spot::grade`). What must be fixed comes first,
//! then what rests on more than a guess, then what is farthest past its limit.

use super::emissions::Emissions;
use super::eyes::Eyes;
use super::power::{Picture, Power, Spot, disc};
use super::signals::{Show, Signals};
use super::supply::Supply;
use crate::render::draw_text;
use crate::results::float;
use serde_json::{Value, json};
use std::sync::Arc;

/// Problems in the answer; the window shows all.
const LISTED: usize = 60;
/// A larger factor says no more than "far too much".
const FAR: f64 = 99.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Check {
    Power,
    Signals,
    Eyes,
    Supply,
    Emissions,
}
impl Check {
    /// In the order they run: the later ones use what was typed for the earlier ones.
    pub const ALL: [Check; 5] = [Check::Power, Check::Supply, Check::Signals, Check::Emissions, Check::Eyes];
    pub fn name(self) -> &'static str {
        ["Power", "Signals", "Eyes", "Supply noise", "EMI"][self as usize]
    }
    /// Its tool, and its name in what `pcb_check` takes with "pcb_" before it.
    pub fn tool(self) -> &'static str {
        ["pcb_power", "pcb_signals", "pcb_eyes", "pcb_supply", "pcb_emissions"][self as usize]
    }
    pub fn key(self) -> &'static str {
        &self.tool()[4..]
    }
}

/// The last answer of each check, as far as there is one.
#[derive(Clone, Default)]
pub struct Found {
    pub power: Option<Arc<Power>>,
    pub signals: Option<Arc<Signals>>,
    pub eyes: Option<Arc<Eyes>>,
    pub supply: Option<Arc<Supply>>,
    pub emissions: Option<Arc<Emissions>>,
}

/// What the last run of all checks could not do.
#[derive(Debug, Clone, Default)]
pub struct Run {
    pub path: String,
    pub failed: Vec<(Check, String)>,
}

/// A weak spot of one of the checks.
#[derive(Clone, Copy)]
pub struct Problem<'a> {
    pub check: Check,
    /// Its place in that check's own list.
    pub index: usize,
    pub spot: &'a Spot,
}
impl Problem<'_> {
    /// Must be fixed: bad enough, and not on a guess alone.
    pub fn fix(&self) -> bool {
        self.spot.hot && self.spot.sure
    }
    /// How far past its limit, in words.
    pub fn grade(&self) -> String {
        let g = self.spot.grade;
        if g > FAR { "far past".into() } else if g < 9.95 { format!("{g:.1} ×") } else { format!("{g:.0} ×") }
    }
}

impl Found {
    /// Only what belongs to this board.
    pub fn of(mut self, path: &str) -> Found {
        self.power = self.power.filter(|r| r.path == path);
        self.signals = self.signals.filter(|r| r.path == path);
        self.eyes = self.eyes.filter(|r| r.path == path);
        self.supply = self.supply.filter(|r| r.path == path);
        self.emissions = self.emissions.filter(|r| r.path == path);
        self
    }
    /// Answer, weak spots and layers of a check.
    pub fn get(&self, c: Check) -> Option<(&Value, &[Spot], &[String])> {
        Some(match c {
            Check::Power => self.power.as_ref().map(|r| (&r.answer, &r.spots[..], &r.layers[..]))?,
            Check::Signals => self.signals.as_ref().map(|r| (&r.answer, &r.spots[..], &r.layers[..]))?,
            Check::Eyes => self.eyes.as_ref().map(|r| (&r.answer, &r.spots[..], &r.layers[..]))?,
            Check::Supply => self.supply.as_ref().map(|r| (&r.answer, &r.spots[..], &r.layers[..]))?,
            Check::Emissions => self.emissions.as_ref().map(|r| (&r.answer, &r.spots[..], &r.layers[..]))?,
        })
    }
    pub fn any(&self) -> bool {
        Check::ALL.iter().any(|c| self.get(*c).is_some())
    }
    /// All weak spots, the worst first.
    pub fn problems(&self) -> Vec<Problem<'_>> {
        let mut all: Vec<Problem> = Check::ALL.iter().filter_map(|c| Some((*c, self.get(*c)?.1))).flat_map(|(check, s)| s.iter().enumerate().map(move |(index, spot)| Problem { check, index, spot })).collect();
        all.sort_by(|a, b| b.fix().cmp(&a.fix()).then(b.spot.sure.cmp(&a.spot.sure)).then(b.spot.grade.total_cmp(&a.spot.grade)));
        all
    }
    /// How many problems of a check must be fixed, and how many are only worth a look.
    pub fn count(&self, c: Check) -> (usize, usize) {
        let spots = self.get(c).map_or(&[][..], |r| r.1);
        let fix = spots.iter().filter(|s| s.hot && s.sure).count();
        (fix, spots.len() - fix)
    }

    pub fn answer(&self, failed: &[(Check, String)]) -> Value {
        let all = self.problems();
        let fix = all.iter().filter(|p| p.fix()).count();
        let two = |v: f64| float((v * 100.0).round() / 100.0);
        let checks: Vec<Value> = Check::ALL
            .iter()
            .map(|c| {
                let why = failed.iter().find(|f| f.0 == *c).map(|f| &f.1);
                let (fix, look) = self.count(*c);
                match self.get(*c).filter(|_| why.is_none()) {
                    Some((a, ..)) => json!({"check": c.name(), "tool": c.tool(), "ran": true, "to_fix": fix, "to_look_at": look, "quantities": a["quantities"], "warnings": a["warnings"]}),
                    None => json!({"check": c.name(), "tool": c.tool(), "ran": false, "why": why}),
                }
            })
            .collect();
        let list: Vec<Value> = all
            .iter()
            .take(LISTED)
            .enumerate()
            .map(|(i, p)| {
                let layer = p.spot.layer.and_then(|l| self.get(p.check)?.2.get(l));
                json!({
                    "nr": i + 1, "check": p.check.name(), "tool": p.check.tool(), "nr_there": p.index + 1, "severity": if p.fix() { "fix" } else { "look" },
                    "times_the_limit": two(p.spot.grade.min(FAR)), "rests_on_a_guess": !p.spot.sure, "at_mm": p.spot.at.map(two), "layer": layer, "what": p.spot.text,
                })
            })
            .collect();
        json!({
            "ok": fix == 0,
            "problems": list,
            "problems_left_out": all.len().saturating_sub(LISTED),
            "checks": checks,
            "quantities": [
                {"name": "To fix", "value": fix, "unit": ""},
                {"name": "To look at", "value": all.len() - fix, "unit": ""},
                {"name": "Checks that ran", "value": Check::ALL.len() - failed.len(), "unit": ""},
                {"name": "Checks that could not run", "value": failed.len(), "unit": ""},
            ],
            "note": "Worst first: what must be fixed, then what rests on more than a guess, each by how many times it is past its own limit. The factor puts problems of different kinds in an order; it does not say that they do equal harm. Inputs are estimates until they are given; each check's warnings say which.",
        })
    }

    /// The bare copper of a layer, of whichever check has it.
    pub fn draw(&self, layer: usize, w: usize, h: usize, dark: bool) -> Option<Picture> {
        if let Some(r) = &self.signals {
            return Some(r.draw(Show::Impedance, layer, w, h, false, dark));
        }
        if let Some(r) = &self.eyes {
            return Some(r.draw(layer, w, h, false, dark));
        }
        if let Some(r) = &self.emissions {
            return Some(r.draw(layer, w, h, false, dark));
        }
        if let Some(r) = &self.supply {
            return Some(r.draw(layer, None, w, h, false, dark));
        }
        self.power.as_ref().map(|r| r.draw(super::power::Show::Drop, layer, w, h, false, dark))
    }
    /// Size [mm] and layers of the board.
    pub fn board(&self) -> Option<([f64; 2], &[String])> {
        let size = [self.power.as_ref().map(|r| r.size), self.signals.as_ref().map(|r| r.size), self.eyes.as_ref().map(|r| r.size), self.supply.as_ref().map(|r| r.size), self.emissions.as_ref().map(|r| r.size)];
        Some((size.into_iter().flatten().next()?, Check::ALL.iter().find_map(|c| self.get(*c))?.2))
    }
    /// The board with all problems numbered as in the answer.
    pub fn picture(&self, layer: usize, w: usize, h: usize, dark: bool) -> Option<Picture> {
        let (size, _) = self.board()?;
        let mut pic = self.draw(layer, w, h, dark)?;
        for (i, p) in self.problems().iter().enumerate().take(LISTED).collect::<Vec<_>>().into_iter().rev() {
            let c = pic.place(size, p.spot.at);
            let text = (i + 1).to_string();
            let r = 6.0 + 3.0 * text.len() as f64;
            disc(&mut pic, c, r + 1.5, [255; 3]);
            disc(&mut pic, c, r, if p.fix() { [205, 35, 55] } else { [205, 120, 0] });
            draw_text(&mut pic.rgba, w, h, (c[0] - 3.0 * text.len() as f64 + 0.5).max(0.0) as usize, (c[1] - 3.5).max(0.0) as usize, &text, 1, [255; 3]);
        }
        Some(pic)
    }
}
