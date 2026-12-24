//! Many outcomes: how a part is made (shared with the topology form), the list of mixes, and the table and chart.

use super::theme::{Pal, card, primary};
use super::{Form, SimApp};
use crate::explore::{GOALS, MAX_OUTCOMES, goal_label, process_label};
use crate::render;
use crate::study::Study;
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, pos2, vec2};
use serde_json::{Value, json};

const SIDES: [&str; 6] = ["+x", "-x", "+y", "-y", "+z", "-z"];
const PROCESSES: [(&str, &str); 6] = [("", "Any"), ("fdm", "3D print, layers (FDM)"), ("sls", "3D print, powder (SLS)"), ("milling", "Milling"), ("extrusion", "Extrusion"), ("sheet", "Flat sheet")];

/// How a part is made ("": any way), member sizes, and the settings of each process.
#[derive(Clone, Debug, PartialEq)]
pub struct MakingUi {
    /// A lattice sets the thickness itself: no member sizes.
    pub lattice: bool,
    pub process: String,
    pub min_member: (bool, f64),
    pub max_member: (bool, f64),
    pub build_dir: usize,
    pub overhang: f64,
    pub tool_dirs: [bool; 6],
    pub tool_d: f64,
    pub line_axis: usize,
    pub sheet_t: f64,
}

impl Default for MakingUi {
    fn default() -> Self {
        MakingUi { lattice: false, process: String::new(), min_member: (false, 3.0), max_member: (false, 12.0), build_dir: 4, overhang: 45.0, tool_dirs: [false, false, false, false, true, true], tool_d: 6.0, line_axis: 2, sheet_t: 3.0 }
    }
}

impl MakingUi {
    /// The settings; true when a process was just chosen. `ls` and `suffix`: the length unit.
    pub fn ui(&mut self, ui: &mut egui::Ui, p: &Pal, id: usize, ls: f64, suffix: &str) -> bool {
        let mut chosen = false;
        let len = |ui: &mut egui::Ui, on: bool, v: &mut f64, prefix: &str| {
            let mut x = *v * ls;
            if ui.add_enabled(on, egui::DragValue::new(&mut x).speed(0.1).range(0.0..=1e6).prefix(prefix).suffix(suffix)).changed() {
                *v = x / ls;
            }
        };
        ui.horizontal(|ui| {
            ui.label("Made by");
            egui::ComboBox::from_id_salt(("topo-process", id)).width(190.0).selected_text(PROCESSES.iter().find(|x| x.0 == self.process).map_or("Any", |x| x.1)).show_ui(ui, |ui| {
                for (k, n) in PROCESSES {
                    chosen |= ui.selectable_value(&mut self.process, k.to_string(), n).clicked() && !k.is_empty();
                }
            });
        });
        match self.process.as_str() {
            "fdm" => {
                ui.horizontal(|ui| {
                    ui.label("Up is");
                    egui::ComboBox::from_id_salt(("topo-up", id)).width(50.0).selected_text(SIDES[self.build_dir]).show_ui(ui, |ui| {
                        for (i, n) in SIDES.iter().enumerate() {
                            ui.selectable_value(&mut self.build_dir, i, *n);
                        }
                    });
                    ui.label("overhang up to");
                    ui.add(egui::DragValue::new(&mut self.overhang).speed(1.0).range(26.0..=80.0).suffix("°")).on_hover_text("Measured from the vertical. Held to the next lower of 27, 35, 45, 55 and 63°.");
                });
            }
            "sls" => {
                ui.label(RichText::new("No enclosed cavities, so that powder can get out.").small().color(p.weak));
            }
            "milling" => {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Tool from");
                    for (on, n) in self.tool_dirs.iter_mut().zip(SIDES) {
                        ui.checkbox(on, n);
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Smallest tool");
                    len(ui, true, &mut self.tool_d, "⌀ ");
                });
            }
            "extrusion" | "sheet" => {
                ui.horizontal(|ui| {
                    ui.label(if self.process == "sheet" { "Thickness across" } else { "Profile along" });
                    for (i, n) in ["x", "y", "z"].into_iter().enumerate() {
                        ui.selectable_value(&mut self.line_axis, i, n);
                    }
                    if self.process == "sheet" {
                        len(ui, true, &mut self.sheet_t, "");
                    }
                });
            }
            _ => {}
        }
        for (v, n) in [(&mut self.min_member, "Members at least"), (&mut self.max_member, "Members at most")] {
            ui.add_enabled_ui(!self.lattice, |ui| {
                ui.horizontal(|ui| {
                    ui.checkbox(&mut v.0, n).on_disabled_hover_text("The lattice's walls and skin set the thickness.");
                    len(ui, v.0, &mut v.1, "");
                });
            });
        }
        chosen
    }

    /// The `manufacturing` argument.
    pub fn json(&self) -> Value {
        let mut m = json!({});
        if !self.process.is_empty() {
            m["process"] = json!(self.process);
        }
        match self.process.as_str() {
            "fdm" => {
                m["direction"] = json!(SIDES[self.build_dir]);
                m["max_overhang_deg"] = json!(self.overhang);
            }
            "milling" => {
                m["directions"] = json!(SIDES.iter().zip(self.tool_dirs).filter(|(_, on)| *on).map(|(n, _)| *n).collect::<Vec<_>>());
                m["tool_diameter_mm"] = json!(self.tool_d);
            }
            "extrusion" | "sheet" => m["axis"] = json!(["x", "y", "z"][self.line_axis]),
            _ => {}
        }
        if self.process == "sheet" {
            m["thickness_mm"] = json!(self.sheet_t);
        }
        for (v, k) in [(self.min_member, "min_member_mm"), (self.max_member, "max_member_mm")] {
            if v.0 && !self.lattice {
                m[k] = json!(v.1);
            }
        }
        m
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MixUi {
    pub name: String,
    pub material: String,
    pub safety: (bool, f64),
    pub making: MakingUi,
}

#[derive(Clone, Debug)]
pub struct OutcomesUi {
    pub mixes: Vec<MixUi>,
    pub strictness: String,
    pub goals: [bool; 5],
    pub quantity: u32,
    /// Hourly rates that were changed.
    pub per_hour: std::collections::BTreeMap<String, f64>,
    /// Column and whether it falls.
    pub sort: Option<(usize, bool)>,
    /// Goals on the chart, left to right and bottom to top.
    pub axes: Option<(usize, usize)>,
}

impl Default for OutcomesUi {
    fn default() -> Self {
        let mix = |name: &str, material: &str, process: &str, s: f64| MixUi { name: name.into(), material: material.into(), safety: (true, s), making: MakingUi { process: process.into(), ..Default::default() } };
        OutcomesUi {
            mixes: vec![mix("petg", "PETG (printed)", "fdm", 3.0), mix("nylon", "Nylon PA12", "sls", 3.0), mix("aluminium", "Aluminum 6061-T6", "milling", 2.0)],
            strictness: "1".into(),
            goals: [true, true, false, true, false],
            quantity: 1,
            per_hour: Default::default(),
            sort: None,
            axes: None,
        }
    }
}

impl OutcomesUi {
    fn levels(&self) -> Option<Vec<f64>> {
        let v: Option<Vec<f64>> = self.strictness.split([',', ';', ' ']).filter(|s| !s.is_empty()).map(|s| s.parse().ok().filter(|x: &f64| x.is_finite() && *x > 0.0)).collect();
        v.filter(|v| !v.is_empty())
    }
}

impl SimApp {
    /// The list of mixes. `safety`: each has a safety factor.
    pub(super) fn mixes_card(&mut self, ui: &mut egui::Ui, safety: bool) {
        let p = self.p;
        let (ls, suffix) = (self.units.len_scale(), self.units.len_suffix());
        let materials: Vec<String> = self.core.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).model.materials().into_iter().filter(|m| !m.is_fluid).map(|m| m.name).collect();
        let o = &mut self.opt.outcomes;
        let (mut remove, mut copy) = (None, None);
        ui.label(RichText::new("Mixes of material and process").strong());
        for (i, m) in o.mixes.iter_mut().enumerate() {
            card(ui, &p, |ui| {
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut m.name).desired_width(130.0).hint_text("name"));
                    if ui.small_button("Copy").clicked() {
                        copy = Some(i);
                    }
                    if ui.small_button("✖").on_hover_text("Remove this mix").clicked() {
                        remove = Some(i);
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Material");
                    egui::ComboBox::from_id_salt(("mix-material", i)).width(190.0).selected_text(&m.material).show_ui(ui, |ui| {
                        for n in &materials {
                            ui.selectable_value(&mut m.material, n.clone(), n);
                        }
                    });
                });
                if safety {
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut m.safety.0, "Safety factor at least");
                        ui.add_enabled(m.safety.0, egui::DragValue::new(&mut m.safety.1).speed(0.1).range(0.1..=1e3));
                    });
                }
                m.making.ui(ui, &p, i + 1, ls, suffix);
            });
        }
        if let Some(i) = remove {
            o.mixes.remove(i);
        }
        if let Some(i) = copy {
            let mut m = o.mixes[i].clone();
            m.name = (2..).map(|k| format!("{} {k}", m.name)).find(|n| !o.mixes.iter().any(|x| x.name == *n)).unwrap_or_default();
            o.mixes.insert(i + 1, m);
        }
        if ui.button("＋ Add a mix").clicked() {
            let name = (o.mixes.len() + 1..).map(|k| format!("mix {k}")).find(|n| !o.mixes.iter().any(|x| x.name == *n)).unwrap_or_default();
            o.mixes.push(MixUi { name, material: "PLA Plastic".into(), safety: (true, 3.0), making: MakingUi { process: "fdm".into(), ..Default::default() } });
        }
    }

    /// How the mixes are compared, and the start; `args` holds what is common. `limited`: the lightest shape is looked for.
    pub(super) fn comparison_card(&mut self, ui: &mut egui::Ui, mut args: Value, limited: bool, has_force: bool, has_heat: bool, busy: bool) {
        let p = self.p;
        let o = &mut self.opt.outcomes;
        let offered: Vec<usize> = (0..GOALS.len()).filter(|&i| match GOALS[i] { "displacement" => has_force, "temperature" => has_heat, _ => true }).collect();
        let defaults = crate::cost::Rates::default();
        card(ui, &p, |ui| {
            ui.label(RichText::new("Comparison").strong());
            if limited {
                ui.horizontal(|ui| {
                    ui.label("Strictness");
                    ui.add(egui::TextEdit::singleline(&mut o.strictness).desired_width(90.0)).on_hover_text("Solves each mix once per number. 1.5 asks for 1.5 times the safety factor and frequency, and 1.5 times less stress and movement. Example: 1, 1.5");
                });
            }
            ui.horizontal_wrapped(|ui| {
                ui.label("Best in");
                for &i in &offered {
                    ui.checkbox(&mut o.goals[i], if GOALS[i] == "displacement" { "movement" } else { GOALS[i] });
                }
            });
            ui.horizontal(|ui| {
                ui.label("Quantity");
                ui.add(egui::DragValue::new(&mut o.quantity).range(1..=1_000_000)).on_hover_text("Parts that share the setup and fees");
            });
            for (k, name, d) in [("fdm", "FDM", defaults.fdm.per_hour), ("sls", "SLS", defaults.sls.per_hour), ("milling", "Milling", defaults.milling.per_hour), ("extrusion", "Extrusion", defaults.extrusion.per_hour), ("sheet", "Sheet cutting", defaults.sheet.per_hour)] {
                if o.mixes.iter().any(|m| m.making.process == k) {
                    ui.horizontal(|ui| {
                        ui.label(name);
                        let mut v = o.per_hour.get(k).copied().unwrap_or(d);
                        if ui.add(egui::DragValue::new(&mut v).speed(1.0).range(0.0..=1e9).suffix(" INR/h")).changed() {
                            o.per_hour.insert(k.into(), v);
                        }
                    });
                }
            }
            ui.label(RichText::new("Rates and prices are rough guesses: put your own. Cost and time compare mixes, they are not quotes.").small().color(p.weak));
        });
        let levels = if limited { o.levels() } else { Some(vec![1.0]) };
        let n = o.mixes.len() * levels.as_ref().map_or(0, |l| l.len());
        let goals: Vec<&str> = offered.iter().filter(|&&i| o.goals[i]).map(|&i| GOALS[i]).collect();
        let common = args.get("limits").is_some();
        let hint = if levels.is_none() {
            "Strictness must be numbers above 0, such as 1, 1.5."
        } else if o.mixes.is_empty() {
            "Add at least one mix."
        } else if goals.is_empty() {
            "Choose at least one thing to be best in."
        } else if n > MAX_OUTCOMES {
            "At most 40 outcomes in one run."
        } else if limited && !common && o.mixes.iter().any(|m| !(m.safety.0 && has_force)) {
            "Set a common limit, or a safety factor for each mix."
        } else {
            ""
        };
        if !hint.is_empty() {
            ui.label(RichText::new(hint).small().color(p.warn));
        }
        ui.checkbox(&mut self.opt.step, "Also write CAD solids (STEP)");
        if ui.add_enabled(!busy && hint.is_empty(), primary(&p, &format!("Solve {n} outcome{}", if n == 1 { "" } else { "s" }))).on_hover_text("One full optimisation each: seconds to several minutes. Stop keeps what is finished, and the next run goes on from there.").clicked() {
            let o = &self.opt.outcomes;
            args["mixes"] = o
                .mixes
                .iter()
                .map(|m| {
                    let mut v = json!({"name": m.name, "material": m.material, "manufacturing": m.making.json()});
                    if limited && has_force && m.safety.0 {
                        v["limits"] = json!({"safety_factor": m.safety.1});
                    }
                    v
                })
                .collect();
            if limited {
                args["strictness"] = json!(levels);
            }
            args["goals"] = json!(goals);
            args["quantity"] = json!(o.quantity);
            args["rates"] = Value::Object(o.per_hour.iter().map(|(k, v)| (k.clone(), json!({"per_hour": v}))).collect());
            if self.opt.step {
                args["step"] = json!(true);
            }
            self.start_job("explore_outcomes", args);
        }
    }

    /// Table and chart; what was clicked is added to `actions`.
    pub(super) fn draw_outcomes(&mut self, ui: &mut egui::Ui, st: &Study, actions: &mut Vec<(String, Value)>) {
        let p = self.p;
        let Some(t) = &st.terms else { return };
        let o = &mut self.opt.outcomes;
        let shown: Vec<usize> = (0..GOALS.len()).filter(|&i| st.outcomes.iter().any(|r| r.goal(GOALS[i]).is_some())).collect();
        let mut order: Vec<usize> = (0..st.outcomes.len()).collect();
        if let Some((c, down)) = o.sort {
            let v = |i: usize| st.outcomes[i].goal(GOALS[c]);
            // no value: always last
            order.sort_by(|&a, &b| match (v(a), v(b)) {
                (Some(a), Some(b)) => if down { b.total_cmp(&a) } else { a.total_cmp(&b) },
                (a, b) => b.is_some().cmp(&a.is_some()),
            });
        }
        let busy = self.core.is_busy();
        egui::Grid::new("outcomes").striped(true).show(ui, |ui| {
            if ui.add(egui::Label::new(RichText::new("Outcome").strong()).sense(Sense::click())).on_hover_text("Click a heading to sort").clicked() {
                o.sort = None;
            }
            ui.label(RichText::new("Made of").strong());
            for &i in &shown {
                let mark = match o.sort {
                    Some((c, down)) if c == i => if down { " ⬇" } else { " ⬆" },
                    _ => "",
                };
                if ui.add(egui::Label::new(RichText::new(format!("{}{mark}", goal_label(GOALS[i], &t.currency))).strong().color(p.accent)).sense(Sense::click())).clicked() {
                    o.sort = Some((i, o.sort == Some((i, false))));
                }
            }
            ui.label(RichText::new("Limits").strong());
            ui.end_row();
            for &i in &order {
                let r = &st.outcomes[i];
                let paint = |s: String| if r.best { RichText::new(s).strong().color(p.ok) } else if r.valid { RichText::new(s) } else { RichText::new(s).color(p.weak) };
                let name = paint(format!("{}{}", if r.best { "★ " } else { "" }, r.name));
                if r.density.is_some() {
                    if ui.add_enabled(!busy, egui::Button::new(name).small()).on_hover_text("Show this shape and put its material on the model").clicked() {
                        actions.push(("open_outcome".into(), json!({"name": r.name})));
                    }
                } else {
                    ui.label(name);
                }
                ui.label(paint(format!("{}, {}", r.material, process_label(&r.process))));
                for &g in &shown {
                    ui.label(paint(r.goal(GOALS[g]).map(render::fmt_val).unwrap_or_else(|| "—".into())));
                }
                match (&r.beaten_by, r.valid) {
                    (_, false) => ui.label(RichText::new(format!("not met: {}", short(&r.reasons.join("; ")))).color(p.err)).on_hover_text(r.reasons.join("\n")),
                    (Some(b), _) => ui.label(RichText::new(format!("met; beaten by {b}")).color(p.weak)),
                    _ => ui.label(RichText::new("met").color(p.ok)),
                };
                ui.end_row();
            }
        });
        ui.label(RichText::new("★ no other outcome that meets the limits is as good on every goal and better on one. Cost and time are rough, not quotes.").small().color(p.weak));
        if shown.len() < 2 || !st.outcomes.iter().any(|r| r.valid) {
            return;
        }
        ui.add_space(6.0);
        let at = |g: Option<&String>, or: usize| g.and_then(|g| GOALS.iter().position(|x| x == g)).filter(|i| shown.contains(i)).unwrap_or(or);
        let (mut x, mut y) = o.axes.filter(|(x, y)| shown.contains(x) && shown.contains(y)).unwrap_or((at(t.goals.first(), shown[0]), at(t.goals.get(1), shown[1])));
        let mut chosen = false;
        ui.horizontal(|ui| {
            for (n, v) in [("Chart", &mut y), ("over", &mut x)] {
                ui.label(n);
                egui::ComboBox::from_id_salt(("outcome-axis", n)).width(140.0).selected_text(goal_label(GOALS[*v], &t.currency)).show_ui(ui, |ui| {
                    for &i in &shown {
                        chosen |= ui.selectable_value(v, i, goal_label(GOALS[i], &t.currency)).clicked();
                    }
                });
            }
        });
        if chosen {
            o.axes = Some((x, y));
        }
        let rows: Vec<_> = st.outcomes.iter().filter(|r| r.valid).filter_map(|r| Some((r.name.as_str(), r.goal(GOALS[x])?, r.goal(GOALS[y])?, r.best))).collect();
        if let Some(name) = scatter(ui, &p, &rows, &goal_label(GOALS[x], &t.currency), vec2(ui.available_width().clamp(300.0, 700.0), 200.0))
            && !busy
        {
            actions.push(("open_outcome".into(), json!({"name": name})));
        }
    }

    pub(super) fn open_outcomes_form(&mut self) {
        // limits are what makes mixes comparable
        if self.form != Form::Outcomes && !self.opt.lightest {
            self.opt.lightest = true;
            self.opt.iters = self.opt.iters.max(80);
        }
        self.form = Form::Outcomes;
    }
}

fn short(s: &str) -> String {
    if s.chars().count() > 70 { s.chars().take(69).chain(['…']).collect() } else { s.into() }
}

/// Points over two goals, those that no other beats on these two joined; returns the one that was clicked.
fn scatter(ui: &mut egui::Ui, p: &Pal, rows: &[(&str, f64, f64, bool)], xlabel: &str, size: egui::Vec2) -> Option<String> {
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 6.0, p.card);
    let range = |v: &dyn Fn(&(&str, f64, f64, bool)) -> f64| {
        let (lo, hi) = rows.iter().map(v).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
        let pad = if hi - lo > 1e-12 * hi.abs() { 0.08 * (hi - lo) } else { hi.abs().max(1e-9) * 0.1 };
        (lo - pad, hi + pad)
    };
    let ((x0, x1), (y0, y1)) = (range(&|r| r.1), range(&|r| r.2));
    let plot = Rect::from_min_max(rect.min + vec2(62.0, 14.0), rect.max - vec2(30.0, 32.0));
    let at = |x: f64, y: f64| -> Pos2 { pos2(plot.min.x + ((x - x0) / (x1 - x0)) as f32 * plot.width(), plot.max.y - ((y - y0) / (y1 - y0)) as f32 * plot.height()) };
    painter.line_segment([plot.left_bottom(), plot.right_bottom()], Stroke::new(1.0, p.border));
    painter.line_segment([plot.left_bottom(), plot.left_top()], Stroke::new(1.0, p.border));
    for i in 0..=4 {
        let f = i as f64 / 4.0;
        let (x, y) = (x0 + (x1 - x0) * f, y0 + (y1 - y0) * f);
        let q = at(x, y);
        painter.text(pos2(plot.min.x - 6.0, q.y), Align2::RIGHT_CENTER, render::fmt_val(y), FontId::proportional(10.0), p.weak);
        painter.text(pos2(q.x, plot.max.y + 4.0), Align2::CENTER_TOP, render::fmt_val(x), FontId::proportional(10.0), p.weak);
        painter.line_segment([pos2(plot.min.x, q.y), pos2(plot.max.x, q.y)], Stroke::new(0.5, p.border.gamma_multiply(0.5)));
    }
    painter.text(pos2(plot.center().x, rect.max.y - 2.0), Align2::CENTER_BOTTOM, xlabel, FontId::proportional(11.0), p.weak);
    painter.add(egui::Shape::line(crate::report::front(rows).iter().map(|r| at(r.1, r.2)).collect(), Stroke::new(1.5, p.ok)));
    let near = resp.hover_pos().and_then(|h| rows.iter().map(|r| (r, at(r.1, r.2).distance(h))).filter(|r| r.1 < 14.0).min_by(|a, b| a.1.total_cmp(&b.1)).map(|r| r.0));
    for r in rows {
        let q = at(r.1, r.2);
        painter.circle_filled(q, if r.3 { 5.0 } else { 3.5 }, if r.3 { p.ok } else { Color32::GRAY });
        if r.3 || near.is_some_and(|n| n.0 == r.0) {
            let left = q.x > plot.center().x;
            painter.text(q + vec2(if left { -8.0 } else { 8.0 }, -4.0), if left { Align2::RIGHT_BOTTOM } else { Align2::LEFT_BOTTOM }, r.0, FontId::proportional(11.0), p.text);
        }
    }
    if let Some(n) = near {
        painter.circle_stroke(at(n.1, n.2), 7.0, Stroke::new(1.5, p.text));
    }
    near.filter(|_| resp.clicked()).map(|n| n.0.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_line_joins_only_what_nothing_beats_on_the_chart() {
        // c is best because of a third goal, but a beats it on these two
        let rows = [("c", 2.0, 5.0, true), ("b", 3.0, 1.0, true), ("a", 1.0, 4.0, true), ("d", 9.0, 9.0, false)];
        assert_eq!(crate::report::front(&rows).iter().map(|r| r.0).collect::<Vec<_>>(), ["a", "b"]);
    }

    /// What the form sends is accepted, whatever process is chosen.
    #[test]
    fn the_form_gives_valid_arguments() {
        let core = crate::session::new_core();
        core.call("add_box", &json!({"name": "D", "size": [30, 30, 30]})).unwrap();
        let model = core.session.lock().unwrap().model.clone();
        let mut o = OutcomesUi::default();
        for (k, _) in &PROCESSES[1..] {
            o.mixes.push(MixUi { name: format!("m {k}"), material: "ABS Plastic".into(), safety: (true, 2.0), making: MakingUi { process: k.to_string(), min_member: (true, 5.0), ..Default::default() } });
        }
        let mixes: Vec<Value> = o.mixes.iter().map(|m| json!({"name": m.name, "material": m.material, "manufacturing": m.making.json(), "limits": {"safety_factor": m.safety.1}})).collect();
        o.strictness = "1, 1.5;2".into();
        assert_eq!(o.levels(), Some(vec![1.0, 1.5, 2.0]));
        crate::explore::plan(&model, &json!({"mixes": mixes, "strictness": o.levels()}), std::path::Path::new("/tmp/none")).map(|_| ()).unwrap();
        for bad in ["", "a", "1, -2", "0"] {
            o.strictness = bad.into();
            assert_eq!(o.levels(), None, "{bad}");
        }
    }
}
