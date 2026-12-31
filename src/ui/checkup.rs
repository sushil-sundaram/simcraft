//! All checks of a board with one button: how each went on the left, the board with every problem in the middle, and the
//! problems on the right, worst first. Each one opens in the check it comes from.

use super::SimApp;
use super::power::{BoardView, Job, MapView, tag, take};
use super::theme::{Pal, primary};
use crate::kicad::checkup::{Check, Found, Problem, Run};
use eframe::egui::{self, Align2, Color32, FontId, RichText, Stroke, vec2};
use serde_json::{Map, Value, json};
use std::sync::{Arc, PoisonError};

#[derive(Default)]
pub struct CheckupUi {
    path: String,
    job: Option<Job>,
    error: Option<String>,
    layer: usize,
    /// The problem that is picked: its check, and its place there.
    pick: Option<(Check, usize)>,
    /// Bring the picked one into view in the list.
    scroll: bool,
    /// Only problems of this check are listed.
    only: Option<Check>,
    /// A problem to be shown by its own check as soon as that has its answer in the window.
    open: Option<(Check, usize)>,
    at: MapView,
    tex: Option<egui::TextureHandle>,
    key: String,
}

fn view(c: Check) -> BoardView {
    match c {
        Check::Power => BoardView::Power,
        Check::Signals => BoardView::Signals,
        Check::Eyes => BoardView::Eyes,
        Check::Supply => BoardView::Supply,
        Check::Emissions => BoardView::Emissions,
    }
}
fn icon(c: Check) -> &'static str {
    match c {
        Check::Power => "⚡",
        Check::Signals => "📶",
        Check::Eyes => "👁",
        Check::Supply => "🔋",
        Check::Emissions => "📡",
    }
}

impl SimApp {
    /// Run all checks, with everything that is typed in their windows.
    fn check_all(&mut self, path: &str) {
        let mut args = Map::from_iter([("path".to_string(), json!(path))]);
        for (c, q) in [
            (Check::Power, self.power.typed(path)),
            (Check::Signals, self.signals.typed(path)),
            (Check::Eyes, self.eyes.typed(path)),
            (Check::Supply, self.supply.typed(path)),
            (Check::Emissions, self.emissions.typed(path)),
        ] {
            if let Some(Value::Object(mut q)) = q {
                q.remove("path");
                args.insert(c.key().into(), q.into());
            }
        }
        self.checkup.error = None;
        self.checkup.job = Some(self.board_job("pcb_check", args.into()));
    }

    /// The problem that a check was opened for, once.
    pub(super) fn opened(&mut self, c: Check) -> Option<usize> {
        self.checkup.open.take_if(|o| o.0 == c).map(|o| o.1)
    }

    /// For the `__ui` test hook: `layer`, `pick` and `open` (number in the list), and `check`.
    pub(super) fn checkup_request(&mut self, q: &Value) {
        let (path, found) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.found())
        };
        let Some(path) = path else { return };
        if let Some(l) = q["layer"].as_u64() {
            self.checkup.layer = l as usize;
        }
        let found = found.of(&path);
        let nr = |k: &str| q[k].as_u64().and_then(|n| found.problems().get((n as usize).checked_sub(1)?).map(|p| (p.check, p.index)));
        if let Some(p) = nr("pick") {
            (self.checkup.pick, self.checkup.scroll) = (Some(p), true);
        }
        if let Some(p) = nr("open") {
            self.checkup.open = Some(p);
            self.power.view = view(p.0);
        }
        if q["check"] == json!(true) {
            self.check_all(&path);
        }
    }

    pub(super) fn draw_checkup(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (path, found, run, dark) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.found(), s.checkup.clone(), s.display.dark)
        };
        let Some(path) = path else {
            ui.label(RichText::new("Import a KiCad board first (GEOMETRY, KiCad PCB).").color(p.weak));
            return;
        };
        let (found, run) = (found.of(&path), run.filter(|r| r.path == path));
        if self.checkup.path != path && !self.core.is_busy() {
            self.checkup = CheckupUi { path: path.clone(), ..Default::default() };
            // nothing needs to be typed: the first answer comes by itself
            if run.is_none() {
                self.check_all(&path);
            }
        }
        if let Some(r) = take(&mut self.checkup.job) {
            self.checkup.error = r.err();
            if self.checkup.error.is_none() {
                self.signals.checked();
                self.eyes.checked();
                self.supply.checked();
                self.emissions.checked();
            }
        }
        if self.checkup.job.is_some() || self.checkup.path != path {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(120));
        }
        let h = ui.available_height().max(330.0);
        let problems = found.problems();
        let (mut go, mut open) = (false, None);
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(270.0, h), egui::Layout::top_down(egui::Align::Min), |ui| {
                egui::ScrollArea::vertical().id_salt("all-form").auto_shrink([false, false]).show(ui, |ui| go = self.checkup_form(ui, &found, run.as_deref(), &p));
            });
            ui.separator();
            if !found.any() {
                ui.vertical(|ui| {
                    ui.label(RichText::new("No answer yet").color(p.weak));
                    ui.label("One button runs every check of the board: power, supply noise, signals, emissions and eyes. All problems then stand in one list, the worst first, and each opens in the check it comes from. Currents, speeds, cables and chips are filled in with estimates. You can type over all of them afterwards.");
                });
                return;
            }
            let wide = ui.available_width();
            let list = if wide > 500.0 { (0.48 * wide).clamp(280.0, 620.0) } else { 0.0 };
            ui.vertical(|ui| {
                ui.set_width((wide - list - 14.0).max(260.0));
                self.checkup_map(ui, &found, &problems, if list == 0.0 { 0.6 * h } else { h }, dark);
                if list == 0.0 {
                    open = self.checkup_list(ui, &found, &problems, &p);
                }
            });
            if list > 0.0 {
                ui.separator();
                ui.vertical(|ui| open = self.checkup_list(ui, &found, &problems, &p));
            }
        });
        if go {
            self.check_all(&path);
        }
        if let Some((c, i)) = open {
            self.checkup.open = i.map(|i| (c, i));
            self.power.view = view(c);
        }
    }

    fn checkup_form(&mut self, ui: &mut egui::Ui, found: &Found, run: Option<&Run>, p: &Pal) -> bool {
        let mut go = false;
        let changed = [self.signals.is_changed(), self.eyes.is_changed(), self.supply.is_changed(), self.emissions.is_changed()].contains(&true);
        let m = &mut self.checkup;
        ui.horizontal(|ui| {
            if m.job.is_some() {
                if ui.add(primary(p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
                ui.spinner();
            } else {
                go = ui.add_enabled(!self.core.is_busy(), primary(p, "✔  Check everything")).clicked();
                if changed {
                    ui.label(RichText::new("Changed: check again").small().color(p.warn));
                }
            }
        });
        if m.job.is_some() {
            let pr = self.core.progress.lock().unwrap_or_else(PoisonError::into_inner).clone();
            ui.add(egui::ProgressBar::new(pr.fraction as f32).desired_height(8.0));
            ui.label(RichText::new(pr.message).small().color(p.weak));
        }
        if let Some(e) = &m.error {
            ui.colored_label(p.err, e);
        }
        if run.is_none() && !found.any() {
            return go;
        }
        ui.add_space(6.0);
        egui::Grid::new("all-checks").num_columns(3).striped(true).spacing([8.0, 7.0]).show(ui, |ui| {
            for c in Check::ALL {
                let why = run.and_then(|r| r.failed.iter().find(|f| f.0 == c)).map(|f| f.1.as_str());
                let ran = found.get(c).is_some();
                let (fix, look) = found.count(c);
                if ui.link(format!("{}  {}", icon(c), c.name())).on_hover_text("Open this check: its map, its numbers, and the estimates to type over").clicked() {
                    self.power.view = view(c);
                }
                if !ran {
                    ui.label(RichText::new(if why.is_some() { "could not run" } else { "not run yet" }).color(p.weak)).on_hover_text(why.unwrap_or("Press Check everything"));
                    ui.label("");
                    ui.end_row();
                    continue;
                }
                ui.label(if fix > 0 { RichText::new(format!("{fix} to fix")).strong().color(p.err) } else { RichText::new(if look == 0 { "✔" } else { "" }).color(p.ok) });
                ui.label(if look > 0 { RichText::new(format!("{look} to look at")).color(p.warn) } else { RichText::new("") });
                ui.end_row();
            }
        });
        for (c, why) in run.iter().flat_map(|r| &r.failed).filter(|f| found.get(f.0).is_none()) {
            ui.label(RichText::new(format!("{} could not run: {why}", c.name())).small().color(p.weak));
        }
        ui.add_space(8.0);
        ui.label(RichText::new("What the answers rest on").strong());
        ui.label(RichText::new("SimCraft filled in what the board does not tell. Open a check to type over it.").small().color(p.weak));
        for c in Check::ALL {
            let Some((a, ..)) = found.get(c) else { continue };
            let notes: Vec<&str> = a["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str()).collect();
            if notes.is_empty() {
                continue;
            }
            egui::CollapsingHeader::new(format!("{} ({})", c.name(), notes.len())).id_salt(("all-notes", c.key())).show(ui, |ui| {
                for n in notes {
                    ui.label(RichText::new(n).small());
                }
            });
        }
        go
    }

    fn checkup_map(&mut self, ui: &mut egui::Ui, found: &Found, all: &[Problem], h: f32, dark: bool) {
        let p = self.p;
        let Some((size, layers)) = found.board() else { return };
        let m = &mut self.checkup;
        m.layer = m.layer.min(layers.len() - 1);
        ui.horizontal_wrapped(|ui| {
            for (i, l) in layers.iter().enumerate() {
                ui.selectable_value(&mut m.layer, i, l.trim_end_matches(".Cu"));
            }
            if !m.at.whole() && ui.small_button("Whole board").clicked() {
                m.at = MapView::default();
            }
        });
        let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), (h - 40.0).clamp(180.0, 1600.0)), egui::Sense::click_and_drag());
        let painter = ui.painter_at(area);
        let (board, scale) = m.at.place(ui, &resp, size);
        let px = (board.size() * ui.ctx().pixels_per_point()).max_elem().min(1600.0) / board.size().max_elem();
        let (w, hh) = (((board.width() * px) as usize).max(8), ((board.height() * px) as usize).max(8));
        let of = |a: Option<*const ()>| a.map_or(0, |a| a as usize);
        let key = format!("{:x} {:x} {:x} {:x} {:x} {} {w} {hh} {dark}", of(found.signals.as_ref().map(|r| Arc::as_ptr(r).cast())), of(found.eyes.as_ref().map(|r| Arc::as_ptr(r).cast())), of(found.emissions.as_ref().map(|r| Arc::as_ptr(r).cast())), of(found.supply.as_ref().map(|r| Arc::as_ptr(r).cast())), of(found.power.as_ref().map(|r| Arc::as_ptr(r).cast())), m.layer);
        if key != m.key || m.tex.is_none() {
            if let Some(pic) = found.draw(m.layer, w, hh, dark) {
                m.tex = Some(ui.ctx().load_texture("all-map", egui::ColorImage::from_rgba_unmultiplied([w, hh], &pic.rgba), egui::TextureOptions::LINEAR));
            }
            m.key = key;
        }
        if let Some(t) = &m.tex {
            painter.image(t.id(), board, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        }
        let place = |q: [f64; 2]| board.left_bottom() + vec2(q[0] as f32, -q[1] as f32) * scale;
        let shown = |q: &Problem| m.only.is_none_or(|c| c == q.check);
        let picked = |q: &Problem| m.pick == Some((q.check, q.index));
        // the worst on top, and the picked one above all
        for front in [false, true] {
            for (i, q) in all.iter().enumerate().filter(|(_, q)| shown(q) && picked(q) == front).rev() {
                let c = place(q.spot.at);
                if front {
                    painter.circle_stroke(c, 16.0, Stroke::new(3.0, p.accent));
                }
                painter.circle(c, 9.0, if q.fix() { p.err } else { p.warn }, Stroke::new(1.5, Color32::WHITE));
                painter.text(c, Align2::CENTER_CENTER, i + 1, FontId::proportional(if i < 99 { 11.0 } else { 9.0 }), Color32::WHITE);
            }
        }
        let under = |at: egui::Pos2| all.iter().enumerate().filter(|(_, q)| shown(q)).find(|(_, q)| place(q.spot.at).distance(at) < 10.0);
        if let Some((i, q)) = resp.hover_pos().and_then(under) {
            let more = all.iter().filter(|x| shown(x) && place(x.spot.at).distance(place(q.spot.at)) < 6.0).count() - 1;
            let c = place(q.spot.at) + vec2(0.0, -20.0);
            tag(&painter, egui::pos2(c.x.clamp(area.left() + 110.0, (area.right() - 110.0).max(area.left() + 110.0)), c.y), &format!("{}  {}{}", i + 1, q.check.name(), if more > 0 { format!(", and {more} more here") } else { String::new() }), Color32::from_black_alpha(215), 13.0);
        }
        if resp.clicked() {
            let hit = resp.interact_pointer_pos().and_then(under).map(|(_, q)| (q.check, q.index));
            (m.pick, m.scroll) = (hit, hit.is_some());
        }
    }

    /// The problems, worst first. Some check, and a problem of it, to be opened.
    fn checkup_list(&mut self, ui: &mut egui::Ui, found: &Found, all: &[Problem], p: &Pal) -> Option<(Check, Option<usize>)> {
        let m = &mut self.checkup;
        let fix = all.iter().filter(|q| q.fix()).count();
        ui.horizontal_wrapped(|ui| {
            ui.label(match (fix, all.len()) {
                (0, 0) => RichText::new("✔ Nothing to fix").strong().color(p.ok),
                (0, _) => RichText::new("✔ Nothing that must be fixed").strong().color(p.ok),
                (1, _) => RichText::new("⚠ 1 thing to fix").strong().color(p.err),
                _ => RichText::new(format!("⚠ {fix} things to fix")).strong().color(p.err),
            });
            if all.len() > fix {
                ui.label(RichText::new(format!("{} to look at", all.len() - fix)).color(p.warn));
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut m.only, None, "All");
            for c in Check::ALL.into_iter().filter(|c| found.count(*c) != (0, 0)) {
                ui.selectable_value(&mut m.only, Some(c), c.name());
            }
        });
        let mut open = None;
        egui::ScrollArea::vertical().id_salt("all-list").auto_shrink([false, false]).show(ui, |ui| {
            let mut guessed = false;
            for (i, q) in all.iter().enumerate().filter(|(_, q)| m.only.is_none_or(|c| c == q.check)) {
                if !q.spot.sure && !guessed {
                    guessed = true;
                    ui.add_space(4.0);
                    ui.label(RichText::new("These rest on a guess: check the guess first").small().color(p.weak));
                }
                let on = m.pick == Some((q.check, q.index));
                let colour = if q.fix() { p.err } else { p.warn };
                let row = egui::Frame::group(ui.style()).fill(if on { p.accent.gamma_multiply(0.18) } else { Color32::TRANSPARENT }).inner_margin(6.0).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("{}", i + 1)).strong().color(colour));
                        ui.label(RichText::new(format!("{} {}", icon(q.check), q.check.name())).small());
                        ui.label(RichText::new(format!("{} its limit", q.grade())).small().color(colour)).on_hover_text("How far past what is allowed. It puts problems of different kinds in an order, and does not say that they do equal harm");
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("Open").on_hover_text(format!("Show it in {}, where the estimates behind it can be typed over", q.check.name())).clicked() {
                                open = Some((q.check, Some(q.index)));
                            }
                        });
                    });
                    ui.add(egui::Label::new(&q.spot.text).wrap().sense(egui::Sense::click())).on_hover_text("Show it on the map").clicked()
                });
                if row.inner {
                    m.pick = (!on).then_some((q.check, q.index));
                    if let (false, Some((_, layers))) = (on, found.board()) {
                        m.layer = q.spot.layer.unwrap_or(m.layer).min(layers.len() - 1);
                        m.at.go_to(q.spot.at);
                    }
                }
                if on && m.scroll {
                    row.response.scroll_to_me(Some(egui::Align::Center));
                    m.scroll = false;
                }
            }
            ui.add_space(6.0);
            ui.label(RichText::new("Worst first: what must be fixed, then by how many times each is past its own limit.").small().color(p.weak));
        });
        open
    }
}
