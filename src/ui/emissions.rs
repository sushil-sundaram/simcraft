//! Emissions check of a whole board: the cables, the signals and what is taken for them on the left, the board and the
//! spectrum in the middle, the weak spots on the right.

use super::SimApp;
use super::power::{Job, MapView, color_bar, tag, take};
use super::supply::{number, rgb, short};
use super::theme::{Pal, primary};
use crate::kicad::checkup::Check;
use crate::kicad::emissions::{Class, Emissions, FROM, Row, TICKS, TO, limit};
use crate::kicad::supply::hertz;
use eframe::egui::{self, Align2, Color32, FontId, RichText, Stroke, vec2};
use serde_json::{Map, Value, json};
use std::collections::BTreeMap;
use std::sync::{Arc, PoisonError};

/// The numbers of a net that can be typed over, as `pcb_emissions` calls them.
const NET: [&str; 3] = ["mhz", "rise_ns", "volts"];

/// What was typed for a net, and for a connector.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct OwnNet {
    numbers: [Option<f64>; 3],
    clock: Option<bool>,
}
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct OwnCable {
    attached: Option<bool>,
    length: Option<f64>,
    shielded: Option<bool>,
    ferrite: Option<f64>,
}

pub struct EmissionsUi {
    path: String,
    nets: BTreeMap<String, OwnNet>,
    cables: BTreeMap<String, OwnCable>,
    /// Edge of ordinary logic; None: as it is taken by itself or for the signal check.
    rise: Option<f64>,
    gap: Option<f64>,
    class: Class,
    /// Something was typed since the last check.
    changed: bool,
    job: Option<Job>,
    error: Option<String>,
    layer: usize,
    seen: usize,
    find: String,
    /// Net that is picked.
    pick: Option<String>,
    at: MapView,
    tex: Option<egui::TextureHandle>,
    key: String,
}
impl Default for EmissionsUi {
    fn default() -> Self {
        EmissionsUi { path: String::new(), nets: BTreeMap::new(), cables: BTreeMap::new(), rise: None, gap: None, class: Class::B, changed: false, job: None, error: None, layer: 0, seen: 0, find: String::new(), pick: None, at: MapView::default(), tex: None, key: String::new() }
    }
}

/// An object of those values that are there.
fn object(list: Vec<(&str, Option<Value>)>) -> Option<Value> {
    let m: Map<String, Value> = list.into_iter().filter_map(|(k, v)| Some((k.to_string(), v?))).collect();
    (!m.is_empty()).then_some(m.into())
}

impl EmissionsUi {
    /// What was typed for this board, as its tool takes it; None: the window has not been open for it.
    pub(super) fn typed(&self, path: &str) -> Option<Value> {
        (self.path == path).then(|| self.question())
    }
    pub(super) fn is_changed(&self) -> bool {
        self.changed
    }
    /// All checks ran, this one among them.
    pub(super) fn checked(&mut self) {
        (self.changed, self.error) = (false, None);
    }
    /// Settings of an earlier check of this board.
    fn fill(&mut self, old: &Value) {
        for (n, v) in old["nets"].as_object().into_iter().flatten() {
            self.nets.insert(n.clone(), OwnNet { numbers: NET.map(|k| v[k].as_f64()), clock: v["clock"].as_bool() });
        }
        for (n, v) in old["cables"].as_object().into_iter().flatten() {
            self.cables.insert(n.clone(), OwnCable { attached: v["attached"].as_bool(), length: v["length_m"].as_f64(), shielded: v["shielded"].as_bool(), ferrite: v["ferrite_ohm"].as_f64() });
        }
        self.rise = old["rise_ns"].as_f64().or(self.rise);
        self.gap = old["outer_gap_mm"].as_f64().or(self.gap);
        if let Some(c) = old["class"].as_str() {
            self.class = if c == "A" { Class::A } else { Class::B };
        }
    }
    fn question(&self) -> Value {
        let nets: Map<String, Value> = self
            .nets
            .iter()
            .filter_map(|(n, o)| Some((n.clone(), object(NET.iter().zip(o.numbers).map(|(k, v)| (*k, v.map(Value::from))).chain([("clock", o.clock.map(Value::from))]).collect())?)))
            .collect();
        let cables: Map<String, Value> = self
            .cables
            .iter()
            .filter_map(|(n, o)| Some((n.clone(), object(vec![("attached", o.attached.map(Value::from)), ("length_m", o.length.map(Value::from)), ("shielded", o.shielded.map(Value::from)), ("ferrite_ohm", o.ferrite.map(Value::from))])?)))
            .collect();
        json!({"path": self.path, "nets": nets, "cables": cables, "class": if self.class == Class::A { "A" } else { "B" }, "rise_ns": self.rise, "outer_gap_mm": self.gap})
    }
    fn picked(&self, r: &Emissions) -> Option<usize> {
        r.row(self.pick.as_ref()?)
    }
}

/// Name of a row: one half of a pair stands for both.
fn title(r: &Row) -> String {
    r.partner.as_ref().map_or(short(&r.name).to_string(), |q| format!("{} / {}", short(&r.name), short(q)))
}
/// Distance from the limit, in words.
fn over(v: f64) -> String {
    if v < -60.0 { "far below".into() } else { format!("{v:+.0} dB") }
}

impl SimApp {
    fn check_emissions(&mut self, args: Value) {
        self.emissions.error = None;
        self.emissions.changed = false;
        self.emissions.job = Some(self.board_job("pcb_emissions", args));
    }

    /// For the `__ui` test hook: `layer`, `net` (picked), what `pcb_emissions` takes, and `check`.
    pub(super) fn emissions_request(&mut self, q: &Value) {
        if let Some(l) = q["layer"].as_u64() {
            self.emissions.layer = l as usize;
        }
        if let Some(n) = q["net"].as_str() {
            self.emissions.pick = Some(n.into());
        }
        self.emissions.fill(q);
        if q["check"] == json!(true) {
            self.check_emissions(self.emissions.question());
        }
    }

    pub(super) fn draw_emissions(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (path, old, result, dark) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.model.emissions.clone(), s.emissions.clone(), s.display.dark)
        };
        let Some(path) = path else {
            ui.label(RichText::new("Import a KiCad board first (GEOMETRY, KiCad PCB).").color(p.weak));
            return;
        };
        let result = result.filter(|r| r.path == path);
        if self.emissions.path != path && !self.core.is_busy() {
            self.emissions = EmissionsUi { path: path.clone(), ..Default::default() };
            if let Some(old) = &old {
                self.emissions.fill(old);
            }
            // nothing needs to be typed: the first answer comes by itself
            if result.is_none() {
                self.check_emissions(json!({"path": path}));
            }
        }
        if let Some(r) = take(&mut self.emissions.job) {
            self.emissions.error = r.err();
        }
        if let Some(r) = result.as_ref().filter(|_| self.emissions.path == path)
            && let Some(i) = self.opened(Check::Emissions)
        {
            self.emissions.seen = Arc::as_ptr(r) as usize;
            self.show_emissions_spot(r, i);
        }
        if self.emissions.job.is_some() || self.emissions.path != path {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(120));
        }
        let h = ui.available_height().max(330.0);
        let mut go = false;
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(330.0, h), egui::Layout::top_down(egui::Align::Min), |ui| go = self.emissions_form(ui, result.as_ref(), &p));
            ui.separator();
            let Some(r) = result else {
                ui.vertical(|ui| {
                    ui.label(RichText::new("No answer yet").color(p.weak));
                    ui.label("Every signal that switches makes radio noise, and a cable on the board is the antenna that sends most of it out. SimCraft estimates how strong it is, net by net, against the legal limits. How often each signal switches and which cables there are is filled in from the board. You can type over all of it afterwards.");
                });
                return;
            };
            let wide = ui.available_width();
            let list = if wide > 760.0 { 330.0 } else { 0.0 };
            ui.vertical(|ui| {
                ui.set_width((wide - list - 14.0).max(260.0));
                self.emissions_map(ui, &r, h, dark);
                if list == 0.0 {
                    self.emissions_answer(ui, &r, &p);
                }
            });
            if list > 0.0 {
                ui.separator();
                egui::ScrollArea::vertical().id_salt("emissions-answer").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| self.emissions_answer(ui, &r, &p)));
            }
        });
        if go {
            self.check_emissions(self.emissions.question());
        }
    }

    fn emissions_form(&mut self, ui: &mut egui::Ui, r: Option<&Arc<Emissions>>, p: &Pal) -> bool {
        let m = &mut self.emissions;
        let mut go = false;
        ui.horizontal(|ui| {
            if m.job.is_some() {
                if ui.add(primary(p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
                ui.spinner();
                ui.label("Looking at every signal");
            } else {
                go = ui.add_enabled(!self.core.is_busy(), primary(p, "📡  Check emissions")).clicked();
                if m.changed {
                    ui.label(RichText::new("Changed: check again").small().color(p.warn));
                }
            }
        });
        if let Some(e) = &m.error {
            ui.colored_label(p.err, e);
        }
        ui.add_space(4.0);
        let mut changed = false;
        egui::CollapsingHeader::new("Limit, edges and insulation").id_salt("emissions-more").default_open(false).show(ui, |ui| {
            egui::Grid::new("emissions-limits").num_columns(3).show(ui, |ui| {
                ui.label("Limit").on_hover_text("Class B: for use at home, the stricter one. Class A: for offices and industry");
                ui.horizontal(|ui| {
                    changed |= ui.selectable_value(&mut m.class, Class::B, "Home (B)").changed();
                    changed |= ui.selectable_value(&mut m.class, Class::A, "Industry (A)").changed();
                });
                ui.end_row();
                ui.label("Edge of ordinary logic").on_hover_text("Time that a signal takes to switch. Shorter edges radiate more. It is in the chip's datasheet (rise time)");
                changed |= number(ui, &mut m.rise, Some(1.0), "ns", ("guess", "1 ns, or what the signal check was given", p.warn), p);
                m.rise = m.rise.filter(|v| *v > 0.0);
                ui.end_row();
                ui.label("Under the outer layers").on_hover_text("Thickness of the insulation under the top and bottom copper: take it from your board maker's stack-up");
                changed |= number(ui, &mut m.gap, None, "mm", ("as in the file", "From the board's file, or what the signal check was given", p.weak), p);
                m.gap = m.gap.filter(|v| *v > 0.0);
                ui.end_row();
            });
        });
        let Some(r) = r else {
            m.changed |= changed;
            return go;
        };
        let h = ui.available_height();
        let picked = m.picked(r);
        // a picked signal needs the room
        let room = if m.pick.is_some() { 0.2 } else { 0.36 } * h;
        let on = r.cables.iter().filter(|c| c.attached).count();
        egui::CollapsingHeader::new(format!("Cables ({on} of {} connectors)", r.cables.len())).id_salt("emissions-cables").default_open(true).show(ui, |ui| {
            egui::ScrollArea::vertical().id_salt("emissions-cable-list").max_height(room.max(64.0)).auto_shrink([false, true]).show(ui, |ui| changed |= cable_numbers(ui, m, r, p));
        });
        if let Some(i) = picked {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                changed |= net_numbers(ui, m, &r.rows[i], p);
            });
        } else if let Some(n) = m.pick.clone() {
            // a net that does not switch, by its name or as typed: here it can be made to
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(RichText::new(short(&n)).strong()).on_hover_text(&n);
                let mut own = m.nets.get(&n).copied().unwrap_or_default();
                ui.horizontal(|ui| {
                    ui.label("Switches");
                    if number(ui, &mut own.numbers[0], Some(0.0), if own.clock == Some(true) { "MHz" } else { "Mbit/s" }, ("guess", "Taken for a net that does not switch", p.warn), p) {
                        m.nets.insert(n.clone(), own);
                        changed = true;
                    }
                });
            });
        }
        m.changed |= changed;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Signals").strong());
            ui.add(egui::TextEdit::singleline(&mut m.find).hint_text("find").desired_width(120.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(RichText::new("over the limit").small().color(p.weak)));
        });
        let want = m.find.to_lowercase();
        let list: Vec<usize> = (0..r.rows.len()).filter(|&i| want.is_empty() || r.rows[i].name.to_lowercase().contains(&want) || r.rows[i].partner.as_ref().is_some_and(|q| q.to_lowercase().contains(&want))).collect();
        let line = ui.text_style_height(&egui::TextStyle::Body) + 6.0;
        egui::ScrollArea::vertical().id_salt("emissions-nets").auto_shrink([false, false]).show_rows(ui, line, list.len(), |ui, range| {
            for &i in &list[range] {
                let q = &r.rows[i];
                let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), line), egui::Sense::click());
                if picked == Some(i) || resp.hovered() {
                    ui.painter().rect_filled(area, 3.0, if picked == Some(i) { p.accent.gamma_multiply(0.35) } else { p.weak.gamma_multiply(0.18) });
                }
                let left = egui::Rect::from_min_max(area.min, egui::pos2(area.right() - 76.0, area.bottom()));
                ui.painter_at(left).text(egui::pos2(area.left() + 4.0, area.center().y), Align2::LEFT_CENTER, title(q), FontId::proportional(13.0), p.text);
                ui.painter_at(area).text(egui::pos2(area.right() - 6.0, area.center().y), Align2::RIGHT_CENTER, over(q.over), FontId::proportional(13.0), if q.over > 0.0 { p.warn } else { p.text });
                if resp.on_hover_text(format!("{}: click to see its spectrum and to change what is taken for it", q.name)).clicked() {
                    m.pick = (picked != Some(i)).then(|| q.name.clone());
                    if m.pick.is_some() {
                        m.layer = q.at.1;
                        if !m.at.whole() {
                            m.at.look_at = Some(q.at.0);
                        }
                    }
                }
            }
        });
        go
    }

    fn emissions_map(&mut self, ui: &mut egui::Ui, r: &Arc<Emissions>, h: f32, dark: bool) {
        let p = self.p;
        let m = &mut self.emissions;
        if m.seen != Arc::as_ptr(r) as usize {
            if m.seen == 0 && m.layer == 0 {
                m.layer = r.spots.first().and_then(|s| s.layer).unwrap_or_else(|| r.busiest_layer());
            }
            m.seen = Arc::as_ptr(r) as usize;
        }
        m.layer = m.layer.min(r.layers.len() - 1);
        ui.horizontal_wrapped(|ui| {
            for (i, l) in r.layers.iter().enumerate() {
                ui.selectable_value(&mut m.layer, i, l.trim_end_matches(".Cu"));
            }
            if !m.at.whole() && ui.small_button("Whole board").clicked() {
                m.at = MapView::default();
            }
        });
        let row = m.picked(r);
        let low = (0.36 * h).clamp(130.0, 300.0);
        let size = vec2(ui.available_width(), (h - low - 84.0).clamp(160.0, 1400.0));
        let (area, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        let painter = ui.painter_at(area);
        let (board, scale) = m.at.place(ui, &resp, r.size);
        let px = (board.size() * ui.ctx().pixels_per_point()).max_elem().min(1600.0) / board.size().max_elem();
        let (w, hh) = (((board.width() * px) as usize).max(8), ((board.height() * px) as usize).max(8));
        let key = format!("{:p} {} {w} {hh} {dark}", Arc::as_ptr(r), m.layer);
        if key != m.key || m.tex.is_none() {
            let pic = r.draw(m.layer, w, hh, false, dark);
            m.tex = Some(ui.ctx().load_texture("emissions-map", egui::ColorImage::from_rgba_unmultiplied([w, hh], &pic.rgba), egui::TextureOptions::LINEAR));
            m.key = key;
        }
        if let Some(t) = &m.tex {
            painter.image(t.id(), board, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        }
        let place = |q: [f64; 2]| board.left_bottom() + vec2(q[0] as f32, -q[1] as f32) * scale;
        let picked = |net: usize| row.is_some() && r.row_index(net) == row;
        for front in [false, true] {
            for s in r.stretches.iter().filter(|s| s.layer == m.layer && picked(s.net) == front) {
                let (a, b) = (place(s.a), place(s.b));
                let wide = (s.w as f32 * scale).max(1.2);
                if !egui::Rect::from_two_pos(a, b).expand(wide).intersects(area) {
                    continue;
                }
                let c = r.color(s).map_or(p.weak.gamma_multiply(0.6), rgb);
                if front {
                    painter.line_segment([a, b], Stroke::new(wide + 3.0, p.text));
                }
                painter.line_segment([a, b], Stroke::new(wide, if front || row.is_none() { c } else { c.gamma_multiply(0.55) }));
                if wide > 3.0 {
                    painter.circle_filled(a, 0.5 * wide, c);
                    painter.circle_filled(b, 0.5 * wide, c);
                }
            }
        }
        for (c, o) in r.cables.iter().zip(&r.cable_over).filter(|c| c.0.attached) {
            let around = egui::Rect::from_two_pos(place(c.lo), place(c.hi)).expand(2.0);
            painter.rect_stroke(around, 2.0, Stroke::new(1.6, if o.is_some_and(|o| o > 0.0) { p.warn } else { p.text }), egui::StrokeKind::Outside);
            if around.width() > 14.0 {
                tag(&painter, around.center(), &c.part, Color32::from_black_alpha(170), 11.0);
            }
        }
        for (i, s) in r.spots.iter().enumerate().filter(|(_, s)| s.layer.is_none_or(|l| l == m.layer)).rev() {
            let c = place(s.at);
            painter.circle(c, 9.0, if s.hot { p.err } else { p.warn }, Stroke::new(1.5, Color32::WHITE));
            painter.text(c, Align2::CENTER_CENTER, i + 1, FontId::proportional(11.0), Color32::WHITE);
        }
        let under = |at: egui::Pos2| r.near(m.layer, [((at.x - board.left()) / scale) as f64, ((board.bottom() - at.y) / scale) as f64], (3.0 / scale) as f64);
        if let Some(at) = resp.hover_pos()
            && let Some(s) = under(at)
        {
            let t = r.row_index(s.net).map_or("does not switch".to_string(), |i| {
                let q = &r.rows[i];
                format!("{} against the limit, at {}", over(q.over), hertz(q.worst.f))
            });
            tag(&painter, at + vec2(0.0, -18.0), &format!("{}   {t}", r.name(s.net)), Color32::from_black_alpha(215), 13.0);
        }
        if resp.clicked()
            && let Some(at) = resp.interact_pointer_pos()
        {
            m.pick = under(at).map(|s| r.row_index(s.net).map_or(r.name(s.net), |i| &r.rows[i].name).to_string());
        }
        let (lo, hi) = r.scale();
        ui.horizontal(|ui| {
            ui.label(format!("{lo:.0}"));
            color_bar(ui);
            ui.label(format!("+{hi:.0} dB over the limit"));
        });
        draw_spectrum(ui, r, m.picked(r), low, &p);
    }

    /// Bring a weak spot into sight.
    fn show_emissions_spot(&mut self, r: &Emissions, i: usize) {
        let Some(s) = r.spots.get(i) else { return };
        let m = &mut self.emissions;
        m.pick = Some(r.rows[r.spot_rows[i]].name.clone());
        if let Some(l) = s.layer {
            m.layer = l;
        }
        m.at.go_to(s.at);
    }

    fn emissions_answer(&mut self, ui: &mut egui::Ui, r: &Arc<Emissions>, p: &Pal) {
        let a = &r.answer;
        if a["ok"] == json!(true) {
            ui.label(RichText::new(if r.spots.is_empty() { "✔ Nothing to fix" } else { "✔ Nothing that must be fixed" }).strong().color(p.ok));
        } else {
            ui.label(RichText::new("⚠ Something to fix").strong().color(p.err));
        }
        egui::Grid::new("emissions-numbers").num_columns(2).striped(true).show(ui, |ui| {
            for q in a["quantities"].as_array().into_iter().flatten().filter(|q| q["name"] != json!("Weak spots")) {
                ui.label(q["name"].as_str().unwrap_or(""));
                let (v, unit) = (q["value"].as_f64().unwrap_or(0.0), q["unit"].as_str().unwrap_or(""));
                ui.label(RichText::new(if unit.is_empty() { format!("{v:.0}") } else { format!("{v:.1} {unit}") }).strong());
                ui.end_row();
            }
        });
        if !r.spots.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("Weak spots").strong());
            for (i, s) in r.spots.iter().enumerate() {
                let t = RichText::new(format!("{}  {}", i + 1, s.text)).color(if s.hot { p.err } else { p.warn });
                if ui.add(egui::Label::new(t).sense(egui::Sense::click()).wrap()).on_hover_text("Show it on the map").clicked() {
                    self.show_emissions_spot(r, i);
                }
            }
        }
        ui.add_space(6.0);
        for w in a["warnings"].as_array().into_iter().flatten() {
            ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
        }
        ui.label(RichText::new(a["note"].as_str().unwrap_or("")).small().color(p.weak));
    }
}

/// Field at 3 m over frequency: all signals together, the picked one, and the limit.
fn draw_spectrum(ui: &mut egui::Ui, r: &Emissions, row: Option<usize>, h: f32, p: &Pal) {
    ui.label(RichText::new(row.map_or("Field at 3 m: all signals together".into(), |i| format!("Field at 3 m: {} in front of all signals together", title(&r.rows[i])))).strong());
    let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), h), egui::Sense::hover());
    let painter = ui.painter_at(area);
    let inner = egui::Rect::from_min_max(area.min + vec2(58.0, 6.0), area.max - vec2(18.0, 20.0));
    let (lo, hi) = r.ends();
    let wide = (TO / FROM).ln();
    let x = |f: f64| inner.left() + inner.width() * ((f / FROM).ln() / wide) as f32;
    let y = |e: f64| inner.bottom() - inner.height() * ((e.clamp(lo, hi) - lo) / (hi - lo)) as f32;
    let small = FontId::proportional(11.0);
    let grid = Stroke::new(0.7, p.weak.gamma_multiply(0.35));
    for f in TICKS {
        painter.vline(x(f), inner.y_range(), grid);
        painter.text(egui::pos2(x(f), inner.bottom() + 4.0), Align2::CENTER_TOP, hertz(f), small.clone(), p.weak);
    }
    for e in (lo as i32..=hi as i32).step_by(20) {
        painter.hline(inner.x_range(), y(e as f64), grid);
        painter.text(egui::pos2(inner.left() - 5.0, y(e as f64)), Align2::RIGHT_CENTER, if e == lo as i32 { "dBµV/m".to_string() } else { e.to_string() }, small.clone(), p.weak);
    }
    let bar = |f: f64, e: f64, s: Stroke| {
        painter.line_segment([egui::pos2(x(f), inner.bottom()), egui::pos2(x(f), y(e))], s);
    };
    r.total.iter().for_each(|(f, e)| bar(*f, *e, Stroke::new(2.0, p.weak.gamma_multiply(if row.is_some() { 0.4 } else { 0.8 }))));
    if let Some(i) = row {
        r.rows[i].tones.iter().filter(|t| t.e > lo).for_each(|t| bar(t.f, t.e, Stroke::new(2.0, p.accent)));
    }
    let edge: Vec<egui::Pos2> = (0..=300).map(|i| FROM * (TO / FROM).powf(i as f64 / 300.0)).map(|f| egui::pos2(x(f), y(limit(r.class, f)))).collect();
    painter.text(edge[4] - vec2(0.0, 3.0), Align2::LEFT_BOTTOM, if r.class == Class::A { "limit, class A" } else { "limit, class B" }, small, p.err);
    painter.add(egui::Shape::line(edge, Stroke::new(2.0, p.err)));
    if let Some(at) = resp.hover_pos().filter(|a| inner.contains(*a)) {
        let list: Vec<(f64, f64)> = row.map_or(r.total.clone(), |i| r.rows[i].tones.iter().map(|t| (t.f, t.e)).collect());
        if let Some((f, e)) = list.into_iter().min_by(|a, b| (x(a.0) - at.x).abs().total_cmp(&(x(b.0) - at.x).abs())) {
            painter.vline(x(f), inner.y_range(), Stroke::new(1.0, p.text));
            tag(&painter, egui::pos2(x(f).clamp(inner.left() + 100.0, (inner.right() - 100.0).max(inner.left() + 100.0)), inner.top() + 10.0), &format!("{}   {e:.0} dBµV/m, {}", hertz(f), over(e - limit(r.class, f))), Color32::from_black_alpha(215), 12.0);
        }
    }
}

/// The connectors: whether a cable is on them, how long and whether it has a shield, to type over. True when changed.
fn cable_numbers(ui: &mut egui::Ui, m: &mut EmissionsUi, r: &Emissions, p: &Pal) -> bool {
    let mut hit = false;
    egui::Grid::new("emissions-cables-own").num_columns(5).show(ui, |ui| {
        for (t, tip) in [("on", "A cable is plugged in"), ("", ""), ("length", ""), ("shield", "A shield around all wires, joined to the board's ground at the connector"), ("ferrite", "Impedance of a ferrite core around the cable, from its datasheet at 100 MHz; 0: none")] {
            ui.label(RichText::new(t).small().color(p.weak)).on_hover_text(tip);
        }
        ui.end_row();
        // the loudest cables first, connectors without one last
        let mut order: Vec<usize> = (0..r.cables.len()).collect();
        let loud = |i: usize| r.cable_over[i].unwrap_or(f64::NEG_INFINITY);
        order.sort_by(|a, b| r.cables[*b].attached.cmp(&r.cables[*a].attached).then(loud(*b).total_cmp(&loud(*a))));
        for c in order {
            let (q, o) = (&r.cables[c], r.cable_over[c]);
            let mut own = m.cables.get(&q.part).copied().unwrap_or_default();
            let before = own;
            let mut on = own.attached.unwrap_or(q.attached);
            if ui.checkbox(&mut on, "").changed() {
                own.attached = Some(on);
            }
            let typed = own != OwnCable::default();
            ui.label(RichText::new(&q.part).color(if o.is_some_and(|o| o > 0.0) { p.warn } else { p.text })).on_hover_text(format!("{} with {} wires{}{}", q.what, q.wires, o.map_or(String::new(), |o| format!(", {} against the limit", over(o))), if typed { "" } else { ". Taken from the kind of connector" }));
            let color = |mine: bool| if mine { p.text } else { p.warn };
            ui.scope(|ui| {
                ui.visuals_mut().override_text_color = Some(color(own.length.is_some()));
                let mut v = own.length.unwrap_or(q.length);
                if ui.add_enabled(on, egui::DragValue::new(&mut v).speed(0.01).range(0.02..=100.0).max_decimals(2).suffix(" m")).changed() {
                    own.length = Some(v);
                }
            });
            let mut s = own.shielded.unwrap_or(q.shielded);
            if ui.add_enabled(on, egui::Checkbox::new(&mut s, "")).changed() {
                own.shielded = Some(s);
            }
            let mut z = own.ferrite.unwrap_or(q.ferrite);
            if ui.add_enabled(on, egui::DragValue::new(&mut z).speed(1.0).range(0.0..=10000.0).max_decimals(0).suffix(" Ω")).changed() {
                own.ferrite = Some(z);
            }
            ui.end_row();
            if own != before {
                m.cables.insert(q.part.clone(), own);
                hit = true;
            }
        }
    });
    hit
}

/// What is taken for one signal, to look at and to type over. True when changed.
fn net_numbers(ui: &mut egui::Ui, m: &mut EmissionsUi, q: &Row, p: &Pal) -> bool {
    ui.label(RichText::new(title(q)).strong()).on_hover_text(&q.name);
    ui.label(RichText::new(format!("{}, {:.0} mm, of it {:.0} mm seen from outside", q.what, q.length, q.open)).small().color(p.weak)).on_hover_text("Tracks between ground layers are not seen from outside and hardly radiate");
    let name = m.nets.keys().find(|n| **n == q.name || q.partner.as_ref() == Some(n)).cloned().unwrap_or(q.name.clone());
    let mut own = m.nets.get(&name).copied().unwrap_or_default();
    let mut hit = false;
    egui::Grid::new("emissions-own").num_columns(3).show(ui, |ui| {
        let mut clock = own.clock.unwrap_or(q.rate.clock);
        ui.label("Switches").on_hover_text("0: does not switch");
        hit |= number(ui, &mut own.numbers[0], Some(q.rate.mega), if clock { "MHz" } else { "Mbit/s" }, if q.rate.sure { ("board", &q.rate.why, p.ok) } else { ("guess", &q.rate.why, p.warn) }, p);
        ui.end_row();
        ui.label("").on_hover_text("");
        if ui.checkbox(&mut clock, "steady clock").on_hover_text("A clock puts all of its noise on a few frequencies. Data spreads it out").changed() {
            own.clock = Some(clock);
            hit = true;
        }
        ui.end_row();
        ui.label("Edge").on_hover_text("Time that it takes to switch. Slower edges radiate less");
        hit |= number(ui, &mut own.numbers[1], Some(q.rise), "ns", if q.given[1] { ("signal check", "Typed in the signal check", p.ok) } else { ("guess", "Usual for this kind of signal", p.warn) }, p);
        ui.end_row();
        ui.label("Swing").on_hover_text("Voltage between low and high, of one track");
        hit |= number(ui, &mut own.numbers[2], Some(q.volts), "V", if q.given[2] { ("signal check", "Typed in the signal check", p.ok) } else { ("guess", &q.swing_from, p.warn) }, p);
        ui.end_row();
    });
    own.numbers[1] = own.numbers[1].filter(|v| *v > 0.0);
    own.numbers[2] = own.numbers[2].filter(|v| *v > 0.0);
    if hit {
        m.nets.insert(name, own);
    }
    hit
}
