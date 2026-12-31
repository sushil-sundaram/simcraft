//! Signal check of a whole board: the nets and what is taken for them on the left, the tracks coloured by impedance or
//! crosstalk in the middle, the weak spots on the right.

use super::SimApp;
use super::power::{Job, MapView, color_bar, tag, take};
use super::theme::{Pal, primary};
use crate::kicad::checkup::Check;
use crate::kicad::signals::{Row, Show, Signals};
use eframe::egui::{self, Align2, Color32, FontId, RichText, Stroke, vec2};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::sync::{Arc, PoisonError};

/// The numbers of a net that can be typed over, as `pcb_signals` calls them.
const OWN: [&str; 3] = ["target_ohm", "rise_ns", "volts"];

pub struct SignalsUi {
    path: String,
    /// What was typed, by net.
    own: BTreeMap<String, [Option<f64>; 3]>,
    rise: f64,
    limit: f64,
    tolerance: f64,
    /// Insulation under the outer layers [mm]; 0: as in the file.
    gap: f64,
    /// Something was typed since the last check.
    changed: bool,
    job: Option<Job>,
    error: Option<String>,
    show: Show,
    layer: usize,
    seen: usize,
    find: String,
    /// Row of the answer that is picked.
    row: Option<usize>,
    at: MapView,
    tex: Option<egui::TextureHandle>,
    key: String,
}
impl Default for SignalsUi {
    fn default() -> Self {
        SignalsUi { path: String::new(), own: BTreeMap::new(), rise: 1.0, limit: 10.0, tolerance: 10.0, gap: 0.0, changed: false, job: None, error: None, show: Show::Impedance, layer: 0, seen: 0, find: String::new(), row: None, at: MapView::default(), tex: None, key: String::new() }
    }
}

impl SignalsUi {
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
        for (net, v) in old["nets"].as_object().into_iter().flatten() {
            self.own.insert(net.clone(), OWN.map(|k| v[k].as_f64()));
        }
        for (k, v) in [("rise_ns", &mut self.rise), ("max_noise_percent", &mut self.limit), ("tolerance_percent", &mut self.tolerance), ("outer_gap_mm", &mut self.gap)] {
            if let Some(x) = old[k].as_f64() {
                *v = x;
            }
        }
    }
    fn question(&self) -> Value {
        let nets: serde_json::Map<String, Value> = self
            .own
            .iter()
            .filter(|(_, v)| v.iter().any(|x| x.is_some()))
            .map(|(n, v)| (n.clone(), OWN.iter().zip(v).filter_map(|(k, x)| Some((k.to_string(), json!((*x)?)))).collect::<serde_json::Map<_, _>>().into()))
            .collect();
        let gap = (self.gap > 0.0).then_some(self.gap);
        json!({"path": self.path, "nets": nets, "rise_ns": self.rise, "max_noise_percent": self.limit, "tolerance_percent": self.tolerance, "outer_gap_mm": gap})
    }
}

/// Name of a row: one half of a pair stands for both.
fn title(r: &Row) -> String {
    let last = |n: &str| n.rsplit('/').next().unwrap_or(n).to_string();
    r.partner.as_ref().map_or(last(&r.name), |q| format!("{} / {}", last(&r.name), last(q)))
}

impl SimApp {
    fn check_signals(&mut self, args: Value) {
        self.signals.error = None;
        self.signals.changed = false;
        self.signals.job = Some(self.board_job("pcb_signals", args));
    }

    /// For the `__ui` test hook: `show`, `layer`, `net` (picked), `nets` as `pcb_signals` takes them, and `check`.
    pub(super) fn signals_request(&mut self, q: &Value) {
        if let Some(s) = q["show"].as_str().and_then(Show::parse) {
            self.signals.show = s;
        }
        if let Some(l) = q["layer"].as_u64() {
            self.signals.layer = l as usize;
        }
        if let Some(n) = q["net"].as_str() {
            let r = self.core.session.lock().unwrap_or_else(PoisonError::into_inner).signals.clone();
            self.signals.row = r.and_then(|r| r.rows.iter().position(|r| r.name == n || r.partner.as_deref() == Some(n)));
        }
        self.signals.fill(q);
        if q["check"] == json!(true) {
            self.check_signals(self.signals.question());
        }
    }

    pub(super) fn draw_signals(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (path, old, result, dark) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.model.signals.clone(), s.signals.clone(), s.display.dark)
        };
        let Some(path) = path else {
            ui.label(RichText::new("Import a KiCad board first (GEOMETRY, KiCad PCB).").color(p.weak));
            return;
        };
        let result = result.filter(|r| r.path == path);
        if self.signals.path != path && !self.core.is_busy() {
            self.signals = SignalsUi { path: path.clone(), show: self.signals.show, ..Default::default() };
            if let Some(old) = &old {
                self.signals.fill(old);
            }
            // nothing needs to be typed: the first answer comes by itself
            if result.is_none() {
                self.check_signals(json!({"path": path}));
            }
        }
        if let Some(r) = take(&mut self.signals.job) {
            self.signals.error = r.err();
        }
        if let Some(r) = result.as_ref().filter(|_| self.signals.path == path)
            && let Some(i) = self.opened(Check::Signals)
        {
            self.signals.seen = Arc::as_ptr(r) as usize;
            self.show_signals_spot(r, i);
        }
        if self.signals.job.is_some() || self.signals.path != path {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(120));
        }
        let h = ui.available_height().max(330.0);
        let mut go = false;
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(330.0, h), egui::Layout::top_down(egui::Align::Min), |ui| go = self.signals_form(ui, result.as_ref(), &p));
            ui.separator();
            let Some(r) = result else {
                ui.vertical(|ui| {
                    ui.label(RichText::new("No answer yet").color(p.weak));
                    ui.label("SimCraft cuts across every track and works out its impedance and how much its neighbours disturb it. What each net is, how fast it switches and which impedance it wants is filled in from its name, its net class and its chips. You can type over all of it afterwards.");
                });
                return;
            };
            let wide = ui.available_width();
            let list = if wide > 760.0 { 330.0 } else { 0.0 };
            ui.vertical(|ui| {
                ui.set_width((wide - list - 14.0).max(260.0));
                self.signals_map(ui, &r, h, dark);
                if list == 0.0 {
                    self.signals_answer(ui, &r, &p);
                }
            });
            if list > 0.0 {
                ui.separator();
                egui::ScrollArea::vertical().id_salt("signals-answer").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| self.signals_answer(ui, &r, &p)));
            }
        });
        if go {
            self.check_signals(self.signals.question());
        }
    }

    fn signals_form(&mut self, ui: &mut egui::Ui, r: Option<&Arc<Signals>>, p: &Pal) -> bool {
        let m = &mut self.signals;
        let mut go = false;
        ui.horizontal(|ui| {
            if m.job.is_some() {
                if ui.add(primary(p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
                ui.spinner();
                ui.label("Looking at every track");
            } else {
                go = ui.add_enabled(!self.core.is_busy(), primary(p, "📶  Check signals")).clicked();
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
        egui::CollapsingHeader::new("Edges, limits and insulation").id_salt("signals-more").default_open(false).show(ui, |ui| {
            egui::Grid::new("signals-limits").num_columns(2).show(ui, |ui| {
                ui.label("Edge of ordinary logic").on_hover_text("Time that a signal takes to switch. Shorter edges make more crosstalk. It is in the chip's datasheet (rise time)");
                changed |= ui.add(egui::DragValue::new(&mut m.rise).speed(0.01).range(0.01..=1000.0).suffix(" ns")).changed();
                ui.end_row();
                ui.label("Crosstalk up to").on_hover_text("Largest noise that is still fine, of the signal's swing");
                changed |= ui.add(egui::DragValue::new(&mut m.limit).speed(0.1).range(0.1..=100.0).suffix(" %")).changed();
                ui.end_row();
                ui.label("Impedance within").on_hover_text("How far it may be off what the net wants");
                changed |= ui.add(egui::DragValue::new(&mut m.tolerance).speed(0.1).range(0.5..=50.0).suffix(" %")).changed();
                ui.end_row();
                ui.label("Under the outer layers").on_hover_text("Thickness of the insulation under the top and bottom copper. It decides the impedance more than anything else: take it from your board maker's stack-up");
                changed |= ui.add(egui::DragValue::new(&mut m.gap).speed(0.005).range(0.0..=3.0).max_decimals(3).custom_formatter(|v, _| if v == 0.0 { "as in the file".into() } else { format!("{v:.3} mm") }).custom_parser(|s| s.trim().trim_end_matches("mm").trim().parse().ok())).changed();
                ui.end_row();
            });
        });
        m.changed |= changed;
        let Some(r) = r else { return go };
        ui.add_space(4.0);
        m.row = m.row.filter(|i| *i < r.rows.len());
        if let Some(i) = m.row {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                net_numbers(ui, m, &r.rows[i], p);
            });
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new("Nets").strong());
            ui.add(egui::TextEdit::singleline(&mut m.find).hint_text("find").desired_width(120.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(RichText::new("impedance, crosstalk").small().color(p.weak)));
        });
        let want = m.find.to_lowercase();
        let list: Vec<usize> = r.order.iter().copied().filter(|&i| want.is_empty() || r.rows[i].name.to_lowercase().contains(&want) || r.rows[i].partner.as_ref().is_some_and(|q| q.to_lowercase().contains(&want))).collect();
        let line = ui.text_style_height(&egui::TextStyle::Body) + 6.0;
        egui::ScrollArea::vertical().id_salt("signals-nets").auto_shrink([false, false]).show_rows(ui, line, list.len(), |ui, range| {
            for &i in &list[range] {
                let q = &r.rows[i];
                let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), line), egui::Sense::click());
                if m.row == Some(i) || resp.hovered() {
                    ui.painter().rect_filled(area, 3.0, if m.row == Some(i) { p.accent.gamma_multiply(0.35) } else { p.weak.gamma_multiply(0.18) });
                }
                let put = |x: f32, align: Align2, t: String, c: Color32| {
                    ui.painter_at(area).text(egui::pos2(x, area.center().y), align, t, FontId::proportional(13.0), c);
                };
                let left = egui::Rect::from_min_max(area.min, egui::pos2(area.right() - 118.0, area.bottom()));
                ui.painter_at(left).text(egui::pos2(area.left() + 4.0, area.center().y), Align2::LEFT_CENTER, title(q), FontId::proportional(13.0), p.text);
                put(area.right() - 58.0, Align2::RIGHT_CENTER, q.z.map_or("–".into(), |z| format!("{:.0} Ω", z[0])), if q.off_target { p.warn } else { p.text });
                put(area.right() - 6.0, Align2::RIGHT_CENTER, format!("{:.1} %", q.noise), if q.noise > m.limit { p.warn } else { p.text });
                if resp.on_hover_text(format!("{}: click to see and change what is taken for it", q.name)).clicked() {
                    m.row = (m.row != Some(i)).then_some(i);
                    if let Some(s) = m.row.and_then(|i| r.longest(i)) {
                        m.layer = s.layer;
                        if !m.at.whole() {
                            m.at.look_at = Some([0.5 * (s.a[0] + s.b[0]), 0.5 * (s.a[1] + s.b[1])]);
                        }
                    }
                }
            }
        });
        go
    }

    fn signals_map(&mut self, ui: &mut egui::Ui, r: &Arc<Signals>, h: f32, dark: bool) {
        let p = self.p;
        let m = &mut self.signals;
        if m.seen != Arc::as_ptr(r) as usize {
            if m.seen == 0 && m.layer == 0 {
                m.layer = r.busiest_layer();
            }
            m.seen = Arc::as_ptr(r) as usize;
        }
        m.layer = m.layer.min(r.layers.len() - 1);
        ui.horizontal_wrapped(|ui| {
            for (s, name, tip) in [(Show::Impedance, "Impedance", "Of each track by itself; that of the pairs is in the list. Violet: no ground near"), (Show::Crosstalk, "Crosstalk", "Noise that all neighbours together make on a net, of its swing")] {
                ui.selectable_value(&mut m.show, s, name).on_hover_text(tip);
            }
            ui.separator();
            for (i, l) in r.layers.iter().enumerate() {
                ui.selectable_value(&mut m.layer, i, l.trim_end_matches(".Cu"));
            }
            if !m.at.whole() && ui.small_button("Whole board").clicked() {
                m.at = MapView::default();
            }
        });
        let size = vec2(ui.available_width(), (h - 62.0).clamp(220.0, 1400.0));
        let (area, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        let painter = ui.painter_at(area);
        let (board, scale) = m.at.place(ui, &resp, r.size);
        let px = (board.size() * ui.ctx().pixels_per_point()).max_elem().min(1600.0) / board.size().max_elem();
        let (w, hh) = (((board.width() * px) as usize).max(8), ((board.height() * px) as usize).max(8));
        let key = format!("{:p} {} {w} {hh} {dark}", Arc::as_ptr(r), m.layer);
        if key != m.key || m.tex.is_none() {
            let pic = r.draw(m.show, m.layer, w, hh, false, dark);
            m.tex = Some(ui.ctx().load_texture("signals-map", egui::ColorImage::from_rgba_unmultiplied([w, hh], &pic.rgba), egui::TextureOptions::LINEAR));
            m.key = key;
        }
        if let Some(t) = &m.tex {
            painter.image(t.id(), board, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        }
        let place = |q: [f64; 2]| board.left_bottom() + vec2(q[0] as f32, -q[1] as f32) * scale;
        let picked = |net: usize| m.row.is_some() && r.row_index(net) == m.row;
        for front in [false, true] {
            for s in r.stretches.iter().filter(|s| s.layer == m.layer && picked(s.net) == front) {
                let (a, b) = (place(s.a), place(s.b));
                let wide = (s.w as f32 * scale).max(1.2);
                if !egui::Rect::from_two_pos(a, b).expand(wide).intersects(area) {
                    continue;
                }
                let [x, y, z] = r.color(m.show, s);
                let c = Color32::from_rgb(x, y, z);
                if front {
                    painter.line_segment([a, b], Stroke::new(wide + 3.0, p.text));
                }
                painter.line_segment([a, b], Stroke::new(wide, if front || m.row.is_none() { c } else { c.gamma_multiply(0.55) }));
                // round ends, where they can be seen
                if wide > 3.0 {
                    painter.circle_filled(a, 0.5 * wide, c);
                    painter.circle_filled(b, 0.5 * wide, c);
                }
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
            let mut t = format!("{}   {}", r.name(s.net), if s.z.is_nan() { "no ground near".into() } else { format!("{:.0} Ω", s.z) });
            if let Some(z) = s.zdiff {
                t += &format!(", pair {z:.0} Ω");
            }
            if let Some(q) = r.row(s.net) {
                t += &format!(", crosstalk {:.1} %", q.noise);
            }
            tag(&painter, at + vec2(0.0, -18.0), &t, Color32::from_black_alpha(215), 13.0);
        }
        if resp.clicked()
            && let Some(at) = resp.interact_pointer_pos()
        {
            m.row = under(at).and_then(|s| r.row_index(s.net));
        }
        let (lo, hi) = r.scale(m.show);
        ui.horizontal(|ui| {
            ui.label(format!("{lo:.0}"));
            color_bar(ui);
            ui.label(format!("{hi:.0} {}", m.show.unit()));
        });
    }

    /// Bring a weak spot into sight.
    fn show_signals_spot(&mut self, r: &Signals, i: usize) {
        let Some(s) = r.spots.get(i) else { return };
        let m = &mut self.signals;
        if let Some(l) = s.layer {
            m.layer = l;
            m.row = r.near(l, s.at, 0.05).and_then(|s| r.row_index(s.net));
        }
        m.at.go_to(s.at);
    }

    fn signals_answer(&mut self, ui: &mut egui::Ui, r: &Arc<Signals>, p: &Pal) {
        let a = &r.answer;
        if a["ok"] == json!(true) {
            ui.label(RichText::new(if r.spots.is_empty() { "✔ Nothing to fix" } else { "✔ Nothing that must be fixed" }).strong().color(p.ok));
        } else {
            ui.label(RichText::new("⚠ Something to fix").strong().color(p.err));
        }
        egui::Grid::new("signals-numbers").num_columns(2).striped(true).show(ui, |ui| {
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
                    self.show_signals_spot(r, i);
                }
            }
        }
        ui.add_space(6.0);
        let stack = &a["stack_up"];
        ui.label(RichText::new(if stack["from_file"] == json!(true) { "Insulation, from the board's file" } else { "Insulation, in part assumed" }).strong());
        egui::Grid::new("signals-stack").num_columns(3).striped(true).show(ui, |ui| {
            for g in stack["insulation"].as_array().into_iter().flatten() {
                ui.label(format!("below {}", g["below"].as_str().unwrap_or("").trim_end_matches(".Cu")));
                ui.label(format!("{:.3} mm", g["mm"].as_f64().unwrap_or(0.0)));
                ui.label(format!("εr {:.2}", g["permittivity"].as_f64().unwrap_or(0.0)));
                ui.end_row();
            }
        });
        ui.add_space(4.0);
        for w in a["warnings"].as_array().into_iter().flatten() {
            ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
        }
        ui.label(RichText::new(a["note"].as_str().unwrap_or("")).small().color(p.weak));
    }
}

/// What is known and taken for one net, to look at and to type over.
fn net_numbers(ui: &mut egui::Ui, m: &mut SignalsUi, q: &Row, p: &Pal) {
    ui.label(RichText::new(title(q)).strong()).on_hover_text(&q.name);
    ui.label(RichText::new(format!("{}, {:.1} mm, {:.0} ps", q.what, q.length, q.delay)).small().color(p.weak));
    if let Some([z, lo, hi]) = q.z {
        ui.label(format!("{z:.0} Ω, between {lo:.0} and {hi:.0} Ω along the way"));
    }
    let name = m.own.keys().find(|n| **n == q.name || q.partner.as_ref() == Some(n)).cloned().unwrap_or(q.name.clone());
    let mut own = m.own.get(&name).copied().unwrap_or_default();
    let before = own;
    // the estimate, unless the answer already holds a typed value
    let taken = [q.target, Some(q.rise), Some(q.volts)];
    egui::Grid::new("signals-own").num_columns(3).show(ui, |ui| {
        for (k, (label, unit, tip)) in [("Should have", " Ω", "Impedance that this net wants; of a pair between its two tracks"), ("Edge", " ns", "Time that it takes to switch"), ("Swing", " V", "Voltage between low and high, of one track")].into_iter().enumerate() {
            ui.label(label).on_hover_text(tip);
            let mut v = own[k].or(taken[k]).unwrap_or(0.0);
            let speed = [0.5, 0.01, 0.01][k];
            if ui.add(egui::DragValue::new(&mut v).speed(speed).range(0.0..=1000.0).max_decimals(3).custom_formatter(move |v, _| if v == 0.0 { "any".into() } else { format!("{}{unit}", (v * 1e3).round() / 1e3) }).custom_parser(|s| s.trim().trim_end_matches(|c: char| !c.is_ascii_digit()).parse().ok())).changed() {
                own[k] = (v > 0.0).then_some(v);
            }
            ui.horizontal(|ui| {
                let (word, why, c) = match (own[k], k) {
                    (Some(_), _) => ("yours", "Your value".to_string(), p.weak),
                    (None, 0) if q.class.is_some() => ("net class", q.class.clone().unwrap_or_default(), p.ok),
                    (None, 0) if q.target.is_none() => ("", String::new(), p.weak),
                    (None, 2) => ("guess", q.swing_from.clone(), p.warn),
                    _ => ("guess", format!("Usual for {}", q.what), p.warn),
                };
                ui.label(RichText::new(word).small().color(c)).on_hover_text(why);
                if own[k].is_some() && ui.small_button("✕").on_hover_text("Back to the estimate").clicked() {
                    own[k] = None;
                }
            });
            ui.end_row();
        }
    });
    if own != before {
        m.changed = true;
        m.own.insert(name, own);
    }
    if !q.from.is_empty() {
        ui.label(RichText::new(format!("{:.1} % noise, from", q.noise)).small());
        for (n, x) in &q.from {
            ui.label(RichText::new(format!("   {n}  {x:.1} %")).small().color(p.weak));
        }
    }
}
