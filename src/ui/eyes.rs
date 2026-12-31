//! Eye diagrams of a whole board: the fast signals and what is taken for them on the left, the board and the eye of the
//! picked signal in the middle, the weak spots on the right.

use super::SimApp;
use super::power::{Job, MapView, color_bar, tag, take};
use super::supply::{number, rgb, short};
use super::theme::{Pal, primary};
use crate::kicad::checkup::Check;
use crate::kicad::eyes::{Eyes, Row, tick};
use eframe::egui::{self, Align2, Color32, FontId, RichText, Stroke, vec2};
use serde_json::{Map, Value, json};
use std::collections::BTreeMap;
use std::sync::{Arc, PoisonError};

/// The numbers of a signal that can be typed over, as `pcb_eyes` calls them.
const NET: [&str; 9] = ["mbps", "rise_ns", "volts", "driver_ohm", "receiver_ohm", "receiver_pf", "need_mv", "need_ui", "jitter_ui"];

/// What was typed for a signal: its numbers, and the parts at its ends.
#[derive(Debug, Clone, Default, PartialEq)]
struct Own {
    numbers: [Option<f64>; 9],
    ends: [Option<String>; 2],
}

#[derive(Default)]
pub struct EyesUi {
    path: String,
    nets: BTreeMap<String, Own>,
    /// Edge of ordinary logic, insulation under the outer layers and its loss tangent; None: as they are taken by themselves.
    more: [Option<f64>; 3],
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
    eye: Option<egui::TextureHandle>,
    eye_key: String,
}
const MORE: [&str; 3] = ["rise_ns", "outer_gap_mm", "loss_tangent"];

impl EyesUi {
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
            self.nets.insert(n.clone(), Own { numbers: NET.map(|k| v[k].as_f64()), ends: ["from", "to"].map(|k| v[k].as_str().map(String::from)) });
        }
        for (v, k) in self.more.iter_mut().zip(MORE) {
            *v = old[k].as_f64().or(*v);
        }
    }
    fn question(&self) -> Value {
        let nets: Map<String, Value> = self
            .nets
            .iter()
            .map(|(n, o)| {
                let numbers = NET.iter().zip(o.numbers).filter_map(|(k, v)| Some((k.to_string(), json!(v?))));
                let ends = ["from", "to"].iter().zip(&o.ends).filter_map(|(k, v)| Some((k.to_string(), json!(v.as_ref()?))));
                (n.clone(), numbers.chain(ends).collect::<Map<_, _>>())
            })
            .filter(|n| !n.1.is_empty())
            .map(|(n, o)| (n, o.into()))
            .collect();
        let mut q = json!({"path": self.path, "nets": nets});
        for (v, k) in self.more.iter().zip(MORE) {
            q[k] = json!(v);
        }
        q
    }
    fn picked(&self, r: &Eyes) -> Option<usize> {
        r.row(self.pick.as_ref()?)
    }
    /// Pick a signal and show it on the map.
    fn show(&mut self, r: &Eyes, row: usize) {
        self.pick = Some(r.rows[row].name.clone());
        if let Some(s) = r.longest(row) {
            self.layer = s.layer;
            if !self.at.whole() {
                self.at.look_at = Some([0, 1].map(|k| 0.5 * (s.a[k] + s.b[k])));
            }
        }
    }
}

/// Name of a row: one half of a pair stands for both.
fn title(r: &Row) -> String {
    r.partner.as_ref().map_or(short(&r.name).to_string(), |q| format!("{} / {}", short(&r.name), short(q)))
}
fn opening(r: &Row) -> String {
    if r.eye.height > 0.0 { format!("{:.0} mV high, {:.0} % of a bit wide", 1e3 * r.eye.height, 100.0 * r.eye.width) } else { "closed".into() }
}

impl SimApp {
    fn check_eyes(&mut self, args: Value) {
        self.eyes.error = None;
        self.eyes.changed = false;
        self.eyes.job = Some(self.board_job("pcb_eyes", args));
    }

    /// For the `__ui` test hook: `layer`, `net` (picked), what `pcb_eyes` takes, and `check`.
    pub(super) fn eyes_request(&mut self, q: &Value) {
        if let Some(l) = q["layer"].as_u64() {
            self.eyes.layer = l as usize;
        }
        if let Some(n) = q["net"].as_str() {
            self.eyes.pick = Some(n.into());
        }
        self.eyes.fill(q);
        if q["check"] == json!(true) {
            self.check_eyes(self.eyes.question());
        }
    }

    pub(super) fn draw_eyes(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (path, old, result, dark) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.model.eyes.clone(), s.eyes.clone(), s.display.dark)
        };
        let Some(path) = path else {
            ui.label(RichText::new("Import a KiCad board first (GEOMETRY, KiCad PCB).").color(p.weak));
            return;
        };
        let result = result.filter(|r| r.path == path);
        if self.eyes.path != path && !self.core.is_busy() {
            self.eyes = EyesUi { path: path.clone(), ..Default::default() };
            if let Some(old) = &old {
                self.eyes.fill(old);
            }
            // nothing needs to be typed: the first answer comes by itself
            if result.is_none() {
                self.check_eyes(json!({"path": path}));
            }
        }
        if let Some(r) = take(&mut self.eyes.job) {
            self.eyes.error = r.err();
        }
        if let Some(r) = result.as_ref().filter(|_| self.eyes.path == path)
            && let Some(i) = self.opened(Check::Eyes)
        {
            self.eyes.seen = Arc::as_ptr(r) as usize;
            self.show_eyes_spot(r, i);
        }
        if self.eyes.job.is_some() || self.eyes.path != path {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(120));
        }
        let h = ui.available_height().max(330.0);
        let mut go = false;
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(330.0, h), egui::Layout::top_down(egui::Align::Min), |ui| go = self.eyes_form(ui, result.as_ref(), &p));
            ui.separator();
            let Some(r) = result else {
                ui.vertical(|ui| {
                    ui.label(RichText::new("No answer yet").color(p.weak));
                    ui.label("Lay all bits of a signal over each other, and an open space is left between the ones and the zeros: the eye. The larger it is, the surer the receiver reads each bit. SimCraft follows every fast signal along its tracks and vias and works out how much of the eye is left at the far end. Speeds, chips and what the receivers need are filled in with usual values. You can type over all of them afterwards.");
                });
                return;
            };
            let wide = ui.available_width();
            let list = if wide > 760.0 { 330.0 } else { 0.0 };
            ui.vertical(|ui| {
                ui.set_width((wide - list - 14.0).max(260.0));
                self.eyes_map(ui, &r, h, dark);
                if list == 0.0 {
                    self.eyes_answer(ui, &r, &p);
                }
            });
            if list > 0.0 {
                ui.separator();
                egui::ScrollArea::vertical().id_salt("eyes-answer").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| self.eyes_answer(ui, &r, &p)));
            }
        });
        if go {
            self.check_eyes(self.eyes.question());
        }
    }

    fn eyes_form(&mut self, ui: &mut egui::Ui, r: Option<&Arc<Eyes>>, p: &Pal) -> bool {
        let m = &mut self.eyes;
        let mut go = false;
        ui.horizontal(|ui| {
            if m.job.is_some() {
                if ui.add(primary(p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
                ui.spinner();
                ui.label("Following the fast signals");
            } else {
                go = ui.add_enabled(!self.core.is_busy(), primary(p, "👁  Check eyes")).clicked();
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
        egui::CollapsingHeader::new("Edges and insulation").id_salt("eyes-more").default_open(false).show(ui, |ui| {
            egui::Grid::new("eyes-stack").num_columns(3).show(ui, |ui| {
                ui.label("Edge of ordinary logic").on_hover_text("Time that a signal takes to switch. It is in the chip's datasheet (rise time)");
                changed |= number(ui, &mut m.more[0], Some(1.0), "ns", ("guess", "1 ns, or what the signal check was given", p.warn), p);
                m.more[0] = m.more[0].filter(|v| *v > 0.0);
                ui.end_row();
                ui.label("Under the outer layers").on_hover_text("Thickness of the insulation under the top and bottom copper: take it from your board maker's stack-up");
                changed |= number(ui, &mut m.more[1], None, "mm", ("as in the file", "From the board's file, or what the signal check was given", p.weak), p);
                m.more[1] = m.more[1].filter(|v| *v > 0.0);
                ui.end_row();
                ui.label("Loss tangent").on_hover_text("How much of a wave the insulation swallows, from the laminate's datasheet (Df): ordinary FR-4 has 0.02, laminates for fast signals 0.002 to 0.01");
                changed |= number(ui, &mut m.more[2], None, "", ("as in the file", "From the board's file, else 0.02 as for ordinary FR-4", p.weak), p);
                m.more[2] = m.more[2].filter(|v| *v < 0.5);
                ui.end_row();
            });
        });
        let Some(r) = r else {
            m.changed |= changed;
            return go;
        };
        let picked = m.picked(r);
        if let Some(i) = picked {
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                changed |= net_numbers(ui, m, &r.rows[i], p);
            });
        } else if let Some(n) = m.pick.clone() {
            // a net that is not looked at, by its name or as typed: with a rate it is
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(RichText::new(short(&n)).strong()).on_hover_text(&n);
                let why = r.skipped.iter().find(|s| s.0 == n).map_or("Taken for a slow or steady signal: with a rate it is looked at", |s| &s.1);
                ui.label(RichText::new(why).small().color(p.weak));
                let mut own = m.nets.get(&n).cloned().unwrap_or_default();
                ui.horizontal(|ui| {
                    ui.label("Bits");
                    if number(ui, &mut own.numbers[0], None, "Mbit/s", ("not looked at", why, p.weak), p) {
                        m.nets.insert(n.clone(), own);
                        changed = true;
                    }
                });
            });
        }
        m.changed |= changed;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Fast signals").strong());
            ui.add(egui::TextEdit::singleline(&mut m.find).hint_text("find").desired_width(110.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(RichText::new("of what is needed").small().color(p.weak)));
        });
        let want = m.find.to_lowercase();
        let list: Vec<usize> = (0..r.rows.len()).filter(|&i| want.is_empty() || r.rows[i].nets.iter().any(|n| n.to_lowercase().contains(&want))).collect();
        let line = ui.text_style_height(&egui::TextStyle::Body) + 6.0;
        egui::ScrollArea::vertical().id_salt("eyes-nets").auto_shrink([false, false]).show_rows(ui, line, list.len(), |ui, range| {
            for &i in &list[range] {
                let q = &r.rows[i];
                let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), line), egui::Sense::click());
                if picked == Some(i) || resp.hovered() {
                    ui.painter().rect_filled(area, 3.0, if picked == Some(i) { p.accent.gamma_multiply(0.35) } else { p.weak.gamma_multiply(0.18) });
                }
                let left = egui::Rect::from_min_max(area.min, egui::pos2(area.right() - 62.0, area.bottom()));
                ui.painter_at(left).text(egui::pos2(area.left() + 4.0, area.center().y), Align2::LEFT_CENTER, title(q), FontId::proportional(13.0), p.text);
                ui.painter_at(area).text(egui::pos2(area.right() - 6.0, area.center().y), Align2::RIGHT_CENTER, format!("{:.0} %", 100.0 * q.margin), FontId::proportional(13.0), if q.weak() { p.warn } else { p.text });
                if resp.on_hover_text(format!("{}: {}. Click to see its eye and to change what is taken for it", q.name, opening(q))).clicked() {
                    if picked == Some(i) { m.pick = None } else { m.show(r, i) }
                }
            }
        });
        go
    }

    fn eyes_map(&mut self, ui: &mut egui::Ui, r: &Arc<Eyes>, h: f32, dark: bool) {
        let p = self.p;
        let m = &mut self.eyes;
        if m.seen != Arc::as_ptr(r) as usize {
            if m.seen == 0 && m.layer == 0 {
                m.layer = r.busiest_layer();
            }
            // the tightest eye is the one to look at first
            if m.pick.is_none() && !r.rows.is_empty() {
                m.show(r, r.spot_rows.first().copied().unwrap_or(0));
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
        let low = (0.46 * h).clamp(150.0, 420.0);
        let size = vec2(ui.available_width(), (h - low - 118.0).clamp(150.0, 1400.0));
        let (area, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        let painter = ui.painter_at(area);
        let (board, scale) = m.at.place(ui, &resp, r.size);
        let px = (board.size() * ui.ctx().pixels_per_point()).max_elem().min(1600.0) / board.size().max_elem();
        let (w, hh) = (((board.width() * px) as usize).max(8), ((board.height() * px) as usize).max(8));
        let key = format!("{:p} {} {w} {hh} {dark}", Arc::as_ptr(r), m.layer);
        if key != m.key || m.tex.is_none() {
            let pic = r.draw(m.layer, w, hh, false, dark);
            m.tex = Some(ui.ctx().load_texture("eyes-map", egui::ColorImage::from_rgba_unmultiplied([w, hh], &pic.rgba), egui::TextureOptions::LINEAR));
            m.key = key;
        }
        let all = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
        if let Some(t) = &m.tex {
            painter.image(t.id(), board, all, Color32::WHITE);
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
                painter.line_segment([a, b], Stroke::new(wide, c));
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
            let t = r.row_index(s.net).map_or("not looked at".to_string(), |i| opening(&r.rows[i]));
            tag(&painter, at + vec2(0.0, -18.0), &format!("{}   {t}", r.name(s.net)), Color32::from_black_alpha(215), 13.0);
        }
        if resp.clicked()
            && let Some(at) = resp.interact_pointer_pos()
        {
            m.pick = under(at).map(|s| r.row_index(s.net).map_or(r.name(s.net), |i| &r.rows[i].name).to_string());
        }
        ui.horizontal(|ui| {
            ui.label(format!("{:.0} % and more", r.scale().1));
            color_bar(ui);
            ui.label("closed").on_hover_text("How open each eye is, against what its receiver needs: 100 % is just enough");
        });
        let Some(i) = m.picked(r) else {
            ui.label(RichText::new("Click a coloured track or a signal in the list to see its eye").color(p.weak));
            return;
        };
        // ---- the eye
        let q = &r.rows[i];
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("Eye of {} at {}", title(q), q.to)).strong());
            ui.label(RichText::new(opening(q)).color(if q.ok() { p.text } else { p.warn }));
        });
        let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), low), egui::Sense::hover());
        let painter = ui.painter_at(area);
        let inner = egui::Rect::from_min_max(area.min + vec2(58.0, 6.0), area.max - vec2(18.0, 20.0));
        let (top, bit) = (q.top(), 1e12 / q.bits);
        let x = |b: f64| inner.center().x + 0.5 * inner.width() * b as f32;
        let y = |v: f64| inner.center().y - 0.5 * inner.height() * (v / top) as f32;
        let (small, grid) = (FontId::proportional(11.0), Stroke::new(0.7, p.weak.gamma_multiply(0.35)));
        let ps = |b: f64| if bit >= 2000.0 { format!("{:.1} ns", b * bit * 1e-3) } else { format!("{:.0} ps", b * bit) };
        for b in [-1.0, -0.5, 0.0, 0.5, 1.0] {
            painter.vline(x(b), inner.y_range(), grid);
            painter.text(egui::pos2(x(b), inner.bottom() + 4.0), Align2::CENTER_TOP, ps(b), small.clone(), p.weak);
        }
        let step = tick(top);
        for v in (-10..=10).map(|k| k as f64 * step).filter(|v| v.abs() <= top) {
            painter.hline(inner.x_range(), y(v), grid);
            painter.text(egui::pos2(inner.left() - 5.0, y(v)), Align2::RIGHT_CENTER, format!("{:.0} mV", v * 1e3), small.clone(), p.weak);
        }
        let px = ui.ctx().pixels_per_point();
        let (w, hh) = (((inner.width() * px) as usize).clamp(8, 1600), ((inner.height() * px) as usize).clamp(8, 1200));
        let key = format!("{:p} {i} {w} {hh} {dark}", Arc::as_ptr(r));
        if key != m.eye_key || m.eye.is_none() {
            m.eye = Some(ui.ctx().load_texture("eye", egui::ColorImage::from_rgba_unmultiplied([w, hh], &q.density(w, hh, dark)), egui::TextureOptions::LINEAR));
            m.eye_key = key;
        }
        if let Some(t) = &m.eye {
            painter.image(t.id(), inner, all, Color32::WHITE);
        }
        let line = |v: &[[f64; 2]], c| painter.add(egui::Shape::line(v.iter().map(|q| egui::pos2(x(q[0]), y(q[1]))).collect(), Stroke::new(2.0, c)));
        line(&q.worst(1.0), p.warn);
        line(&q.worst(-1.0), p.warn);
        line(&q.mask(), p.err);
        painter.text(egui::pos2(x(0.0), y(0.0)), Align2::CENTER_CENTER, "needed", small, p.err);
        if let Some(at) = resp.hover_pos().filter(|a| inner.contains(*a)) {
            let (b, v) = (2.0 * ((at.x - inner.center().x) / inner.width()) as f64, 2.0 * top * ((inner.center().y - at.y) / inner.height()) as f64);
            tag(&painter, egui::pos2(at.x.clamp(inner.left() + 70.0, (inner.right() - 70.0).max(inner.left() + 70.0)), at.y - 16.0), &format!("{}   {:.0} mV", ps(b), 1e3 * v), Color32::from_black_alpha(215), 12.0);
        }
    }

    /// Bring a weak spot into sight.
    fn show_eyes_spot(&mut self, r: &Eyes, i: usize) {
        let Some(s) = r.spots.get(i) else { return };
        let m = &mut self.eyes;
        m.show(r, r.spot_rows[i]);
        if let Some(l) = s.layer {
            m.layer = l;
        }
        m.at.go_to(s.at);
    }

    fn eyes_answer(&mut self, ui: &mut egui::Ui, r: &Arc<Eyes>, p: &Pal) {
        let a = &r.answer;
        if a["ok"] == json!(true) {
            ui.label(RichText::new(if r.spots.is_empty() { "✔ Nothing to fix" } else { "✔ Nothing that must be fixed" }).strong().color(p.ok));
        } else {
            ui.label(RichText::new("⚠ Something to fix").strong().color(p.err));
        }
        egui::Grid::new("eyes-numbers").num_columns(2).striped(true).show(ui, |ui| {
            for q in a["quantities"].as_array().into_iter().flatten().filter(|q| q["name"] != json!("Weak spots")) {
                ui.label(q["name"].as_str().unwrap_or(""));
                let (v, unit) = (q["value"].as_f64().unwrap_or(0.0), q["unit"].as_str().unwrap_or(""));
                ui.label(RichText::new(format!("{v:.0} {unit}")).strong());
                ui.end_row();
            }
        });
        if let Some(q) = self.eyes.picked(r).map(|i| &r.rows[i]) {
            ui.add_space(6.0);
            ui.label(RichText::new(format!("What closes the eye of {}", title(q))).strong());
            egui::Grid::new("eyes-causes").num_columns(3).striped(true).show(ui, |ui| {
                for (t, tip) in [("", ""), ("height", "How much higher the eye would be without it"), ("width", "How much wider, in parts of a bit")] {
                    ui.label(RichText::new(t).small().color(p.weak)).on_hover_text(tip);
                }
                ui.end_row();
                for (c, mv, ui_) in q.causes.iter().filter(|c| c.1 >= 0.5 || c.2 >= 0.005) {
                    ui.label(c.name());
                    ui.label(format!("{mv:.0} mV"));
                    ui.label(format!("{:.0} %", 100.0 * ui_));
                    ui.end_row();
                }
            });
            let mut way = format!("{:.0} mm, {:.0} ps, {:.1} dB lost at half the bit rate, {} via{}", q.length, q.delay, q.loss, q.vias, if q.vias == 1 { "" } else { "s" });
            if q.stub > 0.05 {
                way += &format!(", open via ends of up to {:.1} mm", q.stub);
            }
            if q.branch > 0.05 {
                way += &format!(", a branch of {:.1} mm", q.branch);
            }
            if q.partner.is_some() {
                way += &format!(", one track arrives {:.0} ps later", q.skew.1);
            }
            if q.over >= 0.05 {
                way += &format!(", goes {:.0} % of its swing beyond the supply", 100.0 * q.over);
            }
            ui.label(RichText::new(way).small().color(p.weak));
        }
        if !r.spots.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("Weak spots").strong());
            for (i, s) in r.spots.iter().enumerate() {
                let t = RichText::new(format!("{}  {}", i + 1, s.text)).color(if s.hot { p.err } else { p.warn });
                if ui.add(egui::Label::new(t).sense(egui::Sense::click()).wrap()).on_hover_text("Show it on the map").clicked() {
                    self.show_eyes_spot(r, i);
                }
            }
        }
        if !r.skipped.is_empty() {
            ui.add_space(6.0);
            egui::CollapsingHeader::new(format!("Not followed ({})", r.skipped.len())).id_salt("eyes-skipped").show(ui, |ui| {
                for (n, why) in &r.skipped {
                    ui.label(RichText::new(format!("{}: {why}", short(n))).small()).on_hover_text(n);
                }
            });
        }
        ui.add_space(6.0);
        for w in a["warnings"].as_array().into_iter().flatten() {
            ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
        }
        ui.label(RichText::new(a["note"].as_str().unwrap_or("")).small().color(p.weak));
    }
}

/// What is taken for one signal, to look at and to type over. True when changed.
fn net_numbers(ui: &mut egui::Ui, m: &mut EyesUi, q: &Row, p: &Pal) -> bool {
    ui.label(RichText::new(title(q)).strong()).on_hover_text(q.nets.join("\n"));
    ui.label(RichText::new(&q.what).small().color(p.weak));
    let name = m.nets.keys().find(|n| q.nets.contains(n)).cloned().unwrap_or(q.name.clone());
    let mut own = m.nets.get(&name).cloned().unwrap_or_default();
    let before = own.clone();
    ui.horizontal(|ui| {
        for (k, now, word) in [(0, &q.from, "From"), (1, &q.to, "to")] {
            ui.label(word).on_hover_text("The driver, and the part at which the eye is looked at");
            egui::ComboBox::from_id_salt(("eyes-end", k)).selected_text(own.ends[k].as_ref().unwrap_or(now)).width(70.0).show_ui(ui, |ui| {
                for part in &q.parts {
                    if ui.selectable_label(part == now, part).clicked() {
                        own.ends[k] = Some(part.clone());
                        // the two ends change places
                        if own.ends[1 - k].as_ref().unwrap_or([&q.from, &q.to][1 - k]) == part {
                            own.ends[1 - k] = Some(now.clone());
                        }
                    }
                }
            });
        }
    });
    let usual = |i: usize, why: &'static str| if q.given[i] { ("signal check", "Typed in the signal check", p.ok) } else { ("guess", why, p.warn) };
    let mut hit = false;
    egui::Grid::new("eyes-own").num_columns(3).show(ui, |ui| {
        let n = &mut own.numbers;
        ui.label("Bits").on_hover_text("Bits per second on this track or pair. 0: do not look at it");
        hit |= number(ui, &mut n[0], Some(q.bits * 1e-6), "Mbit/s", if q.rate.sure { ("board", &q.rate.why, p.ok) } else { ("guess", &q.rate.why, p.warn) }, p);
        ui.end_row();
        ui.label("Edge").on_hover_text("Time that it takes to switch, from 10 to 90 %");
        hit |= number(ui, &mut n[1], Some(q.rise), "ns", usual(1, "Usual for this kind of signal"), p);
        ui.end_row();
        ui.label("Swing").on_hover_text("Voltage between low and high, of one track");
        hit |= number(ui, &mut n[2], Some(q.volts), "V", if q.given[2] { ("signal check", "Typed in the signal check", p.ok) } else { ("guess", &q.swing_from, p.warn) }, p);
        ui.end_row();
        ui.label("Driver").on_hover_text("Resistance of the chip's output, of each track. Its datasheet or IBIS model has it");
        hit |= number(ui, &mut n[3], Some(q.driver), "Ω", usual(3, "Fits the track, or 30 Ω for ordinary logic"), p);
        ui.end_row();
        ui.label("Receiver").on_hover_text("Resistance to ground at the far end, of each track. 0: none, as at an ordinary input");
        hit |= number(ui, &mut n[4], Some(q.receiver.unwrap_or(0.0)), "Ω", usual(4, "Fits the track, or none for ordinary logic"), p);
        ui.end_row();
        ui.label("its input").on_hover_text("Capacitance of the receiver's pin, from its datasheet");
        hit |= number(ui, &mut n[5], Some(q.farad * 1e12), "pF", usual(5, "Usual for this kind of signal"), p);
        ui.end_row();
        ui.label("Needs, high").on_hover_text("Least height of the eye, from the lowest 1 to the highest 0. The receiver's datasheet or the standard has it");
        hit |= number(ui, &mut n[6], Some(q.need.0), "mV", usual(6, q.need_from), p);
        ui.end_row();
        ui.label("and wide").on_hover_text("Least width of the eye, as a part of one bit (UI): 1 is all of it");
        hit |= number(ui, &mut n[7], Some(q.need.1), "bit", usual(7, q.need_from), p);
        ui.end_row();
        ui.label("Jitter").on_hover_text("How much the driver's edges move in time, all in all, as a part of one bit");
        hit |= number(ui, &mut n[8], Some(q.jitter), "bit", usual(8, "Usual for a transmitter in order"), p);
        ui.end_row();
    });
    for (i, v) in own.numbers.iter_mut().enumerate() {
        // no edge, swing or driver of 0; no width or jitter of a whole bit
        *v = v.filter(|v| !(1..=3).contains(&i) || *v > 0.0).filter(|v| i < 7 || *v < 1.0);
    }
    hit |= own != before;
    if hit {
        m.nets.insert(name, own);
    }
    hit
}
