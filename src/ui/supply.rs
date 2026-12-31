//! Supply noise check of a whole board: the chips and what is taken for them on the left, the board and the impedance curve
//! of the picked chip in the middle, the weak spots on the right.

use super::SimApp;
use super::power::{Job, MapView, color_bar, tag, take};
use super::theme::{Pal, primary};
use crate::kicad::checkup::Check;
use crate::kicad::supply::{Cap, FROM, Row, Supply, hertz, ohm};
use eframe::egui::{self, Align2, Color32, FontId, RichText, Stroke, vec2};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::sync::{Arc, PoisonError};

/// The numbers of a capacitor and of a supply that can be typed over, as `pcb_supply` calls them.
const CAP: [&str; 3] = ["uf", "mohm", "nh"];
const RAIL: [&str; 3] = ["volts", "feed_mohm", "feed_nh"];
/// How many capacitors of the picked chip are listed.
const NEAR: usize = 6;

type Own = BTreeMap<String, [Option<f64>; 3]>;

pub struct SupplyUi {
    path: String,
    /// What was typed: currents by supply and chip, and the numbers of capacitors and supplies.
    amps: BTreeMap<(String, String), f64>,
    caps: Own,
    rails: Own,
    ripple: f64,
    step: f64,
    top: f64,
    /// Insulation under the outer layers [mm]; 0: as in the file.
    gap: f64,
    /// Something was typed since the last check.
    changed: bool,
    job: Option<Job>,
    error: Option<String>,
    layer: usize,
    seen: usize,
    find: String,
    /// Chip and supply that are picked.
    pick: Option<(String, String)>,
    at: MapView,
    tex: Option<egui::TextureHandle>,
    key: String,
}
impl Default for SupplyUi {
    fn default() -> Self {
        SupplyUi { path: String::new(), amps: BTreeMap::new(), caps: Own::new(), rails: Own::new(), ripple: 5.0, step: 50.0, top: 50.0, gap: 0.0, changed: false, job: None, error: None, layer: 0, seen: 0, find: String::new(), pick: None, at: MapView::default(), tex: None, key: String::new() }
    }
}

fn read(into: &mut Own, from: &Value, keys: [&str; 3]) {
    for (k, v) in from.as_object().into_iter().flatten() {
        into.insert(k.clone(), keys.map(|q| v[q].as_f64()));
    }
}
fn written(own: &Own, keys: [&str; 3]) -> Value {
    let of = |v: &[Option<f64>; 3]| keys.iter().zip(v).filter_map(|(k, x)| Some((k.to_string(), json!((*x)?)))).collect::<serde_json::Map<_, _>>();
    own.iter().filter(|(_, v)| v.iter().any(|x| x.is_some())).map(|(k, v)| (k.clone(), of(v).into())).collect::<serde_json::Map<_, _>>().into()
}

impl SupplyUi {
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
        for (net, parts) in old["amps"].as_object().into_iter().flatten() {
            for (part, a) in parts.as_object().into_iter().flatten() {
                if let Some(a) = a.as_f64() {
                    self.amps.insert((net.clone(), part.clone()), a);
                }
            }
        }
        read(&mut self.caps, &old["caps"], CAP);
        read(&mut self.rails, &old["rails"], RAIL);
        for (k, v) in [("ripple_percent", &mut self.ripple), ("step_percent", &mut self.step), ("top_mhz", &mut self.top), ("outer_gap_mm", &mut self.gap)] {
            if let Some(x) = old[k].as_f64() {
                *v = x;
            }
        }
    }
    fn question(&self) -> Value {
        let mut amps = json!({});
        for ((net, part), a) in &self.amps {
            amps[net][part] = json!(a);
        }
        let gap = (self.gap > 0.0).then_some(self.gap);
        json!({"path": self.path, "amps": amps, "caps": written(&self.caps, CAP), "rails": written(&self.rails, RAIL), "ripple_percent": self.ripple, "step_percent": self.step, "top_mhz": self.top, "outer_gap_mm": gap})
    }
    fn picked(&self, r: &Supply) -> Option<usize> {
        let (part, net) = self.pick.as_ref()?;
        r.row(part, Some(net))
    }
    fn choose(&mut self, r: &Supply, i: usize) {
        self.pick = Some((r.rows[i].part.clone(), r.rows[i].net.clone()));
    }
}

pub(super) fn rgb([a, b, c]: [u8; 3]) -> Color32 {
    Color32::from_rgb(a, b, c)
}
/// Name of a net without its sheet.
pub(super) fn short(net: &str) -> &str {
    net.rsplit('/').next().unwrap_or(net)
}
fn three(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let d = 10f64.powi(2 - v.abs().log10().floor() as i32);
    format!("{}", (v * d).round() / d)
}

impl SimApp {
    fn check_supply(&mut self, args: Value) {
        self.supply.error = None;
        self.supply.changed = false;
        self.supply.job = Some(self.board_job("pcb_supply", args));
    }

    /// For the `__ui` test hook: `layer`, `pick` [part, net], what `pcb_supply` takes, and `check`.
    pub(super) fn supply_request(&mut self, q: &Value) {
        if let Some(l) = q["layer"].as_u64() {
            self.supply.layer = l as usize;
        }
        if let (Some(p), Some(n)) = (q["pick"][0].as_str(), q["pick"][1].as_str()) {
            self.supply.pick = Some((p.into(), n.into()));
        }
        self.supply.fill(q);
        if q["check"] == json!(true) {
            self.check_supply(self.supply.question());
        }
    }

    pub(super) fn draw_supply(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (path, old, result, dark) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.model.supply.clone(), s.supply.clone(), s.display.dark)
        };
        let Some(path) = path else {
            ui.label(RichText::new("Import a KiCad board first (GEOMETRY, KiCad PCB).").color(p.weak));
            return;
        };
        let result = result.filter(|r| r.path == path);
        if self.supply.path != path && !self.core.is_busy() {
            self.supply = SupplyUi { path: path.clone(), ..Default::default() };
            if let Some(old) = &old {
                self.supply.fill(old);
            }
            // nothing needs to be typed: the first answer comes by itself
            if result.is_none() {
                self.check_supply(json!({"path": path}));
            }
        }
        if let Some(r) = take(&mut self.supply.job) {
            self.supply.error = r.err();
        }
        if let Some(r) = result.as_ref().filter(|_| self.supply.path == path)
            && let Some(i) = self.opened(Check::Supply)
        {
            self.supply.seen = Arc::as_ptr(r) as usize;
            self.show_supply_spot(r, i);
        }
        if self.supply.job.is_some() || self.supply.path != path {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(120));
        }
        let h = ui.available_height().max(330.0);
        let mut go = false;
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(330.0, h), egui::Layout::top_down(egui::Align::Min), |ui| go = self.supply_form(ui, result.as_ref(), &p));
            ui.separator();
            let Some(r) = result else {
                ui.vertical(|ui| {
                    ui.label(RichText::new("No answer yet").color(p.weak));
                    ui.label("When a chip suddenly draws more current, the capacitors next to it must deliver it. SimCraft works out how well they do, for every chip. What the capacitors lose under voltage, how long the way to them is and what the chips draw is filled in from the board. You can type over all of it afterwards.");
                });
                return;
            };
            let wide = ui.available_width();
            let list = if wide > 760.0 { 330.0 } else { 0.0 };
            ui.vertical(|ui| {
                ui.set_width((wide - list - 14.0).max(260.0));
                self.supply_map(ui, &r, h, dark);
                if list == 0.0 {
                    self.supply_answer(ui, &r, &p);
                }
            });
            if list > 0.0 {
                ui.separator();
                egui::ScrollArea::vertical().id_salt("supply-answer").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| self.supply_answer(ui, &r, &p)));
            }
        });
        if go {
            self.check_supply(self.supply.question());
        }
    }

    fn supply_form(&mut self, ui: &mut egui::Ui, r: Option<&Arc<Supply>>, p: &Pal) -> bool {
        let m = &mut self.supply;
        let mut go = false;
        ui.horizontal(|ui| {
            if m.job.is_some() {
                if ui.add(primary(p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
                ui.spinner();
                ui.label("Working out every supply");
            } else {
                go = ui.add_enabled(!self.core.is_busy(), primary(p, "🔋  Check supply noise")).clicked();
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
        egui::CollapsingHeader::new("Limits and insulation").id_salt("supply-more").default_open(false).show(ui, |ui| {
            egui::Grid::new("supply-limits").num_columns(2).show(ui, |ui| {
                ui.label("Noise up to").on_hover_text("Largest noise that is still fine, of the supply's voltage. Chips usually allow 5 %");
                changed |= ui.add(egui::DragValue::new(&mut m.ripple).speed(0.05).range(0.1..=50.0).suffix(" %")).changed();
                ui.end_row();
                ui.label("Jump of the current").on_hover_text("Share of a chip's current that it switches on and off at once");
                changed |= ui.add(egui::DragValue::new(&mut m.step).speed(0.5).range(1.0..=100.0).suffix(" %")).changed();
                ui.end_row();
                ui.label("Board counts up to").on_hover_text("Above this frequency the capacitors inside the chips do the work, and nothing on the board helps");
                changed |= ui.add(egui::DragValue::new(&mut m.top).speed(1.0).range(1.0..=1000.0).suffix(" MHz")).changed();
                ui.end_row();
                ui.label("Under the outer layers").on_hover_text("Thickness of the insulation under the top and bottom copper: take it from your board maker's stack-up");
                changed |= ui.add(egui::DragValue::new(&mut m.gap).speed(0.005).range(0.0..=3.0).max_decimals(3).custom_formatter(|v, _| if v == 0.0 { "as in the file".into() } else { format!("{v:.3} mm") }).custom_parser(|s| s.trim().trim_end_matches("mm").trim().parse().ok())).changed();
                ui.end_row();
            });
        });
        m.changed |= changed;
        let Some(r) = r else { return go };
        ui.add_space(4.0);
        if let Some(i) = m.picked(r) {
            let most = 0.6 * ui.available_height();
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.set_width(ui.available_width());
                egui::ScrollArea::vertical().id_salt("supply-chip").max_height(most).show(ui, |ui| chip_numbers(ui, m, r, i, p));
            });
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new("Chips").strong());
            ui.add(egui::TextEdit::singleline(&mut m.find).hint_text("find").desired_width(120.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(RichText::new("noise").small().color(p.weak)));
        });
        let want = m.find.to_lowercase();
        let list: Vec<usize> = (0..r.rows.len()).filter(|&i| want.is_empty() || r.rows[i].part.to_lowercase().contains(&want) || r.rows[i].net.to_lowercase().contains(&want)).collect();
        let line = ui.text_style_height(&egui::TextStyle::Body) + 6.0;
        let picked = m.picked(r);
        egui::ScrollArea::vertical().id_salt("supply-chips").auto_shrink([false, false]).show_rows(ui, line, list.len(), |ui, range| {
            for &i in &list[range] {
                let q = &r.rows[i];
                let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), line), egui::Sense::click());
                if picked == Some(i) || resp.hovered() {
                    ui.painter().rect_filled(area, 3.0, if picked == Some(i) { p.accent.gamma_multiply(0.35) } else { p.weak.gamma_multiply(0.18) });
                }
                let over = q.target.is_some_and(|t| q.worst.1 > t);
                let put = |x: f32, align: Align2, t: String, c: Color32| ui.painter_at(area).text(egui::pos2(x, area.center().y), align, t, FontId::proportional(13.0), c);
                put(area.left() + 4.0, Align2::LEFT_CENTER, q.part.clone(), p.text);
                let middle = egui::Rect::from_min_max(egui::pos2(area.left() + 70.0, area.top()), egui::pos2(area.right() - 78.0, area.bottom()));
                ui.painter_at(middle).text(middle.left_center(), Align2::LEFT_CENTER, short(&q.net), FontId::proportional(13.0), p.weak);
                put(area.right() - 6.0, Align2::RIGHT_CENTER, q.percent().map_or("not known".into(), |v| format!("{} %", three(v))), if over { p.warn } else if q.noise.is_none() { p.weak } else { p.text });
                if resp.on_hover_text(format!("{} on {}: click to see its curve and what is taken for it", q.part, q.net)).clicked() {
                    if picked == Some(i) {
                        m.pick = None;
                    } else {
                        m.choose(r, i);
                        if !m.at.whole() {
                            m.at.look_at = Some(q.at);
                        }
                    }
                }
            }
        });
        go
    }

    fn supply_map(&mut self, ui: &mut egui::Ui, r: &Arc<Supply>, h: f32, dark: bool) {
        let p = self.p;
        let m = &mut self.supply;
        if m.seen != Arc::as_ptr(r) as usize {
            if m.seen == 0 && m.layer == 0 {
                m.layer = r.busiest_layer();
            }
            m.seen = Arc::as_ptr(r) as usize;
        }
        m.layer = m.layer.min(r.layers.len() - 1);
        let picked = m.picked(r);
        ui.horizontal_wrapped(|ui| {
            for (i, l) in r.layers.iter().enumerate() {
                ui.selectable_value(&mut m.layer, i, l.trim_end_matches(".Cu"));
            }
            if !m.at.whole() && ui.small_button("Whole board").clicked() {
                m.at = MapView::default();
            }
        });
        let curve = (0.36 * h).clamp(150.0, 330.0);
        let size = vec2(ui.available_width(), (h - curve - 104.0).clamp(160.0, 1400.0));
        let (area, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        let painter = ui.painter_at(area);
        let (board, scale) = m.at.place(ui, &resp, r.size);
        let px = (board.size() * ui.ctx().pixels_per_point()).max_elem().min(1600.0) / board.size().max_elem();
        let (w, hh) = (((board.width() * px) as usize).max(8), ((board.height() * px) as usize).max(8));
        let net = picked.map(|i| r.rows[i].net.clone());
        let key = format!("{:p} {} {w} {hh} {dark} {net:?}", Arc::as_ptr(r), m.layer);
        if key != m.key || m.tex.is_none() {
            let pic = r.draw(m.layer, net.as_deref(), w, hh, false, dark);
            m.tex = Some(ui.ctx().load_texture("supply-map", egui::ColorImage::from_rgba_unmultiplied([w, hh], &pic.rgba), egui::TextureOptions::LINEAR));
            m.key = key;
        }
        if let Some(t) = &m.tex {
            painter.image(t.id(), board, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        }
        let place = move |q: [f64; 2]| board.left_bottom() + vec2(q[0] as f32, -q[1] as f32) * scale;
        let body = move |lo: [f64; 2], hi: [f64; 2]| egui::Rect::from_two_pos(place(lo), place(hi)).expand(0.5);
        // ---- capacitors: of the picked chip by the loop to them
        let loops: BTreeMap<usize, f64> = picked.map(|i| r.rows[i].caps.iter().copied().collect()).unwrap_or_default();
        let sketch = |q: egui::Rect, c: Color32, wide: f32| {
            painter.rect_filled(q, 1.0, c);
            painter.rect_stroke(q, 1.0, Stroke::new(wide, p.text), egui::StrokeKind::Outside);
        };
        for (k, c) in r.caps.iter().enumerate() {
            match loops.get(&k) {
                Some(nh) => sketch(body(c.lo, c.hi), rgb(Supply::loop_color(*nh)), 0.8),
                None if picked.is_none() => sketch(body(c.lo, c.hi), Color32::from_gray(245), 0.8),
                None => {}
            }
        }
        // ---- chips, the noisiest supply of each last, so that it shows
        for (i, q) in r.rows.iter().enumerate().rev() {
            match picked {
                Some(k) if k == i => {}
                Some(k) if r.rows[k].net != q.net || r.rows[k].part == q.part => {}
                Some(_) => sketch(body(q.lo, q.hi), rgb(r.color(q)).gamma_multiply(0.6), 0.8),
                None => sketch(body(q.lo, q.hi), rgb(r.color(q)), 0.8),
            }
        }
        if let Some(i) = picked {
            let q = &r.rows[i];
            sketch(body(q.lo, q.hi), rgb(r.color(q)), 2.5);
            tag(&painter, body(q.lo, q.hi).center(), &q.part, Color32::from_black_alpha(170), 13.0);
        }
        for (i, s) in r.spots.iter().enumerate().filter(|(i, _)| net.as_ref().is_none_or(|n| r.rows[r.spot_rows[*i]].net == *n)).rev() {
            let c = place(s.at);
            painter.circle(c, 9.0, if s.hot { p.err } else { p.warn }, Stroke::new(1.5, Color32::WHITE));
            painter.text(c, Align2::CENTER_CENTER, i + 1, FontId::proportional(11.0), Color32::WHITE);
        }
        // ---- what is under the pointer: the smallest part
        let over = |at: egui::Pos2| (0..r.rows.len()).filter(move |i| body(r.rows[*i].lo, r.rows[*i].hi).contains(at)).filter(|i| picked.is_none_or(|k| k == *i || r.rows[k].net == r.rows[*i].net || r.rows[k].part == r.rows[*i].part));
        if let Some(at) = resp.hover_pos() {
            let cap = r.caps.iter().enumerate().find(|(k, c)| (picked.is_none() || loops.contains_key(k)) && body(c.lo, c.hi).expand(1.5).contains(at));
            let t = match cap {
                Some((k, c)) => Some(format!("{}   {}{}", c.part, value(c), loops.get(&k).map_or(String::new(), |nh| format!(", loop of {} nH", three(*nh))))),
                None => over(at).next().map(|i| {
                    let q = &r.rows[i];
                    format!("{} on {}   {}", q.part, short(&q.net), q.noise.zip(q.percent()).map_or("not judged".into(), |(v, s)| format!("{} mV, {} %", three(v * 1e3), three(s))))
                }),
            };
            if let Some(t) = t {
                tag(&painter, at + vec2(0.0, -18.0), &t, Color32::from_black_alpha(215), 13.0);
            }
        }
        if resp.clicked()
            && let Some(at) = resp.interact_pointer_pos()
        {
            // again on the same chip: its next supply
            let here: Vec<usize> = over(at).collect();
            let next = picked.and_then(|k| here.iter().position(|i| *i == k)).map_or(0, |k| k + 1);
            match here.get(next) {
                Some(i) => m.choose(r, *i),
                None => m.pick = None,
            }
        }
        ui.horizontal(|ui| {
            let (lo, hi) = r.scale();
            ui.label(if picked.is_some() { format!("Noise {lo:.0}, loop 1") } else { format!("Noise {lo:.0}") });
            color_bar(ui);
            ui.label(if picked.is_some() { format!("{hi:.0} %, 10 nH") } else { format!("{hi:.0} %") }).on_hover_text("Colour of the chips. With a chip picked, its capacitors take the same colours from 1 to 10 nH of loop: blue ones reach it quickly");
        });
        match picked.or((!r.rows.is_empty()).then_some(0)) {
            Some(i) => draw_curve(ui, r, i, curve, &p),
            None => ui.label("").rect,
        };
    }

    /// Bring a weak spot into sight.
    fn show_supply_spot(&mut self, r: &Supply, i: usize) {
        let Some(s) = r.spots.get(i) else { return };
        self.supply.choose(r, r.spot_rows[i]);
        self.supply.at.go_to(s.at);
    }

    fn supply_answer(&mut self, ui: &mut egui::Ui, r: &Arc<Supply>, p: &Pal) {
        let a = &r.answer;
        if a["ok"] == json!(true) {
            ui.label(RichText::new(if r.spots.is_empty() { "✔ Nothing to fix" } else { "✔ Nothing that must be fixed" }).strong().color(p.ok));
        } else {
            ui.label(RichText::new("⚠ Something to fix").strong().color(p.err));
        }
        egui::Grid::new("supply-numbers").num_columns(2).striped(true).show(ui, |ui| {
            for q in a["quantities"].as_array().into_iter().flatten().filter(|q| q["name"] != json!("Weak spots")) {
                ui.label(q["name"].as_str().unwrap_or(""));
                let (v, unit) = (q["value"].as_f64().unwrap_or(0.0), q["unit"].as_str().unwrap_or(""));
                ui.label(RichText::new(if unit.is_empty() { format!("{v:.0}") } else { format!("{} {unit}", three(v)) }).strong());
                ui.end_row();
            }
        });
        if !r.spots.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("Weak spots").strong());
            for (i, s) in r.spots.iter().enumerate() {
                let t = RichText::new(format!("{}  {}", i + 1, s.text)).color(if s.hot { p.err } else { p.warn });
                if ui.add(egui::Label::new(t).sense(egui::Sense::click()).wrap()).on_hover_text("Show it on the map").clicked() {
                    self.show_supply_spot(r, i);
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

fn value(c: &Cap) -> String {
    format!("{} µF", three(c.real.nominal.unwrap_or(c.real.uf)))
}

/// Impedance over frequency of a row, both in decades.
fn draw_curve(ui: &mut egui::Ui, r: &Supply, i: usize, h: f32, p: &Pal) -> egui::Rect {
    let q = &r.rows[i];
    ui.label(RichText::new(format!("What {} sees on {}: the lower, the steadier", q.part, short(&q.net))).strong());
    let (area, resp) = ui.allocate_exact_size(vec2(ui.available_width(), h), egui::Sense::hover());
    let painter = ui.painter_at(area);
    let inner = egui::Rect::from_min_max(area.min + vec2(58.0, 6.0), area.max - vec2(14.0, 20.0));
    let (lo, hi) = r.decades(i);
    let wide = (r.freq.last().copied().unwrap_or(1e9) / FROM).log10();
    let x = |f: f64| inner.left() + inner.width() * ((f / FROM).log10() / wide) as f32;
    let y = |z: f64| inner.bottom() - inner.height() * ((z.max(1e-9).log10() - lo as f64) / (hi - lo) as f64) as f32;
    let small = FontId::proportional(11.0);
    let grid = Stroke::new(0.7, p.weak.gamma_multiply(0.35));
    for d in 0..=wide.round() as i32 {
        let f = FROM * 10f64.powi(d);
        painter.vline(x(f), inner.y_range(), grid);
        painter.text(egui::pos2(x(f), inner.bottom() + 4.0), if d == wide.round() as i32 { Align2::RIGHT_TOP } else { Align2::CENTER_TOP }, hertz(f), small.clone(), p.weak);
    }
    for d in lo..=hi {
        let z = 10f64.powi(d);
        painter.hline(inner.x_range(), y(z), grid);
        painter.text(egui::pos2(inner.left() - 5.0, y(z)), Align2::RIGHT_CENTER, ohm(z), small.clone(), p.weak);
    }
    // above, the chip helps itself
    painter.rect_filled(egui::Rect::from_min_max(egui::pos2(x(q.top), inner.top()), inner.max), 0.0, p.weak.gamma_multiply(0.12));
    if let Some(t) = q.target {
        painter.line_segment([egui::pos2(inner.left(), y(t)), egui::pos2(x(q.top), y(t))], Stroke::new(2.0, p.err));
        painter.text(egui::pos2(inner.left() + 6.0, y(t) - 2.0), Align2::LEFT_BOTTOM, format!("wanted: at most {}", ohm(t)), small.clone(), p.err);
    }
    painter.add(egui::Shape::line(r.freq.iter().zip(&q.z).map(|(f, z)| egui::pos2(x(*f), y(*z))).collect(), Stroke::new(2.0, p.accent)));
    painter.circle_filled(egui::pos2(x(q.worst.0), y(q.worst.1)), 4.0, p.accent);
    if let Some(at) = resp.hover_pos().filter(|a| inner.contains(*a)) {
        let f = FROM * 10f64.powf(((at.x - inner.left()) / inner.width()) as f64 * wide);
        let k = r.freq.partition_point(|v| *v < f).min(r.freq.len() - 1);
        painter.vline(at.x, inner.y_range(), Stroke::new(1.0, p.weak));
        tag(&painter, egui::pos2(at.x.clamp(inner.left() + 60.0, inner.right() - 60.0), inner.top() + 10.0), &format!("{}   {}", hertz(r.freq[k]), ohm(q.z[k])), Color32::from_black_alpha(215), 12.0);
    }
    area
}

/// A number that can be typed over (looking into the field and leaving it as it is does not count): where it comes from, and the way back to the estimate. True when it was changed.
pub(super) fn number(ui: &mut egui::Ui, own: &mut Option<f64>, taken: Option<f64>, unit: &'static str, from: (&str, &str, Color32), p: &Pal) -> bool {
    let mut hit = false;
    let was = own.or(taken).unwrap_or(f64::NAN);
    let mut v = was;
    let speed = (v.abs() * 0.01).max(1e-4);
    let shown = move |v: f64, _| if v.is_nan() { "?".to_string() } else { format!("{} {unit}", three(v)) };
    let typed = |s: &str| s.trim().trim_end_matches(|c: char| !c.is_ascii_digit()).replace(',', ".").parse().ok();
    if ui.add(egui::DragValue::new(&mut v).speed(if speed.is_nan() { 0.01 } else { speed }).range(0.0..=1e6).max_decimals(6).custom_formatter(shown).custom_parser(typed)).changed() && v.is_finite() && three(v) != three(was) {
        (*own, hit) = (Some(v), true);
    }
    ui.horizontal(|ui| {
        let (word, why, c) = if own.is_some() { ("yours", "Your value", p.weak) } else { from };
        ui.label(RichText::new(word).small().color(c)).on_hover_text(why);
        if own.is_some() && ui.small_button("✕").on_hover_text("Back to the estimate").clicked() {
            (*own, hit) = (None, true);
        }
    });
    hit
}

/// What is taken for one chip on one supply, to look at and to type over.
fn chip_numbers(ui: &mut egui::Ui, m: &mut SupplyUi, r: &Supply, i: usize, p: &Pal) {
    let q: &Row = &r.rows[i];
    ui.label(RichText::new(format!("{} on {}", q.part, short(&q.net))).strong()).on_hover_text(&q.net);
    if let (Some(v), Some(t)) = (q.noise, q.target) {
        ui.label(format!("Up to {} mV of noise: {} at {}, {} wanted", three(v * 1e3), ohm(q.worst.1), hertz(q.worst.0), ohm(t)));
    }
    let mut hit = false;
    let mut rail = m.rails.get(&q.net).copied().unwrap_or_default();
    let key = (q.net.clone(), q.part.clone());
    let mut amps = m.amps.get(&key).copied();
    egui::Grid::new("supply-own").num_columns(3).show(ui, |ui| {
        ui.label("Draws").on_hover_text("Current of this chip from this supply. The noise grows with it");
        let from = if q.given {
            ("power check", "Typed in the power check", p.ok)
        } else if q.why.starts_with("datasheet") {
            ("datasheet", q.why.as_str(), p.ok)
        } else {
            (if q.amps.is_some() { "guess" } else { "not known" }, q.why.as_str(), p.warn)
        };
        hit |= number(ui, &mut amps, q.amps, "A", from, p);
        ui.end_row();
        ui.label("Supply");
        let from = q.volts_why.as_ref().map_or(("name", "From the net's name", p.ok), |w| ("guess", w.as_str(), p.warn));
        hit |= number(ui, &mut rail[0], q.volts, "V", from, p);
        ui.end_row();
        for (k, name, unit, v) in [(1, "Fed through", "mΩ", q.feed_z.0 * 1e3), (2, "", "nH", q.feed_z.1 * 1e9)] {
            ui.label(name).on_hover_text("Resistance and inductance of what feeds this supply");
            hit |= number(ui, &mut rail[k], Some(v), unit, ("guess", &q.feed, p.warn), p);
            ui.end_row();
        }
    });
    rail[0] = rail[0].filter(|v| *v > 0.0);
    rail[2] = rail[2].filter(|v| *v > 0.0);
    if !q.caps.is_empty() {
        egui::CollapsingHeader::new("Nearest capacitors").id_salt("supply-caps").default_open(true).show(ui, |ui| {
            egui::Grid::new("supply-caps-own").num_columns(5).show(ui, |ui| {
                for (t, tip) in [("", ""), ("µF left", "Capacitance that is left under the supply's voltage: ceramic ones lose much of it"), ("mΩ", "Series resistance of the part"), ("nH", "Series inductance of the part itself"), ("loop, nH", "Inductance of the whole way from the chip to this capacitor and back, the part included. Shorter is better")] {
                    ui.label(RichText::new(t).small().color(p.weak)).on_hover_text(tip);
                }
                ui.end_row();
                for (k, nh) in q.caps.iter().take(NEAR) {
                    let c = &r.caps[*k];
                    let mut own = m.caps.get(&c.part).copied().unwrap_or_default();
                    let before = own;
                    let resp = ui.label(&c.part).on_hover_text(format!("{}, {}", value(c), c.real.why));
                    for (k, v) in [c.real.uf, c.real.mohm, c.real.nh].into_iter().enumerate() {
                        let was = own[k].unwrap_or(v);
                        let mut v = was;
                        let color = if own[k].is_some() { p.text } else { p.warn };
                        let speed = (v * 0.01).max(1e-4);
                        ui.scope(|ui| {
                            ui.visuals_mut().override_text_color = Some(color);
                            let shown = |v: f64, _| three(v);
                            let typed = |s: &str| s.trim().trim_end_matches(|c: char| !c.is_ascii_digit()).replace(',', ".").parse().ok();
                            let d = ui.add(egui::DragValue::new(&mut v).speed(speed).range(0.0..=1e6).max_decimals(6).custom_formatter(shown).custom_parser(typed));
                            if d.on_hover_text(if own[k].is_some() { "Your value" } else { "An estimate: type over it" }).changed() && three(v) != three(was) {
                                own[k] = (v > 0.0 || k > 0).then_some(v);
                            }
                        });
                    }
                    ui.label(three(*nh));
                    if own.iter().any(|v| v.is_some()) && ui.small_button("✕").on_hover_text("Back to the estimates").clicked() {
                        own = [None; 3];
                    }
                    ui.end_row();
                    if resp.interact(egui::Sense::click()).clicked() {
                        m.at.go_to(c.at);
                    }
                    if own != before {
                        hit = true;
                        m.caps.insert(c.part.clone(), own);
                    }
                }
            });
            if q.caps.len() > NEAR {
                ui.label(RichText::new(format!("and {} more on this supply", q.caps.len() - NEAR)).small().color(p.weak));
            }
        });
    }
    if hit {
        m.changed = true;
        m.rails.insert(q.net.clone(), rail);
        match amps {
            Some(a) => m.amps.insert(key, a),
            None => m.amps.remove(&key),
        };
    }
}
