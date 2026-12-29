//! Power check of a whole board: rails, loads and currents on the left, the copper coloured by the answer on the right.

use super::SimApp;
use super::theme::{Pal, primary};
use crate::kicad::power::{HOT, Power, Show};
use crate::render::{band_color, fmt_val};
use eframe::egui::{self, Align2, Color32, FontId, RichText, Stroke, vec2};
use serde_json::{Value, json};
use std::sync::{Arc, Mutex, PoisonError};

type Job = Arc<Mutex<Option<Result<Value, String>>>>;

struct LoadUi {
    part: String,
    amps: f64,
    /// Feeds another rail, so its current can be worked out from there.
    feeds: bool,
    auto: bool,
}
struct RailUi {
    net: String,
    volts: f64,
    source: String,
    regulator: String,
    /// 0: linear.
    efficiency: f64,
    parts: Vec<String>,
    loads: Vec<LoadUi>,
}
pub struct PowerUi {
    /// One net between two pads instead of the whole board.
    pub one_net: bool,
    path: String,
    rails: Vec<RailUi>,
    rail: usize,
    ground: Option<String>,
    ambient: f64,
    film: f64,
    limit: f64,
    finding: Option<Job>,
    job: Option<Job>,
    error: Option<String>,
    show: Show,
    layer: usize,
    seen: usize,
    zoom: f32,
    pan: egui::Vec2,
    /// Bring this place to the middle.
    look_at: Option<[f64; 2]>,
    tex: Option<egui::TextureHandle>,
    key: String,
}
impl Default for PowerUi {
    fn default() -> Self {
        PowerUi { one_net: false, path: String::new(), rails: vec![], rail: 0, ground: None, ambient: 25.0, film: 10.0, limit: 5.0, finding: None, job: None, error: None, show: Show::Drop, layer: 0, seen: 0, zoom: 1.0, pan: vec2(0.0, 0.0), look_at: None, tex: None, key: String::new() }
    }
}

fn take(job: &mut Option<Job>) -> Option<Result<Value, String>> {
    let r = job.as_ref()?.lock().unwrap_or_else(PoisonError::into_inner).take()?;
    *job = None;
    Some(r)
}

impl PowerUi {
    /// Rows from the rails that the board suggests, with the numbers of an earlier check (`old`) filled in.
    fn fill(&mut self, found: &Value, old: Option<&Value>) {
        let text = |v: &Value| v.as_str().unwrap_or("").to_string();
        let asked = |net: &str| old?["rails"].as_array()?.iter().find(|r| r["net"].as_str().is_some_and(|n| n.eq_ignore_ascii_case(net)));
        self.ground = found["ground"].as_str().map(String::from);
        self.rails = found["rails"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|r| {
                let net = text(&r["net"]);
                let was = asked(&net);
                let pick = |k: &str| was.map_or(text(&r[k]), |w| text(&w[k]));
                let mut loads: Vec<LoadUi> = r["loads"].as_array().into_iter().flatten().map(|l| { let f = l["feeds_another_rail"] == json!(true); LoadUi { part: text(&l["part"]), amps: 0.0, feeds: f, auto: f } }).collect();
                for l in was.and_then(|w| w["loads"].as_array()).into_iter().flatten() {
                    let part = text(&l["part"]);
                    let k = loads.iter().position(|x| x.part.eq_ignore_ascii_case(&part)).unwrap_or_else(|| {
                        loads.push(LoadUi { part, amps: 0.0, feeds: false, auto: false });
                        loads.len() - 1
                    });
                    (loads[k].auto, loads[k].amps) = (l["amps"].is_null(), l["amps"].as_f64().unwrap_or(0.0));
                }
                RailUi {
                    volts: was.and_then(|w| w["volts"].as_f64()).or(r["volts"].as_f64()).unwrap_or(0.0),
                    source: pick("source"),
                    regulator: pick("regulator"),
                    efficiency: was.and_then(|w| w["efficiency"].as_f64()).unwrap_or(0.0),
                    parts: r["parts"].as_array().into_iter().flatten().map(text).collect(),
                    net,
                    loads,
                }
            })
            .collect();
        for (k, v) in [("ambient_c", &mut self.ambient), ("film", &mut self.film), ("max_drop_percent", &mut self.limit)] {
            if let Some(x) = old.and_then(|o| o[k].as_f64()) {
                *v = x;
            }
        }
        self.rail = self.rails.iter().position(|r| r.loads.iter().any(|l| l.amps > 0.0)).unwrap_or(0);
    }

    fn feeds(&self, part: &str, rail: usize) -> bool {
        self.rails[rail].source == part || self.rails[rail].regulator == part
    }

    /// The rails that carry current: those with loads, and those that feed them. A feeding rail whose own source is not chosen
    /// yet stays out, and is named in the second value.
    fn carrying(&self) -> (Vec<bool>, Vec<usize>) {
        let mut on: Vec<bool> = self.rails.iter().map(|r| r.loads.iter().any(|l| !l.auto && l.amps > 0.0)).collect();
        for _ in 0..self.rails.len() {
            for i in 0..on.len() {
                on[i] |= !self.rails[i].source.is_empty() && self.passes_on(i, &on);
            }
        }
        let left = (0..on.len()).filter(|&i| !on[i] && self.passes_on(i, &on)).collect();
        (on, left)
    }

    fn passes_on(&self, i: usize, on: &[bool]) -> bool {
        self.rails[i].loads.iter().any(|l| l.auto && (0..on.len()).any(|q| q != i && on[q] && self.feeds(&l.part, q)))
    }

    /// What to ask `pcb_power`, or what is missing.
    fn question(&self) -> Result<Value, String> {
        let (on, _) = self.carrying();
        if !on.contains(&true) {
            return Err("Enter the current of at least one part".into());
        }
        let mut rails = Vec::new();
        for (i, r) in self.rails.iter().enumerate().filter(|(i, _)| on[*i]) {
            if r.source.is_empty() {
                return Err(format!("Choose the part that feeds {}", r.net));
            }
            let mut loads = Vec::new();
            for l in r.loads.iter().filter(|l| l.part != r.source) {
                if l.auto {
                    if (0..on.len()).any(|q| q != i && on[q] && self.feeds(&l.part, q)) {
                        loads.push(json!({"part": l.part}));
                    }
                } else if l.amps > 0.0 {
                    loads.push(json!({"part": l.part, "amps": l.amps}));
                }
            }
            let mut v = json!({"net": r.net, "source": r.source, "loads": loads});
            for (k, x) in [("volts", r.volts), ("efficiency", r.efficiency)] {
                if x > 0.0 {
                    v[k] = json!(x);
                }
            }
            if !r.regulator.is_empty() {
                v["regulator"] = json!(r.regulator);
            }
            rails.push(v);
        }
        Ok(json!({"path": self.path, "rails": rails, "ambient_c": self.ambient, "film": self.film, "max_drop_percent": self.limit}))
    }
}

impl SimApp {
    fn power_job(&self, tool: &'static str, args: Value) -> Job {
        let slot: Job = Arc::default();
        let (core, out) = (self.core.clone(), slot.clone());
        std::thread::spawn(move || {
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| core.call(tool, &args)))
                .unwrap_or_else(|_| Err(anyhow::anyhow!("internal error in {tool}")))
                .map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null))
                .map_err(|e| format!("{e:#}"));
            *out.lock().unwrap_or_else(PoisonError::into_inner) = Some(r);
        });
        slot
    }

    /// For the `__ui` test hook: `show`, `layer`, `amps` {net: {part: amps}} and `check`.
    pub(super) fn power_request(&mut self, q: &Value) {
        if let Some(s) = q["show"].as_str().and_then(Show::parse) {
            self.power.show = s;
        }
        if let Some(l) = q["layer"].as_u64() {
            self.power.layer = l as usize;
        }
        for (net, loads) in q["amps"].as_object().into_iter().flatten() {
            if let Some(i) = self.power.rails.iter().position(|r| r.net == *net) {
                self.power.rail = i;
                for l in &mut self.power.rails[i].loads {
                    if let Some(a) = loads[&l.part].as_f64() {
                        (l.amps, l.auto) = (a, false);
                    }
                }
            }
        }
        if q["check"] == json!(true) {
            match self.power.question() {
                Ok(q) => self.power.job = Some(self.power_job("pcb_power", q)),
                Err(e) => self.power.error = Some(e),
            }
        }
    }

    pub(super) fn draw_power(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (path, old, result, dark) = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            (s.pcb_path(), s.model.power.clone(), s.power.clone(), s.display.dark)
        };
        let Some(path) = path else {
            ui.label(RichText::new("Import a KiCad board first (GEOMETRY, KiCad PCB).").color(p.weak));
            return;
        };
        if self.power.path != path {
            let show = self.power.show;
            self.power = PowerUi { path: path.clone(), show, ..Default::default() };
            self.power.finding = Some(self.power_job("pcb_rails", json!({"path": path})));
        }
        match take(&mut self.power.finding) {
            Some(Ok(v)) => self.power.fill(&v, old.as_ref()),
            Some(Err(e)) => self.power.error = Some(e),
            None => {}
        }
        if let Some(r) = take(&mut self.power.job) {
            self.power.error = r.err();
        }
        if self.power.finding.is_some() || self.power.job.is_some() {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(120));
        }
        let result = result.filter(|r| r.path == path);
        let h = ui.available_height().max(330.0);
        let mut go = None;
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(330.0, h), egui::Layout::top_down(egui::Align::Min), |ui| {
                egui::ScrollArea::vertical().id_salt("power-form").auto_shrink([false, false]).show(ui, |ui| go = self.power_form(ui, &p));
            });
            ui.separator();
            let Some(r) = result else {
                ui.vertical(|ui| {
                    ui.label(RichText::new("No answer yet").color(p.weak));
                    ui.label("Enter what each part draws and press Check. You then see on the copper where voltage is lost, where the current crowds and how warm the board gets.");
                });
                return;
            };
            let wide = ui.available_width();
            let list = if wide > 760.0 { 330.0 } else { 0.0 };
            ui.vertical(|ui| {
                ui.set_width((wide - list - 14.0).max(260.0));
                self.power_map(ui, &r, h, dark);
                if list == 0.0 {
                    self.power_answer(ui, &r, &p);
                }
            });
            if list > 0.0 {
                ui.separator();
                egui::ScrollArea::vertical().id_salt("power-answer").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| self.power_answer(ui, &r, &p)));
            }
        });
        if let Some(q) = go {
            self.power.error = None;
            self.power.job = Some(self.power_job("pcb_power", q));
        }
    }

    fn power_form(&mut self, ui: &mut egui::Ui, p: &Pal) -> Option<Value> {
        let m = &mut self.power;
        if m.finding.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Reading the board");
            });
            return None;
        }
        let question = m.question();
        let mut go = None;
        ui.horizontal(|ui| {
            if m.job.is_some() {
                if ui.add(primary(p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
                ui.spinner();
            } else if ui.add_enabled(question.is_ok() && !self.core.is_busy(), primary(p, "⚡  Check power")).clicked() {
                go = question.clone().ok();
            }
            if let Err(e) = &question {
                ui.label(RichText::new(e).small().color(p.weak));
            }
        });
        if let Some(e) = &m.error {
            ui.colored_label(p.err, e);
        }
        if m.rails.is_empty() {
            ui.label(RichText::new("No supply rails found by their names. An agent can still run pcb_power with any net.").color(p.weak));
            return go;
        }
        ui.add_space(4.0);
        let (on, left) = m.carrying();
        m.rail = m.rail.min(m.rails.len() - 1);
        ui.horizontal(|ui| {
            ui.label("Rail");
            egui::ComboBox::from_id_salt("power-rail").width(220.0).height(360.0).selected_text(m.rails[m.rail].net.clone()).show_ui(ui, |ui| {
                for (i, r) in m.rails.iter().enumerate() {
                    ui.selectable_value(&mut m.rail, i, format!("{}{}", if on[i] { "● " } else { "    " }, r.net));
                }
            });
            ui.label(RichText::new(format!("{} of {} in use", on.iter().filter(|x| **x).count(), on.len())).small().color(p.weak));
        });
        for i in left {
            if ui.link(RichText::new(format!("{} is left out until you choose what feeds it", m.rails[i].net)).small()).clicked() {
                m.rail = i;
            }
        }
        let r = &mut m.rails[m.rail];
        egui::Grid::new("power-rail-numbers").num_columns(2).show(ui, |ui| {
            ui.label("Voltage");
            ui.add(egui::DragValue::new(&mut r.volts).speed(0.05).range(0.0..=1000.0).custom_formatter(|v, _| if v == 0.0 { "not known".into() } else { format!("{v} V") }));
            ui.end_row();
            ui.label("Fed by").on_hover_text("The part that the rail's current comes from: a regulator, its inductor, or a connector");
            egui::ComboBox::from_id_salt("power-source").width(130.0).height(320.0).selected_text(if r.source.is_empty() { "choose" } else { &r.source }).show_ui(ui, |ui| {
                for x in &r.parts {
                    ui.selectable_value(&mut r.source, x.clone(), x);
                }
            });
            ui.end_row();
            ui.label("Returns to").on_hover_text("The part whose ground pads the current goes back to, when the feeding part has none: the chip behind an inductor, or the connector behind a fuse");
            ui.add(egui::TextEdit::singleline(&mut r.regulator).hint_text("the same part").desired_width(122.0));
            ui.end_row();
            ui.label("Efficiency").on_hover_text("Of a switching regulator. Linear: it draws the current it gives");
            ui.add(egui::DragValue::new(&mut r.efficiency).speed(0.005).range(0.0..=1.0).custom_formatter(|v, _| if v == 0.0 { "linear".into() } else { format!("{:.0} %", v * 100.0) }).custom_parser(|s| s.trim().trim_end_matches('%').trim().parse::<f64>().ok().map(|v| if v > 1.0 { v / 100.0 } else { v })));
            ui.end_row();
        });
        ui.add_space(4.0);
        ui.label(RichText::new("What the parts on it draw").strong());
        let source = r.source.clone();
        let mut drop = None;
        egui::Grid::new("power-loads").num_columns(3).striped(true).show(ui, |ui| {
            for (i, l) in r.loads.iter_mut().enumerate().filter(|(_, l)| l.part != source) {
                ui.label(&l.part);
                ui.add_enabled(!l.auto, egui::DragValue::new(&mut l.amps).speed(0.01).range(0.0..=1000.0).max_decimals(4).suffix(" A"));
                ui.horizontal(|ui| {
                    if l.feeds {
                        ui.checkbox(&mut l.auto, "from the rail it feeds");
                    } else if ui.small_button("✕").on_hover_text("Take out of the list").clicked() {
                        drop = Some(i);
                    }
                });
                ui.end_row();
            }
        });
        if let Some(i) = drop {
            r.loads.remove(i);
        }
        let rest: Vec<String> = r.parts.iter().filter(|x| **x != r.source && !r.loads.iter().any(|l| l.part == **x)).cloned().collect();
        if !rest.is_empty() {
            egui::ComboBox::from_id_salt("power-add").width(130.0).height(320.0).selected_text("Add a part").show_ui(ui, |ui| {
                for x in rest {
                    if ui.selectable_label(false, &x).clicked() {
                        r.loads.push(LoadUi { part: x, amps: 0.0, feeds: false, auto: false });
                    }
                }
            });
        }
        ui.add_space(6.0);
        egui::CollapsingHeader::new("Surroundings and limit").id_salt("power-more").show(ui, |ui| {
            egui::Grid::new("power-air").num_columns(2).show(ui, |ui| {
                ui.label("Air");
                ui.add(egui::DragValue::new(&mut m.ambient).speed(0.5).range(-60.0..=200.0).suffix(" °C"));
                ui.end_row();
                ui.label("Cooling of each side").on_hover_text("10: still air with radiation. 25 to 50: a fan");
                ui.add(egui::DragValue::new(&mut m.film).speed(0.5).range(1.0..=500.0).suffix(" W/m²K"));
                ui.end_row();
                ui.label("Largest drop").on_hover_text("There and back through the ground, of the rail's voltage");
                ui.add(egui::DragValue::new(&mut m.limit).speed(0.1).range(0.1..=50.0).suffix(" %"));
                ui.end_row();
            });
            ui.label(RichText::new(format!("Ground: {}", m.ground.as_deref().unwrap_or("none found"))).small().color(p.weak));
        });
        go
    }

    fn power_map(&mut self, ui: &mut egui::Ui, r: &Arc<Power>, h: f32, dark: bool) {
        let p = self.p;
        let m = &mut self.power;
        // a new answer starts on its busiest layer
        if m.seen != Arc::as_ptr(r) as usize {
            if m.seen != 0 || m.layer == 0 {
                m.layer = r.busiest_layer();
            }
            m.seen = Arc::as_ptr(r) as usize;
        }
        m.layer = m.layer.min(r.layers.len() - 1);
        ui.horizontal_wrapped(|ui| {
            for (s, name, tip) in [(Show::Drop, "Voltage lost", "How much voltage is gone by each place; on the ground, how far it has risen"), (Show::Current, "Current", "Current density in the copper"), (Show::Heat, "Heat", "Board temperature from the copper loss and the parts")] {
                ui.selectable_value(&mut m.show, s, name).on_hover_text(tip);
            }
            ui.separator();
            for (i, l) in r.layers.iter().enumerate() {
                ui.selectable_value(&mut m.layer, i, l.trim_end_matches(".Cu"));
            }
            if (m.zoom != 1.0 || m.pan != vec2(0.0, 0.0)) && ui.small_button("Whole board").clicked() {
                (m.zoom, m.pan) = (1.0, vec2(0.0, 0.0));
            }
        });
        let size = vec2(ui.available_width(), (h - 62.0).clamp(220.0, 1400.0));
        let (area, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        let painter = ui.painter_at(area);
        let ppp = ui.ctx().pixels_per_point();
        let fit = ((size.x - 16.0) / r.size[0] as f32).min((size.y - 16.0) / r.size[1] as f32).max(1e-3);
        if resp.dragged() {
            m.pan += resp.drag_delta();
        }
        if let Some(at) = resp.hover_pos() {
            let turn = ui.input(|i| i.smooth_scroll_delta.y / 240.0 + i.zoom_delta().ln());
            if turn != 0.0 {
                let z = (m.zoom * turn.exp()).clamp(1.0, 30.0);
                let c = at - area.center();
                m.pan = c - (c - m.pan) * (z / m.zoom);
                m.zoom = z;
                ui.input_mut(|i| i.smooth_scroll_delta = vec2(0.0, 0.0));
            }
        }
        let scale = fit * m.zoom;
        if let Some(q) = m.look_at.take() {
            m.pan = vec2((r.size[0] / 2.0 - q[0]) as f32, (q[1] - r.size[1] / 2.0) as f32) * scale;
        }
        let whole = vec2(r.size[0] as f32, r.size[1] as f32) * scale;
        let board = egui::Rect::from_center_size(area.center() + m.pan, whole);
        // sharp up to the size of the map; beyond that the picture is stretched
        let px = (whole * ppp).max_elem().min(2200.0) / whole.max_elem();
        let (w, hh) = (((whole.x * px) as usize).max(8), ((whole.y * px) as usize).max(8));
        let key = format!("{:p} {:?} {} {w} {hh} {dark}", Arc::as_ptr(r), m.show, m.layer);
        if key != m.key || m.tex.is_none() {
            let pic = r.draw(m.show, m.layer, w, hh, false, dark);
            m.tex = Some(ui.ctx().load_texture("power-map", egui::ColorImage::from_rgba_unmultiplied([w, hh], &pic.rgba), egui::TextureOptions::LINEAR));
            m.key = key;
        }
        if let Some(t) = &m.tex {
            painter.image(t.id(), board, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        }
        let place = |q: [f64; 2]| board.left_bottom() + vec2(q[0] as f32, -q[1] as f32) * scale;
        for (name, a, b) in r.parts() {
            let q = egui::Rect::from_two_pos(place(*a), place(*b));
            painter.rect_stroke(q, 2.0, Stroke::new(1.0, p.text), egui::StrokeKind::Middle);
            if q.width() > 14.0 {
                tag(&painter, q.center(), name, Color32::from_black_alpha(150), 10.0);
            }
        }
        for (i, s) in r.spots.iter().enumerate().filter(|(_, s)| s.layer.is_none_or(|l| l == m.layer)) {
            let c = place(s.at);
            painter.circle(c, 9.0, if s.hot { p.err } else { p.warn }, Stroke::new(1.5, Color32::WHITE));
            painter.text(c, Align2::CENTER_CENTER, i + 1, FontId::proportional(11.0), Color32::WHITE);
        }
        if let Some(at) = resp.hover_pos() {
            let q = [((at.x - board.left()) / scale) as f64, ((board.bottom() - at.y) / scale) as f64];
            if let Some((net, v)) = r.value(m.show, m.layer, q) {
                let t = format!("{}{} {}", net.map(|n| format!("{n}   ")).unwrap_or_default(), fmt_val(v), m.show.unit());
                tag(&painter, at + vec2(0.0, -18.0), &t, Color32::from_black_alpha(215), 13.0);
            }
        }
        // colour scale
        let (lo, hi) = r.scale(m.show);
        ui.horizontal(|ui| {
            ui.label(format!("{lo:.*}", (lo != 0.0) as usize));
            let (bar, _) = ui.allocate_exact_size(vec2((ui.available_width() - 130.0).clamp(90.0, 420.0), 12.0), egui::Sense::hover());
            let step = bar.width() / 9.0;
            for i in 0..9 {
                let [a, b, c] = band_color((i as f64 + 0.5) / 9.0);
                ui.painter().rect_filled(egui::Rect::from_min_size(bar.min + vec2(step * i as f32, 0.0), vec2(step, bar.height())), 0.0, Color32::from_rgb(a, b, c));
            }
            ui.label(format!("{}{} {}", if m.show == Show::Heat { format!("{hi:.1}") } else { crate::results::float(hi).to_string() }, if m.show == Show::Current { " and more" } else { "" }, m.show.unit()));
        });
    }

    fn power_answer(&mut self, ui: &mut egui::Ui, r: &Arc<Power>, p: &Pal) {
        let a = &r.answer;
        if a["ok"] == json!(true) {
            ui.label(RichText::new("✔ Nothing to fix").strong().color(p.ok));
        } else {
            ui.label(RichText::new("⚠ Something to fix").strong().color(p.err));
        }
        egui::Grid::new("power-numbers").num_columns(2).striped(true).show(ui, |ui| {
            for q in a["quantities"].as_array().into_iter().flatten().filter(|q| q["name"] != json!("Weak spots")) {
                ui.label(q["name"].as_str().unwrap_or(""));
                ui.label(RichText::new(format!("{} {}", fmt_val(q["value"].as_f64().unwrap_or(0.0)), q["unit"].as_str().unwrap_or(""))).strong());
                ui.end_row();
            }
        });
        if !r.spots.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new("Weak spots").strong());
            for (i, s) in r.spots.iter().enumerate() {
                let t = RichText::new(format!("{}  {}", i + 1, s.text)).color(if s.hot { p.err } else { p.warn });
                if ui.add(egui::Label::new(t).sense(egui::Sense::click()).wrap()).on_hover_text("Show it on the map").clicked() {
                    if let Some(l) = s.layer {
                        self.power.layer = l;
                    }
                    let m = &mut self.power;
                    m.zoom = m.zoom.max(4.0);
                    m.look_at = Some(s.at);
                }
            }
        }
        ui.add_space(6.0);
        ui.label(RichText::new("What reaches the parts").strong());
        egui::Grid::new("power-parts").num_columns(4).striped(true).show(ui, |ui| {
            for t in ["Part", "Draws", "Gets", "Lost"] {
                ui.label(RichText::new(t).small().color(p.weak));
            }
            ui.end_row();
            for rail in a["rails"].as_array().into_iter().flatten() {
                for l in rail["loads"].as_array().into_iter().flatten() {
                    ui.label(l["part"].as_str().unwrap_or("")).on_hover_text(rail["net"].as_str().unwrap_or(""));
                    ui.label(format!("{:.3} A", l["amps"].as_f64().unwrap_or(0.0)));
                    if l["joined"] == json!(false) {
                        ui.colored_label(p.err, "not joined");
                        ui.end_row();
                        continue;
                    }
                    ui.label(l["volts_at_part"].as_f64().map_or("".into(), |v| format!("{v:.3} V")));
                    let mv = |k: &str| l[k].as_f64().unwrap_or(0.0);
                    let t = RichText::new(match l["drop_percent"].as_f64() {
                        Some(q) => format!("{:.1} mV, {q:.2} %", mv("total_drop_mv")),
                        None => format!("{:.1} mV", mv("total_drop_mv")),
                    });
                    ui.label(if l["within_limit"] == json!(false) { t.color(p.err) } else { t }).on_hover_text(format!("{:.1} mV on the way there, {:.1} mV in the ground on the way back", mv("rail_drop_mv"), mv("ground_rise_mv")));
                    ui.end_row();
                }
            }
        });
        let parts = a["temperature"]["parts"].as_array().filter(|v| !v.is_empty());
        if let Some(parts) = parts {
            ui.add_space(6.0);
            ui.label(RichText::new("Board under the parts").strong());
            egui::Grid::new("power-warm").num_columns(3).striped(true).show(ui, |ui| {
                for q in parts.iter().take(12) {
                    ui.label(q["part"].as_str().unwrap_or(""));
                    ui.label(format!("{:.2} W", q["heat_w"].as_f64().unwrap_or(0.0)));
                    ui.label(format!("{:.0} °C", q["board_under_it_c"].as_f64().unwrap_or(0.0)));
                    ui.end_row();
                }
            });
        }
        ui.add_space(4.0);
        for w in a["warnings"].as_array().into_iter().flatten() {
            ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
        }
        ui.label(RichText::new(format!("Direct current only. Tracks and vias are marked from 10 °C of warming and red from {HOT:.0} °C (IPC-2221).")).small().color(p.weak));
    }
}

/// Text on a dark plate.
fn tag(painter: &egui::Painter, at: egui::Pos2, text: &str, plate: Color32, size: f32) {
    let g = painter.layout_no_wrap(text.to_string(), FontId::proportional(size), Color32::WHITE);
    let q = egui::Rect::from_center_size(at, g.size() + vec2(6.0, 2.0));
    painter.rect_filled(q, 3.0, plate);
    painter.galley(q.min + vec2(3.0, 1.0), g, Color32::WHITE);
}
