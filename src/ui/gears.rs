//! Gears and bearings: numbers that follow every change at once.

use super::theme::card;
use super::{Form, SimApp};
use crate::render::fmt_val;
use eframe::egui::{self, RichText};
use serde_json::{Value, json};

const KINDS: [(&str, &str); 4] = [("Gear pair", "spur"), ("Planetary", "planetary"), ("Bought gearbox", "bought"), ("Bearing", "bearing")];

#[derive(Clone)]
pub struct GearsUi {
    kind: usize,
    /// Load at the output.
    torque: f64,
    rpm: f64,
    module: f64,
    teeth: [u32; 2],
    shift: [f64; 2],
    width: f64,
    planets: u32,
    bore: [f64; 2],
    material: [String; 2],
    load_factor: f64,
    ratio: f64,
    rated: f64,
    peak: f64,
    efficiency: f64,
    rated_life: f64,
    rated_rpm: f64,
    c: f64,
    c0: f64,
    f0: f64,
    radial: f64,
    axial: f64,
    swing: f64,
    sure: f64,
    /// What was asked last, and the answer.
    asked: Value,
    answer: Result<Value, String>,
    said: Option<(String, bool)>,
}

impl Default for GearsUi {
    fn default() -> Self {
        let steel = || "Structural Steel".to_string();
        GearsUi {
            kind: 0, torque: 2.0, rpm: 60.0, module: 1.0, teeth: [18, 54], shift: [0.0; 2], width: 8.0, planets: 3, bore: [5.0, 8.0], material: [steel(), steel()], load_factor: 1.5,
            ratio: 50.0, rated: 5.0, peak: 18.0, efficiency: 75.0, rated_life: 7000.0, rated_rpm: 2000.0,
            c: 5.0, c0: 2.5, f0: 13.0, radial: 200.0, axial: 0.0, swing: 360.0, sure: 90.0,
            asked: Value::Null, answer: Ok(Value::Null), said: None,
        }
    }
}

impl GearsUi {
    fn question(&self) -> (&'static str, Value) {
        let load = json!({"type": KINDS[self.kind].1, "torque": self.torque, "speed_rpm": self.rpm});
        let with = |mut a: Value, b: Value| {
            b.as_object().into_iter().flatten().for_each(|(k, v)| a[k] = v.clone());
            a
        };
        match self.kind {
            3 => {
                let mut a = json!({"dynamic_rating_kn": self.c, "static_rating_kn": self.c0, "f0": self.f0, "radial_n": self.radial, "axial_n": self.axial, "speed_rpm": self.rpm, "reliability_pct": self.sure});
                if self.swing < 360.0 {
                    a["swing_deg"] = json!(self.swing);
                }
                ("bearing_life", a)
            }
            2 => ("design_gears", with(load, json!({"ratio": self.ratio, "rated_torque": self.rated, "peak_torque": self.peak, "efficiency_pct": self.efficiency, "rated_life_h": self.rated_life, "rated_speed_rpm": self.rated_rpm}))),
            k => {
                let [a, b] = &self.material;
                let mut g = with(load, json!({"module": self.module, "teeth": self.teeth, "width": self.width, "load_factor": self.load_factor, "bore": self.bore}));
                if k == 1 {
                    g["planets"] = json!(self.planets);
                    g["materials"] = json!([a, b, b]);
                } else {
                    g["shift"] = json!(self.shift);
                    g["materials"] = json!([a, b]);
                }
                ("design_gears", g)
            }
        }
    }
}

impl SimApp {
    pub(super) fn open_gears(&mut self) {
        self.form = Form::Gears;
        self.gears.asked = Value::Null;
    }

    pub(super) fn gears_form(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let weak = |t: &str| RichText::new(t).small().color(p.weak);
        ui.heading("⚙ Gears and bearings");
        ui.label(weak("Calculated by formulas, without a mesh. The numbers follow every change."));
        ui.add_space(4.0);
        let names: Vec<String> = {
            let s = self.core.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            s.model.materials().into_iter().filter(|m| !m.is_fluid && m.youngs_modulus_gpa > 0.0).map(|m| m.name).collect()
        };
        let g = &mut self.gears;
        ui.horizontal_wrapped(|ui| {
            for (i, k) in KINDS.iter().enumerate() {
                ui.selectable_value(&mut g.kind, i, k.0);
            }
        });
        ui.add_space(4.0);
        card(ui, &p, |ui| {
            egui::Grid::new("gears-in").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                let row = |ui: &mut egui::Ui, name: &str, tip: &str, v: &mut f64, unit: &str, speed: f64, range: std::ops::RangeInclusive<f64>| {
                    ui.label(name).on_hover_text(tip);
                    ui.add(egui::DragValue::new(v).speed(speed).range(range).max_decimals(3).suffix(format!(" {unit}")));
                    ui.end_row();
                };
                if g.kind < 3 {
                    row(ui, "Output torque", "At the slow side", &mut g.torque, "N·m", 0.05, 0.001..=1e6);
                }
                row(ui, if g.kind == 3 { "Speed" } else { "Output speed" }, "With a swinging joint: swings to and fro per minute", &mut g.rpm, "rpm", 1.0, 0.0..=1e6);
                match g.kind {
                    0 | 1 => {
                        row(ui, "Module", "Pitch diameter = module × teeth", &mut g.module, "mm", 0.05, 0.1..=50.0);
                        ui.label("Teeth");
                        ui.horizontal(|ui| {
                            for (i, n) in (if g.kind == 1 { ["sun ", "planet "] } else { ["pinion ", "gear "] }).into_iter().enumerate() {
                                ui.add(egui::DragValue::new(&mut g.teeth[i]).range(5..=1000).prefix(n));
                            }
                        });
                        ui.end_row();
                        if g.kind == 1 {
                            ui.label("Planets");
                            ui.add(egui::DragValue::new(&mut g.planets).range(2..=12));
                        } else {
                            ui.label("Profile shift").on_hover_text("In modules. Outwards (above 0) makes few teeth stronger and avoids undercut");
                            ui.horizontal(|ui| g.shift.iter_mut().for_each(|x| {
                                ui.add(egui::DragValue::new(x).speed(0.01).range(-0.8..=0.8).max_decimals(2));
                            }));
                        }
                        ui.end_row();
                        row(ui, "Face width", "", &mut g.width, "mm", 0.1, 0.1..=1000.0);
                        ui.label("Bores");
                        ui.horizontal(|ui| g.bore.iter_mut().for_each(|x| {
                            ui.add(egui::DragValue::new(x).speed(0.1).range(0.0..=1000.0).max_decimals(2).suffix(" mm"));
                        }));
                        ui.end_row();
                        for (i, n) in (if g.kind == 1 { ["Sun", "Planets, ring"] } else { ["Pinion", "Gear"] }).into_iter().enumerate() {
                            ui.label(n);
                            egui::ComboBox::from_id_salt(("gear-mat", i)).width(170.0).selected_text(g.material[i].clone()).show_ui(ui, |ui| {
                                for m in &names {
                                    ui.selectable_value(&mut g.material[i], m.clone(), m);
                                }
                            });
                            ui.end_row();
                        }
                        row(ui, "Load factor", "Extra load from shocks, vibration and uneven contact", &mut g.load_factor, "", 0.02, 1.0..=20.0);
                    }
                    2 => {
                        row(ui, "Ratio", "", &mut g.ratio, ": 1", 0.5, 0.01..=1e5);
                        row(ui, "Rated torque", "Output torque it stands for its rated life", &mut g.rated, "N·m", 0.1, 0.001..=1e6);
                        row(ui, "Peak torque", "Output torque it stands for a moment", &mut g.peak, "N·m", 0.1, 0.001..=1e6);
                        row(ui, "Efficiency", "", &mut g.efficiency, "%", 0.5, 1.0..=100.0);
                        row(ui, "Rated life", "", &mut g.rated_life, "h", 50.0, 1.0..=1e6);
                        row(ui, "at input speed", "", &mut g.rated_rpm, "rpm", 10.0, 1.0..=1e6);
                    }
                    _ => {
                        row(ui, "Dynamic rating C", "From the catalogue", &mut g.c, "kN", 0.05, 0.001..=1e5);
                        row(ui, "Static rating C₀", "From the catalogue", &mut g.c0, "kN", 0.05, 0.001..=1e5);
                        row(ui, "Factor f₀", "From the catalogue, 12 to 16", &mut g.f0, "", 0.1, 1.0..=20.0);
                        row(ui, "Radial load", "", &mut g.radial, "N", 1.0, 0.0..=1e8);
                        row(ui, "Axial load", "", &mut g.axial, "N", 1.0, 0.0..=1e8);
                        row(ui, "Swing", "Whole angle of a joint that swings; 360 = it turns round", &mut g.swing, "°", 1.0, 1.0..=360.0);
                        row(ui, "Reliability", "", &mut g.sure, "%", 0.1, 90.0..=99.0);
                    }
                }
            });
        });
        let (tool, args) = g.question();
        if g.asked != args {
            g.answer = self.core.call(tool, &args).map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null)).map_err(|e| format!("{e:#}"));
            (g.asked, g.said) = (args.clone(), None);
        }
        ui.add_space(6.0);
        match &g.answer {
            Err(e) => {
                ui.colored_label(p.err, e);
            }
            Ok(v) => {
                card(ui, &p, |ui| {
                    egui::Grid::new("gears-out").num_columns(2).striped(true).show(ui, |ui| {
                        for x in v["quantities"].as_array().into_iter().flatten() {
                            let (name, n) = (x["name"].as_str().unwrap_or(""), x["value"].as_f64().unwrap_or(0.0));
                            let low = n < 1.0 && (name.contains("safety") || name.starts_with("Reserve"));
                            ui.label(name);
                            let t = RichText::new(format!("{} {}", fmt_val(n), x["unit"].as_str().unwrap_or(""))).strong();
                            ui.label(if low { t.color(p.err) } else { t });
                            ui.end_row();
                        }
                    });
                });
                for w in v["warnings"].as_array().into_iter().flatten() {
                    ui.colored_label(p.warn, format!("⚠ {}", w.as_str().unwrap_or("")));
                }
                if g.kind < 2 && ui.button("Save shapes (STL)…").on_hover_text("Each gear as a file to print, or to import and solve in 3D").clicked()
                    && let Some(f) = rfd::FileDialog::new().set_title("Folder for the gears").pick_folder()
                {
                    let mut a = args;
                    a["stl_folder"] = json!(f.to_string_lossy());
                    g.said = Some(match self.core.call("design_gears", &a) {
                        Ok(_) => (format!("Saved in {}", f.display()), false),
                        Err(e) => (format!("{e:#}"), true),
                    });
                }
            }
        }
        if let Some((t, bad)) = &g.said {
            ui.colored_label(if *bad { p.err } else { p.ok }, t);
        }
    }
}
