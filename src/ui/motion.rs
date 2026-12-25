//! Loads from motion: a file with forces over time, and what they do to the part.

use super::theme::{card, primary};
use super::{Form, SimApp};
use crate::render::fmt_val;
use eframe::egui::{self, RichText};
use serde_json::{Value, json};
use std::sync::{Arc, Mutex, PoisonError};

type Job = Arc<Mutex<Option<Result<Value, String>>>>;

#[derive(Clone)]
pub struct MotionUi {
    path: String,
    repeats: f64,
    /// Faces left out, separated by commas.
    away: String,
    job: Option<Job>,
    answer: Option<Value>,
    error: Option<String>,
}
impl Default for MotionUi {
    fn default() -> Self {
        MotionUi { path: String::new(), repeats: 1e6, away: String::new(), job: None, answer: None, error: None }
    }
}

impl SimApp {
    pub(super) fn open_motion(&mut self) {
        self.form = Form::Motion;
    }

    pub(super) fn motion_form(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let done = self.motion.job.as_ref().and_then(|j| j.lock().unwrap_or_else(PoisonError::into_inner).take());
        if let Some(r) = done {
            self.motion.job = None;
            match r {
                Ok(v) => self.motion.answer = Some(v),
                Err(e) => self.motion.error = Some(e),
            }
        }
        let running = self.motion.job.is_some();
        if running {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        let weak = |t: &str| RichText::new(t).small().color(p.weak);
        ui.heading("🏃 Loads from motion");
        ui.label(weak("Strength and fatigue under forces that change with time, for example from a robot simulation."));
        ui.add_space(4.0);
        let m = &mut self.motion;
        card(ui, &p, |ui| {
            ui.label("File").on_hover_text("CSV: time, then columns such as \"Arm.top Fx\" or \"Arm.top Mz\" [N, N·m], and gx, gy, gz [m/s²]. Or JSON.");
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut m.path).hint_text("motion.csv or .json").desired_width(200.0));
                if ui.button("…").on_hover_text("Choose the file").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("Motion", &["csv", "json"]).pick_file()
                {
                    m.path = f.to_string_lossy().into_owned();
                }
            });
            ui.horizontal(|ui| {
                ui.label("Repeats").on_hover_text("How often the motion must repeat");
                let speed = m.repeats * 0.01;
                ui.add(egui::DragValue::new(&mut m.repeats).speed(speed).range(1.0..=1e12));
            });
            ui.label("Not judged around").on_hover_text("Faces with sharp corners that are not real, such as the clamped one, separated by commas");
            ui.add(egui::TextEdit::singleline(&mut m.away).hint_text("Arm.bottom").desired_width(230.0));
        });
        ui.add_space(6.0);
        let go = ui.add_enabled(!running && !self.core.is_busy() && !self.motion.path.trim().is_empty(), primary(&p, "Evaluate motion")).clicked();
        if running {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(weak("One solve for each load component, then the cycles at every point."));
            });
        }
        if let Some(e) = &self.motion.error {
            ui.colored_label(p.err, e);
        }
        if let Some(v) = &self.motion.answer {
            ui.add_space(4.0);
            card(ui, &p, |ui| {
                egui::Grid::new("motion-out").num_columns(2).striped(true).show(ui, |ui| {
                    for name in ["Motion lowest safety factor", "Motion worst moment", "Fatigue lowest load factor", "Fatigue life of the motion", "Fatigue life in time", "Fastest change of the loads", "First natural frequency of the part"] {
                        let Some(q) = v["quantities"].as_array().into_iter().flatten().find(|q| q["name"] == name) else { continue };
                        let x = q["value"].as_f64().unwrap_or(0.0);
                        let endless = name == "Fatigue life of the motion" && x >= crate::fatigue::INFINITE;
                        ui.label(name);
                        ui.label(RichText::new(if endless { "endless".into() } else { format!("{} {}", fmt_val(x), q["unit"].as_str().unwrap_or("")) }).strong());
                        ui.end_row();
                    }
                });
                let list = |k: &str| v["motion"][k].clone();
                if list("tired")["between_layers"] == true {
                    ui.label(weak("It tires first between the printed layers."));
                }
                ui.label(weak("Worst moments:"));
                for w in list("worst_moments").as_array().into_iter().flatten() {
                    let loads = w["loads"].as_object().into_iter().flatten().map(|(k, v)| format!("{k} {}", fmt_val(v.as_f64().unwrap_or(0.0)))).collect::<Vec<_>>().join("\n");
                    ui.label(format!("{} s: safety {}", fmt_val(w["time_s"].as_f64().unwrap_or(0.0)), fmt_val(w["safety_factor"].as_f64().unwrap_or(0.0)))).on_hover_text(loads);
                }
            });
            for w in v["warnings"].as_array().into_iter().flatten() {
                ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
            }
        }
        if go {
            let away: Vec<&str> = self.motion.away.split(',').map(str::trim).filter(|s| !s.is_empty()).collect();
            let args = json!({"path": self.motion.path.trim(), "repeats": self.motion.repeats, "away_from": away});
            let slot: Job = Arc::default();
            let (core, out) = (self.core.clone(), slot.clone());
            std::thread::spawn(move || {
                let r = core.call("motion_fatigue", &args).map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null)).map_err(|e| format!("{e:#}"));
                *out.lock().unwrap_or_else(PoisonError::into_inner) = Some(r);
            });
            (self.motion.job, self.motion.answer, self.motion.error) = (Some(slot), None, None);
        }
    }
}
