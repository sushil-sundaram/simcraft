//! Print warping: how a printed part bends off the bed, and the shape bent the other way.

use super::theme::{card, primary};
use super::{Form, SimApp};
use crate::render::fmt_val;
use eframe::egui::{self, RichText};
use serde_json::{Value, json};
use std::sync::{Arc, Mutex, PoisonError};

type Job = Arc<Mutex<Option<Result<Value, String>>>>;

#[derive(Clone)]
pub struct WarpUi {
    /// Take the plastic's temperatures from its name.
    by_name: bool,
    solid_c: f64,
    bed_c: f64,
    chamber_c: f64,
    layer_mm: f64,
    scale: f64,
    /// Measured lift [mm], 0 = none.
    measured: f64,
    path: String,
    job: Option<Job>,
    answer: Option<Value>,
    error: Option<String>,
}
impl Default for WarpUi {
    fn default() -> Self {
        WarpUi { by_name: true, solid_c: 80.0, bed_c: 75.0, chamber_c: 25.0, layer_mm: 0.2, scale: 1.0, measured: 0.0, path: String::new(), job: None, answer: None, error: None }
    }
}

impl SimApp {
    pub(super) fn open_warp(&mut self) {
        self.form = Form::Warp;
    }

    pub(super) fn warp_form(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let done = self.warp.job.as_ref().and_then(|j| j.lock().unwrap_or_else(PoisonError::into_inner).take());
        if let Some(r) = done {
            self.warp.job = None;
            match r {
                Ok(v) => self.warp.answer = Some(v),
                Err(e) => self.warp.error = Some(e),
            }
        }
        let running = self.warp.job.is_some();
        if running {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        let weak = |t: &str| RichText::new(t).small().color(p.weak);
        ui.heading("🔥 Print warping");
        ui.label(weak("How a printed part bends when it cools and comes off the bed. Approximate."));
        ui.add_space(4.0);
        let m = &mut self.warp;
        card(ui, &p, |ui| {
            ui.checkbox(&mut m.by_name, "Temperatures by the plastic's name").on_hover_text("PLA, PETG, ABS, ASA, PC and nylon are known");
            egui::Grid::new("warp-in").num_columns(2).show(ui, |ui| {
                let mut row = |name: &str, tip: &str, v: &mut f64, unit: &str, speed: f64, range: std::ops::RangeInclusive<f64>| {
                    ui.label(name).on_hover_text(tip);
                    ui.add(egui::DragValue::new(v).speed(speed).range(range).suffix(unit));
                    ui.end_row();
                };
                if !m.by_name {
                    row("Turns solid at", "About the glass transition of the plastic", &mut m.solid_c, " °C", 1.0, 30.0..=350.0);
                    row("Bed", "", &mut m.bed_c, " °C", 1.0, 0.0..=250.0);
                }
                row("Air around it", "In the printer's chamber while printing", &mut m.chamber_c, " °C", 1.0, 0.0..=250.0);
                row("Printed layer", "Thickness of a layer", &mut m.layer_mm, " mm", 0.01, 0.02..=5.0);
                row("Factor", "On the shrinkage, from a measured part", &mut m.scale, "", 0.01, 0.01..=20.0);
                row("Measured lift", "How far a corner of this part lifted in reality (0: not measured). The answer then gives the factor.", &mut m.measured, " mm", 0.01, 0.0..=100.0);
            });
            ui.label("Write the shape bent the other way").on_hover_text("An STL that warps into the shape you want. Its underside is not flat: use a raft or supports.");
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut m.path).hint_text("optional: bent.stl").desired_width(200.0));
                if ui.button("…").on_hover_text("Choose the file").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("STL", &["stl"]).set_file_name("bent.stl").save_file()
                {
                    m.path = f.to_string_lossy().into_owned();
                }
            });
        });
        ui.add_space(6.0);
        let go = ui.add_enabled(!running && !self.core.is_busy(), primary(&p, "Compute warping")).clicked();
        if running {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(weak("Printing it layer by layer."));
            });
        }
        if let Some(e) = &self.warp.error {
            ui.colored_label(p.err, e);
        }
        if let Some(v) = &self.warp.answer {
            ui.add_space(4.0);
            card(ui, &p, |ui| {
                egui::Grid::new("warp-out").num_columns(2).striped(true).show(ui, |ui| {
                    for q in v["quantities"].as_array().into_iter().flatten() {
                        ui.label(q["name"].as_str().unwrap_or(""));
                        ui.label(RichText::new(format!("{} {}", fmt_val(q["value"].as_f64().unwrap_or(0.0)), q["unit"].as_str().unwrap_or(""))).strong());
                        ui.end_row();
                    }
                    if let Some(f) = v["warp"]["scale_from_measurement"].as_f64() {
                        ui.label("Factor from the measured lift");
                        ui.label(RichText::new(fmt_val(f)).strong());
                        ui.end_row();
                    }
                });
                if let Some(f) = v["warp"]["stl"].as_str() {
                    ui.label(weak(&format!("Written: {f}")));
                }
            });
            for w in v["warnings"].as_array().into_iter().flatten() {
                ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
            }
        }
        if go {
            let m = &self.warp;
            let mut args = json!({"chamber_c": m.chamber_c, "layer_mm": m.layer_mm, "scale": m.scale});
            if !m.by_name {
                args["solid_c"] = json!(m.solid_c);
                args["bed_c"] = json!(m.bed_c);
            }
            if m.measured > 0.0 {
                args["measured_lift_mm"] = json!(m.measured);
            }
            if !m.path.trim().is_empty() {
                args["export_path"] = json!(m.path.trim());
            }
            let slot: Job = Arc::default();
            let (core, out) = (self.core.clone(), slot.clone());
            std::thread::spawn(move || {
                let r = core.call("print_warp", &args).map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null)).map_err(|e| format!("{e:#}"));
                *out.lock().unwrap_or_else(PoisonError::into_inner) = Some(r);
            });
            (self.warp.job, self.warp.answer, self.warp.error) = (Some(slot), None, None);
        }
    }
}
