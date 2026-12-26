//! Bending of a circuit board from uneven copper and heat.

use super::theme::{card, primary};
use super::{Form, SimApp};
use crate::render::fmt_val;
use eframe::egui::{self, RichText};
use serde_json::{Value, json};
use std::sync::{Arc, Mutex, PoisonError};

type Job = Arc<Mutex<Option<Result<Value, String>>>>;

#[derive(Clone)]
pub struct BoardUi {
    from_c: f64,
    to_c: f64,
    side_c: f64,
    solution: bool,
    job: Option<Job>,
    answer: Option<Value>,
    error: Option<String>,
}
impl Default for BoardUi {
    fn default() -> Self {
        BoardUi { from_c: 150.0, to_c: 20.0, side_c: 0.0, solution: false, job: None, answer: None, error: None }
    }
}

impl SimApp {
    pub(super) fn open_board_bending(&mut self) {
        self.form = Form::Board;
    }

    pub(super) fn board_form(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let done = self.board.job.as_ref().and_then(|j| j.lock().unwrap_or_else(PoisonError::into_inner).take());
        if let Some(r) = done {
            self.board.job = None;
            match r {
                Ok(v) => self.board.answer = Some(v),
                Err(e) => self.board.error = Some(e),
            }
        }
        let running = self.board.job.is_some();
        if running {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        let weak = |t: &str| RichText::new(t).small().color(p.weak);
        ui.heading("Board bending");
        ui.label(weak("How the board bends when copper and laminate shrink by different amounts."));
        ui.add_space(4.0);
        let m = &mut self.board;
        card(ui, &p, |ui| {
            egui::Grid::new("board-in").num_columns(2).show(ui, |ui| {
                let mut row = |name: &str, tip: &str, v: &mut f64, on: bool| {
                    ui.label(name).on_hover_text(tip);
                    ui.add_enabled(on, egui::DragValue::new(v).speed(1.0).range(-100.0..=400.0).suffix(" °C"));
                    ui.end_row();
                };
                row("Flat at", "Where the board is flat and free of stress: about where the laminate softens", &mut m.from_c, true);
                row("Now at", "20 in the room, 85 in use, 245 in reflow", &mut m.to_c, !m.solution);
                row("Top warmer by", "Top side less bottom side", &mut m.side_c, !m.solution);
            });
            ui.checkbox(&mut m.solution, "Temperatures from the thermal solution").on_hover_text("Solve a steady thermal analysis of this board first");
        });
        ui.add_space(6.0);
        let go = ui.add_enabled(!running && !self.core.is_busy(), primary(&p, "Compute bending")).clicked();
        if running {
            ui.spinner();
        }
        if let Some(e) = &self.board.error {
            ui.colored_label(p.err, e);
        }
        if let Some(v) = &self.board.answer {
            ui.add_space(4.0);
            card(ui, &p, |ui| {
                egui::Grid::new("board-out").num_columns(2).striped(true).show(ui, |ui| {
                    for q in v["quantities"].as_array().into_iter().flatten() {
                        ui.label(q["name"].as_str().unwrap_or(""));
                        ui.label(RichText::new(format!("{} {}", fmt_val(q["value"].as_f64().unwrap_or(0.0)), q["unit"].as_str().unwrap_or(""))).strong());
                        ui.end_row();
                    }
                });
                ui.label(weak("Usual limit for bow and twist with surface-mount parts: 0.75 %."));
            });
            for w in v["warnings"].as_array().into_iter().flatten() {
                ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
            }
        }
        if go {
            let m = &self.board;
            let args = if m.solution { json!({"from_c": m.from_c, "temperatures": "solution"}) } else { json!({"from_c": m.from_c, "to_c": m.to_c, "top_minus_bottom_c": m.side_c}) };
            let slot: Job = Arc::default();
            let (core, out) = (self.core.clone(), slot.clone());
            std::thread::spawn(move || {
                let r = core.call("board_bending", &args).map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null)).map_err(|e| format!("{e:#}"));
                *out.lock().unwrap_or_else(PoisonError::into_inner) = Some(r);
            });
            (self.board.job, self.board.answer, self.board.error) = (Some(slot), None, None);
        }
    }
}
