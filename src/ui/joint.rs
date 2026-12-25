//! Joint designer: what the joint has to do, the offers, and the housing of one of them.

use super::theme::{card, primary};
use super::{Form, SimApp};
use crate::render::fmt_val;
use eframe::egui::{self, RichText};
use serde_json::{Value, json};
use std::sync::{Arc, Mutex, PoisonError};

type Job = Arc<Mutex<Option<(String, Result<Value, String>)>>>;

#[derive(Clone)]
pub struct JointUi {
    /// Seconds, torque, speed.
    cycle: Vec<[f64; 3]>,
    voltage: f64,
    diameter: f64,
    length: f64,
    mass: f64,
    gears: [bool; 3],
    winding: f64,
    radial: f64,
    axial: f64,
    /// A bought motor instead of a designed one.
    bought: bool,
    stepper: bool,
    name: String,
    /// kg, mm, mm, A, Ω.
    motor: [f64; 5],
    /// Torque constant and highest speed; holding torque, inductance and set current.
    brushless: [f64; 2],
    step: [f64; 3],
    job: Option<Job>,
    answer: Option<Value>,
    chosen: usize,
    said: Option<(String, bool)>,
}

impl Default for JointUi {
    fn default() -> Self {
        JointUi {
            cycle: vec![[1.0, 6.0, 20.0], [3.0, 2.0, 60.0]], voltage: 24.0, diameter: 80.0, length: 80.0, mass: 0.0, gears: [true; 3], winding: 120.0, radial: 0.0, axial: 0.0,
            bought: false, stepper: true, name: "17HS3401".into(), motor: [0.23, 42.3, 34.0, 1.3, 2.4], brushless: [0.05, 6000.0], step: [0.28, 2.8, 1.3], job: None, answer: None, chosen: 0, said: None,
        }
    }
}

impl JointUi {
    fn question(&self) -> Value {
        let gears: Vec<&str> = ["none", "spur", "planetary"].into_iter().zip(self.gears).filter(|g| g.1).map(|g| g.0).collect();
        let mut a = json!({
            "cycle": self.cycle.iter().map(|c| json!({"seconds": c[0], "torque": c[1], "speed_rpm": c[2]})).collect::<Vec<_>>(),
            "voltage": self.voltage, "max_diameter": self.diameter, "max_length": self.length, "gears": gears, "max_winding_c": self.winding, "radial_n": self.radial, "axial_n": self.axial,
        });
        if self.mass > 0.0 {
            a["max_mass_kg"] = json!(self.mass);
        }
        if self.bought {
            let [kg, d, l, i, r] = self.motor;
            let mut m = json!({"name": self.name, "type": if self.stepper { "stepper" } else { "brushless" }, "mass_kg": kg, "diameter": d, "length": l, "rated_current": i, "resistance": r});
            if self.stepper {
                (m["holding_torque"], m["inductance_mh"], m["run_current"]) = (json!(self.step[0]), json!(self.step[1]), json!(self.step[2]));
            } else {
                (m["torque_constant"], m["max_rpm"]) = (json!(self.brushless[0]), json!(self.brushless[1]));
            }
            a["motors"] = json!([m]);
        }
        a
    }
}

impl SimApp {
    fn joint_job(&mut self, tool: &str, args: Value) {
        let slot: Job = Arc::default();
        let (core, out, tool) = (self.core.clone(), slot.clone(), tool.to_string());
        std::thread::spawn(move || {
            let r = core.call(&tool, &args).map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null)).map_err(|e| format!("{e:#}"));
            *out.lock().unwrap_or_else(PoisonError::into_inner) = Some((tool, r));
        });
        self.joint.job = Some(slot);
        self.joint.said = None;
    }

    pub(super) fn open_joint(&mut self) {
        self.form = Form::Joint;
        if self.joint.answer.is_none() {
            self.joint.answer = self.core.session.lock().unwrap_or_else(PoisonError::into_inner).joint.clone();
        }
    }

    pub(super) fn joint_form(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let done = self.joint.job.as_ref().and_then(|j| j.lock().unwrap_or_else(PoisonError::into_inner).take());
        if let Some((tool, r)) = done {
            self.joint.job = None;
            match (tool.as_str(), r) {
                (_, Err(e)) => self.joint.said = Some((e, true)),
                ("design_joint", Ok(v)) => (self.joint.answer, self.joint.chosen) = (Some(v), 0),
                (_, Ok(v)) => {
                    // the shape optimiser starts on the housing just built
                    self.joint.said = Some(("The housing is the open model now.".into(), false));
                    self.start_job("topology_optimize", v["optimise"].clone());
                }
            }
        }
        let running = self.joint.job.is_some();
        if running {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        let weak = |t: &str| RichText::new(t).small().color(p.weak);
        ui.heading("🔩 Joint designer");
        ui.label(weak("Finds motor, gears and size for the work of a robot joint."));
        ui.add_space(4.0);
        let j = &mut self.joint;
        card(ui, &p, |ui| {
            ui.label(RichText::new("Work at the output").strong()).on_hover_text("Stages that repeat for ever");
            let mut gone = None;
            egui::Grid::new("joint-cycle").num_columns(4).spacing([6.0, 4.0]).show(ui, |ui| {
                let many = j.cycle.len() > 1;
                for (i, c) in j.cycle.iter_mut().enumerate() {
                    ui.add(egui::DragValue::new(&mut c[0]).speed(0.1).range(0.01..=1e6).max_decimals(2).suffix(" s"));
                    ui.add(egui::DragValue::new(&mut c[1]).speed(0.05).range(0.0..=1e5).max_decimals(3).suffix(" N·m"));
                    ui.add(egui::DragValue::new(&mut c[2]).speed(1.0).range(0.0..=1e5).max_decimals(1).suffix(" rpm"));
                    if many && ui.small_button("✖").on_hover_text("Remove this stage").clicked() {
                        gone = Some(i);
                    }
                    ui.end_row();
                }
            });
            if let Some(i) = gone {
                j.cycle.remove(i);
            }
            if ui.small_button("+ stage").clicked() {
                j.cycle.push([1.0, 0.0, 0.0]);
            }
        });
        ui.add_space(4.0);
        card(ui, &p, |ui| {
            egui::Grid::new("joint-limits").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                let row = |ui: &mut egui::Ui, name: &str, tip: &str, v: &mut f64, unit: &str, speed: f64, range: std::ops::RangeInclusive<f64>| {
                    ui.label(name).on_hover_text(tip);
                    ui.add(egui::DragValue::new(v).speed(speed).range(range).max_decimals(3).suffix(format!(" {unit}")));
                    ui.end_row();
                };
                row(ui, "Voltage", "Supply, DC", &mut j.voltage, "V", 0.5, 1.0..=1000.0);
                row(ui, "Largest diameter", "Outside of the housing", &mut j.diameter, "mm", 0.5, 15.0..=2000.0);
                row(ui, "Largest length", "", &mut j.length, "mm", 0.5, 15.0..=2000.0);
                row(ui, "Largest mass", "0: no limit", &mut j.mass, "kg", 0.05, 0.0..=1000.0);
                row(ui, "Winding up to", "", &mut j.winding, "°C", 1.0, 40.0..=250.0);
                row(ui, "Radial load", "On the output bearing", &mut j.radial, "N", 1.0, 0.0..=1e6);
                row(ui, "Axial load", "On the output bearing", &mut j.axial, "N", 1.0, 0.0..=1e6);
                ui.label("Gears");
                ui.horizontal(|ui| {
                    for (g, n) in j.gears.iter_mut().zip(["none", "spur", "planetary"]) {
                        ui.checkbox(g, n);
                    }
                });
                ui.end_row();
                ui.label("Motor");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut j.bought, false, "Designed");
                    ui.selectable_value(&mut j.bought, true, "Bought");
                });
                ui.end_row();
                if j.bought {
                    ui.label("Type");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut j.stepper, true, "Stepper");
                        ui.selectable_value(&mut j.stepper, false, "Brushless");
                    });
                    ui.end_row();
                    ui.label("Name");
                    ui.add(egui::TextEdit::singleline(&mut j.name).desired_width(140.0));
                    ui.end_row();
                    let [kg, d, l, i, r] = &mut j.motor;
                    row(ui, "Mass", "", kg, "kg", 0.01, 0.001..=1000.0);
                    row(ui, "Diameter or side", "", d, "mm", 0.1, 3.0..=2000.0);
                    row(ui, "Length", "Without the shaft", l, "mm", 0.1, 3.0..=2000.0);
                    row(ui, "Rated current", "Stepper: RMS per phase", i, "A", 0.05, 0.001..=1e4);
                    row(ui, "Resistance", "Between two wires; stepper: one phase", r, "Ω", 0.01, 0.0001..=1e5);
                    if j.stepper {
                        let [t, h, a] = &mut j.step;
                        row(ui, "Holding torque", "At the rated current", t, "N·m", 0.01, 0.0001..=1e4);
                        row(ui, "Inductance", "One phase", h, "mH", 0.05, 0.001..=1e4);
                        row(ui, "Driver set to", "RMS per phase", a, "A", 0.05, 0.001..=1e4);
                    } else {
                        let [k, n] = &mut j.brushless;
                        row(ui, "Torque constant", "", k, "N·m/A", 0.001, 0.00001..=1e3);
                        row(ui, "Highest speed", "", n, "rpm", 10.0, 1.0..=1e6);
                    }
                }
            });
        });
        ui.add_space(6.0);
        let busy = running || self.core.is_busy();
        let j = &self.joint;
        let mut start = None;
        if ui.add_enabled(!busy && j.gears.contains(&true), primary(&p, "Find joints")).clicked() {
            start = Some(("design_joint", j.question()));
        }
        if running {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(weak("A few minutes: every offered motor is solved again finely."));
            });
        }
        if let Some((t, bad)) = &j.said {
            ui.colored_label(if *bad { p.err } else { p.ok }, t);
        }
        let mut chosen = j.chosen;
        if let Some(v) = &j.answer {
            for (i, o) in v["offers"].as_array().into_iter().flatten().enumerate() {
                ui.add_space(4.0);
                card(ui, &p, |ui| {
                    if ui.selectable_label(chosen == i, RichText::new(format!("{}. {}", i + 1, o["title"].as_str().unwrap_or(""))).strong()).clicked() {
                        chosen = i;
                    }
                    if chosen != i {
                        return;
                    }
                    egui::Grid::new(("joint-out", i)).num_columns(2).striped(true).show(ui, |ui| {
                        for x in o["quantities"].as_array().into_iter().flatten() {
                            ui.label(x["name"].as_str().unwrap_or(""));
                            ui.label(RichText::new(format!("{} {}", fmt_val(x["value"].as_f64().unwrap_or(0.0)), x["unit"].as_str().unwrap_or(""))).strong());
                            ui.end_row();
                        }
                    });
                    for w in o["warnings"].as_array().into_iter().flatten() {
                        ui.label(RichText::new(format!("⚠ {}", w.as_str().unwrap_or(""))).small().color(p.warn));
                    }
                    ui.horizontal_wrapped(|ui| {
                        if ui.add_enabled(!busy, egui::Button::new("Make its housing")).on_hover_text("Replaces the open model and finds the lightest housing for its load and heat").clicked() {
                            start = Some(("joint_housing", json!({"offer": i + 1})));
                        }
                        if o["motor"]["designed"] == true && ui.add_enabled(!busy, egui::Button::new("Open its motor")).on_hover_text("As a motor section to look at and change").clicked() {
                            start = Some(("set_motor", o["motor"]["spec"].clone()));
                        }
                    });
                });
            }
            for w in v["warnings"].as_array().into_iter().flatten() {
                ui.label(weak(w.as_str().unwrap_or("")));
            }
        }
        self.joint.chosen = chosen;
        match start {
            Some(("set_motor", a)) => {
                self.run("set_motor", a);
            }
            Some((tool, a)) => self.joint_job(tool, a),
            None => {}
        }
    }
}
