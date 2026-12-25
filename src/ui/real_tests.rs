//! Real tests: the kit to print, a measurement to enter, the fit and what to test next.

use super::theme::{card, primary};
use super::{Form, SimApp};
use crate::render::fmt_val;
use crate::tested::{DIRECTIONS, Test};
use eframe::egui::{self, RichText};
use serde_json::{Value, json};
use std::path::Path;
use std::sync::{Arc, Mutex, PoisonError};

/// What can be measured: name, quantity, units.
const KINDS: [(&str, &str, &[&str]); 3] = [("Breaking force", "break_force", &["kg", "N"]), ("Bending", "deflection", &["mm"]), ("Temperature", "temperature", &["°C"])];

type Job = Arc<Mutex<Option<(String, Result<Value, String>)>>>;

#[derive(Clone)]
pub struct RealTestsUi {
    path: String,
    /// The file as last read, and whether that worked.
    tests: Vec<Test>,
    unreadable: Option<String>,
    material: String,
    bar: bool,
    kind: usize,
    unit: usize,
    direction: usize,
    value: f64,
    force: f64,
    filament: String,
    note: String,
    job: Option<Job>,
    fit: Option<Value>,
    next: Option<Value>,
    /// Last message and whether it is an error.
    said: Option<(String, bool)>,
}

impl Default for RealTestsUi {
    fn default() -> Self {
        RealTestsUi { path: String::new(), tests: vec![], unreadable: None, material: "PETG (printed)".into(), bar: true, kind: 0, unit: 0, direction: 0, value: 0.0, force: 19.6, filament: String::new(), note: String::new(), job: None, fit: None, next: None, said: None }
    }
}

impl RealTestsUi {
    pub(super) fn open_file(&mut self, path: String) {
        self.path = path;
        (self.fit, self.next, self.said) = (None, None, None);
        self.read();
        if let Some(t) = self.tests.last() {
            self.material = t.material.clone();
        }
    }
    fn read(&mut self) {
        self.unreadable = None;
        self.tests.clear();
        if Path::new(&self.path).exists() {
            match crate::tested::read(Path::new(&self.path)) {
                Ok(t) => self.tests = t,
                Err(e) => self.unreadable = Some(format!("{e:#}")),
            }
        }
    }
    fn finished(&mut self) {
        let done = self.job.as_ref().and_then(|j| j.lock().unwrap_or_else(PoisonError::into_inner).take());
        let Some((tool, r)) = done else { return };
        self.job = None;
        match (tool.as_str(), r) {
            (_, Err(e)) => self.said = Some((e, true)),
            ("record_test", Ok(v)) => {
                self.said = Some((format!("Entered {} {} as '{}'", fmt_val(v["value"].as_f64().unwrap_or(0.0)), v["unit"].as_str().unwrap_or(""), v["recorded"].as_str().unwrap_or("")), false));
                (self.value, self.fit, self.next) = (0.0, None, None);
                self.read();
            }
            ("fit_to_tests", Ok(v)) => (self.fit, self.said) = (Some(v), None),
            ("suggest_test", Ok(v)) => (self.next, self.said) = (Some(v), None),
            (_, Ok(v)) => self.said = Some((v["next"].as_str().unwrap_or("Done").to_string(), false)),
        }
    }
}

impl SimApp {
    fn real_tests_job(&mut self, tool: &str, args: Value) {
        let slot: Job = Arc::default();
        let (core, out, tool) = (self.core.clone(), slot.clone(), tool.to_string());
        std::thread::spawn(move || {
            let r = core.call(&tool, &args).map(|o| serde_json::from_str(&o.text).unwrap_or(Value::Null)).map_err(|e| format!("{e:#}"));
            *out.lock().unwrap_or_else(PoisonError::into_inner) = Some((tool, r));
        });
        self.real.job = Some(slot);
        self.real.said = None;
    }

    pub(super) fn real_tests_form(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        self.real.finished();
        let busy = self.real.job.is_some() || self.core.is_busy();
        if self.real.job.is_some() {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        let weak = |t: &str| RichText::new(t).small().color(p.weak);
        ui.heading("🔨 Real tests");
        ui.label(weak("Break printed bars or real parts, enter what you measured, and SimCraft corrects the material by it."));
        ui.add_space(4.0);
        let mut start: Option<(&str, Value)> = None;
        card(ui, &p, |ui| {
            ui.horizontal(|ui| {
                if ui.button("Save test kit…").on_hover_text("Three bars to print, a guide for breaking them with a hanging scale, and a warm-up log for a motor").clicked()
                    && let Some(f) = rfd::FileDialog::new().set_title("Folder for the test kit").pick_folder()
                {
                    start = Some(("make_test_kit", json!({"folder": f.join("simcraft-test-kit").to_string_lossy()})));
                }
                if ui.button("Open tests…").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("Tests", &["json"]).pick_file()
                {
                    self.real.open_file(f.to_string_lossy().into());
                }
                if ui.button("New…").on_hover_text("A new file for your tests").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("Tests", &["json"]).set_file_name("tests.json").save_file()
                {
                    self.real.open_file(f.with_extension("json").to_string_lossy().into());
                }
            });
            let r = &self.real;
            if r.path.is_empty() {
                ui.label(weak("Choose or make a file for your tests first."));
            } else {
                let n = r.tests.len();
                let name = Path::new(&r.path).file_name().map_or(r.path.clone(), |f| f.to_string_lossy().into());
                ui.label(format!("{name}: {n} {}", if n == 1 { "test" } else { "tests" })).on_hover_text(&r.path);
                if let Some(e) = &r.unreadable {
                    ui.colored_label(p.err, e);
                }
            }
        });
        let usable = !self.real.path.is_empty() && self.real.unreadable.is_none();
        let names: Vec<String> = {
            let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
            s.model.materials().into_iter().filter(|m| !m.is_fluid && m.tested.is_none()).map(|m| m.name).collect()
        };
        ui.add_space(6.0);
        ui.add_enabled_ui(usable && !busy, |ui| {
            card(ui, &p, |ui| {
                let r = &mut self.real;
                ui.label(RichText::new("Enter a measurement").strong());
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut r.bar, true, "Bar of the kit");
                    ui.selectable_value(&mut r.bar, false, "Open model").on_hover_text("The part you tested is the open model, with the supports and loads of the test");
                });
                egui::Grid::new("real-test").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                    ui.label("Material");
                    egui::ComboBox::from_id_salt("real-mat").width(170.0).selected_text(r.material.clone()).show_ui(ui, |ui| {
                        for n in &names {
                            ui.selectable_value(&mut r.material, n.clone(), n);
                        }
                    });
                    ui.end_row();
                    if r.bar {
                        r.kind = r.kind.min(1);
                        ui.label("Printed");
                        ui.horizontal(|ui| {
                            for (i, d) in ["flat", "on edge", "upright"].into_iter().enumerate() {
                                ui.selectable_value(&mut r.direction, i, d);
                            }
                        });
                        ui.end_row();
                    }
                    ui.label("Measured");
                    egui::ComboBox::from_id_salt("real-kind").width(170.0).selected_text(KINDS[r.kind].0).show_ui(ui, |ui| {
                        for (i, k) in KINDS.iter().enumerate().take(if r.bar { 2 } else { 3 }) {
                            if ui.selectable_value(&mut r.kind, i, k.0).clicked() {
                                r.unit = 0;
                            }
                        }
                    });
                    ui.end_row();
                    ui.label("Value");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut r.value).speed(0.05).range(0.0..=1e7).max_decimals(3));
                        let units = KINDS[r.kind].2;
                        r.unit = r.unit.min(units.len() - 1);
                        if units.len() == 1 {
                            ui.label(units[0]);
                        } else {
                            for (i, u) in units.iter().enumerate() {
                                ui.selectable_value(&mut r.unit, i, *u);
                            }
                        }
                    });
                    ui.end_row();
                    if r.bar && r.kind == 1 {
                        ui.label("at a force of");
                        ui.add(egui::DragValue::new(&mut r.force).speed(0.1).range(0.01..=1e6).suffix(" N"));
                        ui.end_row();
                    }
                    ui.label("Filament");
                    ui.add(egui::TextEdit::singleline(&mut r.filament).desired_width(170.0).hint_text("optional"));
                    ui.end_row();
                    ui.label("Note");
                    ui.add(egui::TextEdit::singleline(&mut r.note).desired_width(170.0).hint_text("optional"));
                    ui.end_row();
                });
                if ui.add_enabled(r.value > 0.0, primary(&p, "Enter")).clicked() {
                    let mut a = json!({"path": r.path, "material": r.material, "quantity": KINDS[r.kind].1, "value": r.value, "unit": KINDS[r.kind].2[r.unit], "filament": r.filament, "note": r.note});
                    if r.bar {
                        a["bar"] = json!({"direction": DIRECTIONS[r.direction]});
                        if r.kind == 1 {
                            a["force_n"] = json!(r.force);
                        }
                    }
                    start = Some(("record_test", a));
                }
            });
        });
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            let a = json!({"path": self.real.path, "material": self.real.material});
            if ui.add_enabled(usable && !busy && !self.real.tests.is_empty(), primary(&p, "Correct the material")).clicked() {
                start = Some(("fit_to_tests", a.clone()));
            }
            if ui.add_enabled(usable && !busy, egui::Button::new("What to test next?")).clicked() {
                start = Some(("suggest_test", a));
            }
        });
        if self.real.job.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(weak("Solving the tests…"));
            });
        }
        if let Some((t, bad)) = &self.real.said {
            ui.colored_label(if *bad { p.err } else { p.ok }, t);
        }
        if let Some(n) = &self.real.next {
            ui.label(n["summary"].as_str().unwrap_or(""));
        }
        let mut give: Option<String> = None;
        if let Some(f) = &self.real.fit {
            ui.add_space(4.0);
            card(ui, &p, |ui| {
                match f["material"].as_str() {
                    Some(m) => {
                        ui.colored_label(p.ok, RichText::new(format!("New material: {m}")).strong());
                        if ui.button("Give it to the bodies").on_hover_text("Every body of the tested material gets the corrected one").clicked() {
                            give = Some(m.to_string());
                        }
                    }
                    None => {
                        ui.label(RichText::new("The material stays as it is").strong());
                    }
                }
                for part in f["summary"].as_str().unwrap_or("").split("; ") {
                    ui.label(part);
                }
                egui::Grid::new("real-factors").num_columns(3).striped(true).show(ui, |ui| {
                    for (k, v) in f["factors"].as_object().into_iter().flatten().filter(|(_, v)| v["tested"] == true) {
                        ui.label(k.replace('_', " "));
                        ui.label(format!("× {:.2}", v["factor"].as_f64().unwrap_or(1.0)));
                        ui.label(weak(&format!("± {:.0} %", v["uncertainty_pct"].as_f64().unwrap_or(0.0))));
                        ui.end_row();
                    }
                });
                for t in f["left_out"].as_array().into_iter().flatten() {
                    ui.colored_label(p.warn, format!("'{}' left out: measured {}, expected about {} {}. A slip?", t["id"].as_str().unwrap_or(""), fmt_val(t["measured"].as_f64().unwrap_or(0.0)), fmt_val(t["expected"].as_f64().unwrap_or(0.0)), t["unit"].as_str().unwrap_or("")));
                }
            });
        }
        if let Some(m) = give {
            let base = self.real.fit.as_ref().and_then(|f| f["base"].as_str()).unwrap_or("").to_string();
            let bodies: Vec<String> = self.core.session.lock().unwrap_or_else(PoisonError::into_inner).model.bodies.iter().filter(|b| b.material.eq_ignore_ascii_case(&base)).map(|b| b.name.clone()).collect();
            self.real.said = Some(if bodies.is_empty() {
                (format!("No body is made of '{base}'"), true)
            } else {
                self.run("set_material", json!({"material": m, "bodies": bodies}));
                (format!("{} now made of '{m}'", bodies.join(", ")), false)
            });
        }
        if !self.real.tests.is_empty() {
            egui::CollapsingHeader::new("Entered so far").id_salt("real-list").show(ui, |ui| {
                egui::Grid::new("real-rows").num_columns(4).striped(true).show(ui, |ui| {
                    for t in &self.real.tests {
                        ui.label(&t.id).on_hover_text(format!("{} {} {}", t.date, t.filament, t.note));
                        ui.label(t.bar.as_ref().map_or("model".into(), |b| b.direction.replace('_', " ")));
                        ui.label(t.quantity.replace('_', " "));
                        ui.label(format!("{} {}", fmt_val(t.value), t.unit));
                        ui.end_row();
                    }
                });
            });
        }
        if let Some((tool, args)) = start {
            self.real_tests_job(tool, args);
        }
    }

    pub(super) fn open_real_tests(&mut self) {
        self.form = Form::RealTests;
        self.real.read();
        let s = self.core.session.lock().unwrap_or_else(PoisonError::into_inner);
        if self.real.tests.is_empty()
            && let Some(m) = s.model.bodies.iter().filter_map(|b| s.resolve_material(&b.material).ok()).find(|m| m.strength_along_layers_mpa.is_some())
        {
            self.real.material = m.tested.as_ref().map_or(m.name.clone(), |t| t.base.clone());
        }
    }
}
