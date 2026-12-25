//! Motor tab: the numbers of the section, its live picture, the solved field at any rotor position, results and curves.

use super::SimApp;
use super::theme::{line_chart, primary};
use crate::motor::{DiscLayout, Flux, MagnetLayout, Magnetization, MotorMesh, MotorResult, MotorSpec, Quality, Rotor, mesh, picture};
use crate::motor::spec::Stage;
use crate::render;
use eframe::egui::{self, Color32, RichText, vec2};
use serde_json::{Value, json};
use std::sync::Arc;

#[derive(Default)]
pub(crate) struct MotorUi {
    pub open: bool,
    /// Numbers being edited; None until the tab is first drawn.
    draft: Option<MotorSpec>,
    /// The model's motor that `draft` started from.
    base: Option<MotorSpec>,
    /// Section of the drafted motor on a coarse mesh (it follows every drag), or why it cannot be built.
    shape: Option<(MotorSpec, Result<MotorMesh, String>)>,
    pub position: usize,
    curve: usize,
    /// Show the parts although there are results.
    parts: bool,
    tex: Option<egui::TextureHandle>,
    key: String,
    /// Upper end of the picture's colour scale.
    top: Option<f64>,
}

type Get = fn(&mut MotorSpec) -> &mut f64;
type Count = fn(&mut MotorSpec) -> &mut u32;

const SIZES: [(&str, &str, Get); 14] = [
    ("Stack length", " mm", |m| &mut m.length),
    ("Bore diameter", " mm", |m| &mut m.bore_diameter),
    ("Air gap", " mm", |m| &mut m.air_gap),
    ("Magnet thickness", " mm", |m| &mut m.magnet_thickness),
    ("Magnet share of pole", "", |m| &mut m.magnet_arc),
    ("Stator yoke diameter", " mm", |m| &mut m.stator_yoke_diameter),
    ("Rotor yoke diameter", " mm", |m| &mut m.rotor_yoke_diameter),
    ("Yoke thickness", " mm", |m| &mut m.yoke_thickness),
    ("Tooth width", " mm", |m| &mut m.tooth_width),
    ("Slot opening", " mm", |m| &mut m.slot_opening),
    ("Tip height", " mm", |m| &mut m.tip_height),
    ("Tip angle", "°", |m| &mut m.tip_angle),
    ("Stacking factor", "", |m| &mut m.stacking_factor),
    ("Slot fill", "", |m| &mut m.slot_fill),
];
/// Of a flat motor, instead of those above up to the tips.
const DISCS: [(&str, &str, Get); 11] = [
    ("Outer diameter", " mm", |m| &mut m.outer_diameter),
    ("Inner diameter", " mm", |m| &mut m.inner_diameter),
    ("Air gap", " mm", |m| &mut m.air_gap),
    ("Magnet thickness", " mm", |m| &mut m.magnet_thickness),
    ("Magnet share of pole", "", |m| &mut m.magnet_arc),
    ("Stator thickness", " mm", |m| &mut m.stator_thickness),
    ("Yoke thickness", " mm", |m| &mut m.yoke_thickness),
    ("Rotor iron thickness", " mm", |m| &mut m.rotor_thickness),
    ("Slot width", " mm", |m| &mut m.slot_width),
    ("Slot opening", " mm", |m| &mut m.slot_opening),
    ("Tip height", " mm", |m| &mut m.tip_height),
];
const BURIED: [(&str, &str, Get); 4] = [
    ("Magnet width", " mm", |m| &mut m.magnet_width),
    ("Iron above them", " mm", |m| &mut m.magnet_depth),
    ("Bridge to surface", " mm", |m| &mut m.magnet_bridge),
    ("Iron between poles", " mm", |m| &mut m.magnet_spacing),
];
const V_SHAPE: [(&str, &str, Get); 2] = [
    ("Angle of the V", "°", |m| &mut m.magnet_v_angle),
    ("Iron inside the V", " mm", |m| &mut m.magnet_rib),
];
const DRIVE: [(&str, &str, Get); 6] = [
    ("Peak current", " A", |m| &mut m.current),
    ("Current advance", "°", |m| &mut m.advance_angle),
    ("Speed", " rpm", |m| &mut m.speed_rpm),
    ("Remanence at 20 °C", " T", |m| &mut m.remanence),
    ("Recoil permeability", "", |m| &mut m.recoil_permeability),
    ("Coercivity at 20 °C", " kA/m", |m| &mut m.coercivity),
];
const GIVEN: [(&str, &str, Get); 2] = [
    ("Winding temperature", " °C", |m| &mut m.winding_temperature),
    ("Magnet temperature", " °C", |m| &mut m.magnet_temperature),
];
const COOLING: [(&str, &str, Get); 4] = [
    ("Housing to air", " K/W", |m| &mut m.housing_resistance),
    ("Housing mass", " kg", |m| &mut m.housing_mass),
    ("Its heat capacity", " J/(kg·K)", |m| &mut m.housing_heat_capacity),
    ("Surroundings", " °C", |m| &mut m.ambient_temperature),
];
const HEAT: [(&str, &str, Get); 3] = [
    ("Insulation stands", " °C", |m| &mut m.winding_limit),
    ("Remanence per °C", " %", |m| &mut m.remanence_temp_coeff),
    ("Coercivity per °C", " %", |m| &mut m.coercivity_temp_coeff),
];
const COUNTS: [(&str, Count); 8] = [
    ("Slots", |m| &mut m.slots),
    ("Poles", |m| &mut m.poles),
    ("Turns per coil", |m| &mut m.turns_per_coil),
    ("Coil span (slots)", |m| &mut m.coil_span),
    ("Coil sides per slot", |m| &mut m.layers),
    ("Parallel paths", |m| &mut m.parallel_paths),
    ("Rotor positions", |m| &mut m.steps),
    ("Rings", |m| &mut m.slices),
];

impl SimApp {
    pub(super) fn draw_motor(&mut self, ui: &mut egui::Ui) {
        let p = self.p;
        let (now, result, stale, steels, dark) = {
            let s = self.core.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let steels: Vec<String> = s.model.materials().iter().filter(|m| !m.bh_curve.is_empty()).map(|m| m.name.clone()).collect();
            (s.model.motor.clone(), s.motor.clone(), s.motor_stale(), steels, s.display.dark)
        };
        // changes made elsewhere (an agent, undo, a study) replace the numbers here
        if self.motor.draft.is_none() || self.motor.base != now {
            self.motor.draft = Some(now.clone().unwrap_or_default());
            self.motor.base = now.clone();
        }
        let mut d = self.motor.draft.clone().unwrap_or_default();
        if self.motor.shape.as_ref().is_none_or(|(s, _)| *s != d) {
            self.motor.shape = Some((d.clone(), d.check().and_then(|()| mesh::build(&MotorSpec { mesh_quality: Quality::Coarse, ..d.clone() })).map_err(|e| format!("{e:#}"))));
        }
        let changed = now.as_ref() != Some(&d);
        let busy = self.core.is_busy();
        let bad = self.motor.shape.as_ref().and_then(|s| s.1.as_ref().err().cloned());
        let (mut apply, mut solve) = (false, false);
        ui.horizontal(|ui| {
            if busy {
                if ui.add(primary(&p, "■  Stop").fill(p.err)).clicked() {
                    let _ = self.core.call("cancel", &json!({}));
                }
            } else {
                solve = ui.add_enabled(bad.is_none(), primary(&p, "⚡  Solve motor")).clicked();
            }
            apply = ui.add_enabled(changed && bad.is_none() && !busy, egui::Button::new("Apply")).on_hover_text("Put these numbers in the model without solving").clicked();
            if ui.add_enabled(changed && now.is_some(), egui::Button::new("Undo edits")).clicked() {
                d = now.clone().unwrap_or_default();
            }
            match &bad {
                Some(e) => ui.colored_label(p.err, format!("⚠ {e}")),
                None if stale || changed && result.is_some() => ui.colored_label(p.warn, "The results are from the motor before these changes"),
                None => ui.colored_label(p.weak, if d.flux == Flux::Axial { "Flat motor: its middle ring, unrolled. Lengths in mm." } else { "Round motor, seen along its shaft. Lengths in mm." }),
            };
        });
        ui.separator();
        let h = ui.available_height().max(300.0);
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(270.0, h), egui::Layout::top_down(egui::Align::Min), |ui| {
                egui::ScrollArea::vertical().id_salt("motor-form").auto_shrink([false, false]).show(ui, |ui| form(ui, &mut d, &steels));
            });
            ui.separator();
            let side = h.min(ui.available_width() - 310.0).max(230.0);
            ui.vertical(|ui| {
                ui.set_width(side);
                self.motor_picture(ui, result.as_ref().filter(|_| !changed && !stale), side, dark);
            });
            ui.separator();
            ui.vertical(|ui| match &result {
                Some(r) => self.motor_results(ui, r, h),
                None => {
                    ui.label(RichText::new("No results yet").color(p.weak));
                    ui.label("Solve gives torque, cogging, back-EMF, inductance, resistance and losses.");
                }
            });
        });
        let args = serde_json::to_value(&d).unwrap_or(Value::Null);
        self.motor.draft = Some(d);
        if (apply || solve) && (now.as_ref() == self.motor.draft.as_ref() || self.run("set_motor", args)) && solve {
            // the motor may be there while another analysis is chosen
            let other = self.core.session.lock().unwrap_or_else(std::sync::PoisonError::into_inner).model.analysis.kind != crate::model::AnalysisType::Motor;
            if !other || self.run("set_analysis", json!({"type": "motor"})) {
                self.solve();
            }
        }
    }

    fn motor_picture(&mut self, ui: &mut egui::Ui, result: Option<&Arc<MotorResult>>, side: f32, dark: bool) {
        if let Some(r) = result {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.motor.parts, false, "Flux density");
                ui.selectable_value(&mut self.motor.parts, true, "Parts");
            });
            ui.horizontal(|ui| {
                if !self.motor.parts && r.fields.len() > 1 {
                    ui.spacing_mut().slider_width = (side - 140.0).max(80.0);
                    self.motor.position = self.motor.position.min(r.fields.len() - 1);
                    let n = r.fields.len() as f64;
                    ui.add(egui::Slider::new(&mut self.motor.position, 0..=r.fields.len() - 1).show_value(false)).on_hover_text("Rotor position");
                    ui.label(format!("{:.0}° electrical", 180.0 * self.motor.position as f64 / n));
                }
            });
        }
        let field = result.filter(|_| !self.motor.parts);
        let room = (side - if field.is_some() { 92.0 } else { 6.0 }).max(200.0);
        let px = ((room * ui.ctx().pixels_per_point()) as usize).clamp(200, 1200);
        let Some((spec, shape)) = &self.motor.shape else { return };
        let key = match field {
            Some(r) => format!("{:p} {} {px} {dark}", Arc::as_ptr(r), self.motor.position),
            None => format!("{} {px} {dark}", serde_json::to_string(spec).unwrap_or_default()),
        };
        if key != self.motor.key || self.motor.tex.is_none() {
            let pic = match (field, shape) {
                (Some(r), _) => picture::draw(&r.spec, &r.mesh, Some((r, self.motor.position)), false, px, px, dark),
                (None, Ok(m)) => picture::draw(spec, m, None, false, px, px, dark),
                // keep the last possible shape on screen
                (None, Err(_)) => {
                    if let Some(t) = &self.motor.tex {
                        ui.add(egui::Image::new(t).fit_to_exact_size(vec2(room, room)).tint(Color32::from_white_alpha(90)));
                    }
                    return;
                }
            };
            let img = egui::ColorImage::from_rgba_unmultiplied([pic.w, pic.h], &pic.rgba);
            self.motor.tex = Some(ui.ctx().load_texture("motor", img, egui::TextureOptions::LINEAR));
            self.motor.key = key;
            self.motor.top = pic.top;
        }
        if let Some(t) = &self.motor.tex {
            ui.add(egui::Image::new(t).fit_to_exact_size(vec2(room, room)));
        }
        if let (Some(top), true) = (self.motor.top, field.is_some()) {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                ui.label("0");
                let (bar, _) = ui.allocate_exact_size(vec2((room - 70.0).max(90.0), 12.0), egui::Sense::hover());
                for i in 0..9 {
                    let [r, g, b] = render::band_color((i as f64 + 0.5) / 9.0);
                    let x = |i: usize| bar.min.x + bar.width() * i as f32 / 9.0;
                    ui.painter().rect_filled(egui::Rect::from_min_max(egui::pos2(x(i), bar.min.y), egui::pos2(x(i + 1), bar.max.y)), 0.0, Color32::from_rgb(r, g, b));
                }
                ui.label(format!("{top:.1} T"));
            });
        }
    }

    fn motor_results(&mut self, ui: &mut egui::Ui, r: &MotorResult, h: f32) {
        let p = self.p;
        egui::ScrollArea::vertical().id_salt("motor-results").auto_shrink([false, false]).show(ui, |ui| {
            for w in &r.warnings {
                ui.colored_label(p.warn, format!("⚠ {w}"));
            }
            self.motor.curve = self.motor.curve.min(r.curves.len().saturating_sub(1));
            egui::ComboBox::from_id_salt("motor-curve").width(210.0).selected_text(r.curves.get(self.motor.curve).map_or("", |c| c.name)).show_ui(ui, |ui| {
                for (i, c) in r.curves.iter().enumerate() {
                    ui.selectable_value(&mut self.motor.curve, i, c.name);
                }
            });
            if let Some(c) = r.curves.get(self.motor.curve) {
                let pts: Vec<(f64, f64)> = c.points.iter().map(|q| (q[0], q[1])).collect();
                line_chart(ui, &p, &[(String::new(), pts)], &if c.over == crate::motor::run::ANGLE { format!("{} [{}] at each electrical °", c.name, c.unit) } else { format!("{} [{}] over {}", c.name, c.unit, c.over) }, vec2(ui.available_width().max(220.0), (h * 0.45).clamp(140.0, 260.0)));
            }
            egui::Grid::new("motor-quantities").num_columns(2).striped(true).show(ui, |ui| {
                for q in &r.quantities {
                    ui.label(q.name);
                    ui.label(RichText::new(format!("{} {}", render::fmt_val(q.value), q.unit)).strong());
                    ui.end_row();
                }
            });
        });
    }
}

fn form(ui: &mut egui::Ui, d: &mut MotorSpec, steels: &[String]) {
    let numbers = |ui: &mut egui::Ui, d: &mut MotorSpec, rows: &[(&str, &str, Get)]| {
        for (label, unit, get) in rows {
            ui.label(*label);
            let v = get(d);
            let speed = (v.abs() * 0.01).max(0.005);
            ui.add(egui::DragValue::new(v).speed(speed).max_decimals(4).suffix(*unit));
            ui.end_row();
        }
    };
    egui::CollapsingHeader::new("Shape").default_open(true).show(ui, |ui| {
        egui::Grid::new("motor-shape").num_columns(2).show(ui, |ui| {
            ui.label("Motor");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut d.flux, Flux::Radial, "round");
                if ui.selectable_value(&mut d.flux, Flux::Axial, "flat").on_hover_text("Discs: the flux crosses the air gap along the shaft (axial flux)").clicked() {
                    // neither goes with a flat motor
                    d.magnet_layout = MagnetLayout::Surface;
                    d.housing_resistance = 0.0;
                    d.cycle.clear();
                }
            });
            ui.end_row();
            if d.flux == Flux::Axial {
                ui.label("Discs");
                let name = |l: DiscLayout| match l {
                    DiscLayout::Single => "one stator, one rotor",
                    DiscLayout::DoubleRotor => "two rotors outside",
                    DiscLayout::DoubleStator => "two stators outside",
                };
                egui::ComboBox::from_id_salt("motor-discs").width(130.0).selected_text(name(d.disc_layout)).show_ui(ui, |ui| {
                    for l in [DiscLayout::Single, DiscLayout::DoubleRotor, DiscLayout::DoubleStator] {
                        ui.selectable_value(&mut d.disc_layout, l, name(l));
                    }
                });
                ui.end_row();
                counts(ui, d, &COUNTS[..2]);
                numbers(ui, d, &DISCS);
                return;
            }
            ui.label("Rotor");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut d.rotor, Rotor::Inner, "inside");
                if ui.selectable_value(&mut d.rotor, Rotor::Outer, "outside").clicked() {
                    d.magnet_layout = MagnetLayout::Surface;
                }
            });
            ui.end_row();
            ui.label("Magnets");
            let name = |l: MagnetLayout| match l {
                MagnetLayout::Surface => "on the surface",
                MagnetLayout::Flat => "buried, flat",
                MagnetLayout::V => "buried, in a V",
            };
            ui.add_enabled_ui(d.rotor == Rotor::Inner, |ui| {
                egui::ComboBox::from_id_salt("motor-magnets").width(130.0).selected_text(name(d.magnet_layout)).show_ui(ui, |ui| {
                    ui.selectable_value(&mut d.magnet_layout, MagnetLayout::Surface, name(MagnetLayout::Surface));
                    for l in [MagnetLayout::Flat, MagnetLayout::V] {
                        if ui.selectable_label(d.magnet_layout == l, name(l)).clicked() && d.magnet_layout != l {
                            d.bury(l);
                        }
                    }
                });
            }).response.on_disabled_hover_text("Buried magnets need a rotor inside the stator");
            ui.end_row();
            counts(ui, d, &COUNTS[..2]);
            if d.magnet_layout == MagnetLayout::Surface {
                numbers(ui, d, &SIZES[..12]);
            } else {
                numbers(ui, d, &SIZES[..4]);
                numbers(ui, d, &BURIED);
                if d.magnet_layout == MagnetLayout::V {
                    numbers(ui, d, &V_SHAPE);
                }
                numbers(ui, d, &SIZES[5..12]);
            }
        });
    });
    egui::CollapsingHeader::new("Winding and steel").default_open(true).show(ui, |ui| {
        egui::Grid::new("motor-winding").num_columns(2).show(ui, |ui| {
            counts(ui, d, &COUNTS[2..6]);
            numbers(ui, d, &SIZES[12..]);
            ui.label("Steel");
            egui::ComboBox::from_id_salt("motor-steel").width(130.0).selected_text(d.steel.clone()).show_ui(ui, |ui| {
                for s in steels {
                    ui.selectable_value(&mut d.steel, s.clone(), s);
                }
            });
            ui.end_row();
        });
    });
    egui::CollapsingHeader::new("Magnets and current").default_open(true).show(ui, |ui| {
        egui::Grid::new("motor-drive").num_columns(2).show(ui, |ui| {
            if d.magnet_layout == MagnetLayout::Surface {
                ui.label("Magnetised");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut d.magnetization, Magnetization::Parallel, "parallel");
                    ui.selectable_value(&mut d.magnetization, Magnetization::Radial, "radial");
                });
                ui.end_row();
            }
            numbers(ui, d, &DRIVE[..1]);
            ui.label("Best current angle");
            ui.checkbox(&mut d.best_angle, "find it").on_hover_text("Use the angle that gives the most torque at this current; matters for buried magnets");
            ui.end_row();
            numbers(ui, d, if d.best_angle { &DRIVE[2..] } else { &DRIVE[1..] });
        });
    });
    egui::CollapsingHeader::new("Heat").default_open(true).show(ui, |ui| {
        egui::Grid::new("motor-heat").num_columns(2).show(ui, |ui| {
            let mut solved = d.housing_resistance != 0.0;
            ui.label("Temperatures");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut solved, false, "given");
                if d.flux == Flux::Radial {
                    ui.selectable_value(&mut solved, true, "from losses");
                }
            });
            ui.end_row();
            if solved && d.housing_resistance == 0.0 {
                d.housing_resistance = 1.0;
            } else if !solved {
                d.housing_resistance = 0.0;
                d.cycle.clear();
            }
            numbers(ui, d, if solved { &COOLING } else { &GIVEN });
            // dragging to nothing would switch the choice above
            if solved {
                d.housing_resistance = d.housing_resistance.max(0.01);
            }
            numbers(ui, d, &HEAT);
        });
        if d.housing_resistance > 0.0 {
            cycle(ui, d);
        }
    });
    egui::CollapsingHeader::new("Accuracy").default_open(true).show(ui, |ui| {
        egui::Grid::new("motor-accuracy").num_columns(2).show(ui, |ui| {
            counts(ui, d, if d.flux == Flux::Axial { &COUNTS[6..] } else { &COUNTS[6..7] });
            ui.label("Mesh");
            ui.horizontal(|ui| {
                for (q, name) in [(Quality::Coarse, "coarse"), (Quality::Normal, "normal"), (Quality::Fine, "fine")] {
                    ui.selectable_value(&mut d.mesh_quality, q, name);
                }
            });
            ui.end_row();
        });
    });
}

/// The work cycle: one row for each stage.
fn cycle(ui: &mut egui::Ui, d: &mut MotorSpec) {
    ui.label(if d.cycle.is_empty() { "Work cycle: none, current and speed for ever" } else { "Work cycle, repeated for ever" });
    let (mut remove, speed) = (None, d.speed_rpm);
    egui::Grid::new("motor-cycle").num_columns(5).show(ui, |ui| {
        for (i, s) in d.cycle.iter_mut().enumerate() {
            ui.add(egui::DragValue::new(&mut s.seconds).speed(0.1).range(1e-4..=1e7).max_decimals(4).suffix(" s"));
            let mut by_torque = s.torque.is_some();
            let v = s.torque.or(s.current).unwrap_or(0.0);
            let slot = if by_torque { &mut s.torque } else { &mut s.current };
            ui.add(egui::DragValue::new(slot.get_or_insert(v)).speed(0.05).max_decimals(4));
            egui::ComboBox::from_id_salt(("cycle-kind", i)).width(50.0).selected_text(if by_torque { "N·m" } else { "A" }).show_ui(ui, |ui| {
                ui.selectable_value(&mut by_torque, false, "A");
                ui.selectable_value(&mut by_torque, true, "N·m");
            });
            if by_torque != s.torque.is_some() {
                (s.current, s.torque) = if by_torque { (None, Some(v)) } else { (Some(v), None) };
            }
            let mut rpm = s.speed_rpm.unwrap_or(speed);
            if ui.add(egui::DragValue::new(&mut rpm).speed(1.0).range(0.0..=1e6).suffix(" rpm")).changed() {
                s.speed_rpm = Some(rpm);
            }
            if ui.small_button("✖").clicked() {
                remove = Some(i);
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        d.cycle.remove(i);
    }
    if ui.button("＋ Add stage").clicked() {
        // work first, then a rest
        let current = if d.cycle.len().is_multiple_of(2) { d.current } else { 0.0 };
        d.cycle.push(Stage { seconds: 10.0, current: Some(current), torque: None, speed_rpm: None });
    }
}

fn counts(ui: &mut egui::Ui, d: &mut MotorSpec, rows: &[(&str, Count)]) {
    for (label, get) in rows {
        ui.label(*label);
        ui.add(egui::DragValue::new(get(d)).speed(0.1));
        ui.end_row();
    }
}
