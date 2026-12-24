//! The "Lattice inside" part of the topology form.

use super::theme::Pal;
use eframe::egui::{self, RichText};
use serde_json::{Value, json};

#[derive(Clone, Debug)]
pub struct LatticeUi {
    pub on: bool,
    pub cell: f64,
    pub skin: f64,
    pub wall: f64,
    /// Densest lattice, share.
    pub max: f64,
    pub graded: bool,
    /// Weight as a share of the solid part (None: the middle of what is possible).
    pub weight: Option<f64>,
    pub openings: Vec<String>,
    pub hole: f64,
}

impl Default for LatticeUi {
    fn default() -> Self {
        let d = crate::lattice::Spec::default();
        LatticeUi { on: false, cell: d.cell, skin: d.skin, wall: d.min_wall, max: d.max_density, graded: d.graded, weight: None, openings: vec![], hole: 5.0 }
    }
}

impl LatticeUi {
    /// `len`: scale and suffix of the shown lengths.
    pub fn ui(&mut self, ui: &mut egui::Ui, p: &Pal, selected: &[String], len: (f64, &str)) {
        ui.checkbox(&mut self.on, RichText::new("Lattice inside").strong()).on_hover_text("For printed parts that must keep their outer shape: a solid skin with a gyroid lattice inside, denser where the load is high.");
        if !self.on {
            return;
        }
        ui.label(RichText::new("The outside stays as drawn. The part must be thick: at least two cells between the skins.").small().color(p.weak));
        let mm = |ui: &mut egui::Ui, name: &str, v: &mut f64, hint: &str| {
            ui.horizontal(|ui| {
                ui.label(name).on_hover_text(hint);
                let mut x = *v * len.0;
                if ui.add(egui::DragValue::new(&mut x).speed(0.05 * len.0).range(1e-3 * len.0..=1e4 * len.0).suffix(len.1)).changed() {
                    *v = x / len.0;
                }
            });
        };
        mm(ui, "Cell size", &mut self.cell, "One repeat of the lattice. Larger cells can be lighter and make smaller files.");
        mm(ui, "Skin", &mut self.skin, "Thickness of the solid skin");
        mm(ui, "Thinnest wall", &mut self.wall, "Thinnest lattice wall your printer makes well, for example two nozzle widths");
        ui.horizontal(|ui| {
            ui.label("Densest lattice");
            ui.add(egui::Slider::new(&mut self.max, 0.2..=0.8).custom_formatter(|v, _| format!("{:.0}%", v * 100.0)));
        });
        ui.checkbox(&mut self.graded, "Denser where the load is high");
        ui.horizontal(|ui| {
            if ui.add_enabled(!selected.is_empty(), egui::Button::new("Drill openings in selected faces")).on_hover_text("One hole in each face selected in the view, to let powder out. Openings are not part of the strength check.").clicked() {
                self.openings = selected.to_vec();
            }
            if !self.openings.is_empty() && ui.small_button("Clear").clicked() {
                self.openings.clear();
            }
        });
        if !self.openings.is_empty() {
            ui.label(RichText::new(self.openings.join(", ")).small().color(p.weak));
            mm(ui, "Hole diameter", &mut self.hole, "Diameter of the openings");
        }
        if let Err(e) = self.spec().range() {
            ui.label(RichText::new(format!("{e:#}")).small().color(p.warn));
        }
    }

    /// Weight in place of the share of material to keep.
    pub fn weight_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let mut own = self.weight.is_some();
            if ui.checkbox(&mut own, "Weight").on_hover_text("Share of the solid part's weight. Off: the middle between the lightest and the densest lattice.").changed() {
                self.weight = own.then_some(0.6);
            }
            if let Some(w) = &mut self.weight {
                ui.add(egui::Slider::new(w, 0.1..=0.95).custom_formatter(|v, _| format!("{:.0}%", v * 100.0)));
                ui.label("of the solid part");
            }
        });
    }

    fn spec(&self) -> crate::lattice::Spec {
        crate::lattice::Spec { cell: self.cell, skin: self.skin, min_wall: self.wall, max_density: self.max, graded: self.graded, openings: None }
    }

    pub fn json(&self) -> Value {
        let mut v = json!({"cell_mm": self.cell, "skin_mm": self.skin, "min_wall_mm": self.wall, "max_density": self.max, "graded": self.graded});
        if !self.openings.is_empty() {
            v["openings"] = json!({"faces": self.openings, "diameter_mm": self.hole});
        }
        v
    }
}
