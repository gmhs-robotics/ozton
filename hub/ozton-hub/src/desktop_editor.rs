//! Field and CAD visual metadata editor. Hardware description lives in `robot.yaml`.
use std::path::Path;

use eframe::egui as eg;
use ozton_analysis::project::{Cad, Project};
use ozton_sim_core::CadModelSpec;

use crate::theme;

mod import;
mod joints;

#[derive(Default)]
pub struct Editor {
    pub section: usize,
    import_error: Option<String>,
    joints: joints::Editor,
}

fn metres(ui: &mut eg::Ui, label: &str, value: &mut f32) -> bool {
    let mut mm = *value * 1000.0;
    let changed = ui
        .horizontal(|ui| {
            ui.label(label);
            ui.add(
                eg::DragValue::new(&mut mm)
                    .speed(0.5)
                    .suffix(" mm")
                    .fixed_decimals(2),
            )
            .changed()
        })
        .inner;
    if changed {
        *value = mm / 1000.0;
    }
    changed
}

impl Editor {
    /// Field layout and CAD preview metadata (independent of `robot.yaml` hardware).
    pub fn metadata_ui(&mut self, ui: &mut eg::Ui, p: &mut Project) -> bool {
        let mut changed = metres(ui, "Field width", &mut p.scene.width_m);
        changed |= metres(ui, "Field length", &mut p.scene.length_m);
        changed |= ui
            .checkbox(
                &mut p.scene.override_goals,
                "Override goals and field fixtures",
            )
            .changed();
        changed |= ui
            .checkbox(
                &mut p.scene.initial_objects,
                "Show starting scoring objects",
            )
            .changed();
        changed |= ui
            .add(
                eg::DragValue::new(&mut p.scene.range_max_age_s)
                    .speed(0.01)
                    .prefix("Maximum range age ")
                    .suffix(" s"),
            )
            .changed();
        changed
    }

    /// Robot GLB model selector and placement offset relative to the tracking origin.
    pub fn cad_ui(
        &mut self,
        ui: &mut eg::Ui,
        p: &mut Project,
        root: &Path,
        sim_cad: Option<&CadModelSpec>,
    ) -> bool {
        let mut changed = false;
        ui.heading("Robot model");
        ui.horizontal_wrapped(|ui| {
            if theme::primary(
                ui,
                if p.cad.is_some() {
                    "Replace GLB…"
                } else {
                    "Import GLB…"
                },
            )
            .clicked()
            {
                if let Some(path) = rfd::FileDialog::new()
                    .add_filter("glTF binary", &["glb"])
                    .pick_file()
                {
                    self.import_error = None;
                    match import::import_glb(root, &path, p) {
                        Ok(cad) => {
                            p.cad = Some(cad);
                            changed = true;
                        }
                        Err(error) => {
                            self.import_error = Some(format!("Could not import GLB. {error}"))
                        }
                    }
                }
            }
            if p.cad.is_some()
                && ui
                    .button("Clear selection")
                    .on_hover_text("Keep the file and use the simulation CAD or chassis box")
                    .clicked()
            {
                p.cad = None;
                self.import_error = None;
                changed = true;
            }
        });
        let alternate_model = sim_cad.filter(|sim| {
            !p.cad
                .as_ref()
                .is_some_and(|visual| crate::desktop_geometry::matches_sim_model(root, visual, sim))
        });
        if let Some(sim) = alternate_model {
            if ui.button("Use simulation model for replay").clicked() {
                p.cad = Some(Cad {
                    path: sim.glb_path.clone(),
                    metres_per_unit: sim.metres_per_unit,
                    translation_right_forward_up_m: sim.translation_m,
                    rotation_xyzw: sim.rotation_xyzw,
                    joints: Default::default(),
                });
                self.import_error = None;
                changed = true;
            }
        }
        if let Some(error) = &self.import_error {
            ui.colored_label(theme::Palette::from_ui(ui).red, error);
        }
        if let Some(cad) = &mut p.cad {
            ui.label(
                eg::RichText::new(cad.path.display().to_string())
                    .small()
                    .monospace(),
            );
            let uses_sim = sim_cad
                .is_some_and(|sim| crate::desktop_geometry::matches_sim_model(root, cad, sim));
            if !uses_sim {
                ui.collapsing("Model alignment", |ui| {
                    changed |= ui
                        .add(
                            eg::DragValue::new(&mut cad.metres_per_unit)
                                .speed(0.001)
                                .prefix("Metres per model unit "),
                        )
                        .changed();
                    for (i, name) in ["Right", "Forward", "Up"].iter().enumerate() {
                        changed |= ui
                            .add(
                                eg::DragValue::new(&mut cad.translation_right_forward_up_m[i])
                                    .speed(0.001)
                                    .prefix(format!("{name} "))
                                    .suffix(" m"),
                            )
                            .changed();
                    }
                    for (i, name) in ["Qx", "Qy", "Qz", "Qw"].iter().enumerate() {
                        changed |= ui
                            .add(
                                eg::DragValue::new(&mut cad.rotation_xyzw[i])
                                    .speed(0.01)
                                    .prefix(format!("{name} ")),
                            )
                            .changed();
                    }
                });
            }
            changed |= self.joints.ui(ui, root, cad);
            if let Err(error) = cad.validate() {
                ui.colored_label(theme::Palette::from_ui(ui).red, error);
            }
        } else if let Some(sim) = sim_cad {
            ui.label(format!(
                "Using simulation model · {}",
                sim.glb_path.display()
            ));
        } else {
            ui.label("Using the configured chassis box.");
        }
        changed
    }
}
