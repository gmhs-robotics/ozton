//! Project hardware configuration and metadata.
use std::path::Path;

use egui_macroquad::egui as eg;

use crate::{project, theme, App};

impl App {
    pub(crate) fn robot_ui(&mut self, ui: &mut eg::Ui) {
        theme::section(
            ui,
            "Robot setup",
            "Survey your robot and configure its hardware.",
        );
        if self.project.is_none() {
            theme::panel(ui).show(ui, |ui| {
                ui.heading("Open a robot project");
                ui.label("Robot dimensions, drive configuration, and sensor mounts are stored with the project.");
                ui.horizontal_wrapped(|ui| {
                    if theme::primary(ui, "Open project…").clicked() { self.pick_project(); }
                    if ui.button("New project…").clicked() { self.new_project(); }
                });
            });
            return;
        }
        if self.deployment.busy() {
            ui.label("Finish the active build or transfer before editing hardware configuration.");
            return;
        }
        ui.horizontal(|ui| {
            let p = theme::Palette::from_ui(ui);
            if self.dirty {
                if theme::primary(ui, "Save project")
                    .on_hover_text("Save project settings (Ctrl+S)")
                    .clicked()
                {
                    self.save();
                }
            } else if self.description.has_changes() {
                ui.colored_label(p.yellow, "Unsaved robot description");
            } else {
                ui.colored_label(p.green, "All changes saved");
            }
        });
        if self.description.active() {
            if let Some(robot) = self.description.ui(ui) {
                if let Some(project) = &mut self.project {
                    if let Err(e) = project::apply_description(project, &robot) {
                        self.fail(e);
                    } else {
                        self.preview_geometry = Default::default();
                        self.succeed("Robot description saved");
                    }
                }
            }
            if let Some(p) = &mut self.project {
                if self.editor.cad_ui(ui, p) {
                    self.dirty = true;
                }
                ui.collapsing("Field and visualization metadata", |ui| {
                    if self.editor.metadata_ui(ui, p) {
                        self.dirty = true;
                    }
                });
            }
        } else if self.project.is_some() {
            if ui.button("Create robot.yaml").clicked() {
                if let (Some(root), Some(p)) =
                    (self.root().map(Path::to_path_buf), self.project.as_ref())
                {
                    self.description.create(&root, p.name.clone());
                }
            }
            ui.small(
                "Create a lean robot.yaml description for chassis geometry, ports, and mounts.",
            );
            if let Some(project) = &mut self.project {
                if self.editor.cad_ui(ui, project) {
                    self.dirty = true;
                }
                if self.editor.metadata_ui(ui, project) {
                    self.dirty = true;
                }
            }
        }
        if let Some(root) = self.root().map(Path::to_path_buf) {
            let sim_running = self.field.sims().any(|sim| sim.running());
            if let Some((spec, hot_push)) = self.sim_config.ui(ui, &root, sim_running) {
                for sim in self.field.sims() {
                    sim.force_refresh_routes(Some(&root));
                }
                if let (Some(cad), Some(project)) = (&spec.cad, &mut self.project) {
                    if !cad.glb_path.as_os_str().is_empty() && root.join(&cad.glb_path).is_file() {
                        project.cad = Some(ozton_analysis::project::Cad {
                            path: cad.glb_path.clone(),
                            metres_per_unit: cad.metres_per_unit,
                            translation_right_forward_up_m: cad.translation_m,
                            rotation_xyzw: cad.rotation_xyzw,
                            joints: Default::default(),
                        });
                        self.preview_geometry = Default::default();
                        self.dirty = true;
                    }
                }
                if hot_push {
                    #[cfg(unix)]
                    for sim in self.field.sims() {
                        sim.load_params(spec.physics);
                    }
                }
            }
        }
    }
}
