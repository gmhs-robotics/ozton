//! Project hardware configuration and metadata.
use std::path::Path;

use eframe::egui as eg;
use ozton_sim_core::SimRobotSpec;

use crate::{project, theme, App};

mod preview;
mod tag;

impl App {
    pub(crate) fn poll_robot_sim_config(&mut self) {
        if let Some(root) = self.root().map(Path::to_path_buf) {
            if let Some(spec) = self.sim_config.poll(&root) {
                let sim_running = self.field.sims().any(|sim| sim.running());
                self.refresh_robot_sim(&root, spec, sim_running);
            }
        }
    }

    pub(crate) fn robot_ui(&mut self, ui: &mut eg::Ui) {
        let Some(root) = self.root().map(Path::to_path_buf) else {
            return;
        };
        theme::section(
            ui,
            "Robot setup",
            "Configure the chassis, devices, and model.",
        );
        if self.deployment.busy() {
            ui.label("Finish the active build or transfer before editing hardware configuration.");
            return;
        }

        ui.add_enabled_ui(!self.description.editing_device(), |ui| {
            theme::tabs(
                ui,
                &mut self.editor.section,
                &["Hardware", "Model & field", "AprilTag", "Simulation"],
            );
        });
        match self.editor.section {
            0 => self.robot_hardware_ui(ui, &root),
            1 => {
                let (spec, _) = self.sim_config.robot_spec(&root);
                let sim_cad = spec
                    .and_then(|spec| spec.cad.as_ref())
                    .map(|cad| cad.glb_path.as_path())
                    .filter(|path| root.join(path).is_file());
                if let Some(project) = &mut self.project {
                    self.dirty |= self.editor.cad_ui(ui, project, &root, sim_cad);
                    ui.separator();
                    eg::CollapsingHeader::new("Field settings").show(ui, |ui| {
                        self.dirty |= self.editor.metadata_ui(ui, project);
                    });
                }
                self.robot_settings_save(ui);
            }
            2 => {
                if let Some(project) = &mut self.project {
                    self.dirty |= tag::ui(ui, &mut project.robot_tag);
                }
                self.robot_settings_save(ui);
            }
            _ => {
                let sim_running = self.field.sims().any(|sim| sim.running());
                if let Some((spec, hot_push)) = self.sim_config.ui(ui, &root, sim_running) {
                    self.refresh_robot_sim(&root, spec, hot_push);
                }
            }
        }
    }

    fn robot_settings_save(&mut self, ui: &mut eg::Ui) {
        if ui
            .add_enabled(self.dirty, eg::Button::new("Save project settings"))
            .clicked()
        {
            self.save();
        }
    }

    fn robot_hardware_ui(&mut self, ui: &mut eg::Ui, root: &Path) {
        if self.description.active() {
            if let Some(robot) = self.description.ui(ui) {
                if let Some(project) = &mut self.project {
                    if let Err(error) = project::apply_description(project, &robot) {
                        self.fail(error);
                    } else {
                        self.preview_geometry = Default::default();
                        self.sim_config.reload(root);
                        self.succeed("Robot description saved");
                    }
                }
            }
        } else if let Some(project) = &self.project {
            ui.label("Create robot.yaml to configure smart ports and mount positions.");
            if theme::primary(ui, "Create robot.yaml").clicked() {
                self.description.create(root, project.name.clone());
            }
        }
    }

    fn refresh_robot_sim(&mut self, root: &Path, spec: SimRobotSpec, hot_push: bool) {
        for sim in self.field.sims() {
            sim.force_refresh_routes(Some(root));
            #[cfg(unix)]
            if hot_push {
                sim.load_params(spec.physics);
            }
        }
    }
}
