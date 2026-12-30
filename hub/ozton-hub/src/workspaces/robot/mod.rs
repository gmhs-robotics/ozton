//! Project hardware configuration, mechanics, AprilTags, and model setup.
use std::path::Path;

use crate::{project, App, Form};

pub(crate) mod description;
pub(crate) mod editor;
pub(crate) mod focus;
mod inspection;
pub(crate) mod markers;
pub(crate) mod object;
mod overlays;
mod preview;
mod routing;
pub(crate) use preview::project_point;
pub(crate) mod sim_config;
pub(crate) use sim_config::ImportCommand;
pub(crate) mod state;
pub(crate) mod strings;
mod tag;

pub(crate) use state::{Addition, PickedCadPart, RobotInteraction, RobotSection, RobotSelection};

impl App {
    pub(crate) fn robot_property_tab(&self) -> Option<(&'static str, &'static str)> {
        match self.robot_ui.selection.as_ref()? {
            RobotSelection::Multiple(_) => Some(("layers", "Selection")),
            RobotSelection::Roller(_) => Some(("link", "Roller")),
            RobotSelection::CadPart(part) => Some(match part.kind(self.sim_config.bundle()) {
                "Wheel" => ("circle", "Wheel Properties"),
                "Motor" => ("tune", "Motor Properties"),
                "Sensor" => ("tune", "Sensor Properties"),
                "Radio" => ("tune", "Radio Properties"),
                "Sprocket" => ("tune", "Sprocket Properties"),
                "Polycarbonate" => ("layers", "Polycarbonate Properties"),
                "Clear sheet" => ("layers", "Sheet Properties"),
                _ => ("tune", "Part Properties"),
            }),
            RobotSelection::RubberBand(_) | RobotSelection::RubberBandNet(_) => {
                Some(("link", "Rubber Band Properties"))
            }
            RobotSelection::CadComponent(_) => Some(("tune", "Device Properties")),
            RobotSelection::Polycarbonate(_) => Some(("layers", "Polycarbonate Properties")),
            RobotSelection::ContactMaterial(_) => Some(("layers", "Contact Properties")),
            RobotSelection::AprilTag(_) => None,
        }
    }

    pub(crate) fn selected_cad_occurrences(&self) -> Vec<&[String]> {
        if let Some(drawing) = &self.robot_ui.drawing {
            return drawing.occurrences();
        }
        self.robot_ui
            .selected()
            .iter()
            .filter_map(|selection| match selection {
                RobotSelection::CadPart(part) => {
                    let scope = self
                        .sim_config
                        .bundle()
                        .filter(|bundle| part.kind(Some(bundle)) == "Wheel")
                        .and_then(|bundle| object::wheel_at(bundle, &part.occurrence))
                        .and_then(object::wheel_scope);
                    Some(scope.unwrap_or(&part.occurrence))
                }
                RobotSelection::CadComponent(id) => {
                    let c = &self.sim_config.bundle()?.constraints;
                    c.motors
                        .iter()
                        .find(|m| m.id == *id)
                        .map(|m| m.occurrence.as_slice())
                        .or_else(|| {
                            c.sensors
                                .iter()
                                .find(|s| s.id == *id)
                                .map(|s| s.occurrence.as_slice())
                        })
                }
                RobotSelection::ContactMaterial(path) => Some(path.as_slice()),
                RobotSelection::Polycarbonate(id) => self
                    .sim_config
                    .bundle()?
                    .overrides
                    .components
                    .polycarbonates
                    .get(id)
                    .map(|p| p.occurrence.as_slice()),
                _ => None,
            })
            .collect()
    }
    pub(crate) fn poll_robot_sim_config(&mut self) {
        if self.page != crate::shell::Page::Robot || self.robot_ui.section != RobotSection::Pose {
            self.sim_config.discard_motion();
        }
        if let Some(root) = self.root().map(Path::to_path_buf) {
            if self.sim_config.poll(&root, &mut self.feedback).is_some() {
                self.robot_ui.clear_selection();
                self.robot_ui.clear_modes();
                self.refresh_robot_sim(&root, true);
            }
        }
    }

    pub(crate) fn robot_has_unsaved_changes(&self) -> bool {
        self.dirty || self.description.has_changes() || self.sim_config.has_changes()
    }

    pub(crate) fn save_robot_changes(&mut self) {
        if self.sim_config.previewing_joint() {
            self.fail("Keep or discard the joint preview before saving.");
            return;
        }
        let Some(root) = self.root().map(Path::to_path_buf) else {
            return;
        };
        if self.deployment.busy()
            || self.sim_config.importing()
            || self.description.editing_device()
        {
            return;
        }
        let sim_running = self.field.sims().any(|sim| sim.running());
        let mut restart = false;
        let mut saved_any = false;

        if self.sim_config.bundle().is_some()
            && (self.sim_config.has_changes() || self.description.has_changes())
        {
            let desc_override = self
                .description
                .has_changes()
                .then(|| self.description.draft().cloned())
                .flatten();
            match self.sim_config.save_bundle(&root, desc_override.as_ref()) {
                Ok(Some(structure_changed)) => {
                    self.description.open(&root);
                    restart = structure_changed && sim_running;
                    self.refresh_robot_sim(&root, restart);
                    saved_any = true;
                }
                Ok(None) => {}
                Err(error) => {
                    self.fail(error);
                    return;
                }
            }
        } else if self.description.has_changes() {
            match self.description.save_draft() {
                Ok(robot) => {
                    if let Some(project) = &mut self.project {
                        if let Err(error) = project::apply_description(project, &robot) {
                            self.fail(error);
                            return;
                        }
                    }
                    self.preview_geometry = Default::default();
                    self.sim_config.reload(&root);
                    saved_any = true;
                }
                Err(error) => {
                    self.fail(error);
                    return;
                }
            }
        }

        if self.dirty {
            if !self.save() {
                return;
            }
            saved_any = true;
        }

        if saved_any {
            self.succeed(if restart {
                "Saved. Restart running simulations to load the new model."
            } else if sim_running {
                "Saved. Send live tuning or restart to update simulations."
            } else {
                "Project saved"
            });
        }
    }

    pub(crate) fn reload_robot_changes(&mut self) {
        let Some(root) = self.root().map(Path::to_path_buf) else {
            return;
        };
        if let Some(path) = &self.manifest {
            match project::load(path) {
                Ok(project) => {
                    self.behaviors.set_game(project.game);
                    self.deployment
                        .apply_project_settings(&project.firmware, &self.prefs);
                    self.project = Some(project);
                    self.dirty = false;
                }
                Err(error) => {
                    self.fail(error);
                    return;
                }
            }
        }
        self.description.reload();
        self.sim_config.reload(&root);
        self.robot_ui.clear_modes();
        self.robot_ui.clear_selection();
        self.preview_geometry = Default::default();
        self.succeed("Reloaded robot configuration");
    }

    pub(crate) fn robot_ui(&mut self, ui: &mut Form) {
        let Some(root) = self.root().map(Path::to_path_buf) else {
            return;
        };
        if self.deployment.busy() {
            ui.panel(|ui| {
                ui.weak("Finish the active build or transfer before editing robot configuration.");
            });
            return;
        }

        match self.robot_ui.section {
            RobotSection::Project => {
                if let Some(project) = &mut self.project {
                    ui.label("Project name");
                    self.dirty |= ui.text(&mut project.name, "Project name");
                    self.description.identity_ui(ui);
                    ui.separator();
                    let running = self.field.sims().any(|sim| sim.running());
                    self.dirty |= editor::metadata_ui(ui, project, !running);
                    self.dirty |= editor::cad_ui(ui, project);
                }
            }
            RobotSection::Chassis => {
                self.sim_config.cad_import_ui(ui, &root);
                if let Some(bundle) = self.sim_config.bundle() {
                    editor::bounds(ui, bundle)
                } else if self.description.active() {
                    self.description.geometry_ui(ui);
                } else {
                    self.no_description_banner(ui, &root);
                }
            }
            RobotSection::Drivetrain => {
                self.sim_config.origins_ui(ui, &root);
            }
            RobotSection::Devices => {
                self.sim_config.devices_ui(ui, &root, &mut self.robot_ui);
                if self.description.active() {
                    let title = if self.description.is_cad() {
                        "Additional devices"
                    } else {
                        "Smart Port Devices"
                    };
                    let open = !self.description.is_cad() || self.description.editing_device();
                    ui.card_section(title, open, |ui| {
                        self.description.devices_ui(ui, &mut self.sim_config);
                    });
                } else {
                    self.no_description_banner(ui, &root);
                }
            }
            RobotSection::Object | RobotSection::Part => {
                if matches!(
                    self.robot_ui.selection,
                    Some(
                        RobotSelection::RubberBand(_)
                            | RobotSelection::RubberBandNet(_)
                            | RobotSelection::Roller(_)
                    )
                ) {
                    self.robot_ui.context.controls(ui);
                }
                if matches!(
                    self.robot_ui.selection,
                    Some(RobotSelection::RubberBand(_) | RobotSelection::RubberBandNet(_))
                ) && ui.button("Back to attachments")
                {
                    self.robot_ui.inventory = false;
                    self.robot_ui.set_section(RobotSection::Parts);
                    return;
                }
                self.sim_config.object_ui(ui, &mut self.robot_ui)
            }
            RobotSection::AprilTags => {
                if self.description.active() {
                    self.description.tracking_ui(ui);
                }
                let companion_status = self.field.companion_sync_status();
                let bundle = self.sim_config.bundle();
                if let Some(project) = &mut self.project {
                    self.dirty |=
                        tag::ui(ui, project, bundle, &mut self.robot_ui, companion_status);
                }
            }
            RobotSection::Parts => {
                let browsing = self.robot_ui.adding.is_none() && !self.sim_config.editing_route();
                if browsing {
                    ui.segmented(|ui| {
                        ui.seg(&mut self.robot_ui.inventory, false, "Attachments");
                        ui.seg(&mut self.robot_ui.inventory, true, "Inventory");
                    });
                }
                if !browsing || !self.robot_ui.inventory {
                    self.sim_config.additions_ui(ui, &mut self.robot_ui);
                } else if self.sim_config.parts_ui(
                    ui,
                    self.preview_geometry.robot(),
                    &mut self.prefs.part_prices_usd_cents,
                ) {
                    self.persist_preferences();
                }
            }
            RobotSection::Pose => self.sim_config.pose_ui(ui),
            RobotSection::Inspection => {
                let game = self.project.as_ref().map(|project| project.game);
                let findings = game.and_then(|game| self.sim_config.robot_inspection(&root, game));
                inspection::ui(ui, findings, game.map(|g| g.id()).unwrap_or_default());
            }
            RobotSection::Model => {
                if let Some(spec) = self.sim_config.preview_spec() {
                    let mut show = !self.robot_ui.hide_colliders;
                    ui.toggle(&mut show, "Show collision shapes");
                    self.robot_ui.hide_colliders = !show;
                    if show {
                        let selected = &mut self.robot_ui.collider_body;
                        let name = spec
                            .bodies
                            .iter()
                            .find(|b| selected.as_ref() == Some(&b.id))
                            .map_or_else(
                                || "All bodies".to_string(),
                                |b| sim_config::compact_cad_label(&b.name),
                            );
                        ui.menu(name, |ui| {
                            if ui.button("All bodies") {
                                *selected = None;
                            }
                            for (i, b) in spec.bodies.iter().enumerate() {
                                let label = sim_config::compact_cad_label(&b.name);
                                if ui.button(format!("{} · {label}", i + 1)) {
                                    *selected = Some(b.id.clone());
                                }
                            }
                        });
                    }
                }
                let sim_running = self.field.sims().any(|sim| sim.running());
                self.sim_config.physics_ui(ui, &root, sim_running);
            }
        }
    }

    fn no_description_banner(&mut self, ui: &mut Form, root: &Path) {
        if let Some(project) = &self.project {
            ui.panel(|ui| {
                if !self.description.message().is_empty() {
                    ui.colored_label(ui.p.red, self.description.message());
                    if ui.button("Reload robot model") {
                        self.description.open(root);
                    }
                    return;
                }
                ui.weak("Create robot.yaml to describe a robot without CAD.");
                if ui.primary("Create robot.yaml") {
                    self.description.create(root, project.name.clone());
                }
            });
        }
    }

    pub(crate) fn apply_running_simulation_physics(&mut self) {
        let Some(params) = self.sim_config.live_tuning() else {
            return;
        };
        let mut total = 0;
        let mut queued = 0;
        for sim in self.field.sims().filter(|s| s.running()) {
            total += 1;
            queued += usize::from(sim.queue_tuning(params));
        }
        let message = format!("Live tuning queued for {queued} of {total} simulations");
        if queued == total && total > 0 {
            self.succeed(message);
        } else {
            self.fail(message);
        }
    }

    fn refresh_robot_sim(&mut self, root: &Path, restart: bool) {
        if !self.description.has_changes() {
            self.description.open(root);
        }
        if let Some(project) = &mut self.project {
            if let Err(error) = ozton_robot_model::load_project_description(root)
                .map_err(ozton_analysis::AnalysisError::from)
                .and_then(|robot| project::apply_description(project, &robot))
            {
                self.fail(error);
            }
        }
        for sim in self.field.sims() {
            sim.force_refresh_routes(Some(root));
            sim.model_restart_pending |= restart && sim.running();
        }
    }
}
