//! Project hardware configuration, mechanics, AprilTags, and model setup.
use std::path::Path;

use crate::{project, App, Form};

mod component_edit {
    //! Component previews become part of the model only after Apply.
    use super::{RobotSection, RobotSelection};
    use crate::{shell::Page, App};

    impl App {
        /// Restore a pending editor before an action that would overwrite or bypass its draft.
        pub(crate) fn require_finished_component(&mut self) -> bool {
            if let Some(id) = self.sim_config.modified_band() {
                self.robot_ui.selection = Some(RobotSelection::RubberBand(id.into()));
                self.robot_ui.set_section(RobotSection::Part);
            } else if self.sim_config.route_modified() {
                self.robot_ui.set_section(RobotSection::Parts);
            } else {
                return false;
            }
            self.page = Page::Robot;
            self.field.inspector_open = Some(true);
            self.fail("Apply or cancel the component edit first.");
            true
        }
    }
}
pub(crate) mod description;
pub(crate) mod editor {
    //! Project metadata independent of imported hardware.
    use ozton_analysis::project::Project;

    use crate::Form;

    /// Field layout metadata.
    pub fn metadata_ui(ui: &mut Form, p: &mut Project, can_change_game: bool) -> bool {
        let mut changed = false;
        ui.label("Game");
        if ozton_simulator::games::GAMES.len() == 1 {
            ui.weak(p.game.title());
        } else {
            ui.enabled(can_change_game, |ui| {
                ui.row(|ui| {
                    for &game in ozton_simulator::games::GAMES {
                        changed |= ui.choice(&mut p.game, game, game.title());
                    }
                })
            });
        }
        if changed {
            p.scene.set_game(p.game);
        }
        changed
    }

    pub(super) fn bounds(ui: &mut Form, bundle: &ozton_robot_model::RobotCadBundle) {
        let geometry = bundle.cad_geometry();
        let [width, depth] = geometry.size();
        ui.strong("Footprint · from CAD");
        let mm = |n: f64| format!("{:.1} mm", n * 1000.);
        ui.readout("Width", mm(width));
        ui.readout("Depth", mm(depth));
        if let Some(h) = geometry.height {
            ui.readout("Height", mm(h.metres()));
        }
        ui.collapsing("Extents from drivetrain origin", |ui| {
            for (label, v) in [
                ("Left", geometry.left),
                ("Right", geometry.right),
                ("Front", geometry.front),
                ("Rear", geometry.rear),
            ] {
                ui.readout(label, mm(v.metres()));
            }
        });
        if let Some(saved) = bundle.hardware.geometry {
            if saved != geometry {
                ui.collapsing("Previous measurements · inactive", |ui| {
                    ui.weak("CAD sets the footprint. Tracking retains its surveyed offset.");
                    for (label, v) in [
                        ("Left", saved.left),
                        ("Right", saved.right),
                        ("Front", saved.front),
                        ("Rear", saved.rear),
                    ] {
                        ui.readout(label, mm(v.metres()));
                    }
                    if let Some(h) = saved.height {
                        ui.readout("Height", mm(h.metres()));
                    }
                });
            }
        }
    }
}
pub(crate) mod focus;
mod inspection {
    use gpui::{div, Styled};
    use ozton_simulator::field::judging::{Decision, Finding};

    use crate::Form;

    pub(super) fn ui(ui: &mut Form, findings: Option<&[Finding]>, game: &str) {
        ui.section("Robot inspection", true, |ui| {
            let Some(findings) = findings else {
                ui.weak("Add a robot physics model to check starting size and motor power.");
                return;
            };
            if findings
                .iter()
                .any(|f| f.mark.as_ref().is_some_and(|m| m.sizing.is_some()))
            {
                ui.weak("Cyan shows the size limit. The finding color shows the measured robot.");
            }
            for (index, finding) in findings.iter().enumerate() {
                ui.container(
                    div()
                        .flex()
                        .flex_col()
                        .min_w_0()
                        .gap_0p5()
                        .w_full()
                        .flex_none(),
                    |ui| {
                        if matches!(finding.decision, Decision::Pass | Decision::Info) {
                            ui.finding_header(finding);
                        } else {
                            ui.inspection_link(game, finding, index);
                        }
                        ui.label(finding.message.as_str());
                    },
                );
            }
        });
    }
}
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
pub(crate) mod tree;
mod wiring;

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
            RobotSelection::RubberBand(_) => Some(("link", "Rubber Band Properties")),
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
                self.robot_ui.tree = Default::default();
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
        if self.require_finished_component() {
            return;
        }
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
            && (self.dirty || self.sim_config.has_changes() || self.description.has_changes())
        {
            let desc_override = self
                .description
                .has_changes()
                .then(|| self.description.draft().cloned())
                .flatten();
            match self
                .sim_config
                .save_bundle(&root, desc_override.as_ref(), self.project.as_ref())
            {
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
        } else if self.robot_has_unsaved_changes() {
            self.fail("Load the robot document before saving");
            return;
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
            ui.stack(|ui| {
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
                    let running = self.field.sims().any(|sim| sim.running());
                    self.dirty |= editor::metadata_ui(ui, project, !running);
                }
            }
            RobotSection::Chassis => {
                self.sim_config.cad_import_ui(ui, &root);
                if let Some(bundle) = self.sim_config.bundle() {
                    editor::bounds(ui, bundle)
                } else {
                    self.no_description_banner(ui, &root);
                }
            }
            RobotSection::Devices => {
                self.sim_config.devices_ui(
                    ui,
                    &root,
                    &mut self.robot_ui,
                    self.project.as_ref().and_then(|p| p.calibration.as_ref()),
                );
                if self.sim_config.editing_device() {
                    return;
                }
                if self.description.active() {
                    ui.section(
                        "Additional physical components",
                        self.description.editing_device(),
                        |ui| {
                            self.description.devices_ui(ui, &mut self.sim_config);
                        },
                    );
                } else {
                    self.no_description_banner(ui, &root);
                }
            }
            RobotSection::Object | RobotSection::Part => {
                if matches!(
                    self.robot_ui.selection,
                    Some(RobotSelection::RubberBand(_) | RobotSelection::Roller(_))
                ) {
                    self.robot_ui.context.controls(ui);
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
                if self.robot_ui.adding.is_some() || self.sim_config.editing_route() {
                    self.sim_config.additions_ui(ui, &mut self.robot_ui);
                } else if let Some(feature) = &self.robot_ui.tree.detail {
                    tree::properties(ui, &mut self.sim_config, feature);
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
                self.sim_config.physics_ui(ui, &root);
            }
        }
    }

    fn no_description_banner(&mut self, ui: &mut Form, root: &Path) {
        if !self.description.message().is_empty() {
            ui.stack(|ui| {
                ui.colored_label(ui.p.red, self.description.message());
                if ui.button("Reload robot model") {
                    self.description.open(root);
                }
            });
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
