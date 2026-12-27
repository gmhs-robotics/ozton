//! Onshape import, robot model configuration, and live physics parameters.

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_robot::Robot;
use ozton_sim_core::{
    components::mechanical::rubber_band::{RubberBand, RubberBandModel, RubberBandSpec},
    field::judging::Finding,
    games::ProjectGame,
    CadConnector, RobotCadBundle, SimRobotSpec,
};
use ozton_sim_onshape::{ImportReport, PreparedImport};

use crate::{
    workspaces::robot::{RobotInteraction, RobotSelection},
    Form,
};

mod assignments;
mod band_pattern;
mod cables;
mod device_bindings;
mod imports;
pub(crate) use imports::ImportCommand;
mod materials;
mod origins;
mod physics_ui;
mod polycarbonate;
mod rubber_bands;

#[derive(Default)]
pub struct SimConfigPanel {
    loaded_root: Option<PathBuf>,
    revision: u64,
    bundle: Option<RobotCadBundle>,
    spec: Option<SimRobotSpec>,
    inspection: Option<(ProjectGame, Vec<Finding>)>,
    compile_error: Option<String>,
    saved_bundle: Option<RobotCadBundle>,
    onshape_url: String,
    import_rx: Option<mpsc::Receiver<Result<PreparedImport, crate::HubError>>>,
    last_report: Option<ImportReport>,
    status_msg: Option<(bool, String)>,
    dirty: bool,
    band_editor: rubber_bands::Editor,
    band_pattern_editor: band_pattern::Editor,
    cable_editor: cables::Editor,
}

impl SimConfigPanel {
    pub fn has_changes(&self) -> bool {
        self.dirty
    }

    pub fn bundle(&self) -> Option<&RobotCadBundle> {
        self.bundle.as_ref()
    }

    pub fn importing(&self) -> bool {
        self.import_rx.is_some()
    }

    pub fn unwired_component_count(&self) -> usize {
        let Some(bundle) = &self.bundle else {
            return 0;
        };
        bundle
            .constraints
            .motors
            .iter()
            .map(|m| m.id.as_str())
            .chain(bundle.constraints.sensors.iter().map(|s| s.id.as_str()))
            .filter(|id| {
                bundle
                    .hardware
                    .components
                    .get(*id)
                    .and_then(|c| c.smart_port)
                    .is_none()
            })
            .count()
    }

    pub fn ensure_loaded(&mut self, root: &Path) {
        if self.loaded_root.as_deref() == Some(root) {
            return;
        }
        self.reload(root);
    }

    pub(crate) fn for_project(&self, root: &Path) -> Result<Self, crate::HubError> {
        let mut panel = Self {
            revision: self.revision + 1,
            loaded_root: Some(root.to_owned()),
            ..Self::default()
        };
        let directory = RobotCadBundle::bundle_dir_for_project(root);
        match directory.symlink_metadata() {
            Ok(_) => {
                let bundle = RobotCadBundle::load_from_dir(&directory, Some(root))?;
                panel.set_bundle(bundle);
                if let Some(error) = &panel.compile_error {
                    return Err(error.clone().into());
                }
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                let path = root.join(crate::project::EMPTY_CAD_PATH);
                let cad = gltf::Gltf::open(&path).map_err(|error| {
                    format!(
                        "Project CAD is required. Add cad/robot.ozcad or a template empty scene at {} ({error})",
                        path.display()
                    )
                })?;
                if cad
                    .default_scene()
                    .is_none_or(|scene| scene.nodes().next().is_some())
                {
                    return Err(
                        format!("{} must contain an empty default scene", path.display()).into(),
                    );
                }
            }
            Err(error) => return Err(error.into()),
        }
        Ok(panel)
    }

    pub fn robot_spec(&mut self, root: &Path) -> (Option<&SimRobotSpec>, u64) {
        self.ensure_loaded(root);
        (self.spec.as_ref(), self.revision)
    }

    pub fn robot_inspection(&mut self, root: &Path, game: ProjectGame) -> Option<&[Finding]> {
        self.ensure_loaded(root);
        let spec = self.spec.as_ref()?;
        if self
            .inspection
            .as_ref()
            .is_none_or(|(cached, _)| *cached != game)
        {
            self.inspection = Some((game, game.inspect_robot(spec)));
        }
        self.inspection
            .as_ref()
            .map(|(_, findings)| findings.as_slice())
    }

    pub fn reload(&mut self, root: &Path) {
        if self.import_rx.take().is_some() {
            self.status_msg = Some((
                false,
                "Onshape import canceled because project configuration reloaded".into(),
            ));
        }
        self.revision += 1;
        self.inspection = None;
        self.dirty = false;
        self.band_editor = rubber_bands::Editor::default();
        self.band_pattern_editor = band_pattern::Editor::default();
        self.cable_editor = cables::Editor::default();
        self.loaded_root = Some(root.to_path_buf());
        let directory = RobotCadBundle::bundle_dir_for_project(root);
        match RobotCadBundle::load_from_dir(&directory, Some(root)) {
            Ok(bundle) => self.set_bundle(bundle),
            Err(_) => {
                self.saved_bundle = None;
                self.bundle = None;
                self.spec = None;
                self.compile_error = None;
            }
        }
    }

    fn set_bundle(&mut self, bundle: RobotCadBundle) {
        if self.onshape_url.trim().is_empty() {
            self.onshape_url.clone_from(&bundle.manifest.onshape.url);
        }
        self.recompile(&bundle);
        self.saved_bundle = Some(bundle.clone());
        self.bundle = Some(bundle);
        self.status_msg = None;
    }

    fn recompile(&mut self, bundle: &RobotCadBundle) {
        self.inspection = None;
        match bundle.compile() {
            Ok(spec) => {
                self.spec = Some(spec);
                self.compile_error = None;
            }
            Err(error) => {
                self.spec = None;
                self.compile_error = Some(error.to_string());
            }
        }
    }

    /// Create and connect a rubber band between two CAD mate connectors clicked in the 3D viewport.
    pub fn connect_rubber_band(
        &mut self,
        anchor_a: &str,
        anchor_b: &str,
    ) -> Result<String, crate::HubError> {
        let Some(bundle) = &mut self.bundle else {
            return Err("No CAD bundle loaded.".into());
        };
        let Some(a) = bundle
            .constraints
            .connectors
            .iter()
            .find(|c| c.id == anchor_a)
            .cloned()
        else {
            return Err("First mate connector not found.".into());
        };
        let Some(b) = bundle
            .constraints
            .connectors
            .iter()
            .find(|c| c.id == anchor_b)
            .cloned()
        else {
            return Err("Second mate connector not found.".into());
        };
        if a.body_id == b.body_id {
            return Err("Pick a connector on a different rigid body.".into());
        }
        let pos_a = connector_drivetrain_pos(bundle, &a);
        let pos_b = connector_drivetrain_pos(bundle, &b);
        let dist_m = ((pos_a[0] - pos_b[0]).powi(2)
            + (pos_a[1] - pos_b[1]).powi(2)
            + (pos_a[2] - pos_b[2]).powi(2))
        .sqrt()
        .max(0.005);
        let bands = &mut bundle.overrides.components.rubber_bands;
        let id = rubber_bands::next_id(bands);
        let spec = RubberBandSpec::default_for_spacing(RubberBandModel::OfficeDepot64Crepe, dist_m);
        let band = RubberBand::from_spec([a.id, b.id], spec);
        bands.insert(id.clone(), band);
        self.dirty = true;
        let snapshot = bundle.clone();
        self.band_editor.select_band(&id, &snapshot);
        self.recompile(&snapshot);
        Ok(id)
    }

    pub fn select_rubber_band(&mut self, id: &str) {
        if let Some(bundle) = &self.bundle {
            self.band_editor.select_band(id, bundle);
        }
    }

    pub fn poll(
        &mut self,
        root: &Path,
        feedback: &mut crate::app::feedback::Feedback,
    ) -> Option<Option<SimRobotSpec>> {
        if self.loaded_root.as_deref() != Some(root) {
            self.import_rx = None;
            return None;
        }
        let result = self.import_rx.as_ref()?.try_recv();
        let prepared = match result {
            Err(mpsc::TryRecvError::Empty) => return None,
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("Onshape CAD import stopped unexpectedly".into())
            }
            Ok(prepared) => prepared,
        };
        self.import_rx = None;
        match prepared.and_then(|import| import.save().map_err(Into::into)) {
            Ok(result) => {
                self.revision += 1;
                self.dirty = false;
                self.band_editor = rubber_bands::Editor::default();
                self.band_pattern_editor = band_pattern::Editor::default();
                self.cable_editor = cables::Editor::default();
                for warning in &result.report.warnings {
                    crate::app::journal::event("WARN", "cad_import", warning);
                }
                let message = format!(
                    "Saved Onshape bundle to {}",
                    result.bundle.bundle_dir.display()
                );
                crate::app::journal::event("INFO", "cad_import", &message);
                self.onshape_url
                    .clone_from(&result.bundle.manifest.onshape.url);
                self.recompile(&result.bundle);
                self.saved_bundle = Some(result.bundle.clone());
                self.bundle = Some(result.bundle);
                self.last_report = Some(result.report);
                feedback.success(message.clone());
                self.status_msg = Some((true, message));
                Some(self.spec.clone())
            }
            Err(error) => {
                let message = format!("Onshape import failed. {error}");
                crate::app::journal::event("ERROR", "cad_import", &message);
                feedback.error(message.clone());
                self.status_msg = Some((false, message));
                None
            }
        }
    }

    /// Chassis & Drivetrain Origin section (CAD projects).
    pub fn origins_ui(&mut self, ui: &mut Form, root: &Path) {
        self.ensure_loaded(root);
        let p = ui.p;
        if let Some(bundle) = &mut self.bundle {
            if origins::show(ui, bundle, p) {
                self.dirty = true;
                let snapshot = bundle.clone();
                self.recompile(&snapshot);
            }
        }
    }

    pub fn modifications_ui(
        &mut self,
        ui: &mut Form,
        root: &Path,
        interaction: &mut RobotInteraction,
    ) {
        self.ensure_loaded(root);
        let p = ui.p;
        let Some(bundle) = &mut self.bundle else {
            return;
        };

        let mut edited = false;
        let selection = interaction.selection.clone();
        match selection {
            Some(RobotSelection::CadPart(part)) => {
                ui.heading(if part.label.trim().is_empty() {
                    "CAD part"
                } else {
                    &part.label
                });
                if let Some(id) = cad_device_for_occurrence(bundle, &part.occurrence) {
                    edited |= device_bindings::show_port(ui, bundle, &id);
                }
                edited |= materials::show_part(ui, bundle, &part);
            }
            Some(RobotSelection::CadComponent(id)) => {
                let name = bundle
                    .constraints
                    .motors
                    .iter()
                    .find(|motor| motor.id == id)
                    .map(|motor| motor.name.as_str())
                    .or_else(|| {
                        bundle
                            .constraints
                            .sensors
                            .iter()
                            .find(|sensor| sensor.id == id)
                            .map(|sensor| sensor.name.as_str())
                    });
                if let Some(name) = name {
                    ui.heading(compact_cad_label(name));
                    edited |= device_bindings::show_port(ui, bundle, &id);
                }
            }
            Some(RobotSelection::ContactMaterial(occurrence)) => {
                edited |= materials::show_contact(ui, bundle, &occurrence);
            }
            Some(RobotSelection::Polycarbonate(id)) => {
                edited |= materials::show_saved(ui, bundle, &id);
            }
            _ => {}
        }
        if matches!(interaction.selection, Some(RobotSelection::Polycarbonate(ref id))
            if !bundle.overrides.components.polycarbonates.contains_key(id))
        {
            interaction.selection = None;
        }

        ui.row(|ui| {
            device_bindings::select_device(ui, bundle, interaction);
            materials::select_saved(ui, bundle, interaction);
        });
        edited |= self.band_editor.show(ui, bundle, p, interaction);
        edited |= ui
            .card_section("Generate rubber-band loops", false, |ui| {
                self.band_pattern_editor.show(ui, bundle)
            })
            .unwrap_or(false);
        edited |= self.cable_editor.show(ui, bundle, self.spec.as_ref());
        edited |= assignments::show(ui, bundle, p);
        edited |= device_bindings::brain_and_battery_ui(ui, bundle, p);
        edited |= device_bindings::sensor_overrides_ui(ui, bundle);
        if edited {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }

    /// CAD import & Physics parameters section.
    pub fn cad_and_physics_ui(&mut self, ui: &mut Form, root: &Path, sim_running: bool) {
        self.ensure_loaded(root);
        let p = ui.p;

        ui.panel(|ui| {
            ui.strong("Onshape CAD assembly");
            if let Some((ok, msg)) = &self.status_msg {
                ui.colored_label(if *ok { p.green } else { p.red }, msg);
            }
            self.import_ui(ui);
            self.report_ui(ui, p);
        });

        if self.import_rx.is_some() {
            return;
        }
        if let Some(bundle) = &mut self.bundle {
            if let Some(err) = &self.compile_error {
                ui.colored_label(p.yellow, format!("Bundle validation: {err}"));
            }
            if physics_ui::show(ui, bundle) {
                self.dirty = true;
                let snapshot = bundle.clone();
                self.recompile(&snapshot);
            }
            if sim_running && self.spec.is_some() {
                ui.command_button(
                    true,
                    false,
                    "Apply physics to running simulations",
                    crate::shell::commands::Command::ApplySimulationPhysics,
                );
            }
        }
    }

    pub(crate) fn running_spec(&mut self) -> Option<SimRobotSpec> {
        let spec = self.spec.clone().filter(|_| self.import_rx.is_none())?;
        self.status_msg = Some((true, "Sent parameters to running simulations".into()));
        Some(spec)
    }

    /// Unified atomic save for CAD bundle (optionally merging geometry/surveyed edits from `DescriptionEditor`).
    pub fn save_bundle(
        &mut self,
        root: &Path,
        description_override: Option<&Robot>,
        sim_running: bool,
    ) -> Result<Option<(Option<SimRobotSpec>, bool)>, crate::HubError> {
        let Some(mut bundle) = self.bundle.clone() else {
            return Ok(None);
        };
        if let Some(desc) = description_override {
            // Merge chassis geometry & non-CAD surveyed devices without clobbering live CAD port edits!
            bundle.manifest.name.clone_from(&desc.name);
            bundle.hardware.geometry = Some(desc.geometry);
            for (id, device) in &desc.devices {
                let is_cad_part = bundle.constraints.component_kind(id).is_some();
                if !is_cad_part {
                    let attachment = bundle
                        .hardware
                        .components
                        .get(id)
                        .map(|part| part.attachment.clone())
                        .unwrap_or_else(|| match device.kind {
                            ozton_robot::DeviceKind::Motor | ozton_robot::DeviceKind::Rotation => {
                                ozton_robot::ozcad::Attachment::Unmodeled
                            }
                            _ => bundle.constraints.chassis_id().map_or(
                                ozton_robot::ozcad::Attachment::Unmodeled,
                                |cid| ozton_robot::ozcad::Attachment::Surveyed {
                                    body: cid.into(),
                                    joint: None,
                                },
                            ),
                        });
                    bundle.hardware.components.insert(
                        id.clone(),
                        ozton_sim_core::HardwareComponent::from_device(attachment, device.clone()),
                    );
                }
            }
            // Remove surveyed (non-CAD) devices that were deleted in DescriptionEditor.
            bundle.hardware.components.retain(|id, part| {
                part.attachment == ozton_robot::ozcad::Attachment::Cad
                    || desc.devices.contains_key(id)
            });
            bundle.validate_hardware()?;
        }

        let disk = RobotCadBundle::load_from_dir(&bundle.bundle_dir, Some(root))?;
        if Some(&disk) != self.saved_bundle.as_ref() {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        bundle.save()?;
        self.saved_bundle = Some(bundle.clone());
        self.bundle = Some(bundle.clone());
        self.revision += 1;
        self.dirty = false;
        self.recompile(&bundle);
        self.status_msg = Some((true, "Saved robot model".into()));
        Ok(Some((self.spec.clone(), sim_running)))
    }
}

/// Compute a CAD mate connector's rest position `[right, forward, up]` in drivetrain coordinates.
pub(crate) fn connector_drivetrain_pos(
    bundle: &RobotCadBundle,
    connector: &CadConnector,
) -> [f64; 3] {
    bundle.connector_drivetrain_pos(connector)
}

/// Shorten deeply-nested Onshape assembly paths for compact sidebar tables.
pub(crate) fn compact_cad_label(raw: &str) -> String {
    let (path_part, mate_suffix) = match raw.split_once(" :: ") {
        Some((p, m)) => (p, Some(m)),
        None => (raw, None),
    };
    let mut segs: Vec<&str> = path_part
        .split(" / ")
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .collect();
    if segs.len() > 2 && segs[0].to_ascii_lowercase().starts_with("chassis") {
        segs.remove(0);
    }
    while segs.len() > 2
        && (segs.last().is_some_and(|s| {
            s.contains("(276-") || s.contains("(275-") || s.eq_ignore_ascii_case("wheel + gear <1>")
        }))
    {
        segs.pop();
    }
    let head = if segs.len() > 2 {
        segs[segs.len() - 2..].join(" / ")
    } else {
        segs.join(" / ")
    };
    match mate_suffix {
        Some(m) => format!("{head} · {m}"),
        None => head,
    }
}

fn cad_device_for_occurrence(bundle: &RobotCadBundle, occurrence: &[String]) -> Option<String> {
    bundle
        .constraints
        .motors
        .iter()
        .find(|motor| motor.occurrence == occurrence)
        .map(|motor| motor.id.clone())
        .or_else(|| {
            bundle
                .constraints
                .sensors
                .iter()
                .find(|sensor| sensor.occurrence == occurrence)
                .map(|sensor| sensor.id.clone())
        })
}
