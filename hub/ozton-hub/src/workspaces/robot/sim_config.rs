//! Onshape import, robot model configuration, and live physics parameters.

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_onshape_import::{ImportReport, PreparedImport};
use ozton_robot::Robot;
use ozton_robot_model::{
    components::mechanical::rubber_band::{RubberBand, RubberBandModel, RubberBandSpec},
    CadConnector, RobotCadBundle, SimRobotSpec,
};
use ozton_simulator::{field::judging::Finding, games::ProjectGame};

use crate::{workspaces::robot::RobotInteraction, Form};

mod additions;
mod assignments;
mod band_pattern;
mod cables;
mod device_bindings;
pub(super) mod drivetrain {
    //! Resolve the current editor revision, including unsaved wheel and wiring edits.
    use ozton_robot::{
        assembly::{DifferentialHardware, DriveMotor, TrackingSensor},
        calibration::Calibration,
    };
    use ozton_robot_model::RobotCadBundle;

    use crate::Form;

    pub(in crate::workspaces::robot) struct Preview {
        revision: u64,
        calibration: Option<Calibration>,
        drive: Result<DifferentialHardware, String>,
    }

    impl Preview {
        pub fn show(
            cache: &mut Option<Self>,
            ui: &mut Form,
            bundle: &RobotCadBundle,
            revision: u64,
            profile: Option<&Calibration>,
        ) {
            if let Some(cached) = cache
                .as_ref()
                .filter(|c| c.revision == revision && c.calibration.as_ref() == profile)
            {
                cached.render(ui);
                return;
            }
            let preview = Self {
                revision,
                calibration: profile.cloned(),
                drive: bundle
                    .differential_hardware(profile.cloned().unwrap_or_default())
                    .map_err(|e| e.to_string()),
            };
            cache.insert(preview).render(ui)
        }

        pub(in crate::workspaces::robot) fn wheels(
            &self,
            revision: u64,
        ) -> Option<&std::collections::BTreeSet<Vec<String>>> {
            if revision != self.revision {
                return None;
            }
            Some(&self.drive.as_ref().ok()?.drive_wheels)
        }

        fn details(&self, ui: &mut Form, drive: &DifferentialHardware) {
            ui.readout("Left motors", ports(&drive.left));
            ui.readout("Right motors", ports(&drive.right));
            ui.readout(
                "Track width",
                format!("{:.3} mm", drive.track_width_m * 1000.),
            );
            ui.readout(
                "Wheel diameter",
                format!("{:.2} in", drive.wheel_diameter_m / 0.0254),
            );
            ui.collapsing("Wheel turns per motor turn", |ui| {
                for m in drive.left.iter().chain(&drive.right) {
                    ui.readout(
                        &format!("Port {}", m.port),
                        format!("{:.4}", m.wheel_turns_per_motor_turn),
                    );
                }
            });
            for sensor in &drive.sensors {
                if let TrackingSensor::Wheel { diameter_m, .. } = sensor {
                    ui.readout(
                        &format!("P{} · Effective diameter", sensor.port()),
                        format!("{:.2} in", diameter_m / 0.0254),
                    );
                }
            }
        }

        fn render(&self, ui: &mut Form) {
            match &self.drive {
                Ok(drive) => self.details(ui, drive),
                Err(reason) => ui.colored_label(ui.p.yellow, reason),
            }
        }
    }

    fn ports(motors: &[DriveMotor]) -> String {
        motors
            .iter()
            .map(|m| m.port.to_string())
            .collect::<Vec<_>>()
            .join(", ")
    }
}
mod imports;
mod starting;
pub(crate) use imports::ImportCommand;
mod materials;
mod object_ui;
pub(super) mod origins {
    //! Separate Onshape Origin `(0, 0, 0)` reference vs. editable Drivetrain Origin inspector.

    use ozton_onshape_import::vex_catalog::part_label;
    use ozton_robot_model::RobotCadBundle;

    use crate::{
        theme::Palette,
        ui::form::units::{AngleUnit, LengthUnit},
        Form,
    };

    pub(in crate::workspaces::robot) fn show(
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        p: Palette,
        resolved: Option<&std::collections::BTreeSet<Vec<String>>>,
    ) -> bool {
        let mut edited = false;
        let auto = bundle.wheel_origin();
        let mut active = bundle.effective_drivetrain_origin();
        let is_override = bundle.overrides.drivetrain_origin.is_some();

        ui.stack(|ui| {
            ui.row(|ui| {
                ui.strong("Drivetrain origin (CAD)");
                ui.colored_label(
                    if is_override { p.yellow } else { p.green },
                    if is_override { "Manual" } else { "Auto" },
                );
                if is_override && ui.button("Reset") {
                    bundle.overrides.drivetrain_origin = None;
                    active = auto;
                    edited = true;
                }
            });

            let mut origin_changed = false;
            origin_changed |= ui.vec3_meters(
                "Origin in Onshape frame (X, Y, Z)",
                &mut active.position_in_onshape_m,
                ["X", "Y", "Z"],
                LengthUnit::In,
            );
            origin_changed |= ui.quantity_unit(
                "Yaw in Onshape",
                &mut active.yaw_in_onshape_rad,
                AngleUnit::Deg,
                Some(-std::f64::consts::PI..=std::f64::consts::PI),
            );

            if origin_changed {
                active.manual_override = true;
                bundle.overrides.drivetrain_origin = Some(active);
                edited = true;
            }
        });
        let mut selected = resolved.cloned().unwrap_or_else(|| {
            bundle
                .drive_wheels()
                .map(|w| w.occurrence.clone())
                .collect()
        });
        ui.stack(|ui| {
            let count = selected.len();
            let left = bundle
                .constraints
                .wheels
                .iter()
                .filter(|w| selected.contains(&w.occurrence))
                .filter(|w| active.point_to_drivetrain(w.center_onshape_m)[0] < 0.)
                .count();
            ui.strong(format!("Drive wheels · {count}"));
            ui.weak(format!("{left} left · {} right", count - left));
            ui.menu("Choose drive wheels", |ui| {
                for (i, w) in bundle.constraints.wheels.iter().enumerate() {
                    let chosen = selected.contains(&w.occurrence);
                    let [x, y, _] = active.point_to_drivetrain(w.center_onshape_m);
                    let label = format!(
                        "{} · {} · X {:+.1} Y {:+.1} in",
                        i + 1,
                        part_label(&w.name),
                        x / 0.0254,
                        y / 0.0254
                    );
                    if ui.action(true, chosen, label) {
                        if chosen {
                            selected.remove(&w.occurrence);
                        } else {
                            selected.insert(w.occurrence.clone());
                        }
                        bundle.overrides.drive_wheels = Some(selected.clone());
                        edited = true;
                    }
                }
            });
        });
        edited
    }
}
pub(crate) mod parts;
mod physics_ui;
mod polycarbonate;
mod product_picker;
mod rubber_bands;

#[derive(Default)]
pub struct SimConfigPanel {
    loaded_root: Option<PathBuf>,
    timing_device: String,
    tuning_wheel: String,
    pub(super) revision: u64,
    geometry_revision: u64,
    wiring: super::wiring::Editor,
    compiler: ozton_robot_model::spec::CadCompiler,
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
    pose: starting::Editor,
    parts: parts::Parts,
    product_picker: product_picker::Picker,
    band_editor: rubber_bands::Editor,
    band_pattern_editor: band_pattern::Editor,
    roller: band_pattern::Editor,
    cable_editor: cables::Editor,
}

impl SimConfigPanel {
    pub fn has_changes(&self) -> bool {
        self.dirty || self.route_modified() || self.modified_band().is_some()
    }

    pub(crate) fn preview_spec(&self) -> Option<&SimRobotSpec> {
        self.spec.as_ref()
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
        {
            panel.set_bundle(crate::project::load_cad(root)?);
            if let Some(error) = &panel.compile_error {
                return Err(error.clone().into());
            }
        }
        Ok(panel)
    }

    pub fn robot_spec(&mut self, root: &Path) -> (Option<&SimRobotSpec>, u64) {
        self.ensure_loaded(root);
        (self.spec.as_ref(), self.geometry_revision)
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
        self.compiler = Default::default();
        self.inspection = None;
        self.dirty = false;
        self.pose = Default::default();
        self.wiring = Default::default();
        self.band_editor = rubber_bands::Editor::default();
        self.band_pattern_editor = band_pattern::Editor::default();
        self.cable_editor = cables::Editor::default();
        self.loaded_root = Some(root.to_path_buf());
        let directory = RobotCadBundle::path_for_project(root);
        match RobotCadBundle::load_file(&directory, Some(root)) {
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
        self.geometry_revision = self.revision;
        self.compile_preview(bundle);
    }

    fn compile_preview(&mut self, bundle: &RobotCadBundle) {
        self.inspection = None;
        match self.compiler.compile(bundle) {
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
        self.revision += 1;
        self.dirty = true;
        let snapshot = bundle.clone();
        self.band_editor.select_band(&id, &snapshot);
        self.recompile(&snapshot);
        Ok(id)
    }

    pub(crate) fn start_roller(
        &mut self,
        model: &crate::models::RobotModel,
        paths: [&[String]; 2],
    ) -> Result<(), &'static str> {
        let bundle = self.bundle.as_ref().ok_or("Load a CAD model first.")?;
        let (guides, measured) = model.roller_guides(bundle, paths)?;
        self.roller = band_pattern::Editor::roller(guides, measured);
        Ok(())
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
        self.poll_motion();
        self.poll_settle();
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
                self.pose = Default::default();
                self.wiring = Default::default();
                self.band_editor = rubber_bands::Editor::default();
                self.band_pattern_editor = band_pattern::Editor::default();
                self.cable_editor = cables::Editor::default();
                for warning in &result.report.warnings {
                    crate::app::journal::event("WARN", "cad_import", warning);
                }
                let message = format!(
                    "Saved Onshape bundle to {}",
                    result.bundle.document_path.display()
                );
                crate::app::journal::event("INFO", "cad_import", &message);
                self.onshape_url
                    .clone_from(&result.bundle.manifest.onshape.url);
                self.compiler = Default::default();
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

    pub(crate) fn editing_drivetrain(&self) -> bool {
        self.wiring.editing_drivetrain()
    }

    pub(super) fn drivetrain_wheels(&self) -> Option<&std::collections::BTreeSet<Vec<String>>> {
        self.wiring.drivetrain_wheels()
    }

    pub(super) fn update_devices(&mut self, draft: &Robot) -> Result<(), crate::HubError> {
        let bundle = self.bundle.as_mut().ok_or("No CAD assembly loaded")?;
        let mut next = bundle.description();
        next.devices.clone_from(&draft.devices);
        bundle.update_description(&next)?;
        self.dirty = true;
        self.revision += 1;
        let snapshot = bundle.clone();
        self.recompile(&snapshot);
        Ok(())
    }
    pub(crate) fn device_page(&self) -> usize {
        self.wiring.page_index()
    }

    pub(crate) fn editing_device(&self) -> bool {
        self.wiring.open()
    }

    pub fn devices_ui(
        &mut self,
        ui: &mut Form,
        root: &Path,
        interaction: &mut RobotInteraction,
        profile: Option<&ozton_robot::calibration::Calibration>,
    ) {
        self.ensure_loaded(root);
        let p = ui.p;
        let Some(bundle) = &mut self.bundle else {
            return;
        };

        if self.wiring.show(ui, bundle, self.revision, profile) {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
            return;
        }
        if self.wiring.open() {
            return;
        }
        let previous = interaction.selection.clone();
        ui.collapsing("Physical wiring", |ui| {
            device_bindings::select_device(ui, bundle, interaction)
        });
        let mut edited = false;
        edited |= device_bindings::brain_and_battery_ui(ui, bundle, p);

        if previous != interaction.selection && interaction.selection.is_some() {
            interaction.set_section(super::RobotSection::Part);
        }
        if edited {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }

    pub fn physics_ui(&mut self, ui: &mut Form, root: &Path) {
        self.ensure_loaded(root);
        if self.import_rx.is_some() {
            return;
        }
        if let Some(bundle) = &mut self.bundle {
            if let Some(err) = &self.compile_error {
                ui.colored_label(ui.p.yellow, format!("Bundle validation: {err}"));
            }
            ui.weak(
                "Save and restart simulations after changing collisions, mass, wiring or gears.",
            );
            let contacts_changed = ui.toggle(
                &mut bundle.overrides.skip_shielded_fasteners,
                "Skip shielded fasteners",
            );
            if bundle.overrides.skip_shielded_fasteners {
                ui.weak(format!(
                    "{} parts skipped. Select a part to override in Properties.",
                    self.compiler.skipped_fasteners().len()
                ));
            }
            let edited = physics_ui::show(
                ui,
                bundle,
                self.spec.as_ref(),
                &mut self.timing_device,
                &mut self.tuning_wheel,
            );
            if edited || contacts_changed {
                self.dirty = true;
                self.revision += 1;
                let snapshot = bundle.clone();
                self.compile_preview(&snapshot);
            }
        }
    }

    /// Unified atomic save for CAD bundle (optionally merging geometry/surveyed edits from `DescriptionEditor`).
    pub fn save_bundle(
        &mut self,
        root: &Path,
        description_override: Option<&Robot>,
        project: Option<&crate::project::Project>,
    ) -> Result<Option<bool>, crate::HubError> {
        let Some(mut bundle) = self.bundle.clone() else {
            return Ok(None);
        };
        if let Some(desc) = description_override {
            let mut merged = bundle.description();
            merged.name.clone_from(&desc.name);
            merged.geometry.tracking_origin = desc.geometry.tracking_origin;
            bundle.update_description(&merged)?;
        }

        let disk = RobotCadBundle::load_file(&bundle.document_path, Some(root))?;
        if Some(&disk) != self.saved_bundle.as_ref() {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        if let Some(project) = project {
            bundle.robot_tags = project
                .all_robot_tags()
                .iter()
                .map(serde_json::to_value)
                .collect::<Result<_, _>>()?;
            bundle.calibration.clone_from(&project.calibration);
        }
        bundle.save_setup(root)?;
        bundle.save()?;
        self.saved_bundle = Some(bundle.clone());
        self.bundle = Some(bundle.clone());
        self.revision += 1;
        self.dirty = false;
        let previous = self.compiler.compile(&disk);
        self.recompile(&bundle);
        self.status_msg = Some((true, "Saved robot model".into()));
        let needs_restart = match (previous, &self.spec) {
            (Ok(mut previous), Some(next)) => {
                previous.name.clone_from(&next.name);
                previous != *next
            }
            _ => true,
        };
        Ok(Some(needs_restart))
    }
}

pub(super) fn mate_connectors(
    points: &[CadConnector],
) -> impl Iterator<Item = &CadConnector> + Clone {
    points
        .iter()
        .filter(|point| !ozton_onshape_import::sprocket::is_measured(point))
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
