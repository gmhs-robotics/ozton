//! Onshape import, robot model configuration, and live physics parameters.

use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_robot::{MotorKind, Robot};
use ozton_sim_core::{
    components::{
        mechanical::rubber_band::{RubberBand, RubberBandModel, RubberBandSpec},
        polycarbonate::{DENSITY_KG_M3, VEX_MAX_LEGAL_THICKNESS_M},
    },
    CadConnector, Polycarbonate, PolycarbonateFinish, RobotCadBundle, SimRobotSpec,
};
use ozton_sim_onshape::{ImportReport, PreparedImport};

use crate::{
    desktop_journal,
    desktop_robot::{PickedCadPart, RobotInteraction},
    Form,
};

mod assignments;
mod band_nets;
mod cables;
mod device_bindings;
mod imports;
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
    compile_error: Option<String>,
    saved_bundle: Option<RobotCadBundle>,
    onshape_url: String,
    import_rx: Option<mpsc::Receiver<Result<PreparedImport, String>>>,
    last_report: Option<ImportReport>,
    status_msg: Option<(bool, String)>,
    dirty: bool,
    band_editor: rubber_bands::Editor,
    band_net_editor: band_nets::Editor,
    cable_editor: cables::Editor,
    poly_editor: polycarbonate::Editor,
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

    pub fn compile_error(&self) -> Option<&str> {
        self.compile_error.as_deref()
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

    pub fn robot_spec(&mut self, root: &Path) -> (Option<&SimRobotSpec>, u64) {
        self.ensure_loaded(root);
        (self.spec.as_ref(), self.revision)
    }

    pub fn reload(&mut self, root: &Path) {
        if self.import_rx.take().is_some() {
            self.status_msg = Some((
                false,
                "Onshape import canceled because project configuration reloaded".into(),
            ));
        }
        self.revision += 1;
        self.dirty = false;
        self.band_editor = rubber_bands::Editor::default();
        self.band_net_editor = band_nets::Editor::default();
        self.cable_editor = cables::Editor::default();
        self.poly_editor = polycarbonate::Editor::default();
        self.loaded_root = Some(root.to_path_buf());
        match RobotCadBundle::load_from_project(root) {
            Ok(bundle) => {
                if self.onshape_url.trim().is_empty() {
                    self.onshape_url.clone_from(&bundle.manifest.onshape.url);
                }
                self.recompile(&bundle);
                self.saved_bundle = Some(bundle.clone());
                self.bundle = Some(bundle);
                self.status_msg = None;
            }
            Err(_) => {
                self.saved_bundle = None;
                self.bundle = None;
                self.spec = None;
                self.compile_error = None;
            }
        }
    }

    fn recompile(&mut self, bundle: &RobotCadBundle) {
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

    /// Directly wire a recognized CAD motor or sensor from the 3D viewport or sidebar.
    pub fn wire_cad_component(&mut self, id: &str, port: Option<u8>) -> bool {
        let Some(bundle) = &mut self.bundle else {
            return false;
        };
        bundle.wire_cad_component(id, port);
        self.dirty = true;
        let snapshot = bundle.clone();
        self.recompile(&snapshot);
        true
    }

    /// Directly set a CAD motor's gear cartridge from the viewport popover.
    pub fn set_cad_motor_gearset(&mut self, id: &str, gearset: MotorKind) -> bool {
        let Some(bundle) = &mut self.bundle else {
            return false;
        };
        let part = bundle
            .hardware
            .components
            .entry(id.to_owned())
            .or_insert_with(|| {
                ozton_sim_core::HardwareComponent::unwired_cad(
                    ozton_robot::DeviceKind::Motor,
                    Some(gearset),
                )
            });
        part.gearset = Some(gearset);
        self.dirty = true;
        let snapshot = bundle.clone();
        self.recompile(&snapshot);
        true
    }

    /// Create and connect a rubber band between two CAD mate connectors clicked in the 3D viewport.
    pub fn connect_rubber_band(
        &mut self,
        anchor_a: &str,
        anchor_b: &str,
    ) -> Result<String, &'static str> {
        let Some(bundle) = &mut self.bundle else {
            return Err("No CAD bundle loaded.");
        };
        let Some(a) = bundle
            .constraints
            .connectors
            .iter()
            .find(|c| c.id == anchor_a)
            .cloned()
        else {
            return Err("First mate connector not found.");
        };
        let Some(b) = bundle
            .constraints
            .connectors
            .iter()
            .find(|c| c.id == anchor_b)
            .cloned()
        else {
            return Err("Second mate connector not found.");
        };
        if a.body_id == b.body_id {
            return Err("Pick a connector on a different rigid body.");
        }
        let pos_a = connector_drivetrain_pos(bundle, &a);
        let pos_b = connector_drivetrain_pos(bundle, &b);
        let dist_m = ((pos_a[0] - pos_b[0]).powi(2)
            + (pos_a[1] - pos_b[1]).powi(2)
            + (pos_a[2] - pos_b[2]).powi(2))
        .sqrt()
        .max(0.005);
        let bands = &mut bundle.overrides.components.rubber_bands;
        let id = (1..)
            .map(|n| format!("Band {n}"))
            .find(|id| !bands.contains_key(id))
            .expect("an unused band ID");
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

    pub fn auto_connect_ozton_bands(&mut self) -> ozton_sim_core::AutoConnectReport {
        let Some(bundle) = &mut self.bundle else {
            return ozton_sim_core::AutoConnectReport::default();
        };
        let report = bundle.auto_connect_ozton_bands();
        if !report.connected.is_empty() {
            self.dirty = true;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
        report
    }

    pub fn select_polycarbonate(&mut self, id: &str) {
        self.poly_editor.select(id);
    }

    pub fn select_polycarbonate_by_occurrence(&mut self, occurrence: &[String]) {
        if let Some(bundle) = &self.bundle {
            self.poly_editor.select_by_occurrence(occurrence, bundle);
        }
    }

    /// Assign (or update) a clicked custom CAD part as a structured Polycarbonate component.
    pub fn set_cad_part_polycarbonate(
        &mut self,
        part: &PickedCadPart,
        finish: PolycarbonateFinish,
    ) -> Option<String> {
        let bundle = self.bundle.as_mut()?;
        let origin = bundle.effective_drivetrain_origin();
        let hint_onshape = origin.point_to_onshape(part.center_drivetrain_m);
        let polys = &mut bundle.overrides.components.polycarbonates;
        if let Some((existing_id, existing)) = polys
            .iter_mut()
            .find(|(_, poly)| poly.occurrence == part.occurrence)
        {
            existing.finish = finish;
            let id = existing_id.clone();
            self.poly_editor.select(&id);
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
            return Some(id);
        }
        let base_label = if part.label.trim().is_empty() {
            "Polycarbonate".to_owned()
        } else {
            part.label.trim().to_owned()
        };
        let id = (1..)
            .map(|n| format!("Poly {n}"))
            .find(|candidate| !polys.contains_key(candidate))
            .expect("unused polycarbonate ID");
        // Default to VEX legal 0.070" unless the modeled sheet is thinner (e.g. 1/16" or 1/32").
        let thickness_m = if part.min_thickness_m > 0.0003
            && part.min_thickness_m <= VEX_MAX_LEGAL_THICKNESS_M + 2e-4
        {
            if (part.min_thickness_m - VEX_MAX_LEGAL_THICKNESS_M).abs() < 1.5e-4 {
                VEX_MAX_LEGAL_THICKNESS_M
            } else {
                part.min_thickness_m
            }
        } else {
            VEX_MAX_LEGAL_THICKNESS_M
        };
        let baseline_mass_kg = (part.volume_m3 > 1e-9).then_some(part.volume_m3 * DENSITY_KG_M3);
        let poly = Polycarbonate {
            label: base_label,
            body_id: part.body_id.clone(),
            occurrence: part.occurrence.clone(),
            thickness_m,
            finish,
            area_m2: (part.planar_area_m2 > 1e-6).then_some(part.planar_area_m2),
            baseline_mass_kg,
            collider_hint_onshape_m: Some(hint_onshape),
            ..Default::default()
        };
        polys.insert(id.clone(), poly);
        self.poly_editor.select(&id);
        self.dirty = true;
        self.revision += 1;
        let snapshot = bundle.clone();
        self.recompile(&snapshot);
        Some(id)
    }

    pub fn update_polycarbonate_thickness(&mut self, occurrence: &[String], thickness_m: f64) {
        let Some(bundle) = self.bundle.as_mut() else {
            return;
        };
        if let Some(poly) = bundle
            .overrides
            .components
            .polycarbonates
            .values_mut()
            .find(|poly| poly.occurrence.as_slice() == occurrence)
        {
            poly.thickness_m = thickness_m;
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }

    pub fn update_polycarbonate_finish(
        &mut self,
        occurrence: &[String],
        finish: PolycarbonateFinish,
    ) {
        let Some(bundle) = self.bundle.as_mut() else {
            return;
        };
        if let Some(poly) = bundle
            .overrides
            .components
            .polycarbonates
            .values_mut()
            .find(|poly| poly.occurrence.as_slice() == occurrence)
        {
            poly.finish = finish;
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }

    pub fn remove_polycarbonate_by_occurrence(&mut self, occurrence: &[String]) {
        let Some(bundle) = self.bundle.as_mut() else {
            return;
        };
        let before = bundle.overrides.components.polycarbonates.len();
        bundle
            .overrides
            .components
            .polycarbonates
            .retain(|_, poly| poly.occurrence.as_slice() != occurrence);
        if bundle.overrides.components.polycarbonates.len() != before {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }

    pub fn poll(&mut self, root: &Path) -> Option<Option<SimRobotSpec>> {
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
        match prepared.and_then(|import| import.save().map_err(|error| error.to_string())) {
            Ok(result) => {
                self.revision += 1;
                self.dirty = false;
                self.band_editor = rubber_bands::Editor::default();
                self.band_net_editor = band_nets::Editor::default();
                self.cable_editor = cables::Editor::default();
                for warning in &result.report.warnings {
                    desktop_journal::event("WARN", "cad_import", warning);
                }
                let message = format!(
                    "Saved Onshape bundle to {}",
                    result.bundle.bundle_dir.display()
                );
                desktop_journal::event("INFO", "cad_import", &message);
                self.onshape_url
                    .clone_from(&result.bundle.manifest.onshape.url);
                self.recompile(&result.bundle);
                self.saved_bundle = Some(result.bundle.clone());
                self.bundle = Some(result.bundle);
                self.last_report = Some(result.report);
                self.status_msg = Some((true, message));
                Some(self.spec.clone())
            }
            Err(error) => {
                let message = format!("Onshape import failed. {error}");
                desktop_journal::event("ERROR", "cad_import", &message);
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

    /// Hardware & Smart Ports section (CAD projects).
    pub fn hardware_ui(&mut self, ui: &mut Form, root: &Path, interaction: &mut RobotInteraction) {
        self.ensure_loaded(root);
        let p = ui.p;
        if let Some(bundle) = &mut self.bundle {
            if device_bindings::show(ui, bundle, p, interaction) {
                self.dirty = true;
                let snapshot = bundle.clone();
                self.recompile(&snapshot);
            }
        }
    }

    /// Mechanics, Mate Connectors & Rubber Bands section (CAD projects).
    pub fn mechanics_ui(&mut self, ui: &mut Form, root: &Path, interaction: &mut RobotInteraction) {
        self.ensure_loaded(root);
        let p = ui.p;
        if let Some(bundle) = &mut self.bundle {
            let mut edited = false;
            let poly_edited = self.poly_editor.show(ui, bundle, p, interaction);
            edited |= poly_edited;
            let nets_edited = self.band_net_editor.show(ui, bundle);
            edited |= nets_edited;
            edited |= self.band_editor.show(ui, bundle, p, interaction);
            edited |= self.cable_editor.show(ui, bundle, self.spec.as_ref());
            edited |= assignments::show(ui, bundle, p);
            if edited {
                self.dirty = true;
                if poly_edited || nets_edited {
                    self.revision += 1;
                }
                let snapshot = bundle.clone();
                self.recompile(&snapshot);
            }
        } else {
            ui.panel(|ui| {
                ui.weak("Import an Onshape assembly under CAD & Physics to connect mate connectors as rubber bands and configure joints.");
            });
        }
    }

    /// CAD import & Physics parameters section.
    pub fn cad_and_physics_ui(
        &mut self,
        ui: &mut Form,
        root: &Path,
        sim_running: bool,
    ) -> Option<(Option<SimRobotSpec>, bool)> {
        self.ensure_loaded(root);
        let p = ui.p;
        let mut pushed = None;

        ui.panel(|ui| {
            ui.strong("Onshape CAD assembly");
            if let Some((ok, msg)) = &self.status_msg {
                ui.colored_label(if *ok { p.green } else { p.red }, msg);
            }
            self.import_ui(ui, root);
            self.report_ui(ui, p);
        });

        if self.import_rx.is_some() {
            return None;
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
                if ui.button("Push physics to running sims") {
                    if let Some(spec) = &self.spec {
                        pushed = Some((Some(spec.clone()), true));
                        self.status_msg =
                            Some((true, "Sent parameters to running simulations".into()));
                    }
                }
            }
        }
        pushed
    }

    /// Unified atomic save for CAD bundle (optionally merging geometry/surveyed edits from `DescriptionEditor`).
    pub fn save_bundle(
        &mut self,
        root: &Path,
        description_override: Option<&Robot>,
        sim_running: bool,
    ) -> Result<Option<(Option<SimRobotSpec>, bool)>, String> {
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
            bundle.validate_hardware().map_err(|e| e.to_string())?;
        }

        let disk = RobotCadBundle::load_from_dir(&bundle.bundle_dir, Some(root))
            .map_err(|e| e.to_string())?;
        if Some(&disk) != self.saved_bundle.as_ref() {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        bundle.save().map_err(|e| e.to_string())?;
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
    let full = match mate_suffix {
        Some(m) => format!("{head} · {m}"),
        None => head,
    };
    if full.chars().count() > 30 {
        let mut s: String = full.chars().take(29).collect();
        s.push('…');
        s
    } else {
        full
    }
}
