//! Lean YAML hardware description editor (`robot.yaml`) and geometry projection.
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use ozton_robot::{Length, Robot};

use crate::Form;

mod devices;
mod icons;

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
    baseline: String,
    reserved_component_ids: std::collections::BTreeSet<String>,
    cad: bool,
    wiring_revision: Option<u64>,
    legacy: bool,
    draft: Option<Robot>,
    pub dirty: bool,
    wizard: Option<devices::Wizard>,
    message: String,
    new_file: bool,
}

fn atomic_write(path: &Path, bytes: &[u8]) -> Result<(), crate::HubError> {
    let parent = path.parent().unwrap_or(Path::new("."));
    let mut temp = tempfile::NamedTempFile::new_in(parent)?;
    temp.write_all(bytes)?;
    temp.as_file().sync_all()?;
    temp.persist(path)?;
    Ok(())
}

fn cad_ids(bundle: &ozton_robot_model::RobotCadBundle) -> std::collections::BTreeSet<String> {
    bundle
        .constraints
        .motors
        .iter()
        .map(|m| m.id.clone())
        .chain(bundle.constraints.sensors.iter().map(|s| s.id.clone()))
        .collect()
}

impl DescriptionEditor {
    pub fn open(&mut self, root: &Path) {
        *self = Self::default();
        let path = ozton_robot_model::project_description_path(root);
        self.cad = path
            .file_name()
            .is_some_and(|name| name == ozton_robot_model::BUNDLE_MANIFEST_FILE);
        if !path.exists() {
            return;
        }
        match fs::read_to_string(&path)
            .map_err(crate::HubError::from)
            .and_then(|source| {
                let robot = if self.cad {
                    let bundle = ozton_robot_model::RobotCadBundle::load_from_dir(
                        &ozton_robot_model::RobotCadBundle::bundle_dir_for_project(root),
                        Some(root),
                    )?;
                    self.reserved_component_ids = cad_ids(&bundle);
                    bundle.description()
                } else {
                    Robot::parse(&source)?
                };
                Ok((source, robot))
            }) {
            Ok((source, robot)) => {
                self.legacy = robot.wiring.is_none();
                self.root = Some(root.to_owned());
                self.baseline = source;
                self.draft = Some(robot);
            }
            Err(e) => self.message = e.to_string(),
        }
    }

    pub fn reload(&mut self) {
        if let Some(root) = self.root.clone() {
            self.open(&root);
        }
    }

    pub fn message(&self) -> &str {
        &self.message
    }

    pub fn is_cad(&self) -> bool {
        self.cad
    }

    pub fn create(&mut self, root: &Path, name: String) {
        *self = Self::default();
        self.root = Some(root.to_owned());
        self.draft = Some(Robot::draft(name));
        self.new_file = true;
        self.dirty = true;
    }

    pub fn active(&self) -> bool {
        self.draft.is_some()
    }

    pub fn draft(&self) -> Option<&Robot> {
        self.draft.as_ref()
    }

    pub fn editing_device(&self) -> bool {
        self.wizard.is_some()
    }

    pub fn has_changes(&self) -> bool {
        self.dirty
    }

    pub fn validation_error(&self) -> Option<String> {
        let r = self.draft.as_ref()?;
        let res = if self.cad {
            r.validate_model()
        } else {
            r.validate()
        };
        res.err().map(|e| e.to_string())
    }

    pub fn save_draft(&mut self) -> Result<Robot, crate::HubError> {
        let root = self.root.as_ref().ok_or("No project")?;
        let draft = self.draft.as_ref().ok_or("No description")?;
        let path = ozton_robot_model::project_description_path(root);
        if self.new_file {
            if path.exists() {
                return Err("Robot description already exists; reopen project".into());
            }
        } else if fs::read_to_string(&path)? != self.baseline {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        if self.cad {
            let directory = ozton_robot_model::RobotCadBundle::bundle_dir_for_project(root);
            let mut bundle =
                ozton_robot_model::RobotCadBundle::load_from_dir(&directory, Some(root))?;
            bundle.update_description(draft)?;
            bundle.save()?;
            let robot = bundle.description();
            self.baseline = fs::read_to_string(path)?;
            self.draft = Some(robot.clone());
            self.reserved_component_ids = cad_ids(&bundle);
            self.dirty = false;
            self.message.clear();
            return Ok(robot);
        }
        let source = if self.dirty {
            draft.to_yaml()?
        } else {
            self.baseline.clone()
        };
        atomic_write(&path, source.as_bytes())?;
        self.baseline = source;
        self.legacy = draft.wiring.is_none();
        self.new_file = false;
        self.dirty = false;
        self.message.clear();
        Ok(draft.clone())
    }

    pub fn identity_ui(&mut self, ui: &mut Form) {
        if let Some(robot) = &mut self.draft {
            ui.label("Robot name");
            self.dirty |= ui.text(&mut robot.name, "Robot name");
        }
    }

    pub fn geometry_ui(&mut self, ui: &mut Form) {
        if self.cad {
            return;
        }
        let Some(r) = &mut self.draft else { return };
        let mut changed = false;
        ui.panel(|ui| {
            ui.strong("Chassis footprint");
            changed |= ui.length_pair("Left", &mut r.geometry.left, "Right", &mut r.geometry.right);
            changed |= ui.length_pair("Rear", &mut r.geometry.rear, "Front", &mut r.geometry.front);
            let mut height = r.geometry.height.is_some();
            if ui.toggle(&mut height, "Measured height") {
                r.geometry.height = height.then_some(Length::In(14.0));
                changed = true;
            }
            if let Some(v) = &mut r.geometry.height {
                changed |= ui.length_field("Height", v);
            }
        });
        self.dirty |= changed;
    }
    pub fn tracking_ui(&mut self, ui: &mut Form) {
        let Some(r) = &mut self.draft else { return };
        let mut changed = false;
        ui.panel(|ui| {
            ui.strong("Tracking origin");
            changed |= ui.vec3_length(
                "Offset in survey frame (X, Y, Z)",
                &mut r.geometry.tracking_origin,
                ["X", "Y", "Z"],
            );
        });
        if changed {
            self.dirty = true;
        }
        if let Some(err) = self.validation_error() {
            ui.colored_label(ui.p.red, err);
        }
        if !self.message.is_empty() {
            ui.colored_label(ui.p.yellow, &self.message);
        }
    }

    /// Surveyed / `robot.yaml` devices list and compact add/edit wizard.
    pub fn devices_ui(&mut self, ui: &mut Form, config: &mut super::sim_config::SimConfigPanel) {
        let Some(r) = &mut self.draft else {
            return;
        };
        // Rebase the port picker on current wiring, including unsaved CAD edits.
        if self.cad && self.wiring_revision != Some(config.revision) {
            if let Some(bundle) = config.bundle() {
                r.devices = bundle.description().devices;
                self.wiring_revision = Some(config.revision);
                self.reserved_component_ids = cad_ids(bundle);
            }
        }
        if !self.cad {
            self.dirty |= super::wiring::yaml_ui(ui, r, self.legacy);
        }
        let changed = devices::devices_ui(
            ui,
            r,
            &mut self.wizard,
            self.cad.then_some(&self.reserved_component_ids),
        );
        if changed {
            if self.cad {
                self.wiring_revision = None;
                self.message = config
                    .update_devices(r)
                    .err()
                    .map(|e| e.to_string())
                    .unwrap_or_default();
            } else {
                self.dirty = true
            }
        }
        if !self.message.is_empty() {
            ui.colored_label(ui.p.red, &self.message);
        }
        if let Some(err) = self.validation_error() {
            ui.colored_label(ui.p.red, err);
        }
    }
}
