//! Lean YAML hardware description editor (`robot.yaml`) and geometry projection.
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use ozton_robot::{self as d, Length, Robot};

use crate::Form;

mod devices;
mod icons;

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
    baseline: String,
    reserved_component_ids: std::collections::BTreeSet<String>,
    cad: bool,
    draft: Option<Robot>,
    pub dirty: bool,
    wizard: Option<devices::Wizard>,
    message: String,
    new_file: bool,
}

fn atomic_write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let parent = path.parent().unwrap_or(Path::new("."));
    let mut temp = tempfile::NamedTempFile::new_in(parent).map_err(|e| e.to_string())?;
    temp.write_all(bytes).map_err(|e| e.to_string())?;
    temp.as_file().sync_all().map_err(|e| e.to_string())?;
    temp.persist(path).map_err(|e| e.to_string())?;
    Ok(())
}

impl DescriptionEditor {
    pub fn open(&mut self, root: &Path) {
        *self = Self::default();
        let path = ozton_sim_core::project_description_path(root);
        self.cad = path
            .file_name()
            .is_some_and(|name| name == ozton_sim_core::BUNDLE_MANIFEST_FILE);
        if !path.exists() {
            return;
        }
        match fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|source| {
                let robot = if self.cad {
                    let bundle = ozton_sim_core::RobotCadBundle::load_from_dir(
                        &ozton_sim_core::RobotCadBundle::bundle_dir_for_project(root),
                        Some(root),
                    )
                    .map_err(|e| e.to_string())?;
                    self.reserved_component_ids =
                        bundle.hardware.components.keys().cloned().collect();
                    bundle.description()
                } else {
                    Robot::parse(&source).map_err(|e| e.to_string())?
                };
                Ok((source, robot))
            }) {
            Ok((source, robot)) => {
                self.root = Some(root.to_owned());
                self.baseline = source;
                self.draft = Some(robot);
            }
            Err(e) => self.message = e,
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

    pub fn select_device(&mut self, key: &str) {
        if let Some(device) = self.draft.as_ref().and_then(|robot| robot.devices.get(key)) {
            self.wizard = Some(devices::Wizard::edit(key, device));
        }
    }

    pub fn device_draft(&self) -> Option<(&str, &d::Device, u8)> {
        match &self.wizard {
            Some(devices::Wizard::Configure {
                editing_key,
                device,
                port,
                ..
            }) => Some((editing_key.as_deref().unwrap_or(""), device, *port)),
            _ => None,
        }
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

    pub fn save_draft(&mut self) -> Result<Robot, String> {
        let root = self.root.as_ref().ok_or("No project")?;
        let draft = self.draft.as_ref().ok_or("No description")?;
        let path = ozton_sim_core::project_description_path(root);
        if self.new_file {
            if path.exists() {
                return Err("Robot description already exists; reopen project".into());
            }
        } else if fs::read_to_string(&path).map_err(|e| e.to_string())? != self.baseline {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        if self.cad {
            let directory = ozton_sim_core::RobotCadBundle::bundle_dir_for_project(root);
            let mut bundle = ozton_sim_core::RobotCadBundle::load_from_dir(&directory, Some(root))
                .map_err(|e| e.to_string())?;
            bundle
                .update_description(draft)
                .map_err(|e| e.to_string())?;
            bundle.save().map_err(|e| e.to_string())?;
            let robot = bundle.description();
            self.baseline = fs::read_to_string(path).map_err(|e| e.to_string())?;
            self.draft = Some(robot.clone());
            self.reserved_component_ids = bundle.hardware.components.keys().cloned().collect();
            self.dirty = false;
            self.message.clear();
            return Ok(robot);
        }
        let source = if self.dirty {
            draft.to_yaml().map_err(|e| e.to_string())?
        } else {
            self.baseline.clone()
        };
        atomic_write(&path, source.as_bytes())?;
        self.baseline = source;
        self.new_file = false;
        self.dirty = false;
        self.message.clear();
        Ok(draft.clone())
    }

    /// Clean, compact chassis footprint & `(R, F, U)` tracking origin editor.
    pub fn geometry_ui(&mut self, ui: &mut Form) {
        let Some(r) = &mut self.draft else {
            return;
        };
        let mut changed = false;
        ui.panel(|ui| {
            ui.strong("Robot name");
            changed |= ui.text(&mut r.name, "Robot name");
        });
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
        ui.panel(|ui| {
            ui.strong("Tracking origin");
            changed |= ui.vec3_length(
                "Offset in survey frame (Right, Forward, Up)",
                &mut r.geometry.tracking_origin,
                ["R", "F", "U"],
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
    pub fn devices_ui(&mut self, ui: &mut Form) {
        let Some(r) = &mut self.draft else {
            return;
        };
        let changed = devices::devices_ui(
            ui,
            r,
            &mut self.wizard,
            self.cad.then_some(&self.reserved_component_ids),
        );
        if changed {
            self.dirty = true;
        }
        if let Some(err) = self.validation_error() {
            ui.colored_label(ui.p.red, err);
        }
    }
}
