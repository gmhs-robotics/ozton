//! CAD hardware description editor.
use std::{
    fs,
    path::{Path, PathBuf},
};

use ozton_robot::Robot;
use ozton_robot_model::RobotCadBundle;

use crate::Form;

mod devices;
mod icons;

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
    baseline: String,
    reserved_component_ids: std::collections::BTreeSet<String>,
    wiring_revision: Option<u64>,
    draft: Option<Robot>,
    pub dirty: bool,
    wizard: Option<devices::Wizard>,
    message: String,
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
        match fs::read_to_string(&path)
            .map_err(crate::HubError::from)
            .and_then(|source| {
                let bundle = RobotCadBundle::load_from_dir(
                    &RobotCadBundle::bundle_dir_for_project(root),
                    Some(root),
                )?;
                self.reserved_component_ids = cad_ids(&bundle);
                Ok((source, bundle.description()))
            }) {
            Ok((source, robot)) => {
                self.root = Some(root.to_owned());
                self.baseline = source;
                self.draft = Some(robot);
            }
            Err(crate::HubError::Io(error))
                if error.kind() == std::io::ErrorKind::NotFound && !path.exists() => {}
            Err(error) => self.message = error.to_string(),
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
        r.validate_model().err().map(|error| error.to_string())
    }

    pub fn save_draft(&mut self) -> Result<Robot, crate::HubError> {
        let root = self.root.as_ref().ok_or("No project")?;
        let draft = self.draft.as_ref().ok_or("No description")?;
        let path = ozton_robot_model::project_description_path(root);
        if fs::read_to_string(&path)? != self.baseline {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        let directory = RobotCadBundle::bundle_dir_for_project(root);
        let mut bundle = RobotCadBundle::load_from_dir(&directory, Some(root))?;
        bundle.update_description(draft)?;
        bundle.save()?;
        let robot = bundle.description();
        self.baseline = fs::read_to_string(path)?;
        self.draft = Some(robot.clone());
        self.reserved_component_ids = cad_ids(&bundle);
        self.dirty = false;
        self.message.clear();
        Ok(robot)
    }

    pub fn identity_ui(&mut self, ui: &mut Form) {
        if let Some(robot) = &mut self.draft {
            ui.label("Robot name");
            self.dirty |= ui.text(&mut robot.name, "Robot name");
        }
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

    pub fn devices_ui(&mut self, ui: &mut Form, config: &mut super::sim_config::SimConfigPanel) {
        let Some(r) = &mut self.draft else {
            return;
        };
        // Rebase the port picker on current wiring, including unsaved CAD edits.
        if let (true, Some(bundle)) = (
            self.wiring_revision != Some(config.revision),
            config.bundle(),
        ) {
            r.devices = bundle.description().devices;
            self.wiring_revision = Some(config.revision);
            self.reserved_component_ids = cad_ids(bundle);
        }
        let changed = devices::devices_ui(ui, r, &mut self.wizard, &self.reserved_component_ids);
        if changed {
            self.wiring_revision = None;
            self.message = config
                .update_devices(r)
                .err()
                .map(|e| e.to_string())
                .unwrap_or_default();
        }
        if !self.message.is_empty() {
            ui.colored_label(ui.p.red, &self.message);
        }
        if let Some(err) = self.validation_error() {
            ui.colored_label(ui.p.red, err);
        }
    }
}
