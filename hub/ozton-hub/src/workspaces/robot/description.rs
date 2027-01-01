//! CAD hardware description editor.
use std::path::{Path, PathBuf};

use ozton_robot::Robot;
use ozton_robot_model::RobotCadBundle;

use crate::Form;

mod devices;
mod icons {
    use ozton_robot::{DeviceKind, MotorKind};
    pub(super) fn motor_ratio_label(kind: MotorKind) -> (&'static str, &'static str) {
        match kind {
            MotorKind::Red => ("36:1", "100 rpm"),
            MotorKind::Green => ("18:1", "200 rpm"),
            MotorKind::Blue => ("6:1", "600 rpm"),
            MotorKind::Exp => ("EXP", "5.5W"),
        }
    }

    pub(super) fn device_title(kind: DeviceKind) -> &'static str {
        match kind {
            DeviceKind::Motor => "Motor",
            DeviceKind::Rotation => "Rotation",
            DeviceKind::Inertial => "Inertial",
            DeviceKind::Distance => "Distance",
            DeviceKind::Radio => "Radio",
        }
    }

    pub(super) fn device_subtitle(kind: DeviceKind) -> &'static str {
        match kind {
            DeviceKind::Motor => "V5 Smart Motor",
            DeviceKind::Rotation => "Rotation Sensor",
            DeviceKind::Inertial => "IMU / Heading",
            DeviceKind::Distance => "Range Sensor",
            DeviceKind::Radio => "V5 Radio Link",
        }
    }
}

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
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
        match RobotCadBundle::load_from_project(root) {
            Ok(bundle) => {
                self.reserved_component_ids = cad_ids(&bundle);
                self.root = Some(root.to_owned());
                self.draft = Some(bundle.description());
            }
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

    pub fn identity_ui(&mut self, ui: &mut Form) {
        if let Some(robot) = &mut self.draft {
            ui.label("Robot name");
            self.dirty |= ui.text(&mut robot.name, "Robot name");
        }
    }

    pub fn tracking_ui(&mut self, ui: &mut Form) {
        let Some(r) = &mut self.draft else { return };
        let mut changed = false;
        ui.stack(|ui| {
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
            r.wiring.clone_from(&bundle.hardware.wiring);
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
