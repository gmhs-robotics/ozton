//! Hub owns the wiring policy. A detected assembly never duplicates device data.
use std::{collections::BTreeSet, path::Path};

use serde::{Deserialize, Serialize};

use super::{DescriptionError, DifferentialHardware, FirmwareModel, Robot};
use crate::calibration::Calibration;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DriveMode {
    /// Use a complete differential assembly when detected. Keep raw ports otherwise.
    #[default]
    Auto,
    /// Require a valid differential assembly, even after a CAD reimport.
    Differential,
    /// Let firmware own the individual devices.
    Manual,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DriveSetup {
    pub mode: DriveMode,
    pub motor_balance: bool,
    /// Stable component IDs stay with their sensors when rewired.
    #[serde(skip_serializing_if = "BTreeSet::is_empty")]
    pub excluded_sensors: BTreeSet<String>,
}

impl Default for DriveSetup {
    fn default() -> Self {
        Self {
            mode: DriveMode::Auto,
            motor_balance: true,
            excluded_sensors: BTreeSet::new(),
        }
    }
}
impl DriveSetup {
    pub(super) fn is_default(&self) -> bool {
        self == &Self::default()
    }
}

pub enum FirmwareHardware {
    Ports(Robot, Calibration),
    Differential(DifferentialHardware),
}

impl FirmwareHardware {
    pub fn read(project: &Path, model: &Path) -> Result<Self, DescriptionError> {
        let doc = FirmwareModel::read(model)?;
        Self::resolve(doc, Calibration::read(project)?.unwrap_or_default())
    }

    pub(super) fn resolve(
        doc: FirmwareModel,
        profile: Calibration,
    ) -> Result<Self, DescriptionError> {
        let mode = doc.hardware.drivetrain.mode;
        if mode != DriveMode::Manual {
            match DifferentialHardware::resolve(&doc, profile.clone()) {
                Ok(drive) => return Ok(Self::Differential(drive)),
                Err(e) if mode == DriveMode::Differential => return Err(e),
                Err(_) => {}
            }
        }
        let robot = doc.robot()?;
        profile.check_hardware(&robot)?;
        Ok(Self::Ports(robot, profile))
    }
}
