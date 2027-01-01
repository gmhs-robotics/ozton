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
    pub fn read(_project: &Path, model: &Path) -> Result<Self, DescriptionError> {
        let mut doc = FirmwareModel::read(model)?;
        let calibration = doc.calibration.take().unwrap_or_default();
        calibration.validate()?;
        Self::resolve(doc, calibration)
    }

    pub fn preview(
        document: serde_json::Value,
        profile: Calibration,
    ) -> Result<Self, DescriptionError> {
        Self::resolve(serde_json::from_value(document)?, profile)
    }

    pub fn hardware(&self) -> Result<crate::wiring::Hardware<'_>, DescriptionError> {
        match self {
            Self::Ports(robot, _) => robot.hardware(None),
            Self::Differential(drive) => drive.robot.hardware(Some(drive)),
        }
    }

    pub(super) fn resolve(
        doc: FirmwareModel,
        profile: Calibration,
    ) -> Result<Self, DescriptionError> {
        let mode = doc.hardware.drivetrain.mode;
        if mode == DriveMode::Differential {
            return DifferentialHardware::resolve(&doc, profile).map(Self::Differential);
        }
        let robot = doc.robot()?;
        profile.check_hardware(&robot)?;
        if mode == DriveMode::Auto
            && let Ok(drive) = DifferentialHardware::detect(&doc, robot.clone(), profile.clone())
        {
            // Only an incomplete mechanical assembly can fall back to individual
            // devices. An ownership error must fail in every mode.
            drive.robot.hardware(Some(&drive))?;
            return Ok(Self::Differential(drive));
        }
        Ok(Self::Ports(robot, profile))
    }
}
