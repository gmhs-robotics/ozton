use std::path::Path;

use serde::{Deserialize, Serialize};

use super::{DescriptionError, DifferentialHardware, FirmwareModel, Robot};
use crate::calibration::Calibration;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DriveSetup {
    pub name: String,
    pub left: Vec<String>,
    pub right: Vec<String>,
    #[serde(default)]
    pub tracking: Vec<String>,
    pub motor_balance: bool,
}

impl DriveSetup {
    pub fn members(&self) -> impl Iterator<Item = &String> {
        self.left.iter().chain(&self.right).chain(&self.tracking)
    }

    pub fn remap(&mut self, old: &str, new: &str) {
        for id in self
            .left
            .iter_mut()
            .chain(&mut self.right)
            .chain(&mut self.tracking)
        {
            if id == old {
                *id = new.into();
            }
        }
    }
}

pub enum FirmwareHardware {
    Devices(Robot, Calibration),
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
            Self::Devices(robot, _) => robot.hardware(None),
            Self::Differential(drive) => drive.robot.hardware(Some(drive)),
        }
    }

    pub(super) fn resolve(
        doc: FirmwareModel,
        profile: Calibration,
    ) -> Result<Self, DescriptionError> {
        if doc.hardware.drivetrain.is_some() {
            return DifferentialHardware::resolve(&doc, profile).map(Self::Differential);
        }
        let robot = doc.robot()?;
        profile.check_hardware(&robot)?;
        Ok(Self::Devices(robot, profile))
    }
}
