//! Hardware fields shared by the CAD model, host tools, and firmware generation.

use std::{collections::BTreeMap, fs, path::Path};

use serde::{Deserialize, Serialize};

use crate::{DescriptionError, Device, DeviceKind, Geometry, MotorKind, Mount, Robot};

mod differential;
mod geometry;
mod setup;
pub use differential::{DifferentialHardware, DriveMotor, TrackingSensor};
pub use geometry::{Frame, wheel_center};
pub use setup::{DriveMode, DriveSetup, FirmwareHardware};

pub const OZCAD_SCHEMA_VERSION: u32 = 2;
pub const OZCAD_MODEL_FILE: &str = "bundle.json";

/// Direct Smart Port wiring on this robot's V5 Brain, keyed by physical component ID.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CadHardware {
    #[serde(default, skip_serializing_if = "DriveSetup::is_default")]
    pub drivetrain: DriveSetup,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wiring: Option<crate::wiring::Wiring>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry: Option<Geometry>,
    #[serde(default, deserialize_with = "crate::wiring::unique_ids")]
    pub components: BTreeMap<String, HardwareComponent>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct HardwareComponent {
    pub attachment: Attachment,
    /// Smart Port on the robot's Brain. A missing port represents an unwired component.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub smart_port: Option<u8>,
    pub kind: DeviceKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gearset: Option<MotorKind>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub reversed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount: Option<Mount>,
}

impl HardwareComponent {
    pub fn unwired_cad(kind: DeviceKind, gearset: Option<MotorKind>) -> Self {
        Self {
            attachment: Attachment::Cad,
            smart_port: None,
            kind,
            gearset,
            reversed: false,
            label: None,
            mount: None,
        }
    }

    pub fn from_device(attachment: Attachment, device: Device) -> Self {
        Self {
            attachment,
            smart_port: Some(device.port),
            kind: device.kind,
            gearset: device.gearset,
            reversed: device.reversed,
            label: device.label,
            mount: device.mount,
        }
    }

    pub fn device(&self) -> Option<Device> {
        Some(Device {
            port: self.smart_port?,
            kind: self.kind,
            gearset: self.gearset,
            reversed: self.reversed,
            label: self.label.clone(),
            mount: self.mount,
        })
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Attachment {
    /// This component's ID is its CAD component ID. CAD supplies the mounting and mates.
    Cad,
    /// A physical component with a surveyed mount and/or joint instead of CAD geometry.
    Surveyed {
        body: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        joint: Option<String>,
    },
    /// Wiring is known, but the component has no physical representation in the simulator.
    Unmodeled,
}

#[derive(Deserialize)]
struct FirmwareModel {
    schema_version: u32,
    name: String,
    hardware: CadHardware,
    constraints: Option<geometry::Bounds>,
    #[serde(default)]
    configuration: geometry::Configuration,
}

impl FirmwareModel {
    fn read(path: &Path) -> Result<Self, DescriptionError> {
        let bytes = fs::read(path).map_err(|source| DescriptionError::Io {
            path: path.to_owned(),
            source,
        })?;
        let document: FirmwareModel = serde_json::from_slice(&bytes)?;
        if document.schema_version != OZCAD_SCHEMA_VERSION {
            return Err(DescriptionError::Validation(format!(
                "firmware requires .ozcad schema version {OZCAD_SCHEMA_VERSION}"
            )));
        }
        Ok(document)
    }
    fn robot(&self) -> Result<Robot, DescriptionError> {
        let document = self;
        let mut robot = Robot::draft(document.name.clone());
        robot.geometry = document
            .constraints
            .as_ref()
            .map(|bounds| bounds.project(&document.configuration, document.hardware.geometry))
            .or(document.hardware.geometry)
            .ok_or_else(|| {
                DescriptionError::Validation("missing CAD constraints and hardware geometry".into())
            })?;
        let hardware = &document.hardware;
        robot.wiring = hardware.wired_fields()?;
        for (id, part) in &hardware.components {
            if let Some(device) = part.device() {
                robot.devices.insert(id.clone(), device);
            }
        }
        if robot.wiring.is_none() {
            robot.validate_model()?;
            robot.devices = robot
                .devices
                .into_values()
                .map(|d| (format!("port_{}", d.port), d))
                .collect();
        } else {
            robot.hardware(None)?;
        }
        Ok(robot)
    }
}

/// Read typed Smart Port wiring without claiming any devices for a drive.
pub fn read_firmware_model(path: &Path) -> Result<Robot, DescriptionError> {
    FirmwareModel::read(path)?.robot()
}

/// Hub's contact tolerance for inferring the wheels on the floor.
pub fn ground_wheel(center_z: f64, radius: f64, ground: f64) -> bool {
    center_z - radius <= ground + 0.001
}
