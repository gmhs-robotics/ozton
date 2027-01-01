//! Hardware fields shared by the CAD model, host tools, and firmware generation.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

use serde::{Deserialize, Serialize};

use crate::{
    DescriptionError, Device, DeviceKind, Geometry, Length, MotorKind, Mount, Robot,
    calibration::Calibration,
};

mod differential;
pub use differential::{DifferentialHardware, DriveMotor, TrackingSensor};

pub const ROBOT_VERSION: u32 = 1;
pub const ROBOT_FILE: &str = "robot.ozton";

/// Direct Smart Port wiring on this robot's V5 Brain, keyed by physical component ID.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CadHardware {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drivetrain: Option<DriveSetup>,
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
    #[serde(default)]
    calibration: Option<Calibration>,
    schema_version: u32,
    name: String,
    hardware: CadHardware,
    constraints: Option<Bounds>,
    #[serde(default)]
    configuration: Configuration,
}

impl FirmwareModel {
    fn read(path: &Path) -> Result<Self, DescriptionError> {
        let document: FirmwareModel = serde_json::from_value(crate::document::read(path)?)?;
        if document.schema_version != ROBOT_VERSION {
            return Err(DescriptionError::Validation(format!(
                "firmware requires robot schema version {ROBOT_VERSION}"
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
        robot.hardware(None)?;
        Ok(robot)
    }
}

/// Read typed Smart Port wiring without claiming any devices for a drive.
pub fn read_firmware_model(path: &Path) -> Result<Robot, DescriptionError> {
    FirmwareModel::read(path)?.robot()
}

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

    fn resolve(doc: FirmwareModel, profile: Calibration) -> Result<Self, DescriptionError> {
        if doc.hardware.drivetrain.is_some() {
            return DifferentialHardware::resolve(&doc, profile).map(Self::Differential);
        }
        let robot = doc.robot()?;
        profile.check_hardware(&robot)?;
        Ok(Self::Devices(robot, profile))
    }
}

#[derive(Deserialize, Default, Clone, Copy)]
#[serde(default)]
pub struct Frame {
    pub position_in_onshape_m: [f64; 3],
    pub yaw_in_onshape_rad: f64,
}

impl Frame {
    pub fn point(self, [x, y, z]: [f64; 3]) -> [f64; 3] {
        let [ox, oy, oz] = self.position_in_onshape_m;
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [
            c * (x - ox) + s * (y - oy),
            -s * (x - ox) + c * (y - oy),
            z - oz,
        ]
    }

    /// Preserve the simulator's minimum footprint for incomplete imports.
    pub fn geometry(self, min: [f64; 3], max: [f64; 3], tracking_origin: [Length; 3]) -> Geometry {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for x in [min[0], max[0]] {
            for y in [min[1], max[1]] {
                for z in [min[2], max[2]] {
                    let p = self.point([x, y, z]);
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
            }
        }
        Geometry {
            left: Length::M((-lo[0]).max(0.05)),
            right: Length::M(hi[0].max(0.05)),
            rear: Length::M((-lo[1]).max(0.05)),
            front: Length::M(hi[1].max(0.05)),
            height: Some(Length::M(hi[2].max(0.08))),
            tracking_origin,
        }
    }
}

pub fn wheel_center(wheels: impl Iterator<Item = ([f64; 3], f64)>) -> Option<[f64; 3]> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 2];
    for (center, radius) in wheels {
        for i in 0..2 {
            lo[i] = lo[i].min(center[i]);
            hi[i] = hi[i].max(center[i]);
        }
        lo[2] = lo[2].min(center[2] - radius);
    }
    lo[2]
        .is_finite()
        .then(|| [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, lo[2]])
}

#[derive(Deserialize)]
struct Wheel {
    #[serde(default)]
    body_id: String,
    #[serde(default)]
    spin_axis_onshape: [f64; 3],
    occurrence: Vec<String>,
    center_onshape_m: [f64; 3],
    radius_m: f64,
}

#[derive(Deserialize)]
struct Bounds {
    default_drivetrain_origin: Frame,
    cad_bounds_min_onshape_m: [f64; 3],
    cad_bounds_max_onshape_m: [f64; 3],
    wheels: Vec<Wheel>,
    #[serde(flatten)]
    mechanism: differential::Mechanism,
}

#[derive(Default, Deserialize)]
struct Configuration {
    #[serde(flatten)]
    assignments: differential::Assignments,
    drivetrain_origin: Option<Frame>,
    drive_wheels: Option<BTreeSet<Vec<String>>>,
}

impl Bounds {
    fn frame(&self, config: &Configuration) -> Frame {
        config.drivetrain_origin.unwrap_or_else(|| {
            let mut frame = self.default_drivetrain_origin;
            if let Some(point) = config.drive_wheels.as_ref().and_then(|paths| {
                wheel_center(
                    self.wheels
                        .iter()
                        .filter(|w| paths.contains(&w.occurrence))
                        .map(|w| (w.center_onshape_m, w.radius_m)),
                )
            }) {
                frame.position_in_onshape_m = point;
            }
            frame
        })
    }

    fn project(&self, config: &Configuration, saved: Option<Geometry>) -> Geometry {
        self.frame(config).geometry(
            self.cad_bounds_min_onshape_m,
            self.cad_bounds_max_onshape_m,
            saved.map_or([Length::ZERO; 3], |g| g.tracking_origin),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheel_frame_rotates_bounds_without_losing_survey_offset() {
        let frame = Frame {
            position_in_onshape_m: wheel_center(
                [([-0.1, 0., 0.1], 0.1), ([0.1, 0., 0.1], 0.1)].into_iter(),
            )
            .unwrap(),
            yaw_in_onshape_rad: std::f64::consts::FRAC_PI_2,
        };
        let g = frame.geometry([-0.1, -0.2, 0.], [0.2, 0.3, 0.4], [Length::M(0.01); 3]);
        assert!((g.left.metres() - 0.2).abs() < 1e-10);
        assert!((g.front.metres() - 0.1).abs() < 1e-10);
        assert_eq!(g.tracking_origin[0], Length::M(0.01));
    }
}
