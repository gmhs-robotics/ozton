//! Resolve one differential assembly for both host path planning and firmware.
//! Neither consumer owns a separate set of wheel or motor measurements.
mod sensors;
mod transmission;
mod wheels;

use std::{collections::BTreeSet, path::Path};

use transmission::Transmission;
pub(super) use transmission::{Assignments, Mechanism};

use super::{Attachment, FirmwareModel};
use crate::{DescriptionError, DeviceKind, MotorKind, Robot, calibration::Calibration};

fn invalid(message: impl Into<String>) -> DescriptionError {
    DescriptionError::Validation(format!("differential drivetrain: {}", message.into()))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveMotor {
    pub port: u8,
    pub wheel_turns_per_motor_turn: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackingSensor {
    Imu(u8),
    Wheel { port: u8, diameter_m: f64 },
    Range(u8),
}
impl TrackingSensor {
    pub fn port(self) -> u8 {
        match self {
            Self::Imu(port) | Self::Wheel { port, .. } | Self::Range(port) => port,
        }
    }
}

pub struct DifferentialHardware {
    pub name: String,
    pub robot: Robot,
    pub motor_balance: bool,
    pub calibration: Calibration,
    pub track_width_m: f64,
    pub wheel_diameter_m: f64,
    pub left: Vec<DriveMotor>,
    pub right: Vec<DriveMotor>,
    pub sensors: Vec<TrackingSensor>,
    pub drive_wheels: BTreeSet<Vec<String>>,
}

impl DifferentialHardware {
    /// Read Hub's wheel selection, wiring, effective mates and measured corrections.
    pub fn read(project: &Path, bundle: &Path) -> Result<Self, DescriptionError> {
        let path = project.join(bundle);
        let doc = FirmwareModel::read(&path)?;
        Self::resolve(&doc, Calibration::from_document(&path)?.unwrap_or_default())
    }

    /// Resolve an unsaved Hub model through the same projection as firmware.
    pub fn preview(
        document: serde_json::Value,
        profile: Calibration,
    ) -> Result<Self, DescriptionError> {
        Self::resolve(&serde_json::from_value(document)?, profile)
    }

    pub(super) fn resolve(
        doc: &FirmwareModel,
        calibration: Calibration,
    ) -> Result<Self, DescriptionError> {
        let robot = doc.robot()?;
        calibration.check_hardware(&robot)?;
        let setup = doc
            .hardware
            .drivetrain
            .as_ref()
            .ok_or_else(|| invalid("create a drivetrain in Hub"))?;
        let mut members = BTreeSet::new();
        for id in setup.members() {
            if !members.insert(id) {
                return Err(invalid(format!("duplicate assignment '{id}'")));
            }
            if !robot.devices.contains_key(id) {
                return Err(invalid(format!("missing or unwired component '{id}'")));
            }
        }
        let cad = doc
            .constraints
            .as_ref()
            .ok_or_else(|| invalid("CAD constraints required"))?;
        let transmission = Transmission::new(&cad.mechanism, &doc.configuration.assignments)?;
        let wheels = wheels::Wheels::resolve(cad, &doc.configuration, &transmission)?;
        let mut sides = [vec![], vec![]];
        for (side, ids) in [&setup.left, &setup.right].into_iter().enumerate() {
            for id in ids {
                let part = &doc.hardware.components[id];
                if part.kind != DeviceKind::Motor {
                    return Err(invalid(format!("'{id}' is not a motor")));
                }
                let port = robot.devices[id].port;
                let shaft = transmission
                    .part(id, true, &part.attachment)?
                    .ok_or_else(|| invalid(format!("motor on port {port} needs a joint")))?;
                let Some(&(actual, turns)) = wheels.drive.get(&shaft.group) else {
                    return Err(invalid(format!(
                        "motor on port {port} is not connected to a selected wheel"
                    )));
                };
                if actual != side {
                    return Err(invalid(format!(
                        "motor on port {port} is on the opposite side"
                    )));
                }
                let ratio = (turns / shaft.ratio).abs();
                if !ratio.is_finite() || ratio <= 0. {
                    return Err(invalid(format!("invalid motor ratio on port {port}")));
                }
                sides[side].push(DriveMotor {
                    port,
                    wheel_turns_per_motor_turn: ratio,
                });
            }
        }
        for side in &mut sides {
            if side.is_empty() {
                return Err(invalid(
                    "both sides need motors connected to the selected drive wheels in Hub",
                ));
            }
            // Keep like cartridges together and the gearing paired with its port.
            side.sort_by_key(|m| {
                (
                    robot
                        .devices
                        .values()
                        .any(|d| d.port == m.port && d.gearset == Some(MotorKind::Exp)),
                    m.port,
                )
            });
        }
        let sensors = sensors::resolve(
            &doc.hardware,
            cad,
            &transmission,
            &setup.tracking,
            &wheels,
            &calibration,
        )?;
        let [left, right] = sides;
        let drive = Self {
            name: setup.name.clone(),
            robot,
            motor_balance: setup.motor_balance,
            track_width_m: calibration.track_width_m.unwrap_or(wheels.width),
            wheel_diameter_m: calibration.drive_diameter_m.unwrap_or(wheels.diameter),
            left,
            right,
            sensors,
            drive_wheels: wheels.occurrences,
            calibration,
        };
        drive.robot.hardware(Some(&drive))?;
        Ok(drive)
    }
}

#[cfg(test)]
mod tests;
