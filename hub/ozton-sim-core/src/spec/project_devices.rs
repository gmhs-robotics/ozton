//! Resolve Brain-port wiring bindings (`device_bindings`) against the project's `robot.yaml`.

use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::{Device, DeviceKind, Robot};

use super::{SensorKind, SensorSpec, SimRobotSpec, SpecError};
use crate::motor::MotorGearset;

impl SensorSpec {
    pub fn project_device_kind(&self) -> Option<DeviceKind> {
        match self.kind {
            SensorKind::Radio => Some(DeviceKind::Radio),
            SensorKind::Imu => Some(DeviceKind::Inertial),
            SensorKind::Distance => Some(DeviceKind::Distance),
            SensorKind::Rotation { .. } => Some(DeviceKind::Rotation),
        }
    }
}

impl SimRobotSpec {
    /// Apply saved Brain-port wiring bindings (`robot.yaml`) onto CAD components.
    ///
    /// Also adds logical Brain-wired sensors declared in `robot.yaml` (such as an IMU or
    /// surveyed Distance sensor) that are not yet modeled as CAD parts, using their
    /// drivetrain-origin-relative mounts.
    pub fn with_project_devices(mut self, robot: &Robot) -> Result<Self, SpecError> {
        robot.validate()?;

        let mut bindings = self.device_bindings.clone();
        let mut used_devices = BTreeSet::new();
        let mut find = |id: &str, kind: Option<DeviceKind>| -> Result<Option<&Device>, SpecError> {
            let Some(name) = bindings.remove(id) else {
                return Ok(None);
            };
            let device = robot.devices.get(&name).ok_or_else(|| {
                SpecError::Validation(format!(
                    "CAD component '{id}' is bound to missing device '{name}'"
                ))
            })?;
            if Some(device.kind) != kind {
                return Err(SpecError::Validation(format!(
                    "CAD component '{id}' cannot use device '{name}' of kind {:?}",
                    device.kind
                )));
            }
            if !used_devices.insert(name.clone()) {
                return Err(SpecError::Validation(format!(
                    "multiple CAD components are bound to device '{name}'"
                )));
            }
            Ok(Some(device))
        };

        let mut ports = BTreeMap::new();
        for motor in &mut self.motors {
            if let Some(device) = find(&motor.id, Some(DeviceKind::Motor))? {
                motor.port = device.port;
                motor.firmware_reversed = device.reversed;
                if let Some(gearset) = device.gearset {
                    motor.gearset = MotorGearset::from_robot_kind(gearset);
                }
            }
            reserve_port(&mut ports, motor.port, &motor.id)?;
        }

        for sensor in &mut self.sensors {
            if let Some(device) = find(&sensor.id, sensor.project_device_kind())? {
                sensor.port = device.port;
                sensor.reversed = device.reversed;
                if let Some(mount) = device.mount
                    && matches!(sensor.kind, SensorKind::Distance | SensorKind::Imu)
                    && self
                        .bodies
                        .iter()
                        .any(|body| body.id == sensor.body_id && body.is_chassis)
                {
                    sensor.mount_m = mount.rebased_xyz(robot.geometry.tracking_origin);
                    sensor.mount_rpy_rad = [0.0, 0.0, mount.yaw.radians()];
                }
            }
            reserve_port(&mut ports, sensor.port, &sensor.id)?;
        }

        if let Some((id, _)) = bindings.first_key_value() {
            return Err(SpecError::Validation(format!(
                "binding references missing CAD component '{id}'"
            )));
        }

        // Attach non-CAD Brain-wired sensors declared in `robot.yaml` (e.g. IMU, surveyed Distance, Radio)
        // so standalone robots can run full localization & telemetry even before those parts are modeled in CAD.
        for (name, device) in &robot.devices {
            if used_devices.contains(name) {
                continue;
            }
            let kind = match device.kind {
                DeviceKind::Inertial => SensorKind::Imu,
                DeviceKind::Distance => SensorKind::Distance,
                DeviceKind::Radio => SensorKind::Radio,
                DeviceKind::Motor | DeviceKind::Rotation => continue,
            };
            if ports.contains_key(&device.port) {
                continue;
            }
            let (mount_m, mount_rpy_rad) = device.mount.map_or(([0.0; 3], [0.0; 3]), |mount| {
                (
                    mount.rebased_xyz(robot.geometry.tracking_origin),
                    [0.0, 0.0, mount.yaw.radians()],
                )
            });
            let id = format!("config_{name}");
            reserve_port(&mut ports, device.port, &id)?;
            self.sensors.push(SensorSpec {
                id,
                name: device.display_label(name),
                port: device.port,
                body_id: "chassis".into(),
                mount_m,
                mount_rpy_rad,
                reversed: device.reversed,
                kind,
            });
        }

        Ok(self)
    }
}

fn reserve_port(
    ports: &mut BTreeMap<u8, String>,
    port: u8,
    id: &str,
) -> Result<(), SpecError> {
    if let Some(other) = ports.insert(port, id.to_owned()) {
        return Err(SpecError::Validation(format!(
            "CAD components '{other}' and '{id}' use smart port {port}; check their device bindings"
        )));
    }
    Ok(())
}
