use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::{Device, DeviceKind, Robot};

use super::{RotationTarget, SensorKind, SensorSpec, SimRobotSpec, SpecError};
use crate::motor::MotorGearset;

impl SensorSpec {
    pub fn project_device_kind(&self) -> Option<DeviceKind> {
        if self.adi_port.is_some() {
            return None;
        }
        match self.kind {
            SensorKind::Radio => Some(DeviceKind::Radio),
            SensorKind::Imu => Some(DeviceKind::Inertial),
            SensorKind::Distance => Some(DeviceKind::Distance),
            SensorKind::Rotation { .. } => Some(DeviceKind::Rotation),
            _ => None,
        }
    }
}

impl SimRobotSpec {
    /// Resolve the saved CAD bindings using the current hardware description.
    pub fn with_project_devices(mut self, robot: &Robot) -> Result<Self, SpecError> {
        robot.validate()?;
        if self.device_bindings.is_empty() {
            return Ok(self);
        }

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
        let mut motor_ports = BTreeMap::new();
        for motor in &mut self.motors {
            let old_port = motor.port;
            if let Some(device) = find(&motor.id, Some(DeviceKind::Motor))? {
                motor.port = device.port;
                motor.reversed = device.reversed;
                if let Some(gearset) = device.gearset {
                    motor.gearset = MotorGearset::from_robot_kind(gearset);
                }
            }
            motor_ports.insert(old_port, motor.port);
            reserve_port(&mut ports, motor.port, &motor.id)?;
        }

        for sensor in &mut self.sensors {
            if let Some(device) = find(&sensor.id, sensor.project_device_kind())? {
                sensor.port = device.port;
                sensor.reversed = device.reversed;
                if let Some(mount) = device.mount
                    && matches!(sensor.kind, SensorKind::Distance)
                    && self
                        .bodies
                        .iter()
                        .any(|body| body.id == sensor.body_id && body.is_chassis)
                {
                    sensor.mount_m = mount.xyz();
                    sensor.mount_rpy_rad = [0.0, 0.0, mount.yaw.radians()];
                }
            }
            if sensor.port != 0 && sensor.adi_port.is_none() {
                reserve_port(&mut ports, sensor.port, &sensor.id)?;
            }
            if let SensorKind::Rotation {
                target: RotationTarget::MotorPort { motor_port, .. },
            } = &mut sensor.kind
                && let Some(new_port) = motor_ports.get(motor_port)
            {
                *motor_port = *new_port;
            }
        }
        if let Some((id, _)) = bindings.first_key_value() {
            return Err(SpecError::Validation(format!(
                "binding references missing CAD component '{id}'"
            )));
        }

        Ok(self)
    }
}

fn reserve_port<'a>(
    ports: &mut BTreeMap<u8, &'a str>,
    port: u8,
    id: &'a str,
) -> Result<(), SpecError> {
    if let Some(other) = ports.insert(port, id) {
        return Err(SpecError::Validation(format!(
            "CAD components '{other}' and '{id}' use smart port {port}; check their device bindings"
        )));
    }
    Ok(())
}
