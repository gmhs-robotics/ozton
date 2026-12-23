use super::{CadSensorKind, DrivetrainOrigin, MotorGearset, RobotCadBundle};
use crate::spec::{BatteryDeviceSpec, BrainDeviceSpec, MotorSpec, SensorKind, SensorSpec};

impl RobotCadBundle {
    pub(super) fn compile_devices(
        &self,
        origin: DrivetrainOrigin,
        chassis_id: &str,
    ) -> (Vec<MotorSpec>, Vec<SensorSpec>) {
        let tracking_origin = self
            .hardware
            .geometry
            .map_or([ozton_robot::Length::ZERO; 3], |geometry| {
                geometry.tracking_origin
            });

        let mut motors = self.compile_motors();
        let mut sensors = self.compile_sensors(origin, chassis_id, tracking_origin);
        self.add_surveyed_devices(tracking_origin, &mut motors, &mut sensors);

        (motors, sensors)
    }

    fn compile_motors(&self) -> Vec<MotorSpec> {
        let mut motors = Vec::with_capacity(self.constraints.motors.len());
        for m in &self.constraints.motors {
            let Some(device) = self.hardware.components.get(&m.id) else {
                continue;
            };
            let Some(port) = device.smart_port else {
                continue;
            };
            let ov = self.overrides.motor_assignments.get(&m.id);
            let joint_id = match ov.and_then(|o| o.joint_id.as_ref()) {
                Some(explicit) => explicit.clone(),
                None => m.auto_revolute_joint_id.clone(),
            };
            let gearset = device
                .gearset
                .map(MotorGearset::from_robot_kind)
                .unwrap_or(m.default_gearset);
            motors.push(MotorSpec {
                id: m.id.clone(),
                name: device.label.clone().unwrap_or_else(|| m.name.clone()),
                port,
                gearset,
                reversed: ov.and_then(|o| o.reversed).unwrap_or(false),
                firmware_reversed: device.reversed,
                joint_id,
            });
        }

        motors
    }

    fn compile_sensors(
        &self,
        origin: DrivetrainOrigin,
        chassis_id: &str,
        tracking_origin: [ozton_robot::Length; 3],
    ) -> Vec<SensorSpec> {
        let mut sensors = Vec::with_capacity(self.constraints.sensors.len());
        for s in &self.constraints.sensors {
            let Some(device) = self.hardware.components.get(&s.id) else {
                continue;
            };
            let Some(port) = device.smart_port else {
                continue;
            };
            let ov = self.overrides.sensor_overrides.get(&s.id);
            let pos_onshape = ov
                .and_then(|o| o.position_onshape_m)
                .unwrap_or(s.position_onshape_m);
            let mut rpy = ov
                .and_then(|o| o.rpy_onshape_rad)
                .unwrap_or(s.rpy_onshape_rad);
            let mut mount_m = if s.body_id == chassis_id {
                rpy[2] -= origin.yaw_in_onshape_rad;
                origin.point_to_drivetrain(pos_onshape)
            } else {
                pos_onshape
            };
            if let Some(mount) = device.mount
                && matches!(s.kind, CadSensorKind::Distance | CadSensorKind::Imu)
                && s.body_id == chassis_id
            {
                mount_m = mount.rebased_xyz(tracking_origin);
                rpy = [0.0, 0.0, mount.yaw.radians()];
            }
            let kind = match s.kind {
                CadSensorKind::Radio => SensorKind::Radio,
                CadSensorKind::Imu => SensorKind::Imu,
                CadSensorKind::Distance => SensorKind::Distance,
                CadSensorKind::Rotation => {
                    let jid = match ov.and_then(|o| o.joint_id.as_ref()) {
                        Some(Some(id)) => id.clone(),
                        Some(None) => String::new(),
                        None => s.auto_revolute_joint_id.clone().unwrap_or_default(),
                    };
                    SensorKind::Rotation {
                        joint_id: jid,
                        revs_per_rad: 1.0 / core::f64::consts::TAU,
                    }
                }
            };
            sensors.push(SensorSpec {
                id: s.id.clone(),
                name: device.label.clone().unwrap_or_else(|| s.name.clone()),
                port,
                body_id: s.body_id.clone(),
                mount_m,
                mount_rpy_rad: rpy,
                reversed: ov.and_then(|o| o.reversed).unwrap_or(device.reversed),
                kind,
            });
        }

        sensors
    }

    pub(super) fn compile_brain(
        &self,
        origin: DrivetrainOrigin,
        chassis_id: &str,
    ) -> Option<BrainDeviceSpec> {
        if let Some(cad_brain) = &self.constraints.detected_brain {
            let screen = cad_brain.screen.clone().map(|mut s| {
                if s.body_id == chassis_id {
                    s.center_m = origin.point_to_drivetrain(s.center_m);
                    s.right_axis = origin.vector_to_drivetrain(s.right_axis);
                    s.down_axis = origin.vector_to_drivetrain(s.down_axis);
                    s.normal_axis = origin.vector_to_drivetrain(s.normal_axis);
                }
                s
            });
            Some(BrainDeviceSpec {
                body_id: Some(cad_brain.body_id.clone()),
                occurrence: cad_brain.occurrence.clone(),
                screen,
            })
        } else if self.overrides.include_brain {
            Some(BrainDeviceSpec {
                screen: self.overrides.brain_screen.clone(),
                ..Default::default()
            })
        } else {
            None
        }
    }

    pub(super) fn compile_battery(&self) -> Option<BatteryDeviceSpec> {
        if let Some(cad_bat) = &self.constraints.detected_battery {
            Some(BatteryDeviceSpec {
                body_id: Some(cad_bat.body_id.clone()),
                occurrence: cad_bat.occurrence.clone(),
                model: self.overrides.battery_model,
            })
        } else if self.overrides.include_battery {
            Some(BatteryDeviceSpec {
                model: self.overrides.battery_model,
                ..Default::default()
            })
        } else {
            None
        }
    }
}
