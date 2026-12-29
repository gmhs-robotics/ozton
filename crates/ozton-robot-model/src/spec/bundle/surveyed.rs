use ozton_robot::{DeviceKind, Length};

use super::{
    super::{MotorSpec, SensorKind, SensorSpec},
    Attachment, RobotCadBundle,
};
use crate::motor::MotorGearset;

impl RobotCadBundle {
    pub(super) fn add_surveyed_devices(
        &self,
        tracking_origin: [Length; 3],
        motors: &mut Vec<MotorSpec>,
        sensors: &mut Vec<SensorSpec>,
    ) {
        for (id, part) in &self.hardware.components {
            let Attachment::Surveyed { body, joint } = &part.attachment else {
                continue;
            };
            let Some(device) = part.device() else {
                continue;
            };
            let name = device.display_label(id);
            if device.kind == DeviceKind::Motor {
                motors.push(MotorSpec {
                    id: id.clone(),
                    name,
                    port: device.port,
                    gearset: device
                        .gearset
                        .map(MotorGearset::from_robot_kind)
                        .unwrap_or_default(),
                    reversed: false,
                    firmware_reversed: device.reversed,
                    joint_id: joint.clone(),
                });
                continue;
            }
            let kind = match device.kind {
                DeviceKind::Radio => SensorKind::Radio,
                DeviceKind::Inertial => SensorKind::Imu,
                DeviceKind::Distance => SensorKind::Distance,
                DeviceKind::Rotation => SensorKind::Rotation {
                    joint_id: joint.clone().unwrap_or_default(),
                    revs_per_rad: 1.0 / core::f64::consts::TAU,
                },
                DeviceKind::Motor => unreachable!(),
            };
            let origin = if Some(body.as_str()) == self.constraints.chassis_id() {
                tracking_origin
            } else {
                [Length::ZERO; 3]
            };
            let (mount_m, mount_rpy_rad) = device.mount.map_or(([0.0; 3], [0.0; 3]), |mount| {
                (mount.rebased_xyz(origin), [0.0, 0.0, mount.yaw.radians()])
            });
            sensors.push(SensorSpec {
                id: id.clone(),
                name,
                port: device.port,
                body_id: body.clone(),
                mount_m,
                mount_rpy_rad,
                reversed: device.reversed,
                kind,
            });
        }
    }
}
