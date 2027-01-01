//! Choose mounted observations independently of the motor output groups.

use super::{
    Calibration, DescriptionError, DeviceKind, TrackingSensor, Transmission, invalid,
    wheels::Wheels,
};
use crate::assembly::{CadHardware, geometry::Bounds};

pub(super) fn resolve(
    hardware: &CadHardware,
    cad: &Bounds,
    transmission: &Transmission<'_>,
    tracking: &[String],
    wheels: &Wheels,
    calibration: &Calibration,
) -> Result<Vec<TrackingSensor>, DescriptionError> {
    let mut sensors = Vec::new();
    for id in tracking {
        let part = &hardware.components[id];
        let port = part
            .smart_port
            .ok_or_else(|| invalid(format!("unwired tracking source '{id}'")))?;
        if part.mount.is_none() {
            return Err(invalid(format!("tracking source '{id}' needs a mount")));
        }
        match part.kind {
            DeviceKind::Inertial => {
                sensors.push(TrackingSensor::Imu(port));
            }
            DeviceKind::Distance => {
                sensors.push(TrackingSensor::Range(port));
            }
            DeviceKind::Rotation => {
                let shaft = transmission
                    .part(id, false, &part.attachment)?
                    .ok_or_else(|| invalid(format!("tracking source '{id}' needs a shaft")))?;
                for (motor_id, motor) in &hardware.components {
                    if motor.kind == DeviceKind::Motor
                        && motor.smart_port.is_some()
                        && transmission
                            .part(motor_id, true, &motor.attachment)?
                            .is_some_and(|motor_shaft| motor_shaft.group == shaft.group)
                    {
                        return Err(invalid(format!(
                            "tracking wheel '{id}' is powered by '{motor_id}'"
                        )));
                    }
                }
                let diameter_m = wheels
                    .tracking_diameter(cad, transmission, shaft)?
                    .ok_or_else(|| invalid(format!("'{id}' needs a passive tracking wheel")))?;
                sensors.push(TrackingSensor::Wheel { port, diameter_m });
            }
            _ => return Err(invalid(format!("invalid tracking source '{id}'"))),
        }
    }
    sensors.sort_by_key(|s| match s {
        TrackingSensor::Imu(_) => 0,
        TrackingSensor::Wheel { .. } => 1,
        TrackingSensor::Range(_) => 2,
    });
    if sensors
        .iter()
        .filter(|s| matches!(s, TrackingSensor::Imu(_)))
        .count()
        > 1
    {
        return Err(invalid("select at most one tracking IMU"));
    }
    // TrackingSources implements tuples up to 12 entries, including drive encoders.
    if sensors.len() >= 12 {
        return Err(invalid("select at most 11 sensors in Tracking sources"));
    }
    let wheel_count = sensors
        .iter()
        .filter(|s| matches!(s, TrackingSensor::Wheel { .. }))
        .count();
    if calibration
        .wheel_lever_m
        .keys()
        .any(|i| usize::from(*i) >= wheel_count)
    {
        return Err(invalid(
            "tracking wheel calibration no longer matches the mounted sensors",
        ));
    }
    Ok(sensors)
}
