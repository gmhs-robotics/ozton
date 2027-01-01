//! Choose mounted observations independently of the motor output groups.
use std::collections::BTreeSet;

use super::{
    Calibration, DescriptionError, DeviceKind, TrackingSensor, Transmission, invalid,
    wheels::Wheels,
};
use crate::assembly::{CadHardware, geometry::Bounds};

pub(super) fn resolve(
    hardware: &CadHardware,
    cad: &Bounds,
    transmission: &Transmission<'_>,
    powered: &BTreeSet<usize>,
    wheels: &Wheels,
    calibration: &Calibration,
) -> Result<Vec<TrackingSensor>, DescriptionError> {
    let mut sensors = Vec::new();
    for (id, part) in &hardware.components {
        let Some(port) = part.smart_port else {
            continue;
        };
        if part.mount.is_none() || hardware.drivetrain.excluded_sensors.contains(id) {
            continue;
        }
        match part.kind {
            DeviceKind::Inertial => {
                sensors.push(TrackingSensor::Imu(port));
            }
            DeviceKind::Distance => {
                sensors.push(TrackingSensor::Range(port));
            }
            DeviceKind::Rotation => {
                let Some(shaft) = transmission.part(id, false, &part.attachment)? else {
                    continue;
                };
                if !powered.contains(&shaft.group)
                    && let Some(diameter_m) = wheels.tracking_diameter(cad, transmission, shaft)?
                {
                    sensors.push(TrackingSensor::Wheel { port, diameter_m });
                }
            }
            _ => {}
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
        return Err(invalid(
            "multiple mounted IMUs require explicit tracking sources",
        ));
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
