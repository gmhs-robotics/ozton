//! Read-only motion capture independent of the slower health report.
use ozton_log::{Value, shaft};
use vex_sdk::{
    V5_DeviceT, V5MotorGearset, vexDeviceAbsEncReverseFlagGet, vexDeviceMotorGearingGet,
    vexDeviceMotorReverseFlagGet,
};
use vexide::smart::motor::Gearset;

use super::*;

/// The SDK uses the configured cartridge's ticks for counts, including
/// software-tared positions and position controller targets.
pub(super) unsafe fn degrees_per_unit(device: V5_DeviceT) -> f64 {
    // SAFETY: the caller checked the port type and handle.
    unsafe {
        match vexDeviceMotorEncoderUnitsGet(device) {
            V5MotorEncoderUnits::kMotorEncoderDegrees => 1.,
            V5MotorEncoderUnits::kMotorEncoderRotations => 360.,
            V5MotorEncoderUnits::kMotorEncoderCounts => match vexDeviceMotorGearingGet(device) {
                gear @ (V5MotorGearset::kMotorGearSet_06
                | V5MotorGearset::kMotorGearSet_18
                | V5MotorGearset::kMotorGearSet_36) => {
                    360. / f64::from(Gearset::from(gear).ticks_per_revolution())
                }
                _ => f64::NAN,
            },
            _ => f64::NAN,
        }
    }
}

pub fn sample_shafts(frame: Frame, block: &mut Vec<u8>) {
    block.clear();
    for (index, kind) in devices().into_iter().take(21).enumerate() {
        let sensor = kind == V5_DeviceType::kDeviceTypeAbsEncSensor;
        if !(sensor && channel_enabled("ROTATION")
            || kind == V5_DeviceType::kDeviceTypeMotorSensor && channel_enabled("MOTOR"))
        {
            continue;
        }
        // SAFETY: read-only calls on a non-null Smart Port of the matching type.
        let (position, velocity, voltage, reversed) = unsafe {
            let device = vexDeviceGetByIndex(index as u32);
            if device.is_null() {
                continue;
            }
            if sensor {
                let (position, velocity) = rotation_degrees(
                    vexDeviceAbsEncPositionGet(device),
                    vexDeviceAbsEncVelocityGet(device),
                );
                (
                    position,
                    velocity,
                    f32::NAN,
                    vexDeviceAbsEncReverseFlagGet(device),
                )
            } else {
                (
                    vexDeviceMotorPositionGet(device) * degrees_per_unit(device),
                    vexDeviceMotorActualVelocityGet(device) * 6.,
                    vexDeviceMotorVoltageGet(device) as f32 / 1000.,
                    vexDeviceMotorReverseFlagGet(device),
                )
            }
        };
        shaft::Sample {
            port: (index + 1) as u8,
            rotation_sensor: sensor,
            reversed,
            position: position.to_radians() as f32,
            velocity: velocity.to_radians() as f32,
            voltage,
        }
        .append(block);
    }
    if !block.is_empty() {
        frame.typed(
            ozton_diagnostics::serial::Level::Debug,
            shaft::KIND,
            [(shaft::FIELD, Value::Bytes(block))],
        );
    }
}

#[test]
fn v5_rotation_position_and_speed_have_different_units() {
    // A shaft moving at -900 deg/s advances -18 deg in a 20 ms frame.
    let (start, speed) = rotation_degrees(-38_496, -900);
    let (end, _) = rotation_degrees(-40_296, -900);
    assert!((end - start - speed * 0.020).abs() < 1e-9);
}
