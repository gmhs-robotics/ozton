//! V5 Rotation Sensor

use ozton_simulator::physics::RotationSensorState;
use vex_sdk::V5_DeviceT;

use crate::sim::{port_from_handle, world};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncReset(device: V5_DeviceT) {
    vexDeviceAbsEncPositionSet(device, 0);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncPositionSet(device: V5_DeviceT, position: i32) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.physics.set_rotation_position_cdeg(port as u8, position);
    }
}

fn rotation_sample(device: V5_DeviceT) -> Option<RotationSensorState> {
    let port = port_from_handle(device)? as u8;
    world()
        .lock()
        .ok()?
        .physics
        .sensors
        .rotations
        .get(&port)
        .copied()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncPositionGet(device: V5_DeviceT) -> i32 {
    rotation_sample(device).map_or(0, |r| r.position_cdeg)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncVelocityGet(device: V5_DeviceT) -> i32 {
    // V5 returns whole degrees per second, unlike the position counter.
    rotation_sample(device).map_or(0, |r| (f64::from(r.velocity_cdeg_s) / 100.).round() as i32)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncAngleGet(device: V5_DeviceT) -> i32 {
    rotation_sample(device).map_or(0, absolute_angle)
}

pub(crate) fn absolute_angle(sample: RotationSensorState) -> i32 {
    // The software position origin doesn't move the shaft. Remove it from
    // the same latched sample before wrapping, even at the i32 limits.
    let shaft_cdeg = f64::from(sample.position_cdeg) - sample.offset_cdeg;
    shaft_cdeg.rem_euclid(36_000.0) as i32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncReverseFlagSet(device: V5_DeviceT, value: bool) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    if let Ok(mut w) = world().lock() {
        w.physics.set_rotation_reverse(port as u8, value);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncReverseFlagGet(device: V5_DeviceT) -> bool {
    rotation_sample(device).is_some_and(|r| r.reverse)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncStatusGet(_device: V5_DeviceT) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncDataRateSet(device: V5_DeviceT, rate: u32) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut world) = world().lock()
    {
        world.physics.set_rotation_interval_ms(port as u8, rate);
    }
}
