//! V5 Rotation Sensor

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

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncPositionGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .rotations
                .get(&(port as u8))
                .map(|r| r.position_cdeg)
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncVelocityGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .rotations
                .get(&(port as u8))
                .map(|r| r.velocity_cdeg_s)
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncAngleGet(device: V5_DeviceT) -> i32 {
    vexDeviceAbsEncPositionGet(device).rem_euclid(36000)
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
    let Some(port) = port_from_handle(device) else {
        return false;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .rotations
                .get(&(port as u8))
                .map(|r| r.reverse)
        })
        .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncStatusGet(_device: V5_DeviceT) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceAbsEncDataRateSet(_device: V5_DeviceT, _rate: u32) {}
