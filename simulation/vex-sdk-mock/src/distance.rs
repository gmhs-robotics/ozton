//! V5 Distance Sensor

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;

use crate::sim::{port_from_handle, world};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceDistanceDistanceGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 9999;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .distances
                .get(&(port as u8))
                .map(|d| d.distance_mm)
        })
        .unwrap_or(9999)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceDistanceConfidenceGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .distances
                .get(&(port as u8))
                .map(|d| d.confidence)
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceDistanceStatusGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .distances
                .get(&(port as u8))
                .map(|d| d.status)
        })
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceDistanceObjectSizeGet(device: V5_DeviceT) -> i32 {
    let Some(port) = port_from_handle(device) else {
        return -1;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.physics
                .sensors
                .distances
                .get(&(port as u8))
                .map(|d| d.object_size)
        })
        .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceDistanceObjectVelocityGet(_device: V5_DeviceT) -> c_double {
    0.0
}
