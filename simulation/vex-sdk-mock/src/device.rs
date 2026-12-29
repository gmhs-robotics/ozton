//! V5 Smart Devices

use core::ffi::c_int;

pub use vex_sdk::{V5_DeviceT, V5_DeviceType};

use crate::sim::{INTERNAL_ADI_PORT, handle_from_index, port_from_handle, world};

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicesGetNumber() -> u32 {
    23
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicesGetNumberByType(device_type: V5_DeviceType) -> u32 {
    let Ok(w) = world().lock() else {
        return 0;
    };
    (1..=21)
        .filter(|&port| w.port_device_type(port) == device_type)
        .count() as u32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicesGet() -> V5_DeviceT {
    handle_from_index(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGetByIndex(index: u32) -> V5_DeviceT {
    handle_from_index(index)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceFlagsGetByIndex(_index: u32) -> u32 {
    0
}

/// # Safety
/// A non-null buffer must hold at least 22 writable, aligned device entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGetStatus(devices: *mut V5_DeviceType) -> i32 {
    if devices.is_null() {
        return -1;
    }
    let Ok(w) = world().lock() else {
        return -1;
    };
    for i in 0..21usize {
        // SAFETY: caller provides a V5_MAX_DEVICE_PORTS (>= 22) buffer.
        unsafe {
            *devices.add(i) = w.port_device_type(i + 1);
        }
    }
    // Index 21 corresponds to Brain built-in ADI ports (port 22).
    // SAFETY: V5_MAX_DEVICE_PORTS is 32, so index 21 is within bounds.
    unsafe {
        *devices.add(INTERNAL_ADI_PORT - 1) = V5_DeviceType::kDeviceTypeAdiSensor;
    }
    22
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGetTimestamp(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    let Ok(w) = world().lock() else {
        return 0;
    };
    let port_u8 = port as u8;
    if let Some(d) = w.physics.sensors.distances.get(&port_u8) {
        return d.timestamp_ms;
    }
    if let Some(imu) = w.physics.sensors.imus.get(&port_u8) {
        return imu.ready_timestamp_ms;
    }
    if let Some(rot) = w.physics.sensors.rotations.get(&port_u8) {
        return rot.timestamp_ms;
    }
    if w.physics.robot.motors.iter().any(|m| m.port == port_u8) {
        return w
            .physics
            .sensors
            .encoders
            .get(&port_u8)
            .map_or(1, |s| s.timestamp_ms.max(1));
    }
    w.elapsed_ms().max(1)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericValueGet(_device: V5_DeviceT) -> i32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceTypeGetByIndex(index: u32) -> V5_DeviceType {
    let Ok(w) = world().lock() else {
        return V5_DeviceType::kDeviceTypeNoSensor;
    };
    w.port_device_type((index as usize) + 1)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceButtonStateGet() -> c_int {
    0
}
