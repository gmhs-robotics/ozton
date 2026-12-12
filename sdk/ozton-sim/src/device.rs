//! V5 Smart Devices

use core::ffi::c_int;

pub use vex_sdk::{V5_DeviceT, V5_DeviceType};

use crate::sim::{
    config::{PORT_IMU, port_device_type},
    handle_from_index, port_from_handle, world,
};

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicesGetNumber() -> u32 {
    23
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicesGetNumberByType(device_type: V5_DeviceType) -> u32 {
    (1..=21)
        .filter(|&port| port_device_type(port) == device_type)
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

#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGetStatus(devices: *mut V5_DeviceType) -> i32 {
    if devices.is_null() {
        return -1;
    }
    for i in 0..21usize {
        // SAFETY: caller provides a V5_MAX_DEVICE_PORTS (>= 21) buffer.
        unsafe {
            *devices.add(i) = port_device_type(i + 1);
        }
    }
    21
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGetTimestamp(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    let Ok(w) = world().lock() else {
        return 0;
    };
    if let Some(d) = w.sensors.distance_for_port(port) {
        return d.timestamp_ms;
    }
    if port == PORT_IMU {
        return w.sensors.imu.ready_timestamp_ms;
    }
    if port_device_type(port) == V5_DeviceType::kDeviceTypeAbsEncSensor {
        return w.rotations[port - 1].timestamp_ms;
    }
    w.elapsed_ms().max(1)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGenericValueGet(_device: V5_DeviceT) -> i32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceTypeGetByIndex(index: u32) -> V5_DeviceType {
    port_device_type((index as usize) + 1)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceButtonStateGet() -> c_int {
    0
}
