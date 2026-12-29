//! V5 GPS C ABI stubs (GPS sensors are not modeled on this branch).

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_DeviceGpsAttitude, V5_DeviceGpsQuaternion, V5_DeviceGpsRaw};

use crate::sim::{port_from_handle, world};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsReset(device: V5_DeviceT) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.gps_cfg.entry(port as u8).or_default().rotation_offset_deg = 0.0;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsHeadingGet(_device: V5_DeviceT) -> c_double {
    0.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsDegreesGet(_device: V5_DeviceT) -> c_double {
    0.0
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGpsQuaternionGet(
    _device: V5_DeviceT,
    data: *mut V5_DeviceGpsQuaternion,
) {
    if !data.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *data = V5_DeviceGpsQuaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            };
        }
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGpsAttitudeGet(
    _device: V5_DeviceT,
    data: *mut V5_DeviceGpsAttitude,
    _bRaw: bool,
) {
    if !data.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *data = V5_DeviceGpsAttitude::default();
        }
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGpsRawGyroGet(_device: V5_DeviceT, data: *mut V5_DeviceGpsRaw) {
    if !data.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *data = V5_DeviceGpsRaw::default();
        }
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGpsRawAccelGet(_device: V5_DeviceT, data: *mut V5_DeviceGpsRaw) {
    if !data.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *data = V5_DeviceGpsRaw::default();
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsStatusGet(_device: V5_DeviceT) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsModeSet(device: V5_DeviceT, mode: u32) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.gps_cfg.entry(port as u8).or_default().mode = mode;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsModeGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.gps_cfg.get(&(port as u8)).map(|c| c.mode))
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsDataRateSet(_device: V5_DeviceT, _rate: u32) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsOriginSet(device: V5_DeviceT, ox: c_double, oy: c_double) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        let cfg = w.gps_cfg.entry(port as u8).or_default();
        cfg.origin_x = ox;
        cfg.origin_y = oy;
    }
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceGpsOriginGet(
    device: V5_DeviceT,
    ox: *mut c_double,
    oy: *mut c_double,
) {
    let Some(port) = port_from_handle(device) else {
        return;
    };
    let Ok(w) = world().lock() else {
        return;
    };
    let cfg = w.gps_cfg.get(&(port as u8)).copied().unwrap_or_default();
    if !ox.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *ox = cfg.origin_x;
        }
    }
    if !oy.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *oy = cfg.origin_y;
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsRotationSet(device: V5_DeviceT, value: c_double) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.gps_cfg.entry(port as u8).or_default().rotation_offset_deg = value;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsRotationGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 0.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.gps_cfg.get(&(port as u8)).map(|c| c.rotation_offset_deg))
        .unwrap_or(0.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsInitialPositionSet(
    _device: V5_DeviceT,
    _initial_x: c_double,
    _initial_y: c_double,
    _initial_rotation: c_double,
) {
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceGpsErrorGet(_device: V5_DeviceT) -> c_double {
    0.0
}
