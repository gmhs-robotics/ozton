//! V5 Optical Sensor C ABI stubs (optical sensors are not modeled on this branch).

use core::ffi::c_double;

use vex_sdk::V5_DeviceT;
pub use vex_sdk::{V5_DeviceOpticalGesture, V5_DeviceOpticalRaw, V5_DeviceOpticalRgb};

use crate::sim::{port_from_handle, world};

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalHueGet(_device: V5_DeviceT) -> c_double {
    0.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalSatGet(_device: V5_DeviceT) -> c_double {
    0.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalBrightnessGet(_device: V5_DeviceT) -> c_double {
    0.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalProximityGet(_device: V5_DeviceT) -> i32 {
    0
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceOpticalRgbGet(
    _device: V5_DeviceT,
    data: *mut V5_DeviceOpticalRgb,
) {
    if !data.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *data = V5_DeviceOpticalRgb::default();
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalLedPwmSet(_device: V5_DeviceT, _value: i32) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalLedPwmGet(_device: V5_DeviceT) -> i32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalStatusGet(_device: V5_DeviceT) -> u32 {
    0
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceOpticalRawGet(
    _device: V5_DeviceT,
    data: *mut V5_DeviceOpticalRaw,
) {
    if !data.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *data = V5_DeviceOpticalRaw::default();
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalModeSet(device: V5_DeviceT, mode: u32) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.optical_cfg.entry(port as u8).or_default().mode = mode;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalModeGet(device: V5_DeviceT) -> u32 {
    let Some(port) = port_from_handle(device) else {
        return 0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| w.optical_cfg.get(&(port as u8)).map(|c| c.mode))
        .unwrap_or(0)
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDeviceOpticalGestureGet(
    _device: V5_DeviceT,
    pData: *mut V5_DeviceOpticalGesture,
) -> u32 {
    if !pData.is_null() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *pData = V5_DeviceOpticalGesture::default();
        }
    }
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalGestureEnable(device: V5_DeviceT) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.optical_cfg.entry(port as u8).or_default().gesture_enabled = true;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalGestureDisable(device: V5_DeviceT) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.optical_cfg.entry(port as u8).or_default().gesture_enabled = false;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalProximityThreshold(device: V5_DeviceT, value: i32) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.optical_cfg
            .entry(port as u8)
            .or_default()
            .proximity_threshold = value;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalIntegrationTimeSet(device: V5_DeviceT, timeMs: c_double) {
    if let Some(port) = port_from_handle(device)
        && let Ok(mut w) = world().lock()
    {
        w.optical_cfg
            .entry(port as u8)
            .or_default()
            .integration_time_ms = timeMs.clamp(3.0, 712.0);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDeviceOpticalIntegrationTimeGet(device: V5_DeviceT) -> c_double {
    let Some(port) = port_from_handle(device) else {
        return 103.0;
    };
    world()
        .lock()
        .ok()
        .and_then(|w| {
            w.optical_cfg
                .get(&(port as u8))
                .map(|c| c.integration_time_ms)
        })
        .unwrap_or(103.0)
}
