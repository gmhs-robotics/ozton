//! CTE Workcell Pneumatics C ABI stubs (pneumatics are not modeled on this branch).

pub use vex_sdk::V5_DevicePneumaticCtrl;
use vex_sdk::V5_DeviceT;

use crate::sim::world;

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDevicePneumaticActuationStatusGet(
    _device: V5_DeviceT,
    ac1: *mut u16,
    ac2: *mut u16,
    ac3: *mut u16,
    ac4: *mut u16,
) -> u32 {
    for ptr in [ac1, ac2, ac3, ac4] {
        if !ptr.is_null() {
            // SAFETY: caller provides valid pointers when non-null.
            unsafe {
                *ptr = 0;
            }
        }
    }
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCompressorSet(_device: V5_DeviceT, bState: bool) {
    if let Ok(mut w) = world().lock() {
        w.pneumatic_compressor = bState;
    }
}

/// # Safety
/// A non-null control pointer must be aligned and readable as an initialized control value.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDevicePneumaticCtrlSet(
    _device: V5_DeviceT,
    pCtrl: *mut V5_DevicePneumaticCtrl,
) {
    if pCtrl.is_null() {
        return;
    }
    // SAFETY: caller provides a valid pointer when non-null.
    let ctrl = unsafe { *pCtrl };
    if let Ok(mut w) = world().lock() {
        w.pneumatic_pwm = ctrl.comp_pwm;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCylinderPwmSet(
    _device: V5_DeviceT,
    _id: u32,
    _bState: bool,
    pwm: u8,
) {
    if let Ok(mut w) = world().lock() {
        w.pneumatic_pwm = pwm;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCylinderSet(_device: V5_DeviceT, _id: u32, _bState: bool) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticPwmGet(_device: V5_DeviceT) -> u32 {
    world()
        .lock()
        .map(|w| u32::from(w.pneumatic_pwm))
        .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticPwmSet(_device: V5_DeviceT, pwm: u8) {
    if let Ok(mut w) = world().lock() {
        w.pneumatic_pwm = pwm;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticStatusGet(_device: V5_DeviceT) -> u32 {
    0
}
