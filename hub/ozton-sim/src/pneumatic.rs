//! CTE Workcell Pneumatics Control

pub use vex_sdk::V5_DevicePneumaticCtrl;
use vex_sdk::V5_DeviceT;

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticActuationStatusGet(
    _device: V5_DeviceT,
    ac1: *mut u16,
    ac2: *mut u16,
    ac3: *mut u16,
    ac4: *mut u16,
) -> u32 {
    let Ok(w) = world().lock() else {
        return 0;
    };
    let ptrs = [ac1, ac2, ac3, ac4];
    for (idx, ptr) in ptrs.into_iter().enumerate() {
        if !ptr.is_null() {
            let count = w
                .physics
                .pneumatics
                .cylinders
                .get(idx)
                .map(|c| c.actuation_count.min(u32::from(u16::MAX)) as u16)
                .unwrap_or(0);
            // SAFETY: caller provides valid pointers when non-null.
            unsafe {
                *ptr = count;
            }
        }
    }
    w.physics.pneumatics.cylinders.len() as u32
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCompressorSet(_device: V5_DeviceT, bState: bool) {
    if let Ok(mut w) = world().lock() {
        w.pneumatic_compressor = bState;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCtrlSet(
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
        for i in 0..4usize {
            let extended = (ctrl.flags & (1 << i)) != 0;
            w.physics.pneumatics.set_cylinder_by_index(i, extended);
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCylinderPwmSet(
    _device: V5_DeviceT,
    id: u32,
    bState: bool,
    pwm: u8,
) {
    if let Ok(mut w) = world().lock() {
        w.pneumatic_pwm = pwm;
        w.physics
            .pneumatics
            .set_cylinder_by_index(id as usize, bState);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDevicePneumaticCylinderSet(_device: V5_DeviceT, id: u32, bState: bool) {
    if let Ok(mut w) = world().lock() {
        w.physics
            .pneumatics
            .set_cylinder_by_index(id as usize, bState);
    }
}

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
    let Ok(w) = world().lock() else {
        return 0;
    };
    let mut status = 0u32;
    for (idx, cyl) in w.physics.pneumatics.cylinders.iter().take(4).enumerate() {
        if cyl.valve_extended {
            status |= 1 << idx;
        }
    }
    let psi = w
        .physics
        .pneumatics
        .reservoir_pressure_psi
        .round()
        .clamp(0.0, 255.0) as u32;
    status | (psi << 8)
}
