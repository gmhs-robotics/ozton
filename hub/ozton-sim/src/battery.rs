//! V5 Smart Battery

use core::ffi::c_double;

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryVoltageGet() -> i32 {
    world()
        .lock()
        .map(|w| (w.physics.battery_v * 1000.0).round() as i32)
        .unwrap_or(12800)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryCurrentGet() -> i32 {
    world()
        .lock()
        .map(|w| (w.physics.battery_current_a * 1000.0).round() as i32)
        .unwrap_or(1000)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryTemperatureGet() -> c_double {
    22.0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryCapacityGet() -> c_double {
    85.0
}
