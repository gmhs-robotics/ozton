//! V5 Smart Battery (backed by `ozton-simulator`'s real LiFePO4 voltage, discharge, thermal & brownout model).

use core::ffi::c_double;

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryVoltageGet() -> i32 {
    world()
        .lock()
        .map(|w| (w.physics.battery.terminal_v * 1000.0).round() as i32)
        .unwrap_or(12800)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryCurrentGet() -> i32 {
    world()
        .lock()
        .map(|w| (w.physics.battery.current_a * 1000.0).round() as i32)
        .unwrap_or(450)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryTemperatureGet() -> c_double {
    world()
        .lock()
        .map(|w| w.physics.battery.temperature_c)
        .unwrap_or(24.0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBatteryCapacityGet() -> c_double {
    world()
        .lock()
        .map(|w| w.physics.battery.capacity_pct())
        .unwrap_or(100.0)
}
