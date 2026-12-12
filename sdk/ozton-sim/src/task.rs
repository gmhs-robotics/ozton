//! VEXos Task Scheduler Functions -> advances the 1000 Hz physics simulator.

use core::ffi::{c_char, c_int, c_void};

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskAdd(
    _callback: unsafe extern "C" fn() -> c_int,
    _interval: c_int,
    _label: *const c_char,
) {
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskGetCallbackAndId(_index: u32, _callback_id: *mut c_int) -> *mut c_void {
    core::ptr::null_mut()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskSleep(time: u32) {
    if time > 0 {
        if crate::sim::clock::is_sprint() {
            for _ in 0..time {
                vexTasksRun();
            }
            return;
        }
        crate::sim::clock::real_sleep_us(u64::from(time) * 1000);
    }
    vexTasksRun();
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTaskHardwareConcurrency() -> i32 {
    1
}

#[unsafe(no_mangle)]
pub extern "C" fn vexBackgroundProcessing() {
    vexTasksRun();
}

#[unsafe(no_mangle)]
pub extern "C" fn vexTasksRun() {
    if let Ok(mut w) = world().lock() {
        w.step_to_now();
    }
}
