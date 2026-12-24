//! VEXos Task Scheduler Functions -> advances the 1000 Hz physics simulator.

use core::ffi::{c_char, c_int, c_void};

use crate::sim::{clock, world};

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
    if time == 0 {
        return vexTasksRun();
    }
    // A sleeping task still needs physics, controller input and scene updates.
    let simulator = world();
    let wake = clock::now_ns() + u64::from(time) * 1_000_000;
    loop {
        let Ok(mut sim) = simulator.lock() else {
            return;
        };
        let now = clock::now_ns();
        if now >= wake && (sim.next_step_ns > wake || clock::is_sprint()) {
            return;
        }
        if !clock::is_sprint() && now < sim.next_step_ns {
            let wait_ns = sim.next_step_ns.min(wake) - now;
            drop(sim);
            clock::sleep_us(wait_ns.div_ceil(1_000));
        } else {
            sim.step_to_now();
        }
    }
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
