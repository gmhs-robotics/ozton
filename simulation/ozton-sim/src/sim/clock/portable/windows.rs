//! Link the simulated robot's Instant to physics. Read host time separately
//! so measuring a step never recursively calls the virtual counter.
use std::{sync::OnceLock, time::Duration};

#[link(name = "kernel32")]
unsafe extern "system" {
    fn GetModuleHandleA(name: *const u8) -> *mut std::ffi::c_void;
    fn GetProcAddress(module: *mut std::ffi::c_void, name: *const u8) -> *mut std::ffi::c_void;
    fn QueryPerformanceFrequency(frequency: *mut i64) -> i32;
}

pub(super) fn elapsed() -> Duration {
    type ReadCounter = unsafe extern "system" fn(*mut i64) -> i32;
    static SYSTEM: OnceLock<ReadCounter> = OnceLock::new();
    let read = SYSTEM.get_or_init(|| {
        // SAFETY: kernel32 stays loaded for the process lifetime. Resolve the system
        // counter directly, bypassing the mock linked into the robot executable.
        unsafe {
            let module = GetModuleHandleA(c"kernel32.dll".as_ptr().cast());
            assert!(!module.is_null());
            let symbol = GetProcAddress(module, c"QueryPerformanceCounter".as_ptr().cast());
            assert!(!symbol.is_null());
            std::mem::transmute::<*mut std::ffi::c_void, ReadCounter>(symbol)
        }
    });
    let mut ticks = 0;
    // SAFETY: ticks is writable and the function has the QueryPerformanceCounter ABI.
    let ok = unsafe { read(&mut ticks) };
    assert_ne!(ok, 0, "cannot read system performance counter");
    let ns = ticks as u128 * 1_000_000_000 / u128::from(ticks_per_second());
    Duration::from_nanos(ns as u64)
}

fn ticks_per_second() -> u64 {
    static FREQUENCY: OnceLock<u64> = OnceLock::new();
    *FREQUENCY.get_or_init(|| {
        let mut hz = 0;
        // SAFETY: hz is writable. This frequency is fixed at system boot.
        let ok = unsafe { QueryPerformanceFrequency(&mut hz) };
        assert!(ok != 0 && hz > 0, "performance counter unavailable");
        hz as u64
    })
}

// MSVC imports the counter through a function pointer, MinGW calls it directly.
#[cfg(target_env = "msvc")]
#[unsafe(export_name = "__imp_QueryPerformanceCounter")]
static COUNTER: unsafe extern "system" fn(*mut i64) -> i32 = counter;

#[cfg_attr(
    not(target_env = "msvc"),
    unsafe(export_name = "QueryPerformanceCounter")
)]
unsafe extern "system" fn counter(out: *mut i64) -> i32 {
    if out.is_null() {
        return 0;
    }
    let ticks = u128::from(super::super::now_ns()) * u128::from(ticks_per_second()) / 1_000_000_000;
    // SAFETY: the caller supplies a writable LARGE_INTEGER.
    unsafe { out.write(ticks as i64) };
    1
}
