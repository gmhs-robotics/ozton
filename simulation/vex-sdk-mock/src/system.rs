//! VEXos System Functions

use core::ffi::{VaList, c_char, c_void};

pub use vex_sdk::{
    EX_SIG_MAGIC, V5_SIG_MAGIC, V5_SIG_OPTIONS_EXIT, V5_SIG_OPTIONS_INDG, V5_SIG_OPTIONS_NONE,
    V5_SIG_OPTIONS_THDG, V5_SIG_OWNER_PARTNER, V5_SIG_OWNER_SYS, V5_SIG_OWNER_VEX,
    V5_SIG_TYPE_USER, date, time, vcodesig,
};

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexPrivateApiDisable(_sig: u32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexStdlibMismatchError(_installed_version: u32, _required_version: u32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexScratchMemoryLock() -> bool {
    false
}
#[unsafe(no_mangle)]
pub extern "C" fn vexScratchMemoryUnock() {}

#[unsafe(no_mangle)]
pub extern "C" fn vexSystemTimeGet() -> u32 {
    world().lock().map(|w| w.elapsed_ms()).unwrap_or(0)
}

/// # Safety
/// A non-null pointer must be aligned and writable for one SDK time value.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexGettime(output: *mut time) {
    if !output.is_null() {
        let now = ::time::OffsetDateTime::now_utc();
        // SAFETY: The caller supplies a writable SDK time value.
        unsafe {
            output.write(time {
                ti_hour: now.hour(),
                ti_min: now.minute(),
                ti_sec: now.second(),
                ti_hund: (now.millisecond() / 10) as u8,
            });
        }
    }
}

/// # Safety
/// A non-null pointer must be aligned and writable for one SDK date value.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexGetdate(output: *mut date) {
    if !output.is_null() {
        let now = ::time::OffsetDateTime::now_utc();
        // SAFETY: The caller supplies a writable SDK date value.
        unsafe {
            output.write(date {
                da_year: u16::try_from(now.year() - 1980).unwrap_or_default(),
                da_day: now.day(),
                da_mon: now.month() as u8,
            });
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSystemMemoryDump() {}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemDigitalIO(_pin: u32, _value: u32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemStartupOptions() -> u32 {
    0
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemExitRequest() {
    crate::sim::exit_request()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSystemHighResTimeGet() -> u64 {
    world().lock().map(|w| w.elapsed_us()).unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSystemPowerupTimeGet() -> u64 {
    vexSystemHighResTimeGet()
}

#[unsafe(no_mangle)]
pub extern "C" fn vexSystemLinkAddrGet() -> u32 {
    0
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemTimerGet(_timer: u32) -> u32 {
    0
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemUsbStatus() -> u32 {
    0x3
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemTimerStop() {}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemTimerClearInterrupt() {}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemTimerReinitForRtos(
    _priority: u32,
    _handler: extern "C" fn(data: *mut c_void),
) -> i32 {
    0
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemApplicationIRQHandler(_ulICCIAR: u32) {}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemWatchdogReinitRtos() -> i32 {
    0
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemWatchdogGet() -> u32 {
    0
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemUndefinedException() {
    std::process::abort();
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemFIQInterrupt() {
    std::process::abort();
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemIRQInterrupt() {
    std::process::abort();
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemSWInterrupt() {
    std::process::abort();
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemDataAbortInterrupt() {
    std::process::abort();
}
#[unsafe(no_mangle)]
pub extern "C" fn vexSystemPrefetchAbortInterrupt() {
    std::process::abort();
}

/// # Safety
/// Follow the C format and variadic argument contract. This mock returns -1 without accessing buffers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vex_vprintf(_format: *const c_char, _args: VaList) -> i32 {
    -1
}
/// # Safety
/// Follow the C format and variadic argument contract. This mock returns -1 without accessing buffers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vex_vsprintf(
    _out: *mut c_char,
    _format: *const c_char,
    _args: VaList,
) -> i32 {
    -1
}
/// # Safety
/// Follow the C format and variadic argument contract. This mock returns -1 without accessing buffers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vex_vsnprintf(
    _out: *mut c_char,
    _max_len: u32,
    _format: *const c_char,
    _args: VaList,
) -> i32 {
    -1
}
/// # Safety
/// Follow the C format and variadic argument contract. This mock returns -1 without accessing buffers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vex_printf(_format: *const c_char, _args: ...) -> i32 {
    -1
}
/// # Safety
/// Follow the C format and variadic argument contract. This mock returns -1 without accessing buffers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vex_sprintf(_out: *mut c_char, _format: *const c_char, _args: ...) -> i32 {
    -1
}
/// # Safety
/// Follow the C format and variadic argument contract. This mock returns -1 without accessing buffers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vex_snprintf(
    _out: *mut c_char,
    _max_len: u32,
    _format: *const c_char,
    _args: ...
) -> i32 {
    -1
}
/// # Safety
/// No caller preconditions beyond the SDK system ABI. This stub returns version zero.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexSystemVersion() -> u32 {
    0
}
/// # Safety
/// No caller preconditions beyond the SDK system ABI. This stub returns version zero.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn vexStdlibVersion() -> u32 {
    0
}
