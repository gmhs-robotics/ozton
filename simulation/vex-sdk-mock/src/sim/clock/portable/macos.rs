//! Rust's Instant uses CLOCK_UPTIME_RAW on Apple platforms. Keep wall time,
//! calendar time and CPU accounting independent of the firmware clock.
use std::{sync::OnceLock, time::Duration};

use libc::{CLOCK_UPTIME_RAW, c_int, clockid_t, timespec};

type GetTime = unsafe extern "C" fn(clockid_t, *mut timespec) -> c_int;

fn system_clock() -> GetTime {
    static SYSTEM: OnceLock<GetTime> = OnceLock::new();
    *SYSTEM.get_or_init(|| {
        // SAFETY: skip the executable's definition and resolve the same C ABI in libSystem.
        let symbol = unsafe { libc::dlsym(libc::RTLD_NEXT, c"clock_gettime".as_ptr()) };
        assert!(!symbol.is_null(), "libSystem must provide clock_gettime");
        unsafe { std::mem::transmute::<*mut libc::c_void, GetTime>(symbol) }
    })
}

pub(super) fn elapsed() -> Duration {
    let mut time = timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: time is a valid, writable timespec.
    let result = unsafe { system_clock()(CLOCK_UPTIME_RAW, &mut time) };
    assert_eq!(result, 0, "cannot read system uptime");
    Duration::new(time.tv_sec as u64, time.tv_nsec as u32)
}

#[unsafe(no_mangle)]
unsafe extern "C" fn clock_gettime(id: clockid_t, out: *mut timespec) -> c_int {
    if id != CLOCK_UPTIME_RAW || out.is_null() {
        // SAFETY: forward the original arguments under the caller's ABI contract.
        return unsafe { system_clock()(id, out) };
    }
    let now = Duration::from_nanos(super::super::now_ns());
    // SAFETY: the caller provides storage for one timespec.
    unsafe {
        out.write(timespec {
            tv_sec: now.as_secs() as _,
            tv_nsec: now.subsec_nanos() as _,
        });
    }
    0
}
