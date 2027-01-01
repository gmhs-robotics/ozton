//! Use a host time source independent of the simulated robot's Instant.
#[cfg(target_os = "macos")]
mod macos {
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
}
#[cfg(windows)]
mod windows {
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
        let ticks =
            u128::from(super::super::now_ns()) * u128::from(ticks_per_second()) / 1_000_000_000;
        // SAFETY: the caller supplies a writable LARGE_INTEGER.
        unsafe { out.write(ticks as i64) };
        1
    }
}

use std::time::Duration;

use super::SimSpeed;

struct Clock {
    speed: SimSpeed,
    real_base: Duration,
    virtual_base: Duration,
}

impl Clock {
    fn time_at(&self, elapsed: Duration) -> Duration {
        let since_base = elapsed.saturating_sub(self.real_base);
        self.virtual_base
            + match self.speed {
                SimSpeed::Realtime => since_base,
                SimSpeed::Scaled(scale) => since_base.mul_f64(scale),
                SimSpeed::Sprint => Duration::ZERO,
            }
    }

    fn set_speed(&mut self, speed: SimSpeed, elapsed: Duration) {
        self.virtual_base = self.time_at(elapsed);
        self.real_base = elapsed;
        self.speed = speed;
    }
}

#[cfg(not(target_os = "linux"))]
mod runtime {
    use std::sync::{Mutex, MutexGuard, OnceLock};

    #[cfg(target_os = "macos")]
    use super::macos::elapsed;
    #[cfg(windows)]
    use super::windows::elapsed;
    use super::{Clock, Duration, SimSpeed};

    static CLOCK: OnceLock<Mutex<Clock>> = OnceLock::new();

    #[cfg(not(any(target_os = "macos", windows)))]
    fn elapsed() -> Duration {
        use std::time::Instant;
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        ORIGIN.get_or_init(Instant::now).elapsed()
    }

    fn clock() -> MutexGuard<'static, Clock> {
        CLOCK
            .get_or_init(|| {
                Mutex::new(Clock {
                    speed: SimSpeed::Realtime,
                    real_base: Duration::ZERO,
                    virtual_base: Duration::ZERO,
                })
            })
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    pub fn init() {
        let _ = elapsed();
        drop(clock());
    }

    pub fn speed_mode() -> SimSpeed {
        clock().speed
    }

    pub fn set_speed_mode(speed: SimSpeed) {
        clock().set_speed(speed, elapsed());
    }

    pub fn is_sprint() -> bool {
        matches!(speed_mode(), SimSpeed::Sprint)
    }

    pub fn raw_now_ns() -> u64 {
        clock().time_at(elapsed()).as_nanos() as u64
    }

    pub fn real_monotonic_ns() -> u64 {
        elapsed().as_nanos() as u64
    }

    pub fn advance_virtual_ns(delta_ns: u64) {
        let mut clock = clock();
        if matches!(clock.speed, SimSpeed::Sprint) {
            clock.virtual_base += Duration::from_nanos(delta_ns);
        }
    }

    pub fn real_sleep_us(us: u64) {
        std::thread::sleep(Duration::from_micros(us));
    }
}

#[cfg(not(target_os = "linux"))]
pub use runtime::*;
