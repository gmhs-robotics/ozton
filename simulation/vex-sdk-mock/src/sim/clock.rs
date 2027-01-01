//! Virtual / sprint simulation clock (`OZTON_SIM_SPEED=sprint|<scale>|1`).
//!
//! The robot's Instant and SDK timers share a clock. In sprint mode, each
//! physics step advances firmware timers by 1 ms independent of wall time.

#[cfg(target_os = "linux")]
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU64, Ordering};

mod pacing {
    //! Keep SDK time close to completed physics when a live step overruns.
    //! The raw clock already includes speed changes. Resource timing uses real wall time.

    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

    const RECOVERY_NS: u64 = super::super::SCENE_INTERVAL.as_nanos() as u64;

    pub(super) struct Pacing {
        delay: AtomicU64,
        discarded: AtomicU64,
        published: AtomicU64,
    }

    impl Pacing {
        pub(super) const fn new() -> Self {
            Self {
                delay: AtomicU64::new(0),
                discarded: AtomicU64::new(0),
                published: AtomicU64::new(0),
            }
        }

        pub(super) fn read(&self, raw: u64) -> u64 {
            let now = raw.saturating_sub(self.delay.load(Relaxed));
            self.published.fetch_max(now, Relaxed).max(now)
        }

        pub(super) fn finish_step(&self, raw: u64, next_tick: u64) {
            // Only the simulation thread advances the deadline. Never retract a
            // timestamp already visible to another reader during the step.
            let limit = next_tick.max(self.published.load(Relaxed));
            // A fast step can recover a short overrun, but only as far as the
            // next tick. Discard lag beyond one scene frame so sustained load
            // cannot build a long burst of accelerated play after it clears.
            let lag = raw.saturating_sub(limit);
            let floor = self
                .discarded
                .fetch_max(lag.saturating_sub(RECOVERY_NS), Relaxed);
            self.delay.store(lag.max(floor), Relaxed);
        }
    }
}

pub use ozton_simulator::protocol::SimSpeed;

static PACING: pacing::Pacing = pacing::Pacing::new();

pub fn now_ns() -> u64 {
    PACING.read(imp::raw_now_ns())
}

pub(super) fn finish_step(next_tick: u64) {
    PACING.finish_step(imp::raw_now_ns(), next_tick);
}

#[cfg(target_os = "linux")]
const NS_PER_S: u64 = 1_000_000_000;

pub(super) fn configured_speed() -> SimSpeed {
    if super::launch::settings()
        .get("OZTON_SIM_SPRINT")
        .is_some_and(|v| v != "0" && !v.eq_ignore_ascii_case("false"))
    {
        return SimSpeed::Sprint;
    }
    let Some(raw) = super::launch::settings().get("OZTON_SIM_SPEED") else {
        return SimSpeed::Realtime;
    };
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("sprint")
        || trimmed.eq_ignore_ascii_case("max")
        || trimmed == "0"
    {
        return SimSpeed::Sprint;
    }
    if trimmed.eq_ignore_ascii_case("realtime") || trimmed == "1" || trimmed.is_empty() {
        return SimSpeed::Realtime;
    }
    if let Ok(scale) = trimmed.parse::<f64>()
        && scale.is_finite()
        && scale > 0.0
    {
        if (scale - 1.0).abs() < 1e-6 {
            return SimSpeed::Realtime;
        }
        return SimSpeed::Scaled(scale.clamp(0.05, 100.0));
    }
    SimSpeed::Realtime
}

#[cfg(target_os = "linux")]
mod imp {
    use core::ffi::{c_char, c_int, c_long, c_void};

    use super::*;

    const CLOCK_MONOTONIC: c_int = 1;
    const CLOCK_MONOTONIC_RAW: c_int = 4;
    const CLOCK_BOOTTIME: c_int = 7;
    const RTLD_NEXT: *mut c_void = -1isize as *mut c_void;

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub struct Timespec {
        pub tv_sec: c_long,
        pub tv_nsec: c_long,
    }

    type ClockGettimeFn = unsafe extern "C" fn(c_int, *mut Timespec) -> c_int;
    type ClockNanosleepFn =
        unsafe extern "C" fn(c_int, c_int, *const Timespec, *mut Timespec) -> c_int;

    unsafe extern "C" {
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    }

    static INIT_STATE: AtomicU8 = AtomicU8::new(0); // 0=uninit, 1=initing, 2=ready
    static REAL_GETTIME: AtomicPtr<c_void> = AtomicPtr::new(core::ptr::null_mut());
    static REAL_NANOSLEEP: AtomicPtr<c_void> = AtomicPtr::new(core::ptr::null_mut());

    // 0 = realtime, 1 = sprint, 2 = scaled
    static MODE: AtomicU8 = AtomicU8::new(0);
    static SCALE_MILLI: AtomicU64 = AtomicU64::new(1000);
    static REAL_BASE_NS: AtomicU64 = AtomicU64::new(0);
    static VIRTUAL_BASE_NS: AtomicU64 = AtomicU64::new(0);
    static VIRTUAL_NOW_NS: AtomicU64 = AtomicU64::new(0);
    static SPRINT_ACTIVE: AtomicBool = AtomicBool::new(false);

    #[inline]
    fn is_monotonic(clk_id: c_int) -> bool {
        matches!(
            clk_id,
            CLOCK_MONOTONIC | CLOCK_MONOTONIC_RAW | CLOCK_BOOTTIME
        )
    }

    #[inline]
    fn ns_to_timespec(ns: u64) -> Timespec {
        Timespec {
            tv_sec: (ns / NS_PER_S) as c_long,
            tv_nsec: (ns % NS_PER_S) as c_long,
        }
    }

    #[inline]
    fn timespec_to_ns(ts: Timespec) -> u64 {
        (ts.tv_sec.max(0) as u64)
            .saturating_mul(NS_PER_S)
            .saturating_add(ts.tv_nsec.max(0) as u64)
    }

    fn ensure_init() {
        let state = INIT_STATE.load(Ordering::Acquire);
        if state == 2 {
            return;
        }
        if INIT_STATE
            .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            // SAFETY: resolving standard libc symbols via RTLD_NEXT.
            unsafe {
                let gt = dlsym(RTLD_NEXT, c"clock_gettime".as_ptr());
                let ns = dlsym(RTLD_NEXT, c"clock_nanosleep".as_ptr());
                REAL_GETTIME.store(gt, Ordering::Release);
                REAL_NANOSLEEP.store(ns, Ordering::Release);
            }
            let base = read_real_monotonic_ns();
            REAL_BASE_NS.store(base, Ordering::Release);
            VIRTUAL_BASE_NS.store(base, Ordering::Release);
            VIRTUAL_NOW_NS.store(base, Ordering::Release);
            INIT_STATE.store(2, Ordering::Release);
        } else {
            while INIT_STATE.load(Ordering::Acquire) != 2 {
                core::hint::spin_loop();
            }
        }
    }

    fn apply_speed_locked(speed: SimSpeed) {
        let real_now = read_real_monotonic_ns();
        let virt_now = current_monotonic_ns_raw(real_now);
        REAL_BASE_NS.store(real_now, Ordering::Release);
        VIRTUAL_BASE_NS.store(virt_now, Ordering::Release);
        VIRTUAL_NOW_NS.store(virt_now, Ordering::Release);
        match speed {
            SimSpeed::Realtime => {
                MODE.store(0, Ordering::Release);
                SCALE_MILLI.store(1000, Ordering::Release);
                SPRINT_ACTIVE.store(false, Ordering::Release);
            }
            SimSpeed::Sprint => {
                MODE.store(1, Ordering::Release);
                SPRINT_ACTIVE.store(true, Ordering::Release);
            }
            SimSpeed::Scaled(s) => {
                MODE.store(2, Ordering::Release);
                SCALE_MILLI.store(
                    (s * 1000.0).round().clamp(50.0, 100_000.0) as u64,
                    Ordering::Release,
                );
                SPRINT_ACTIVE.store(false, Ordering::Release);
            }
        }
    }

    fn read_real_monotonic_ns() -> u64 {
        let ptr = REAL_GETTIME.load(Ordering::Acquire);
        if ptr.is_null() {
            return 0;
        }
        let mut ts = Timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: `ptr` is libc's `clock_gettime`.
        let rc = unsafe {
            let f: ClockGettimeFn = core::mem::transmute(ptr);
            f(CLOCK_MONOTONIC, &mut ts)
        };
        if rc == 0 { timespec_to_ns(ts) } else { 0 }
    }

    fn current_monotonic_ns_raw(real_now_ns: u64) -> u64 {
        match MODE.load(Ordering::Acquire) {
            1 => VIRTUAL_NOW_NS.load(Ordering::Acquire),
            2 => {
                let r_base = REAL_BASE_NS.load(Ordering::Acquire);
                let v_base = VIRTUAL_BASE_NS.load(Ordering::Acquire);
                let scale_milli = SCALE_MILLI.load(Ordering::Acquire);
                let elapsed_real = real_now_ns.saturating_sub(r_base);
                let scaled = (u128::from(elapsed_real) * u128::from(scale_milli)) / 1000;
                v_base.saturating_add(scaled as u64)
            }
            _ => {
                let v_base = VIRTUAL_BASE_NS.load(Ordering::Acquire);
                let r_base = REAL_BASE_NS.load(Ordering::Acquire);
                v_base.saturating_add(real_now_ns.saturating_sub(r_base))
            }
        }
    }

    pub fn init() {
        ensure_init();
    }

    pub fn speed_mode() -> SimSpeed {
        ensure_init();
        match MODE.load(Ordering::Acquire) {
            1 => SimSpeed::Sprint,
            2 => SimSpeed::Scaled(SCALE_MILLI.load(Ordering::Acquire) as f64 / 1000.0),
            _ => SimSpeed::Realtime,
        }
    }

    pub fn set_speed_mode(speed: SimSpeed) {
        ensure_init();
        apply_speed_locked(speed);
    }

    pub fn is_sprint() -> bool {
        SPRINT_ACTIVE.load(Ordering::Relaxed)
    }

    pub fn raw_now_ns() -> u64 {
        ensure_init();
        let real_now = read_real_monotonic_ns();
        current_monotonic_ns_raw(real_now)
    }

    pub fn real_monotonic_ns() -> u64 {
        ensure_init();
        read_real_monotonic_ns()
    }

    pub fn advance_virtual_ns(delta_ns: u64) {
        ensure_init();
        VIRTUAL_NOW_NS.fetch_add(delta_ns, Ordering::AcqRel);
    }

    pub fn real_sleep_us(us: u64) {
        ensure_init();
        let ptr = REAL_NANOSLEEP.load(Ordering::Acquire);
        if ptr.is_null() {
            return;
        }
        let req = Timespec {
            tv_sec: (us / 1_000_000) as c_long,
            tv_nsec: ((us % 1_000_000) * 1000) as c_long,
        };
        // SAFETY: `ptr` is libc's `clock_nanosleep`.
        unsafe {
            let f: ClockNanosleepFn = core::mem::transmute(ptr);
            f(CLOCK_MONOTONIC, 0, &req, core::ptr::null_mut());
        }
    }

    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn clock_gettime(clk_id: c_int, tp: *mut Timespec) -> c_int {
        if tp.is_null() {
            return -1;
        }
        ensure_init();
        if is_monotonic(clk_id) && MODE.load(Ordering::Acquire) != 0 {
            let ns = super::now_ns();
            // SAFETY: caller guarantees `tp` is valid when non-null.
            unsafe {
                *tp = ns_to_timespec(ns);
            }
            return 0;
        }
        // In realtime mode or non-monotonic clock, preserve exact monotonic continuity if offset exists.
        if is_monotonic(clk_id) {
            let ns = super::now_ns();
            if ns > 0 {
                // SAFETY: caller guarantees `tp` is valid when non-null.
                unsafe {
                    *tp = ns_to_timespec(ns);
                }
                return 0;
            }
        }
        let ptr = REAL_GETTIME.load(Ordering::Acquire);
        if ptr.is_null() {
            return -1;
        }
        // SAFETY: `ptr` is libc's `clock_gettime`.
        unsafe {
            let f: ClockGettimeFn = core::mem::transmute(ptr);
            f(clk_id, tp)
        }
    }

    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn clock_nanosleep(
        clk_id: c_int,
        flags: c_int,
        request: *const Timespec,
        remain: *mut Timespec,
    ) -> c_int {
        ensure_init();
        match MODE.load(Ordering::Acquire) {
            1 if is_monotonic(clk_id) => {
                // Sprint mode: virtual time advances in vexTasksRun / vexTaskSleep; don't block OS thread.
                if !remain.is_null() {
                    // SAFETY: caller provided non-null `remain`.
                    unsafe {
                        *remain = Timespec {
                            tv_sec: 0,
                            tv_nsec: 0,
                        };
                    }
                }
                0
            }
            2 if is_monotonic(clk_id) && flags == 0 && !request.is_null() => {
                // Scaled relative sleep: scale duration down by speed factor.
                let req_ns = unsafe { timespec_to_ns(*request) };
                let scale_milli = SCALE_MILLI.load(Ordering::Acquire).max(1);
                let scaled_ns = ((u128::from(req_ns) * 1000) / u128::from(scale_milli)) as u64;
                let scaled_req = ns_to_timespec(scaled_ns.max(10_000));
                let ptr = REAL_NANOSLEEP.load(Ordering::Acquire);
                if ptr.is_null() {
                    return 0;
                }
                unsafe {
                    let f: ClockNanosleepFn = core::mem::transmute(ptr);
                    f(clk_id, flags, &scaled_req, remain)
                }
            }
            _ => {
                let ptr = REAL_NANOSLEEP.load(Ordering::Acquire);
                if ptr.is_null() {
                    return 0;
                }
                unsafe {
                    let f: ClockNanosleepFn = core::mem::transmute(ptr);
                    f(clk_id, flags, request, remain)
                }
            }
        }
    }
}

#[cfg(not(target_os = "linux"))]
mod portable;
pub use imp::{
    advance_virtual_ns, init, is_sprint, real_monotonic_ns, real_sleep_us, set_speed_mode,
    speed_mode,
};
#[cfg(not(target_os = "linux"))]
use portable as imp;

/// Sleep for the requested amount of SDK time outside sprint mode.
pub fn sleep_us(us: u64) {
    let real_us = match speed_mode() {
        SimSpeed::Scaled(scale) => (us as f64 / scale).round() as u64,
        _ => us,
    };
    real_sleep_us(real_us);
}
