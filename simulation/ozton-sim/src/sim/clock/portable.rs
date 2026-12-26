//! Use a host time source independent of the simulated robot's Instant.
#[cfg(target_os = "macos")]
mod macos;
#[cfg(windows)]
mod windows;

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changing_speed_preserves_elapsed_simulation_time() {
        let secs = Duration::from_secs;
        let mut clock = Clock {
            speed: SimSpeed::Realtime,
            real_base: secs(0),
            virtual_base: secs(0),
        };
        clock.set_speed(SimSpeed::Scaled(2.0), secs(5));
        assert_eq!(clock.time_at(secs(7)), secs(9));
        clock.set_speed(SimSpeed::Sprint, secs(7));
        assert_eq!(clock.time_at(secs(10)), secs(9));
        clock.virtual_base += secs(1);
        clock.set_speed(SimSpeed::Realtime, secs(10));
        assert_eq!(clock.time_at(secs(12)), secs(12));
    }
}
