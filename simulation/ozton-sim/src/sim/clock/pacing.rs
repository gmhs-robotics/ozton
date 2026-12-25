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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brief_overrun_is_recovered_at_the_next_completed_step() {
        let clock = Pacing::new();
        clock.finish_step(2_200_000, 2_000_000);
        assert_eq!(clock.read(2_200_000), 2_000_000);
        clock.finish_step(2_900_000, 3_000_000);
        assert_eq!(clock.read(2_900_000), 2_900_000);
    }

    #[test]
    fn slow_steps_do_not_create_growing_catch_up_batches() {
        let clock = Pacing::new();
        let tick = 1_000_000;
        let mut raw = tick;
        for step in 1..=100 {
            assert_eq!(clock.read(raw), step * tick);
            raw += 2 * tick;
            clock.finish_step(raw, (step + 1) * tick);
        }
        // Recover at most one frame, still yielding after each tick.
        for step in 1..=100 {
            raw += tick / 2;
            let next = (101 + step) * tick;
            clock.finish_step(raw, next);
            let elapsed = step * tick / 2;
            assert_eq!(
                clock.read(raw),
                101 * tick + elapsed + elapsed.min(RECOVERY_NS)
            );
        }
    }

    #[test]
    fn rescheduling_preserves_time_already_seen_by_firmware() {
        let clock = Pacing::new();
        assert_eq!(clock.read(20), 20);
        clock.finish_step(25, 12);
        assert_eq!(clock.read(25), 20);
        assert_eq!(clock.read(26), 21);
    }
}
