//! Keep SDK time close to completed physics when a live step overruns.
//! The raw clock already includes speed changes. Resource timing uses real wall time.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

pub(super) struct Pacing {
    delay: AtomicU64,
    published: AtomicU64,
}

impl Pacing {
    pub(super) const fn new() -> Self {
        Self {
            delay: AtomicU64::new(0),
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
        self.delay.fetch_max(raw.saturating_sub(limit), Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        // Spare capacity after the overload must resume ordinary pacing.
        raw += tick / 2;
        clock.finish_step(raw, 102 * tick);
        assert_eq!(clock.read(raw), 101 * tick + tick / 2);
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
