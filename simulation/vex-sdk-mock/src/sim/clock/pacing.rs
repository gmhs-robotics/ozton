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
