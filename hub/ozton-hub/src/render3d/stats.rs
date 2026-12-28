use std::time::{Duration, Instant};

/// Submitted geometry in the main viewport pass.
#[derive(Default)]
pub(crate) struct DrawStats {
    pub calls: usize,
    pub triangles: u64,
}

impl DrawStats {
    pub(super) fn record(&mut self, vertices_or_indices: u32, instances: u32) {
        self.calls += 1;
        self.triangles += u64::from(vertices_or_indices / 3) * u64::from(instances);
    }
}

pub(crate) struct FrameStats {
    pub size: [u32; 2],
    pub worker_time: Duration,
    pub draws: DrawStats,
}

/// Measures the cadence of fresh scene images accepted by the viewport.
#[derive(Default)]
pub(crate) struct FrameCadence {
    last_frame: Option<Instant>,
    frame_seconds: Option<f64>,
}

impl FrameCadence {
    const IDLE_AFTER: Duration = Duration::from_secs(1);
    const SMOOTHING_SECONDS: f64 = 0.25;

    pub(super) fn record(&mut self, now: Instant) {
        self.frame_seconds = self
            .last_frame
            .map(|last| now.duration_since(last))
            .filter(|interval| !interval.is_zero() && *interval < Self::IDLE_AFTER)
            .map(|interval| {
                let seconds = interval.as_secs_f64();
                let weight = 1.0 - (-seconds / Self::SMOOTHING_SECONDS).exp();
                let previous = self.frame_seconds.unwrap_or(seconds);
                previous + weight * (seconds - previous)
            });
        self.last_frame = Some(now);
    }

    pub(crate) fn frame_seconds(&self) -> Option<f64> {
        self.last_frame
            .filter(|last| last.elapsed() < Self::IDLE_AFTER)
            .and(self.frame_seconds)
    }
}
