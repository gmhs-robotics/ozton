use std::time::{Duration, Instant};

/// Submitted geometry in the main viewport pass.
#[derive(Default)]
pub(crate) struct DrawStats {
    pub calls: usize,
    pub samples: u32,
    pub refining: bool,
    pub fallback: Option<&'static str>,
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
    window_start: Option<Instant>,
    longest: Duration,
    last_peak: Option<Duration>,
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
                self.longest = self.longest.max(interval);
                let start = self.window_start.get_or_insert(now);
                if now.duration_since(*start) >= Duration::from_secs(1) {
                    self.last_peak = Some(std::mem::take(&mut self.longest));
                    *start = now;
                }
                let seconds = interval.as_secs_f64();
                let weight = 1.0 - (-seconds / Self::SMOOTHING_SECONDS).exp();
                let previous = self.frame_seconds.unwrap_or(seconds);
                previous + weight * (seconds - previous)
            });
        if self.frame_seconds.is_none() {
            self.window_start = Some(now);
            self.longest = Duration::ZERO;
            self.last_peak = None;
        }
        self.last_frame = Some(now);
    }

    pub(crate) fn peak(&self) -> Option<Duration> {
        self.frame_seconds().and(self.last_peak)
    }

    pub(crate) fn frame_seconds(&self) -> Option<f64> {
        self.last_frame
            .filter(|last| last.elapsed() < Self::IDLE_AFTER)
            .and(self.frame_seconds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peak_highlights_stalls_and_resets_after_idle() {
        let mut cadence = FrameCadence::default();
        let start = Instant::now();
        for ms in [0, 250, 500, 600, 1000] {
            cadence.record(start + Duration::from_millis(ms));
        }
        assert_eq!(cadence.peak(), Some(Duration::from_millis(400)));
        cadence.record(start + Duration::from_secs(3));
        assert!(cadence.peak().is_none());
        assert!(cadence.frame_seconds().is_none());
    }
}
