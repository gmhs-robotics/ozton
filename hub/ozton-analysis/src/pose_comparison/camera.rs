//! Independent chassis motion for calibration. Use the same clock/frame checks as comparison.
use super::*;

pub struct CameraTrack {
    samples: Vec<Sample>,
    timing: Timing,
    origin: i128,
    max_gap: i128,
}
impl CameraTrack {
    pub fn aligned(
        robot: Recording<'_>,
        camera: Recording<'_>,
        alignment: Alignment,
        max_gap_s: f64,
    ) -> Result<Self, crate::AnalysisError> {
        let robot = Stream::read(robot)?;
        let camera = Stream::read(camera)?;
        if robot.recording.source != "robot"
            || camera.recording.source.split(':').next() != Some("camera")
        {
            return Err("expected robot and independent camera streams".into());
        }
        robot.check_field_frame(&camera)?;
        let timing = Timing::new(&robot, &camera, alignment)?;
        let max_gap = Duration::try_from_secs_f64(max_gap_s)
            .ok()
            .map(|d| d.as_micros() as i128)
            .filter(|d| *d > 0)
            .ok_or("invalid maximum camera gap")?;
        Ok(Self {
            samples: camera.samples,
            timing,
            origin: robot.session_origin_us(),
            max_gap,
        })
    }

    fn time(&self, t: f64) -> i128 {
        self.timing
            .right_time(self.origin + (t * 1e6).round() as i128 - self.timing.origins[0])
    }

    /// Mean right and forward velocity over a robot session interval in seconds.
    pub fn velocity(&self, start: f64, end: f64) -> Option<[f64; 2]> {
        if !start.is_finite() || !end.is_finite() || end <= start {
            return None;
        }
        let (a, b) = (self.time(start), self.time(end));
        let at = |t| {
            let index = self.samples.partition_point(|s| s.time_us < t);
            match bracket(&self.samples, index, t, self.max_gap) {
                Match::Exact(s) | Match::Interpolated(s) if s.trusted => Some(s),
                _ => None,
            }
        };
        let (from, to) = (at(a)?, at(b)?);
        let mut prev = from;
        for &s in self.samples[self.samples.partition_point(|s| s.time_us <= a)..]
            .iter()
            .take_while(|s| s.time_us < b)
            .chain(std::iter::once(&to))
        {
            if !s.trusted || s.segment != prev.segment || s.time_us - prev.time_us > self.max_gap {
                return None;
            }
            prev = s;
        }
        let (sin, cos) =
            (from.pose.heading + 0.5 * wrap(to.pose.heading - from.pose.heading)).sin_cos();
        let dx = (to.pose.x - from.pose.x) / (end - start);
        let dy = (to.pose.y - from.pose.y) / (end - start);
        Some([cos * dx + sin * dy, cos * dy - sin * dx])
    }
}
