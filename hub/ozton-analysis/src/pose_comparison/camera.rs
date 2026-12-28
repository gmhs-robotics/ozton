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
        if camera
            .recording
            .session
            .stream_sources
            .get(&camera.stream_id)
            != Some(&Some(ozton_log::Source::ExternalObservation))
        {
            return Err("Expected external robot observations from the phone".into());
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
            origin: robot.session_origin_us(),
            max_gap: timing.right_gap_us(max_gap),
            timing,
        })
    }

    fn time(&self, t: f64) -> i128 {
        self.timing
            .right_time(self.origin + (t * 1e6).round() as i128 - self.timing.origins[0])
    }

    pub(crate) fn bounds(&self) -> [f64; 2] {
        [self.samples[0], self.samples[self.samples.len() - 1]]
            .map(|s| seconds(s.time_us - self.time(0.)) / self.timing.right_rate())
    }

    fn at(&self, t: i128) -> Option<Sample> {
        let index = self.samples.partition_point(|s| s.time_us < t);
        match bracket(&self.samples, index, t, self.max_gap) {
            Match::Exact(s) | Match::Interpolated(s) if s.trusted => Some(s),
            _ => None,
        }
    }

    /// Independent field pose at a robot session timestamp.
    pub fn pose(&self, t: f64) -> Option<[f64; 3]> {
        if !t.is_finite() {
            return None;
        }
        let pose = self.at(self.time(t))?.pose;
        Some([pose.x, pose.y, pose.heading])
    }

    /// Mean right and forward velocity over a robot session interval in seconds.
    pub fn velocity(&self, start: f64, end: f64) -> Option<[f64; 2]> {
        if !start.is_finite() || !end.is_finite() || end <= start {
            return None;
        }
        let (from, to) = self.interval(start, end)?;
        let (sin, cos) =
            (from.pose.heading + 0.5 * wrap(to.pose.heading - from.pose.heading)).sin_cos();
        let dx = (to.pose.x - from.pose.x) / (end - start);
        let dy = (to.pose.y - from.pose.y) / (end - start);
        Some([cos * dx + sin * dy, cos * dy - sin * dx])
    }

    pub(crate) fn turn(&self, start: f64, end: f64) -> Option<f64> {
        let (a, b) = self.interval(start, end)?;
        Some(wrap(b.pose.heading - a.pose.heading))
    }

    fn interval(&self, start: f64, end: f64) -> Option<(Sample, Sample)> {
        let (a, b) = (self.time(start), self.time(end));
        if b <= a {
            return None;
        }
        let (from, to) = (self.at(a)?, self.at(b)?);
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
        Some((from, to))
    }
}
