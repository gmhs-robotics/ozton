//! Forward slip evidence from timestamped, opposing mapped range observations.
//! Range-derived displacement cancels the unknown absolute pose; it is not
//! computed by differentiating the corrected particle-filter pose.
use std::time::Duration;

use glam::DVec2;
use ozton_math::{
    geometry::{Pose, direction, wrap_heading},
    localization::range::{Rejection, Surface},
};

use super::{MAX_RANGES, RangeReport, RangeSensorConfig};

const MIN_WINDOW: Duration = Duration::from_millis(80);
const MAX_WINDOW: Duration = Duration::from_millis(250);
const MAX_AGE: Duration = Duration::from_millis(100);

#[derive(Clone, Copy)]
struct Point {
    time: Duration,
    surface: usize,
    heading: Pose,
    coordinate: f64,
    normal: DVec2,
    toward: DVec2,
}

#[derive(Clone, Copy)]
struct Rate {
    time: Duration,
    value: f64,
    toward: DVec2,
}

#[derive(Default)]
pub(super) struct SlipDetector {
    points: [Option<Point>; MAX_RANGES],
    rates: [Option<Rate>; MAX_RANGES],
}

impl SlipDetector {
    pub(super) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(super) fn observe(
        &mut self,
        index: usize,
        report: RangeReport,
        sensor: RangeSensorConfig,
        acquisition: Pose,
        map: &[Surface],
    ) {
        let (Some(sample), Some(distance), Ok(constraint)) = (
            report.observation,
            report.calibrated_distance,
            report.constraint,
        ) else {
            if !matches!(
                report.constraint,
                Err(Rejection::Duplicate | Rejection::Missing)
            ) {
                self.points[index] = None;
                self.rates[index] = None;
            }
            return;
        };
        let hit = constraint.hit;
        let Some(surface) = map.get(hit.surface) else {
            return;
        };
        let forward = direction(acquisition.heading);
        let beam = direction(acquisition.heading + sensor.mount.heading);
        let normal = hit.normal;
        // Nearly axial planes only; unknown lateral displacement must not
        // appear as a longitudinal rate. Reject grazing and large innovations.
        if normal.dot(forward).abs() < 0.98
            || normal.dot(beam).abs() < 0.90
            || constraint.residual.abs() > 0.30
        {
            self.points[index] = None;
            self.rates[index] = None;
            return;
        }
        let offset = acquisition.transform_point(sensor.mount.position) - acquisition.position;
        let coordinate = normal.dot(surface.start - offset) - distance.value * normal.dot(beam);
        let point = Point {
            time: sample.timestamp,
            surface: hit.surface,
            heading: acquisition,
            coordinate,
            normal,
            toward: beam,
        };
        let Some(previous) = self.points[index] else {
            self.points[index] = Some(point);
            return;
        };
        let Some(elapsed) = point.time.checked_sub(previous.time) else {
            return;
        };
        if previous.surface != point.surface
            || previous.normal.dot(point.normal) < 0.99
            || wrap_heading(point.heading.heading - previous.heading.heading)
                .value
                .abs()
                > 0.05
            || elapsed > MAX_WINDOW
        {
            self.points[index] = Some(point);
            self.rates[index] = None;
            return;
        }
        if elapsed < MIN_WINDOW {
            return;
        }
        let value = (point.coordinate - previous.coordinate)
            / (elapsed.as_secs_f64() * normal.dot(forward));
        self.points[index] = Some(point);
        self.rates[index] = value.is_finite().then_some(Rate {
            time: point.time,
            value,
            toward: point.toward,
        });
    }

    fn consensus(&self, now: Duration, yaw: f64) -> Option<f64> {
        if !yaw.is_finite() || yaw.abs() > 0.5 {
            return None;
        }
        let fresh = |r: &Rate| now.checked_sub(r.time).is_some_and(|age| age <= MAX_AGE);
        let mut result: Option<f64> = None;
        for (i, a) in self.rates.iter().enumerate() {
            let Some(a) = a.filter(fresh) else {
                continue;
            };
            for b in self.rates[i + 1..].iter().flatten().filter(|r| fresh(r)) {
                if a.toward.dot(b.toward) > -0.95
                    || (a.value - b.value).abs() > 0.20
                    || a.time.abs_diff(b.time) > Duration::from_millis(50)
                {
                    continue;
                }
                let value = (a.value + b.value) * 0.5;
                if result.is_some_and(|old| (old - value).abs() > 0.20) {
                    return None;
                }
                result = Some(value);
            }
        }
        result
    }

    /// Use only earlier, corroborated range observations to change subsequent
    /// motion predictions. No independent observation means normal odometry.
    pub(super) fn corrected_rate(&self, now: Duration, wheel: f64, yaw: f64) -> Option<f64> {
        let actual = self.consensus(now, yaw)?;
        // Correct over-reporting, not ordinary acceleration/under-reporting.
        // Hysteresis-free deadband bounds sensitivity to normal sensor jitter.
        if wheel.abs() > actual.abs() + 0.25
            && (actual.abs() < 0.15 || actual.signum() == wheel.signum())
        {
            Some(actual)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn detector(a: f64, b: f64) -> SlipDetector {
        let mut detector = SlipDetector::default();
        for (index, (value, toward)) in [(a, DVec2::Y), (b, -DVec2::Y)].into_iter().enumerate() {
            detector.rates[index] = Some(Rate {
                time: Duration::from_millis(100),
                value,
                toward,
            });
        }
        detector
    }

    #[test]
    fn opposing_ranges_reject_complete_wheel_spin() {
        let detector = detector(0.0, 0.0);
        assert_eq!(
            detector.corrected_rate(Duration::from_millis(110), 1.2, 0.0),
            Some(0.0)
        );
        assert_eq!(
            detector.corrected_rate(Duration::from_millis(110), -1.2, 0.0),
            Some(0.0)
        );
    }

    #[test]
    fn mapped_opposing_ranges_measure_motion_independent_of_encoder_pose() {
        use ozton_math::{localization::range::cast, qty};

        use crate::{RangeObservation, field::Field, localizer::ranges::constrain_sample};

        let map: Vec<_> = Field::rectangle(qty!(3 m), qty!(3 m), qty!(30 cm))
            .unwrap()
            .surface_map()
            .unwrap()
            .faces()
            .collect();
        let sensors = [0.0, 180.0]
            .map(|heading| RangeSensorConfig::new(Pose::new(DVec2::ZERO, qty!((heading) deg))));
        let mut detector = SlipDetector::default();
        for (millis, actual_y, encoder_y) in [(10, 0.0, 0.0), (110, 0.04, 0.12)] {
            let predicted = Pose::new(DVec2::new(0.0, encoder_y), qty!(0 deg));
            let truth = Pose::new(DVec2::new(0.0, actual_y), qty!(0 deg));
            for (index, sensor) in sensors.iter().copied().enumerate() {
                let distance = cast(truth, sensor.mount, &map).unwrap().distance;
                let sample = RangeObservation {
                    timestamp: Duration::from_millis(millis),
                    distance: qty!((distance) m),
                    confidence: 1.0,
                    occluded: false,
                };
                detector.observe(
                    index,
                    RangeReport {
                        observation: Some(sample),
                        calibrated_distance: Some(sample.distance),
                        constraint: constrain_sample(predicted, &map, sensor, sample, 0.0),
                    },
                    sensor,
                    predicted,
                    &map,
                );
            }
        }
        let actual = detector
            .corrected_rate(Duration::from_millis(120), 1.2, 0.0)
            .unwrap();
        assert!((actual - 0.4).abs() < 1e-9);
    }

    #[test]
    fn no_correction_for_normal_traction_or_bad_evidence() {
        let now = Duration::from_millis(110);
        assert_eq!(detector(0.8, 0.85).corrected_rate(now, 0.9, 0.0), None);
        assert_eq!(detector(0.0, 0.8).corrected_rate(now, 1.2, 0.0), None);
        assert_eq!(detector(0.0, 0.0).corrected_rate(now, 1.2, 1.0), None);
        assert_eq!(
            detector(0.0, 0.0).corrected_rate(Duration::from_millis(300), 1.2, 0.0),
            None
        );
    }
}
