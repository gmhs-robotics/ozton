//! Prepared differential paths shared by importers and followers.

use alloc::{borrow::Cow, vec::Vec};

#[cfg(not(target_os = "vexos"))]
use glam::DVec2;
use uom::si::f64::{Acceleration, Length, Time, Velocity};

use crate::geometry::Pose;

#[cfg(not(target_os = "vexos"))]
mod builder {
    //! Host-only composable path geometry. Firmware consumes precomputed samples.
    use alloc::{vec, vec::Vec};

    use glam::DVec2;
    use uom::si::f64::{Angle, Length};

    use super::{Limits, MAX_POINTS, Path, PathError, Waypoint};

    pub struct PathBuilder {
        points: Vec<Waypoint>,
        spacing: f64,
        error: Option<PathError>,
    }

    impl PathBuilder {
        pub fn new(start: DVec2, spacing: Length) -> Self {
            Self {
                points: vec![Waypoint::new(start, 1.0)],
                spacing: spacing.value,
                error: None,
            }
        }

        fn last(&self) -> DVec2 {
            self.points[self.points.len() - 1].position
        }

        fn append(&mut self, length: f64, mut sample: impl FnMut(f64, bool) -> DVec2) {
            if self.error.is_some() {
                return;
            }
            if !length.is_finite()
                || length <= 0.0
                || !self.spacing.is_finite()
                || self.spacing <= 0.0
            {
                self.error = Some(PathError::InvalidPoint(self.points.len()));
                return;
            }
            let count = libm::ceil(length / self.spacing) as usize;
            if count > MAX_POINTS - self.points.len() {
                self.error = Some(PathError::TooManyPoints);
                return;
            }
            for i in 1..=count {
                self.points.push(Waypoint::new(
                    sample(i as f64 / count as f64, i == count),
                    1.0,
                ));
            }
        }

        pub fn line_to(mut self, end: DVec2) -> Self {
            let start = self.last();
            // Preserve exactly constant coordinates on axis-aligned departures.
            // Weighted-endpoint interpolation can introduce tiny artificial yaw
            // changes that invalidate flush-wall clearance.
            self.append(start.distance(end), |t, last| {
                if last { end } else { start + (end - start) * t }
            });
            self
        }

        pub fn cubic_to(mut self, b: DVec2, c: DVec2, d: DVec2) -> Self {
            let a = self.last();
            let length = a.distance(b) + b.distance(c) + c.distance(d);
            self.append(length, |t, _| {
                let u = 1.0 - t;
                a * (u * u * u) + b * (3.0 * u * u * t) + c * (3.0 * u * t * t) + d * (t * t * t)
            });
            self
        }

        /// Circle about a field point, signed CCW sweep; supports multiple laps.
        pub fn arc_about(mut self, center: DVec2, sweep: Angle) -> Self {
            let start = self.last();
            let radial = start - center;
            let radians = sweep.value;
            let turns = radians / core::f64::consts::TAU;
            let full_turn = (turns - libm::round(turns)).abs() < 1e-10;
            self.append(radial.length() * radians.abs(), |t, end| {
                if end && full_turn {
                    start
                } else {
                    let (sin, cos) = libm::sincos(radians * t);
                    center
                        + DVec2::new(
                            radial.x * cos - radial.y * sin,
                            radial.x * sin + radial.y * cos,
                        )
                }
            });
            self
        }

        pub fn build(self, limits: Limits) -> Result<Path, PathError> {
            if let Some(error) = self.error {
                return Err(error);
            }
            Path::new(&self.points, limits)
        }
    }
}
#[cfg(not(target_os = "vexos"))]
pub use builder::PathBuilder;
#[cfg(not(target_os = "vexos"))]
mod chain;
#[cfg(not(target_os = "vexos"))]
pub use chain::PathChain;
pub mod clearance;
mod parameterization;
pub mod progress;

/// A +X-right/+Y-forward field coordinate in metres and a fraction of the configured maximum linear speed.
#[cfg(not(target_os = "vexos"))]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Waypoint {
    pub position: DVec2,
    pub speed_fraction: f64,
}

#[cfg(not(target_os = "vexos"))]
impl Waypoint {
    /// Creates a waypoint from right/forward field lengths.
    pub const fn new(position: DVec2, speed_fraction: f64) -> Self {
        Self {
            position,
            speed_fraction,
        }
    }
}

/// Physical constraints in SI units.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    pub track_width: Length,
    pub linear_speed: Velocity,
    pub wheel_speed: Velocity,
    pub acceleration: Acceleration,
    pub deceleration: Acceleration,
    pub lateral_acceleration: Acceleration,
    /// Maximum absolute acceleration of either wheel.
    pub wheel_acceleration: Acceleration,
}

impl Limits {
    /// Creates path limits from physical quantities in any supported units.
    pub const fn from_units(
        track_width: Length,
        linear_speed: Velocity,
        wheel_speed: Velocity,
        acceleration: Acceleration,
        deceleration: Acceleration,
        lateral_acceleration: Acceleration,
    ) -> Self {
        Self {
            track_width,
            linear_speed,
            wheel_speed,
            acceleration,
            deceleration,
            lateral_acceleration,
            wheel_acceleration: acceleration,
        }
    }

    #[must_use]
    pub const fn with_wheel_acceleration(mut self, value: Acceleration) -> Self {
        self.wheel_acceleration = value;
        self
    }

    /// Physical constraints in the same order used by generated path data.
    pub const fn as_array(self) -> [f64; 7] {
        [
            self.track_width.value,
            self.linear_speed.value,
            self.wheel_speed.value,
            self.acceleration.value,
            self.deceleration.value,
            self.lateral_acceleration.value,
            self.wheel_acceleration.value,
        ]
    }

    /// Restore the SI quantities emitted by [`Self::as_array`].
    pub const fn from_array(
        [width, linear, wheel, accel, decel, lateral, wheel_accel]: [f64; 7],
    ) -> Self {
        use crate::qty;
        Self::from_units(
            qty!((width) m),
            qty!((linear) m/s),
            qty!((wheel) m/s),
            qty!((accel) m/s^2),
            qty!((decel) m/s^2),
            qty!((lateral) m/s^2),
        )
        .with_wheel_acceleration(qty!((wheel_accel) m/s^2))
    }

    /// Check a prepared path against the installed drivetrain geometry.
    pub fn matches_width(self, width: Length) -> bool {
        compatible_value(width.value, self.track_width.value)
    }

    pub fn is_valid(self) -> bool {
        self.as_array()
            .iter()
            .all(|value| value.is_finite() && *value > 0.0)
    }

    /// Confirm a generated path uses the current calibration.
    pub fn matches(self, generated: [f64; 7]) -> bool {
        self.as_array()
            .into_iter()
            .zip(generated)
            .all(|(a, b)| compatible_value(a, b))
    }
}

fn compatible_value(actual: f64, generated: f64) -> bool {
    actual > 0.0
        && generated.is_finite()
        && generated > 0.0
        && (actual - generated).abs() <= 1e-10 * generated.abs().max(1.0)
}

#[derive(thiserror::Error, Debug, Clone, Copy, PartialEq, Eq)]
pub enum PathError {
    #[error("invalid path limits")]
    InvalidLimits,
    #[error("invalid waypoint {0}")]
    InvalidPoint(usize),
    #[error("too few waypoints")]
    TooFewPoints,
    #[error("too many waypoints")]
    TooManyPoints,
    #[error("blocked path segment {0}")]
    BlockedSegment(usize),
    #[error("path generation cancelled")]
    Cancelled,
}

pub const MAX_POINTS: usize = 4096;
const JOIN_POSITION_TOLERANCE: f64 = 1e-6;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathSample {
    pub pose: Pose,
    pub curvature: f64,
    pub distance: f64,
    pub speed: f64,
    /// Authored linear velocity ceiling before acceleration/braking parameterization.
    pub speed_cap: f64,
    pub time: f64,
}

#[derive(Debug)]
pub struct Path {
    samples: Cow<'static, [PathSample]>,
    limits: Limits,
}

impl Path {
    /// Precomputes arc length, curvature and a forward/backward velocity pass.
    #[cfg(not(target_os = "vexos"))]
    pub fn new(points: &[Waypoint], limits: Limits) -> Result<Self, PathError> {
        complete_ready(Self::new_cooperative(points, limits, async || true))
    }

    /// Parameterize a path while letting a cooperative runtime service
    /// tracking between bounded batches of samples.
    #[cfg(not(target_os = "vexos"))]
    pub async fn new_cooperative<F>(
        points: &[Waypoint],
        limits: Limits,
        mut checkpoint: F,
    ) -> Result<Self, PathError>
    where
        F: core::ops::AsyncFnMut() -> bool,
    {
        if !limits.is_valid() {
            return Err(PathError::InvalidLimits);
        }
        if points.len() > MAX_POINTS {
            return Err(PathError::TooManyPoints);
        }
        for (index, point) in points.iter().enumerate() {
            if index % 32 == 0 && !checkpoint().await {
                return Err(PathError::Cancelled);
            }
            if !point.position.is_finite()
                || !(0.0..=1.0).contains(&point.speed_fraction)
                || (index > 0
                    && point.position.distance_squared(points[index - 1].position) < 1e-12)
            {
                return Err(PathError::InvalidPoint(index));
            }
        }
        let midpoint;
        let points = match points {
            [start, end] => {
                midpoint = [
                    *start,
                    Waypoint {
                        position: start.position.lerp(end.position, 0.5),
                        speed_fraction: start.speed_fraction.max(end.speed_fraction),
                    },
                    *end,
                ];
                &midpoint
            }
            [_, _, _, ..] => points,
            _ => return Err(PathError::TooFewPoints),
        };
        let mut samples: Vec<PathSample> = Vec::with_capacity(points.len());
        let last = points.len() - 1;
        let mut incoming_length = 0.0;
        for (index, point) in points.iter().enumerate() {
            if index % 32 == 0 && !checkpoint().await {
                return Err(PathError::Cancelled);
            }
            let before = points[index.saturating_sub(1)].position;
            let after = points[(index + 1).min(last)].position;
            let incoming = point.position - before;
            let outgoing = after - point.position;
            let chord = after - before;
            let outgoing_length = outgoing.length();
            let cross = incoming.perp_dot(outgoing);
            let denominator = if index > 0 && index < last {
                incoming_length * outgoing_length * chord.length()
            } else {
                0.0
            };
            if index > 0 && index < last && incoming.dot(outgoing) < 0.0 && cross.abs() < 1e-9 {
                return Err(PathError::InvalidPoint(index));
            }
            let curvature = if denominator > 0.0 {
                2.0 * cross / denominator
            } else {
                0.0
            };
            let distance = samples
                .last()
                .map_or(0.0, |sample| sample.distance + incoming_length);
            let speed_cap = point.speed_fraction * limits.linear_speed.value;
            let mut speed = speed_cap.min(
                limits.wheel_speed.value / (1.0 + curvature.abs() * limits.track_width.value / 2.0),
            );
            if curvature != 0.0 {
                speed = speed.min(crate::numeric::sqrt(
                    limits.lateral_acceleration.value / curvature.abs(),
                ));
            }
            if !distance.is_finite() || !curvature.is_finite() {
                return Err(PathError::InvalidPoint(index));
            }
            samples.push(PathSample {
                pose: Pose::new(point.position, crate::geometry::bearing(chord)),
                curvature,
                distance,
                speed,
                speed_cap,
                time: 0.0,
            });
            incoming_length = outgoing_length;
        }
        parameterize(&mut samples, limits, &mut checkpoint).await?;
        Ok(Self {
            samples: Cow::Owned(samples),
            limits,
        })
    }

    /// Reparameterize tangent-connected paths as one continuous trajectory.
    /// Authored speed caps survive the original stop-at-end profiles.
    /// The caller supplies the common physical limits. No geometric replanning occurs.
    pub async fn join_cooperative<F>(
        paths: &[&Path],
        limits: Limits,
        mut checkpoint: F,
    ) -> Result<Self, PathError>
    where
        F: core::ops::AsyncFnMut() -> bool,
    {
        if !limits.is_valid() {
            return Err(PathError::InvalidLimits);
        }
        let mut samples: Vec<PathSample> = Vec::new();
        for path in paths {
            if (path.limits.track_width.value - limits.track_width.value).abs() > 1e-8 {
                return Err(PathError::InvalidLimits);
            }
            if let Some(previous) = samples.last_mut() {
                let start = path.start();
                if previous.pose.position.distance(start.pose.position) > JOIN_POSITION_TOLERANCE
                    || crate::geometry::wrap_heading(previous.pose.heading - start.pose.heading)
                        .value
                        .abs()
                        > 0.04
                {
                    return Err(PathError::InvalidPoint(samples.len() - 1));
                }
                previous.speed_cap = previous.speed_cap.min(start.speed_cap);
            }
            let offset = samples.last().map_or(0.0, |s| s.distance);
            let skip = usize::from(!samples.is_empty());
            for (i, source) in path.samples().iter().enumerate().skip(skip) {
                if i % 32 == 0 && !checkpoint().await {
                    return Err(PathError::Cancelled);
                }
                if samples.len() >= MAX_POINTS {
                    return Err(PathError::TooManyPoints);
                }
                let mut sample = *source;
                sample.distance += offset;
                sample.time = 0.0;
                samples.push(sample);
            }
        }
        if samples.len() < 3 {
            return Err(PathError::TooFewPoints);
        }
        // Recompute the tangent/curvature at joined samples, exactly as in
        // ordinary path generation; this also preserves curvature continuity.
        let last = samples.len() - 1;
        for i in 0..=last {
            if i % 32 == 0 && !checkpoint().await {
                return Err(PathError::Cancelled);
            }
            let before = samples[i.saturating_sub(1)].pose.position;
            let after = samples[(i + 1).min(last)].pose.position;
            let position = samples[i].pose.position;
            let incoming = position - before;
            let outgoing = after - position;
            let chord = after - before;
            let cross = incoming.perp_dot(outgoing);
            if i > 0 && i < last && incoming.dot(outgoing) < 0.0 && cross.abs() < 1e-9 {
                return Err(PathError::InvalidPoint(i));
            }
            let denominator = incoming.length() * outgoing.length() * chord.length();
            let curvature = if denominator > 0.0 {
                2.0 * cross / denominator
            } else {
                0.0
            };
            let sample = &mut samples[i];
            sample.curvature = curvature;
            sample.pose.heading = crate::geometry::bearing(chord);
            sample.speed = sample.speed_cap.min(limits.linear_speed.value).min(
                limits.wheel_speed.value / (1.0 + curvature.abs() * limits.track_width.value / 2.0),
            );
            if curvature != 0.0 {
                sample.speed = sample.speed.min(crate::numeric::sqrt(
                    limits.lateral_acceleration.value / curvature.abs(),
                ));
            }
        }
        parameterize(&mut samples, limits, &mut checkpoint).await?;
        Ok(Self {
            samples: Cow::Owned(samples),
            limits,
        })
    }

    /// Borrow a host-generated trajectory without allocating or parameterizing
    /// it on the controller. The producer must use the same physical limits
    /// and path algorithm; this checks the serialized sample invariants.
    pub fn from_precomputed(
        samples: &'static [PathSample],
        limits: Limits,
    ) -> Result<Self, PathError> {
        if !limits.is_valid() {
            return Err(PathError::InvalidLimits);
        }
        if samples.len() < 3 {
            return Err(PathError::TooFewPoints);
        }
        if samples.len() > MAX_POINTS {
            return Err(PathError::TooManyPoints);
        }
        for (i, sample) in samples.iter().enumerate() {
            if !sample.pose.is_finite()
                || !sample.curvature.is_finite()
                || !sample.distance.is_finite()
                || !sample.time.is_finite()
                || !sample.speed_cap.is_finite()
                || sample.speed_cap < 0.0
                || sample.speed > sample.speed_cap.min(limits.linear_speed.value) + 1e-8
                || !sample.speed.is_finite()
                || sample.speed < 0.0
                || (i == 0 && (sample.distance != 0.0 || sample.time != 0.0))
                || ((i == 0 || i + 1 == samples.len()) && sample.speed != 0.0)
                || (i > 0 && !parameterization::valid_segment(samples[i - 1], *sample, limits))
            {
                return Err(PathError::InvalidPoint(i));
            }
        }
        Ok(Self {
            samples: Cow::Borrowed(samples),
            limits,
        })
    }

    /// Samples of the prepared path in increasing arc length.
    pub fn samples(&self) -> &[PathSample] {
        &self.samples
    }

    pub fn limits(&self) -> Limits {
        self.limits
    }
    pub fn start(&self) -> PathSample {
        self.samples[0]
    }
    pub fn end(&self) -> PathSample {
        self.samples[self.samples.len() - 1]
    }
    pub fn at_distance(&self, distance: Length) -> PathSample {
        let distance = distance.value;
        let Some((a, b)) = self.bracket(distance, |sample| sample.distance) else {
            return if distance > 0.0 {
                self.end()
            } else {
                self.start()
            };
        };
        let travel = distance - a.distance;
        let acceleration = (b.speed - a.speed) / (b.time - a.time);
        let speed =
            crate::numeric::sqrt((a.speed * a.speed + 2.0 * acceleration * travel).max(0.0));
        let time = a.time + 2.0 * travel / (a.speed + speed);
        blend(a, b, distance, time, speed)
    }
    pub fn at_time(&self, time: Time) -> PathSample {
        let time = time.value;
        let Some((a, b)) = self.bracket(time, |sample| sample.time) else {
            return if time > 0.0 { self.end() } else { self.start() };
        };
        let elapsed = time - a.time;
        let speed = a.speed + (b.speed - a.speed) * elapsed / (b.time - a.time);
        let distance = (a.distance + (a.speed + speed) * elapsed / 2.0).min(b.distance);
        blend(a, b, distance, time, speed)
    }

    fn bracket(
        &self,
        query: f64,
        key: impl Fn(PathSample) -> f64,
    ) -> Option<(PathSample, PathSample)> {
        let upper = self.samples.partition_point(|sample| key(*sample) < query);
        (0 < upper && upper < self.samples.len())
            .then(|| (self.samples[upper - 1], self.samples[upper]))
    }
}

/// Synchronous algorithms supply an always-ready checkpoint. They share
/// the implementation with cooperative callers without requiring an executor.
#[cfg(not(target_os = "vexos"))]
pub(super) fn complete_ready<F: core::future::Future>(future: F) -> F::Output {
    let mut future = core::pin::pin!(future);
    let mut context = core::task::Context::from_waker(core::task::Waker::noop());
    match core::future::Future::poll(future.as_mut(), &mut context) {
        core::task::Poll::Ready(output) => output,
        core::task::Poll::Pending => unreachable!("ready checkpoint suspended"),
    }
}

fn blend(a: PathSample, b: PathSample, distance: f64, time: f64, speed: f64) -> PathSample {
    let fraction = (distance - a.distance) / (b.distance - a.distance);
    PathSample {
        pose: a.pose.interpolate(b.pose, fraction),
        curvature: a.curvature + (b.curvature - a.curvature) * fraction,
        speed,
        speed_cap: a.speed_cap + (b.speed_cap - a.speed_cap) * fraction,
        distance,
        time,
    }
}

fn reachable(speed: f64, acceleration: f64, distance: f64) -> f64 {
    crate::numeric::sqrt(speed * speed + 2.0 * acceleration * distance)
}

/// Shared forward/backward velocity parameterization for authored and joined paths.
async fn parameterize<F>(
    samples: &mut [PathSample],
    limits: Limits,
    checkpoint: &mut F,
) -> Result<(), PathError>
where
    F: core::ops::AsyncFnMut() -> bool,
{
    let last = samples.len() - 1;
    samples[0].speed = 0.0;
    samples[last].speed = 0.0;
    for i in 1..=last {
        if i % 32 == 0 && !checkpoint().await {
            return Err(PathError::Cancelled);
        }
        let previous = samples[i - 1];
        let sample = &mut samples[i];
        sample.speed = sample.speed.min(reachable(
            previous.speed,
            limits.acceleration.value,
            sample.distance - previous.distance,
        ));
    }
    for index in (0..last).rev() {
        if index % 32 == 0 && !checkpoint().await {
            return Err(PathError::Cancelled);
        }
        let next = samples[index + 1];
        let current = &mut samples[index];
        current.speed = current.speed.min(reachable(
            next.speed,
            limits.deceleration.value,
            next.distance - current.distance,
        ));
    }
    parameterization::limit_wheels(samples, limits, checkpoint).await?;
    for index in 1..=last {
        if index % 32 == 0 && !checkpoint().await {
            return Err(PathError::Cancelled);
        }
        let previous = samples[index - 1];
        let current = &mut samples[index];
        let speed_sum = current.speed + previous.speed;
        if speed_sum <= 0.0 {
            return Err(PathError::BlockedSegment(index));
        }
        current.time = previous.time + 2.0 * (current.distance - previous.distance) / speed_sum;
        if !current.time.is_finite() {
            return Err(PathError::InvalidPoint(index));
        }
    }
    Ok(())
}
