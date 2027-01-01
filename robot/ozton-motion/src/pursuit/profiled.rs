//! Fixed-radius geometric Pure Pursuit and time-indexed trajectory tracking.
use core::f64::consts::PI;

use ozton_math::{
    geometry::{DVec2, Pose, direction, pursuit_curvature, wheel_speeds, wrap_heading},
    path::{Path, PathSample, progress::Progress},
    uom::si::{
        angular_velocity::radian_per_second,
        f64::{AngularVelocity, Length, Velocity},
        velocity::meter_per_second,
    },
};

use super::unicycle::Guidance;
use crate::Lookahead;

pub(crate) struct PathObservation {
    pub distance: f64,
    #[cfg(feature = "logging")]
    pub cross_track: f64,
    #[cfg(feature = "logging")]
    pub nominal_progress_time: f64,
}

pub(crate) struct ProfiledFollower<'path> {
    terminal_pose_correction: bool,
    arrival_reference: DVec2,
    maximum_reference_lead: Option<Length>,
    progress: Progress<'path>,
    geometric: PathSample,
    lookahead: Lookahead,
    guidance: Guidance,
    elapsed: f64,
    reference_speed_scale: f64,
}

impl<'path> ProfiledFollower<'path> {
    pub fn new(path: &'path Path, config: crate::PathConfig, guidance: Guidance) -> Self {
        Self {
            progress: Progress::new(path),
            terminal_pose_correction: config.terminal_pose_correction,
            arrival_reference: config.arrival_reference,
            maximum_reference_lead: config.maximum_reference_lead,
            geometric: path.start(),
            lookahead: config.lookahead,
            guidance,
            elapsed: 0.0,
            reference_speed_scale: config.reference_speed_scale,
        }
    }

    pub fn path(&self) -> &'path Path {
        self.progress.path()
    }

    pub fn arrival_error(&self, pose: Pose, target: Pose) -> f64 {
        pose.transform_point(self.arrival_reference)
            .distance(target.transform_point(self.arrival_reference))
    }

    fn time_scale(&self) -> f64 {
        if matches!(self.guidance, Guidance::PurePursuit) {
            1.0
        } else {
            self.reference_speed_scale
        }
    }

    pub fn planned_duration(&self) -> f64 {
        self.progress.path().end().time / self.time_scale()
    }

    pub fn needs_terminal(&self, remaining: f64, distance_to_end: f64, tolerance: Length) -> bool {
        if !self.terminal_pose_correction {
            return false;
        }
        if remaining <= 1e-6 {
            return true;
        }
        if matches!(self.guidance, Guidance::PurePursuit) {
            // Longer steering previews must not give the final approach more of the path.
            let radius = self
                .lookahead
                .nominal()
                .min(crate::PathConfig::DEFAULT.lookahead.nominal())
                .value;
            remaining <= (0.5 * radius).max(tolerance.value) && distance_to_end <= radius
        } else {
            self.elapsed >= self.planned_duration()
                || (remaining <= tolerance.value
                    && distance_to_end <= (2.0 * tolerance.value).max(0.04))
        }
    }

    pub fn observe(&mut self, pose: Pose, advance_limit: Length) -> PathObservation {
        self.progress.update(pose.position, advance_limit);
        let path = self.progress.path();
        let distance = self.progress.distance();
        self.geometric = path.at_distance(ozton_math::qty!((distance) m));
        PathObservation {
            distance,
            #[cfg(feature = "logging")]
            cross_track: self.geometric.pose.position.distance(pose.position),
            #[cfg(feature = "logging")]
            nominal_progress_time: self.geometric.time,
        }
    }

    pub fn command(
        &mut self,
        pose: Pose,
        reverse: bool,
        dt: core::time::Duration,
        rate: f64,
    ) -> [f64; 2] {
        let path = self.progress.path();
        let facing = ozton_math::qty!((if reverse { PI } else { 0.0 }) rad);
        let limits = path.limits();
        let (linear, angular) = if matches!(self.guidance, Guidance::PurePursuit) {
            let remaining = (path.end().distance - self.geometric.distance).max(0.0);
            // Look ahead a short launch horizon (~120 ms) along the velocity profile so
            // starting from rest (or slightly behind s = 0 after an open-loop stroke)
            // ramps smoothly instead of stalling at ~0.02 m/s.
            let launch_dt = dt.as_secs_f64().max(0.12);
            // A lateral miss can keep pursuit active right up to the endpoint.
            // Sampling its zero speed early would stall outside the handoff window.
            let launch = (0.5 * limits.acceleration.value * launch_dt.powi(2)).min(remaining * 0.5);
            let speed = path
                .at_distance(ozton_math::qty!((self.geometric.distance + launch) m))
                .speed;
            let travel_pose = Pose::new(pose.position, pose.heading - facing);
            let radius = self.lookahead.nominal().value;
            let end = path.end().pose;
            // Extend only the steering reference. Shrinking the preview to a
            // point turns small lateral errors into sharp turns at contact.
            let carrot = if !self.terminal_pose_correction && remaining < radius {
                end.position + direction(end.heading) * (radius - remaining)
            } else {
                self.progress.lookahead(pose.position, radius)
            };
            let curvature = pursuit_curvature(travel_pose.to_local(carrot));
            let wheel =
                limits.wheel_speed.value / (1.0 + limits.track_width.value * curvature.abs() * 0.5);
            let lateral = (limits.lateral_acceleration.value / curvature.abs()).sqrt();
            let speed = speed.min(wheel).min(lateral);
            (if reverse { -speed } else { speed }, speed * curvature)
        } else {
            let scale = self.reference_speed_scale;
            // A finite-horizon LQR's last gain belongs to its last moving
            // sample. Reusing it after the trajectory would seek a static pose.
            if self.elapsed >= self.planned_duration()
                || self.geometric.distance >= path.end().distance
            {
                return [0.; 2];
            }
            let t = self.elapsed;
            let reference = path.at_time(ozton_math::qty!((t * scale) s));
            let local = pose.to_local(reference.pose.position);
            let heading = wrap_heading(reference.pose.heading + facing - pose.heading).value;
            let velocity = if reverse {
                -reference.speed
            } else {
                reference.speed
            };
            let twist = [
                velocity * scale * rate,
                reference.speed * reference.curvature * scale * rate,
            ];
            let error = [local.y, -local.x, heading];
            let command = match &self.guidance {
                Guidance::Ramsete(controller) => controller.calculate(error, twist),
                Guidance::Lqr(schedule) => schedule.calculate(t, error, twist),
                Guidance::PurePursuit => [0.0; 2],
            };
            self.elapsed += dt.as_secs_f64() * rate;
            // Keep the trajectory sample and its feedback gains on the same
            // clock when wheel limits delay the robot, especially at a reversal.
            if let Some(lead) = self.maximum_reference_lead {
                let limit = path.at_distance(ozton_math::qty!((self.geometric.distance) m) + lead);
                self.elapsed = self.elapsed.min(limit.time / scale);
            }
            (command[0], command[1])
        };
        wheel_speeds(
            Velocity::new::<meter_per_second>(linear),
            AngularVelocity::new::<radian_per_second>(angular),
            limits.track_width,
        )
        .map(|speed| speed.value)
    }
}

#[cfg(all(test, not(target_os = "vexos")))]
#[test]
fn delayed_launch_limits_reference_progress_and_preserves_the_arrival_point() {
    use ozton_math::{path::PathBuilder, qty};
    let lead = qty!(0.03 m);
    let point = DVec2::new(0.01, 0.2);
    let config = crate::LtvLqr::new()
        .with_maximum_reference_lead(lead)
        .with_arrival_reference(point)
        .config();
    let path = PathBuilder::new(DVec2::ZERO, qty!(0.01 m))
        .line_to(DVec2::Y)
        .build(config.path_limits(qty!(0.3 m)))
        .unwrap();
    let dt = config.timing.period;
    let guidance = Guidance::prepare(&path, config.path, dt, false).unwrap();
    let mut follower = ProfiledFollower::new(&path, config.path, guidance);
    for _ in 0..100 {
        follower.command(path.start().pose, false, dt, 1.);
    }
    let limit = path.at_distance(lead).time;
    assert_eq!(follower.elapsed, limit);
    let advanced = path.at_distance(lead).pose;
    follower.observe(advanced, lead);
    follower.command(advanced, false, dt, 1.);
    assert!(follower.elapsed > limit && follower.elapsed <= limit + dt.as_secs_f64());

    let target = path.end().pose;
    let mut actual = Pose::new(target.position, qty!(0.25 rad));
    assert!(follower.arrival_error(actual, target) > 0.04);
    actual.position += target.transform_point(point) - actual.transform_point(point);
    assert!(follower.arrival_error(actual, target) < 1e-9);
}

#[cfg(all(test, not(target_os = "vexos")))]
#[test]
fn pose_seeking_requires_an_explicit_opt_in_for_every_follower() {
    use ozton_math::{geometry::DVec2, path::PathBuilder, qty};
    for (default, opted_in) in [
        (
            crate::PurePursuit::new().config(),
            crate::PurePursuit::new()
                .with_terminal_pose_correction(true)
                .config(),
        ),
        (
            crate::Ramsete::new().config(),
            crate::Ramsete::new()
                .with_terminal_pose_correction(true)
                .config(),
        ),
        (
            crate::LtvLqr::new().config(),
            crate::LtvLqr::new()
                .with_terminal_pose_correction(true)
                .config(),
        ),
    ] {
        let path = PathBuilder::new(DVec2::ZERO, qty!(0.02 m))
            .line_to(DVec2::Y)
            .build(default.path_limits(qty!(0.3 m)))
            .unwrap();
        for (config, expected) in [(default, false), (opted_in, true)] {
            let dt = config.timing.period;
            let guidance = Guidance::prepare(&path, config.path, dt, false).unwrap();
            let mut follower = ProfiledFollower::new(&path, config.path, guidance);
            let tolerance = config.settling.position_tolerance;
            assert_eq!(follower.needs_terminal(0.01, 0.01, tolerance), expected);
            assert_eq!(follower.needs_terminal(0., 0.1, tolerance), expected);
            if !matches!(follower.guidance, Guidance::PurePursuit) {
                follower.elapsed = follower.planned_duration();
                assert_eq!(follower.needs_terminal(0.1, 0.1, tolerance), expected);
                assert_eq!(follower.command(path.start().pose, false, dt, 1.), [0.; 2]);
            }
        }
    }
}

#[cfg(all(test, not(target_os = "vexos")))]
#[test]
fn tangent_preview_keeps_both_wheels_forward_near_an_offset_endpoint() {
    use ozton_math::{geometry::DVec2, path::PathBuilder, qty};
    let config = crate::PurePursuit::new().config();
    let path = PathBuilder::new(DVec2::ZERO, qty!(0.01 m))
        .line_to(DVec2::Y)
        .build(config.path_limits(qty!(0.3 m)))
        .unwrap();
    let mut follower = ProfiledFollower::new(&path, config.path, Guidance::PurePursuit);
    let pose = Pose::new(DVec2::new(0.01, 0.98), qty!(0 rad));
    follower.observe(pose, qty!(1 m));
    let [left, right] = follower.command(pose, false, config.timing.period, 1.);
    assert!(right > left && left > 0.);
    follower.observe(path.end().pose, qty!(0.1 m));
    assert_eq!(
        follower.command(path.end().pose, false, config.timing.period, 1.),
        [0.; 2]
    );
}

#[cfg(all(test, not(target_os = "vexos")))]
#[test]
fn timed_guidance_obeys_the_assist_reference_rate() {
    use ozton_math::{geometry::DVec2, path::PathBuilder, qty};
    for config in [
        crate::Ramsete::new().config(),
        crate::LtvLqr::new().config(),
    ] {
        let path = PathBuilder::new(DVec2::ZERO, qty!(0.02 m))
            .line_to(DVec2::Y)
            .build(config.path_limits(qty!(0.3 m)))
            .unwrap();
        let dt = config.timing.period;
        let guidance = Guidance::prepare(&path, config.path, dt, false).unwrap();
        let mut follower = ProfiledFollower::new(&path, config.path, guidance);
        let pose = path.start().pose;
        follower.command(pose, false, dt, 0.5);
        follower.command(pose, false, dt, 0.5);
        assert_eq!(follower.elapsed, dt.as_secs_f64());
        follower.command(pose, false, dt, 1.);
        assert_eq!(follower.elapsed, 2. * dt.as_secs_f64());
    }
}
