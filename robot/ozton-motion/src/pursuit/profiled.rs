//! Fixed-radius geometric Pure Pursuit and time-indexed trajectory tracking.
use core::f64::consts::PI;

use ozton_math::{
    following::LqrSchedule,
    geometry::{Pose, pursuit_curvature, wheel_speeds, wrap_heading},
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
    progress: Progress<'path>,
    geometric: PathSample,
    lookahead: Lookahead,
    guidance: Guidance,
    elapsed: f64,
    reference_speed_scale: f64,
    lqr: Option<LqrSchedule>,
}

impl<'path> ProfiledFollower<'path> {
    pub fn new(path: &'path Path, lookahead: Length) -> Self {
        Self {
            progress: Progress::new(path),
            geometric: path.start(),
            lookahead: Lookahead::fixed(lookahead),
            guidance: Guidance::PurePursuit,
            elapsed: 0.0,
            reference_speed_scale: 1.0,
            lqr: None,
        }
    }

    pub fn with_config(mut self, config: crate::PathConfig) -> Option<Self> {
        self.guidance = Guidance::new(config.guidance)?;
        self.reference_speed_scale = config.reference_speed_scale;
        if !config.lookahead.valid() {
            return None;
        }
        self.lookahead = config.lookahead;
        Some(self)
    }

    pub fn prepare(mut self, period: core::time::Duration, reverse: bool) -> Option<Self> {
        let scale = self.reference_speed_scale;
        if !(0.1..=1.0).contains(&scale) {
            return None;
        }
        if let Guidance::Lqr(controller) = self.guidance {
            let path = self.progress.path();
            self.lqr =
                Some(
                    controller.prepare(path.end().time / scale, period.as_secs_f64(), |t| {
                        let sample = path.at_time(ozton_math::qty!((t * scale) s));
                        let v = if reverse { -sample.speed } else { sample.speed };
                        [v * scale, sample.speed * sample.curvature * scale]
                    })?,
                );
        }
        Some(self)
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

    pub fn trajectory_finished(&self) -> bool {
        !matches!(self.guidance, Guidance::PurePursuit) && self.elapsed >= self.planned_duration()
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
            let launch = (0.5 * limits.acceleration.value * launch_dt.powi(2)).min(remaining);
            let speed = path
                .at_distance(ozton_math::qty!((self.geometric.distance + launch) m))
                .speed;
            let travel_pose = Pose::new(pose.position, pose.heading - facing);
            let carrot = self
                .progress
                .lookahead(pose.position, self.lookahead.nominal().value);
            let curvature = pursuit_curvature(travel_pose.to_local(carrot));
            let wheel =
                limits.wheel_speed.value / (1.0 + limits.track_width.value * curvature.abs() * 0.5);
            let lateral = (limits.lateral_acceleration.value / curvature.abs()).sqrt();
            let speed = speed.min(wheel).min(lateral);
            (if reverse { -speed } else { speed }, speed * curvature)
        } else {
            let scale = self.reference_speed_scale;
            let t = self.elapsed.min(path.end().time / scale);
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
            let command = match self.guidance {
                Guidance::Ramsete(controller) => controller.calculate(error, twist),
                Guidance::Lqr(_) => self
                    .lqr
                    .as_ref()
                    .map_or([0.0; 2], |schedule| schedule.calculate(t, error, twist)),
                Guidance::PurePursuit => [0.0; 2],
            };
            self.elapsed += dt.as_secs_f64() * rate;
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
        let mut follower = ProfiledFollower::new(&path, config.path.lookahead.nominal())
            .with_config(config.path)
            .unwrap()
            .prepare(dt, false)
            .unwrap();
        let pose = path.start().pose;
        follower.command(pose, false, dt, 0.5);
        follower.command(pose, false, dt, 0.5);
        assert_eq!(follower.elapsed, dt.as_secs_f64());
        follower.command(pose, false, dt, 1.);
        assert_eq!(follower.elapsed, 2. * dt.as_secs_f64());
    }
}
