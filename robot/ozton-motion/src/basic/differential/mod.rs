//! Closed-loop wheel-speed targets for differential motions.

use std::time::Duration;

use ozton_localization::Feedback;
use ozton_math::{
    desaturate,
    following::Boomerang,
    geometry::{DVec2, Pose, wheel_speeds, wrap_heading},
    uom::{
        ConstZero,
        si::{
            angular_velocity::radian_per_second,
            f64::{Angle, AngularVelocity, Length, Velocity},
            velocity::meter_per_second,
        },
    },
};

mod limits;
mod pid;
mod tuning;
use limits::{limit_lateral_acceleration, limit_transition};
use pid::MotionPid;
pub use tuning::DriveTuning;

mod options;
pub use options::DriveOptions;
mod target;
pub use target::DifferentialTarget;
mod arrival;
mod output;
#[cfg(test)]
mod tests;
/// The differential controller and initial measurements for a single target.
#[derive(Default)]
pub struct DifferentialFeedback {
    pid: MotionPid,
    start_travel: Option<f64>,
    start_heading: Option<Angle>,
    config: crate::MotionConfig,
    last_wheels: [f64; 2],
    pose_position_settled: bool,
    pose_recentering: bool,
    pub(crate) continuous_handoff: bool,
}

impl DifferentialFeedback {
    pub const fn new(tuning: DriveTuning) -> Self {
        Self {
            pid: MotionPid::new(tuning),
            start_travel: None,
            start_heading: None,
            config: crate::MotionConfig::DEFAULT,
            last_wheels: [0.0; 2],
            pose_position_settled: false,
            pose_recentering: false,
            continuous_handoff: false,
        }
    }

    pub const fn with_config(mut self, config: crate::MotionConfig) -> Self {
        self.pid = MotionPid::new(config.tuning).with_rate_filters(
            config.rates.linear_rate_filter,
            config.rates.angular_rate_filter,
        );
        self.config = config;
        self
    }

    pub(crate) fn seed_wheels(&mut self, wheels: [f64; 2]) {
        self.last_wheels = wheels;
    }

    /// Initialize physical slew state from measured chassis velocity at a junction.
    pub(crate) fn seed_velocity(&mut self, feedback: Feedback, options: DriveOptions) {
        self.last_wheels = [
            feedback.forward_velocity.value
                - feedback.angular_velocity.value * options.track_width.value * 0.5,
            feedback.forward_velocity.value
                + feedback.angular_velocity.value * options.track_width.value * 0.5,
        ];
    }

    pub(crate) fn remaining_stopping_distance(
        &self,
        target: &DifferentialTarget,
        feedback: Feedback,
    ) -> Option<f64> {
        match target {
            DifferentialTarget::DriveToPoint { target, .. } => {
                Some(feedback.pose.position.distance(*target))
            }
            DifferentialTarget::DriveToPose { target, .. } => {
                Some(feedback.pose.position.distance(target.position))
            }
            DifferentialTarget::DriveDistance { meters, .. } => self
                .start_travel
                .map(|start| (meters.value - (feedback.forward_travel.value - start)).abs()),
            _ => None,
        }
    }

    /// Returns wheel speeds in metres per second and whether the latest sample
    /// meets all arrival tolerances. The caller applies the required settle time.
    #[cfg(test)]
    pub fn step(
        &mut self,
        target: DifferentialTarget,
        feedback: Feedback,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], bool) {
        let (_, wheels, ready) = self.step_with_desired(target, feedback, dt, options);
        (wheels, ready)
    }

    /// Returns `(desired_wheels, applied_wheels, ready)` so callers can log
    /// pre-slew requests alongside the slew-limited output.
    pub(crate) fn step_with_desired(
        &mut self,
        target: DifferentialTarget,
        feedback: Feedback,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], [f64; 2], bool) {
        self.step_inner(target, feedback, dt, options)
    }

    fn step_inner(
        &mut self,
        target: DifferentialTarget,
        feedback: Feedback,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], [f64; 2], bool) {
        let linear_rate_squared = feedback.forward_velocity.value * feedback.forward_velocity.value
            + feedback.lateral_velocity.value * feedback.lateral_velocity.value;
        let slow = linear_rate_squared <= options.speed_tolerance.value.powi(2)
            && feedback.angular_velocity.value.abs() <= options.angular_speed_tolerance.value;
        let error_at = |heading| wrap_heading(heading - feedback.pose.heading).value;
        let steering_priority = matches!(
            &target,
            DifferentialTarget::DriveToPoint { .. } | DifferentialTarget::DriveToPose { .. }
        );
        let lateral_acceleration = self.config.limits.lateral_acceleration.value;
        let drive = |linear: f64, angular: f64| {
            if !steering_priority {
                return desaturate(
                    wheel_speeds(
                        Velocity::new::<meter_per_second>(linear),
                        AngularVelocity::new::<radian_per_second>(angular),
                        options.track_width,
                    )
                    .map(|speed| speed.value),
                    options.maximum_wheel_speed.value,
                );
            }
            let half = options.track_width.value * 0.5;
            let maximum = options.maximum_wheel_speed.value;
            // Preserve steering authority for target seeking. Arc tracking
            // supplies its own geometric yaw feedforward.
            let angular = angular.clamp(-maximum / half, maximum / half);
            let available = (maximum - angular.abs() * half)
                .max(0.0)
                .min(lateral_acceleration / angular.abs());
            let linear = linear.clamp(-available, available);
            wheel_speeds(
                Velocity::new::<meter_per_second>(linear),
                AngularVelocity::new::<radian_per_second>(angular),
                options.track_width,
            )
            .map(|speed| speed.value)
        };
        let forward_rate = feedback.forward_velocity.value;
        let yaw_rate = feedback.angular_velocity.value;
        let config = self.config;
        let yaw_limit = (2.0 * options.maximum_wheel_speed.value / options.track_width.value)
            .min(config.limits.angular_speed.value);
        let forward = |pid: &mut MotionPid, error: f64, limit: f64| {
            pid.forward(error, forward_rate, limit, dt)
        };
        let angular =
            |pid: &mut MotionPid, error: f64| pid.yaw(error, yaw_rate, 0.0, yaw_limit, dt);
        let (wheels, ready) = match &target {
            DifferentialTarget::Turn { heading } => {
                let error = error_at(*heading);
                let ready = error.abs() <= options.heading_tolerance.value;
                (
                    drive(
                        0.0,
                        if ready && slow {
                            0.0
                        } else {
                            angular(&mut self.pid, error)
                        },
                    ),
                    ready && slow,
                )
            }
            DifferentialTarget::Swing { heading, hold_left } => {
                let error = error_at(*heading);
                let ready = error.abs() <= options.heading_tolerance.value && slow;
                let rate = if ready {
                    0.0
                } else {
                    angular(&mut self.pid, error)
                };
                let active = usize::from(*hold_left);
                let sign = if *hold_left { 1.0 } else { -1.0 };
                let width = options.track_width.value;
                let speed = (rate * width * sign).clamp(
                    -options.maximum_wheel_speed.value,
                    options.maximum_wheel_speed.value,
                );
                let previous = self.last_wheels[active];
                let accelerating = previous == 0.0
                    || (speed.signum() == previous.signum() && speed.abs() > previous.abs());
                let limit = if accelerating {
                    (2.0 * config.limits.acceleration.value)
                        .min(width * config.limits.angular_acceleration.value)
                } else {
                    (2.0 * config.limits.deceleration.value)
                        .min(width * config.limits.angular_deceleration.value)
                }
                .min(
                    config
                        .limits
                        .wheel_acceleration
                        .map_or(f64::INFINITY, |v| v.value),
                );
                let step = limit * dt.as_secs_f64();
                let mut desired = [0.0; 2];
                if !ready {
                    desired[active] = speed;
                }
                let mut wheels = [0.0; 2];
                if !ready {
                    wheels[active] = previous + (speed - previous).clamp(-step, step);
                }
                self.last_wheels = wheels;
                return (desired, wheels, ready);
            }
            DifferentialTarget::TurnToPoint { target } => {
                let delta = *target - feedback.pose.position;
                let error = if delta.length_squared() <= options.position_tolerance.value.powi(2) {
                    0.0
                } else {
                    error_at(ozton_math::geometry::bearing(delta))
                };
                let ready = error.abs() <= options.heading_tolerance.value;
                (
                    drive(
                        0.0,
                        if ready && slow {
                            0.0
                        } else {
                            angular(&mut self.pid, error)
                        },
                    ),
                    ready && slow,
                )
            }
            DifferentialTarget::DriveToPoint {
                target,
                reverse,
                maximum_speed,
            } => {
                let delta = *target - feedback.pose.position;
                let distance = delta.length();
                let reached = distance <= options.position_tolerance.value;
                if reached {
                    let desired = if slow {
                        [0.0; 2]
                    } else {
                        drive(
                            self.pid.forward(0.0, forward_rate, maximum_speed.value, dt),
                            angular(&mut self.pid, 0.0),
                        )
                    };
                    let (wheels, ready) = self.limit_step(desired, slow, dt, options);
                    return (desired, wheels, ready);
                }
                let bearing = ozton_math::geometry::bearing(delta);
                let opposite = ozton_math::qty!(180 deg);
                let heading = error_at(if *reverse {
                    bearing + opposite
                } else {
                    bearing
                });
                // Project the position error onto the commanded travel axis.
                // Misalignment continuously reduces translation while yaw PID
                // retains steering authority; no stop-and-realign mode.
                let sign = if *reverse { -1.0 } else { 1.0 };
                let coast_cap = if self.continuous_handoff {
                    f64::INFINITY
                } else {
                    config.settling.coast_speed_limit(distance)
                };
                let linear = forward(
                    &mut self.pid,
                    sign * distance * heading.cos().max(0.0),
                    maximum_speed.value.min(coast_cap),
                );
                let turn = angular(&mut self.pid, heading);
                (drive(linear, turn), reached && slow)
            }
            DifferentialTarget::DriveToPose {
                target,
                reverse,
                maximum_speed,
            } => {
                let distance = feedback.pose.position.distance(target.position);
                let final_error = error_at(target.heading);
                let pos_hyst = if self.continuous_handoff { 1.0 } else { 1.5 };
                let in_position = if self.pose_position_settled {
                    distance <= options.position_tolerance.value * pos_hyst
                } else {
                    distance <= options.position_tolerance.value
                };
                self.pose_position_settled = in_position;
                if in_position {
                    let ready = final_error.abs() <= options.heading_tolerance.value && slow;
                    let linear = self.pid.forward(0.0, forward_rate, maximum_speed.value, dt);
                    let turn = if ready {
                        0.0
                    } else {
                        angular(&mut self.pid, final_error)
                    };
                    (drive(linear, turn), ready)
                } else {
                    let target_local = target.to_local(feedback.pose.position);
                    let overshot = if *reverse {
                        target_local.y < 0.0
                    } else {
                        target_local.y > 0.0
                    };
                    let sign = if *reverse { -1.0 } else { 1.0 };
                    let behind = if *reverse {
                        target_local.y
                    } else {
                        -target_local.y
                    };
                    let pullback = (target_local.x.abs() * 2.5).clamp(0.08, 0.14);
                    if overshot && target_local.x.abs() > options.position_tolerance.value * 1.1 {
                        self.pose_recentering = true;
                    } else if behind >= pullback {
                        self.pose_recentering = false;
                    }
                    let near_off_axis = !overshot
                        && !self.pose_recentering
                        && distance <= (options.position_tolerance.value * 12.0).max(0.16);
                    if self.pose_recentering && final_error.abs() <= core::f64::consts::FRAC_PI_3 {
                        // Latched pullback when overshot laterally: steer opposite cross-track
                        // while reversing so we return onto the target centerline instead of parallel-backing.
                        let reverse_steer =
                            (-sign * (target_local.x * 1.2).atan2(0.12)).clamp(-0.35, 0.35);
                        let desired_heading =
                            ozton_math::qty!((target.heading.value + reverse_steer) rad);
                        let reverse_err = error_at(desired_heading);
                        let pull_remaining = (pullback - behind).max(0.0);
                        let pull_brake = (2.0 * config.limits.deceleration.value * pull_remaining)
                            .sqrt()
                            .max(0.12);
                        let align_gate =
                            (1.0 - (reverse_err.abs() - 0.15).max(0.0) / 0.30).clamp(0.0, 1.0);
                        let speed = forward(
                            &mut self.pid,
                            -sign * pull_remaining.max(0.03) * align_gate,
                            maximum_speed.value.min(0.24).min(pull_brake),
                        );
                        let turn = angular(&mut self.pid, reverse_err);
                        (drive(speed, turn), false)
                    } else if overshot && final_error.abs() <= core::f64::consts::FRAC_PI_3 {
                        let along = feedback.pose.to_local(target.position).y;
                        let speed = forward(&mut self.pid, along, maximum_speed.value);
                        let turn = angular(&mut self.pid, final_error);
                        (drive(speed, turn), false)
                    } else if near_off_axis {
                        // Close to target: bounded cross-track steering smoothly aligns onto the
                        // final line without atan2 spikes as along -> 0, while respecting the
                        // longitudinal stopping distance to the target plane so we don't overshoot y = 0.
                        let cross_steer = sign * (target_local.x * 1.2).atan2(distance.max(0.11));
                        let desired_heading =
                            ozton_math::qty!((target.heading.value + cross_steer) rad);
                        let heading = error_at(desired_heading);
                        let brake_cap = (2.0 * config.limits.deceleration.value * behind.max(0.0))
                            .sqrt()
                            .max(0.16);
                        let coast_cap = if self.continuous_handoff {
                            if target_local.x.abs() > options.position_tolerance.value * 0.75 {
                                brake_cap
                            } else {
                                f64::INFINITY
                            }
                        } else {
                            config.settling.coast_speed_limit(distance).min(brake_cap)
                        };
                        let align_scale = final_error.cos().max(0.25);
                        let heading_gate =
                            if target_local.x.abs() > options.position_tolerance.value * 0.85 {
                                (1.0 - (heading.abs() - 0.10).max(0.0) / 0.25).clamp(0.0, 1.0)
                            } else {
                                heading.cos().max(0.0)
                            };
                        let speed = forward(
                            &mut self.pid,
                            sign * distance * heading.cos().max(0.0) * align_scale * heading_gate,
                            maximum_speed.value.min(coast_cap),
                        );
                        let turn = angular(&mut self.pid, heading);
                        (drive(speed, turn), false)
                    } else {
                        let Some(guidance) = Boomerang::new(config.approach.boomerang_lead) else {
                            let (wheels, ready) = self.limit_step([0.0; 2], false, dt, options);
                            return ([0.0; 2], wheels, ready);
                        };
                        let carrot = guidance.carrot(feedback.pose.position, *target, *reverse);
                        let bearing =
                            ozton_math::geometry::bearing(carrot - feedback.pose.position);
                        let facing = if *reverse {
                            bearing + ozton_math::qty!(180 deg)
                        } else {
                            bearing
                        };
                        let heading = error_at(facing);
                        let sign = if *reverse { -1.0 } else { 1.0 };
                        let coast_cap = if self.continuous_handoff {
                            f64::INFINITY
                        } else {
                            config.settling.coast_speed_limit(distance)
                        };
                        let speed = forward(
                            &mut self.pid,
                            sign * distance * heading.cos().max(0.0),
                            maximum_speed.value.min(coast_cap),
                        );
                        let turn = angular(&mut self.pid, heading);
                        (drive(speed, turn), false)
                    }
                }
            }
            DifferentialTarget::DriveDistance {
                meters,
                heading,
                maximum_speed,
            } => {
                let start = *self
                    .start_travel
                    .get_or_insert(feedback.forward_travel.value);
                let error = meters.value - (feedback.forward_travel.value - start);
                let heading =
                    error_at(heading.unwrap_or_else(|| {
                        *self.start_heading.get_or_insert(feedback.pose.heading)
                    }));
                let reached = error.abs() <= options.position_tolerance.value;
                let facing = heading.abs() <= options.heading_tolerance.value;
                let coast_cap = if self.continuous_handoff {
                    f64::INFINITY
                } else {
                    config.settling.coast_speed_limit(error.abs())
                };
                let limit = maximum_speed.value.min(coast_cap);
                let translation_error = if reached {
                    0.0
                } else {
                    error * heading.cos().max(0.0)
                };
                let speed = if reached && facing && slow {
                    0.0
                } else {
                    forward(&mut self.pid, translation_error, limit)
                };
                let turning = if facing && reached && slow {
                    0.0
                } else {
                    angular(&mut self.pid, heading)
                };
                (drive(speed, turning), reached && facing && slow)
            }
            DifferentialTarget::DriveArc {
                radius,
                sweep,
                maximum_speed,
            } => {
                let start = *self
                    .start_travel
                    .get_or_insert(feedback.forward_travel.value);
                let arc_length = radius.value * sweep.value.abs();
                let travel = feedback.forward_travel.value - start;
                let remaining = arc_length - travel;
                let reached = remaining.abs() <= options.position_tolerance.value;
                let start_heading = *self.start_heading.get_or_insert(feedback.pose.heading);
                let curvature = sweep.value.signum() / radius.value;
                let heading = error_at(
                    start_heading
                        + if reached {
                            *sweep
                        } else {
                            ozton_math::qty!((travel.clamp(0.0, arc_length) * curvature) rad)
                        },
                );
                let facing = heading.abs() <= options.heading_tolerance.value;
                let wheel_limit = (options.maximum_wheel_speed.value
                    / (1.0 + options.track_width.value * curvature.abs() * 0.5))
                    .min((config.limits.lateral_acceleration.value / curvature.abs()).sqrt());
                let limit = maximum_speed.value.min(wheel_limit);
                let speed = if reached && facing && slow {
                    0.0
                } else {
                    forward(&mut self.pid, if reached { 0.0 } else { remaining }, limit)
                };
                let feedforward = speed * curvature;
                let turning = if reached && facing && slow {
                    0.0
                } else {
                    self.pid.yaw(
                        heading,
                        yaw_rate,
                        feedforward,
                        config.approach.arc_correction_limit.value,
                        dt,
                    )
                };
                (drive(speed, turning), reached && facing && slow)
            }
        };
        let (limited, ready) = self.limit_step(wheels, ready, dt, options);
        (wheels, limited, ready)
    }
}
