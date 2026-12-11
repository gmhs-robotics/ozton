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

#[derive(Debug, Clone, Copy)]
pub struct DriveOptions {
    pub track_width: Length,
    pub maximum_wheel_speed: Velocity,
    pub position_tolerance: Length,
    pub heading_tolerance: Angle,
    pub speed_tolerance: Velocity,
    pub angular_speed_tolerance: AngularVelocity,
    pub settle: Duration,
}

impl DriveOptions {
    /// Supply arrival tolerances, velocity tolerances, and required settle time.
    pub const fn with_settling(
        mut self,
        position: Length,
        heading: Angle,
        speed: Velocity,
        angular_speed: AngularVelocity,
        settle: Duration,
    ) -> Self {
        self.position_tolerance = position;
        self.heading_tolerance = heading;
        self.speed_tolerance = speed;
        self.angular_speed_tolerance = angular_speed;
        self.settle = settle;
        self
    }

    /// Settling defaults for a differential robot.
    pub const fn differential(track_width: Length, maximum_wheel_speed: Velocity) -> Self {
        Self {
            track_width,
            maximum_wheel_speed,
            position_tolerance: ozton_math::qty!(0.025 m),
            heading_tolerance: ozton_math::qty!(0.06 rad),
            speed_tolerance: Velocity {
                value: 0.04,
                ..Velocity::ZERO
            },
            angular_speed_tolerance: AngularVelocity {
                value: 0.12,
                ..AngularVelocity::ZERO
            },
            settle: Duration::from_millis(120),
        }
    }

    pub fn valid(self) -> bool {
        [
            self.track_width.value,
            self.maximum_wheel_speed.value,
            self.position_tolerance.value,
            self.heading_tolerance.value,
            self.speed_tolerance.value,
            self.angular_speed_tolerance.value,
        ]
        .iter()
        .all(|value| value.is_finite() && *value > 0.0)
    }
}

/// Targets supported by the differential feedback controller.
#[derive(Clone, Copy, Debug)]
pub enum DifferentialTarget {
    Turn {
        heading: Angle,
    },
    TurnToPoint {
        target: DVec2,
    },
    Swing {
        heading: Angle,
        hold_left: bool,
    },
    DriveToPoint {
        target: DVec2,
        reverse: bool,
        maximum_speed: Velocity,
    },
    DriveToPose {
        target: Pose,
        reverse: bool,
        maximum_speed: Velocity,
    },
    DriveDistance {
        meters: Length,
        heading: Option<Angle>,
        maximum_speed: Velocity,
    },
    DriveArc {
        radius: Length,
        sweep: Angle,
        maximum_speed: Velocity,
    },
}

/// The differential controller and initial measurements for a single target.
#[derive(Default)]
pub struct DifferentialFeedback {
    pid: MotionPid,
    start_travel: Option<f64>,
    start_heading: Option<Angle>,
    config: crate::MotionConfig,
    last_wheels: [f64; 2],
}

impl DifferentialFeedback {
    pub const fn new(tuning: DriveTuning) -> Self {
        Self {
            pid: MotionPid::new(tuning),
            start_travel: None,
            start_heading: None,
            config: crate::MotionConfig::DEFAULT,
            last_wheels: [0.0; 2],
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

    /// Switch feedback settings without discarding the applied wheel state.
    pub(crate) fn reconfigure(&mut self, config: crate::MotionConfig) {
        let wheels = self.last_wheels;
        *self = Self::new(config.tuning).with_config(config);
        self.last_wheels = wheels;
    }

    /// Reset feedback without losing the wheel command used by the slew limiter.
    pub(crate) fn reset_feedback(&mut self) {
        self.pid.reset();
    }

    /// Reset command state when feedback is interrupted.
    pub fn reset(&mut self) {
        self.reset_feedback();
        self.last_wheels = [0.0; 2];
    }

    /// Returns wheel speeds in metres per second and whether the latest sample
    /// meets all arrival tolerances. The caller applies the required settle time.
    pub fn step(
        &mut self,
        target: DifferentialTarget,
        feedback: Feedback,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], bool) {
        self.step_inner(target, feedback, dt, options)
    }

    fn step_inner(
        &mut self,
        target: DifferentialTarget,
        feedback: Feedback,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], bool) {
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
        let angular = |pid: &mut MotionPid, error: f64| {
            pid.yaw(error, yaw_rate, 0.0, yaw_limit, dt)
        };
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
                let mut wheels = [0.0; 2];
                if !ready {
                    wheels[active] = previous + (speed - previous).clamp(-step, step);
                }
                self.last_wheels = wheels;
                return (wheels, ready);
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
                    let wheels = if slow {
                        [0.0; 2]
                    } else {
                        drive(
                            self.pid.forward(0.0, forward_rate, maximum_speed.value, dt),
                            angular(&mut self.pid, 0.0),
                        )
                    };
                    return self.limit_step(wheels, slow, dt, options);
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
                let linear = forward(
                    &mut self.pid,
                    sign * distance * heading.cos().max(0.0),
                    maximum_speed.value,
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
                if distance <= options.position_tolerance.value {
                    let ready = final_error.abs() <= options.heading_tolerance.value && slow;
                    let linear = self.pid.forward(0.0, forward_rate, maximum_speed.value, dt);
                    let turn = if ready {
                        0.0
                    } else {
                        angular(&mut self.pid, final_error)
                    };
                    (drive(linear, turn), ready)
                } else {
                    let Some(guidance) = Boomerang::new(config.approach.boomerang_lead) else {
                        return self.limit_step([0.0; 2], false, dt, options);
                    };
                    let carrot = guidance.carrot(feedback.pose.position, *target, *reverse);
                    let bearing = ozton_math::geometry::bearing(carrot - feedback.pose.position);
                    let facing = if *reverse {
                        bearing + ozton_math::qty!(180 deg)
                    } else {
                        bearing
                    };
                    let heading = error_at(facing);
                    let sign = if *reverse { -1.0 } else { 1.0 };
                    let speed = forward(
                        &mut self.pid,
                        sign * distance * heading.cos().max(0.0),
                        maximum_speed.value,
                    );
                    let turn = angular(&mut self.pid, heading);
                    (drive(speed, turn), false)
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
                let limit = maximum_speed.value;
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
        self.limit_step(wheels, ready, dt, options)
    }

    /// Feed the actual applied wheel targets back to the slew limiter.
    /// Geometric arrival for a chained transition; no stationary dwell is required.
    pub(crate) fn transit_reached(
        &self,
        target: DifferentialTarget,
        feedback: Feedback,
        options: DriveOptions,
    ) -> bool {
        let pose = feedback.pose;
        let position = options.position_tolerance.value;
        let angle = options.heading_tolerance.value;
        let facing = |heading| wrap_heading(heading - pose.heading).value.abs() <= angle;
        match target {
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => facing(heading),
            DifferentialTarget::TurnToPoint { target } => {
                let delta = target - pose.position;
                delta.length() <= position || facing(ozton_math::geometry::bearing(delta))
            }
            DifferentialTarget::DriveToPoint { target, .. } => pose.position.distance(target) <= position,
            DifferentialTarget::DriveToPose { target, .. } => {
                pose.position.distance(target.position) <= position && facing(target.heading)
            }
            DifferentialTarget::DriveDistance { meters, heading, .. } => {
                let travel = self.start_travel.map_or(0.0, |start| feedback.forward_travel.value - start);
                (meters.value - travel).abs() <= position
                    && heading.or(self.start_heading).is_none_or(facing)
            }
            DifferentialTarget::DriveArc { radius, sweep, .. } => {
                let travel = self.start_travel.map_or(0.0, |start| feedback.forward_travel.value - start);
                (radius.value * sweep.value.abs() - travel).abs() <= position
                    && self.start_heading.is_some_and(|start| facing(start + sweep))
            }
        }
    }

    pub fn record_applied_wheels(&mut self, wheels: [f64; 2]) {
        self.last_wheels = wheels;
    }

    /// Apply coupled linear/angular command slew constraints without changing the public target API.
    pub fn limit_step(
        &mut self,
        desired: [f64; 2],
        ready: bool,
        dt: Duration,
        options: DriveOptions,
    ) -> ([f64; 2], bool) {
        if ready {
            self.last_wheels = [0.0; 2];
            return ([0.0; 2], true);
        }
        let width = options.track_width.value;
        let lateral_limit = self.config.limits.lateral_acceleration.value;
        let maximum = options.maximum_wheel_speed.value;
        let desired = desaturate(desired, maximum);
        let yaw = (desired[1] - desired[0]).abs() / width;
        let yaw_scale = if yaw > self.config.limits.angular_speed.value {
            self.config.limits.angular_speed.value / yaw
        } else {
            1.0
        };
        let desired = limit_lateral_acceleration(
            desired.map(|speed| speed * yaw_scale),
            width,
            lateral_limit,
        );
        let current_v = (self.last_wheels[0] + self.last_wheels[1]) * 0.5;
        let current_w = (self.last_wheels[1] - self.last_wheels[0]) / width;
        let desired_v = (desired[0] + desired[1]) * 0.5;
        let desired_w = (desired[1] - desired[0]) / width;
        let seconds = dt.as_secs_f64();
        let slew = |current: f64, target: f64, acceleration: f64, deceleration: f64| {
            let rate = if (current == 0.0 || current.signum() == target.signum())
                && target.abs() > current.abs()
            {
                acceleration
            } else {
                deceleration
            };
            let step = rate * seconds;
            current + (target - current).clamp(-step, step)
        };
        let v = slew(
            current_v,
            desired_v,
            self.config.limits.acceleration.value,
            self.config.limits.deceleration.value,
        );
        let w = slew(
            current_w,
            desired_w,
            self.config.limits.angular_acceleration.value,
            self.config.limits.angular_deceleration.value,
        );
        let desired = [v - w * width * 0.5, v + w * width * 0.5];
        let scale = self.config.limits.wheel_acceleration.map_or(1.0, |limit| {
            let delta = (desired[0] - self.last_wheels[0])
                .abs()
                .max((desired[1] - self.last_wheels[1]).abs());
            if delta > 0.0 {
                (limit.value * seconds / delta).min(1.0)
            } else {
                1.0
            }
        });
        let candidate = core::array::from_fn(|i| {
            self.last_wheels[i] + scale * (desired[i] - self.last_wheels[i])
        });
        self.last_wheels =
            limit_transition(self.last_wheels, candidate, width, maximum, lateral_limit);
        (self.last_wheels, false)
    }
}
