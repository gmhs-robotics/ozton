use std::time::{Duration, Instant};

use ozton_diagnostics::{log_event, log_fields, log_row, wire::Value};
use ozton_drivetrain::{BrakeMode, ChassisCommand, WheelCommand};
use ozton_localization::{Feedback, LocalizationEstimate};
use ozton_math::{
    geometry::wrap_heading,
    uom::si::{
        f64::{Length, Velocity},
        velocity::meter_per_second,
    },
};

use super::{MotionExecution, PoseMotionError, RangeResetDrive};
use crate::{
    MotionController, MotionOutput, RobotState,
    basic::differential::{DifferentialFeedback, DifferentialTarget, DriveOptions},
};

/// A stopping path needs pose feedback while it still has steering room.
fn terminal_capture(remaining: f64, distance: f64, lookahead: f64) -> bool {
    remaining <= 1e-6 || (remaining <= lookahead && distance <= lookahead)
}

#[cfg(test)]
#[test]
fn terminal_capture_recovers_when_projection_reaches_end() {
    // Recorded Override failure: progress reached 0.431846 m, while the
    // robot was still 70.745 mm and 64.7 degrees from the goal pose.
    assert!(terminal_capture(0.0, 0.070745, 0.1));
    assert!(terminal_capture(0.075, 0.085, 0.1));
    assert!(!terminal_capture(0.15, 0.085, 0.1));
    assert!(!terminal_capture(0.075, 0.2, 0.1));
}

pub(super) struct Trajectory<'a> {
    pub path: &'a ozton_math::path::Path,
    pub reverse: bool,
    pub target: ozton_math::geometry::Pose,
    pub timeout: Duration,
}

/// A path segment's controller and measured end gate.
pub(super) struct PathStage<'a> {
    pub config: crate::MotionConfig,
    pub end_distance: f64,
    pub name: Option<&'a str>,
}

/// A direction cusp must reach zero velocity, but does not require a dwell.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Arrival {
    Stop,
    Reverse,
    Continue,
}

pub(super) struct PoseSession<'a, D: MotionExecution> {
    pub(super) drive: &'a mut D,
    pub(super) options: DriveOptions,
    config: crate::MotionConfig,
    previous_tick: Instant,
    started: Instant,
    finished: bool,
    applied_wheels: [f64; 2],
    last_feedback: Option<Duration>,
    fresh_at: Instant,
    running: bool,
}

impl<'a, D: MotionExecution> PoseSession<'a, D> {
    pub(super) fn new(
        drive: &'a mut D,
        options: DriveOptions,
        config: crate::MotionConfig,
    ) -> Result<Self, PoseMotionError<D::Error>> {
        if !options.valid() || !config.valid() {
            return Err(PoseMotionError::Configuration);
        }
        // Start every independent command with stopped output.
        drive.brake().map_err(PoseMotionError::StopFailed)?;
        let (lkp, lki, lkd) = config.tuning.linear.gains();
        let (akp, aki, akd) = config.tuning.angular.gains();
        log_row!(
            Debug,
            "MOTION_CONFIG",
            "linear_kp={lkp},linear_ki={lki},linear_kd={lkd},angular_kp={akp},angular_ki={aki},angular_kd={akd},wheel_limit_mps={:.6},accel_mps2={:.6},decel_mps2={:.6},lateral_accel_mps2={:.6},track_width_m={:.6}",
            options.maximum_wheel_speed.value,
            config.limits.acceleration.value,
            config.limits.deceleration.value,
            config.limits.lateral_acceleration.value,
            options.track_width.value
        );
        Ok(Self {
            drive,
            options,
            config,
            previous_tick: Instant::now(),
            started: Instant::now(),
            finished: false,
            applied_wheels: [0.0; 2],
            last_feedback: None,
            fresh_at: Instant::now(),
            running: false,
        })
    }

    pub(super) fn configure(
        &mut self,
        config: crate::MotionConfig,
    ) -> Result<(), PoseMotionError<D::Error>> {
        let options = config.options(self.drive.track_width());
        if !config.valid() || !options.valid() {
            return Err(PoseMotionError::Configuration);
        }
        self.options = options;
        self.config = config;
        Ok(())
    }

    async fn tick(&mut self) -> Result<Duration, PoseMotionError<D::Error>> {
        let period = self.config.timing.period;
        let deadline = self
            .previous_tick
            .checked_add(period)
            .ok_or(PoseMotionError::Configuration)?;
        self.drive.wait_until(deadline).await;
        let now = Instant::now();
        let dt = now.saturating_duration_since(self.previous_tick);
        self.previous_tick = now;
        ozton_diagnostics::profile::record(
            ozton_diagnostics::profile::Stage::ControlInterval,
            dt,
            period.saturating_add(self.config.timing.profiling_slack),
        );
        if !self.drive.motion_active() {
            return Err(PoseMotionError::Cancelled);
        }
        if dt.is_zero() || dt > self.config.timing.maximum_gap {
            return Err(PoseMotionError::ControlGap);
        }
        Ok(dt)
    }

    pub(super) async fn run_arrival(
        &mut self,
        target: DifferentialTarget,
        timeout: Duration,
        arrival: Arrival,
    ) -> Result<(), PoseMotionError<D::Error>> {
        self.run_with_arrival(target, timeout, arrival, None).await
    }

    pub(super) async fn run_swing(
        &mut self,
        target: DifferentialTarget,
        timeout: Duration,
        held: usize,
    ) -> Result<(), PoseMotionError<D::Error>> {
        self.run_with_arrival(target, timeout, Arrival::Stop, Some(held))
            .await
    }

    async fn run_with_arrival(
        &mut self,
        target: DifferentialTarget,
        timeout: Duration,
        arrival: Arrival,
        held: Option<usize>,
    ) -> Result<(), PoseMotionError<D::Error>> {
        let status = match target {
            DifferentialTarget::Turn { .. } | DifferentialTarget::TurnToPoint { .. } => {
                "Autonomous: turn"
            }
            DifferentialTarget::Swing { .. } => "Autonomous: swing turn",
            DifferentialTarget::DriveToPoint { .. } => "Autonomous: drive to point",
            DifferentialTarget::DriveToPose { .. } => "Autonomous: Boomerang pose",
            DifferentialTarget::DriveDistance { .. } => "Autonomous: drive distance",
            DifferentialTarget::DriveArc { .. } => "Autonomous: drive arc",
        };
        log_event!(Info, "motion", "{status}: started");
        log_row!(
            Debug,
            "MOTION_COMMAND",
            "state=start,command={status},timeout_ms={}",
            timeout.as_millis()
        );
        let [x, y, heading, travel, radius, sweep] = match target {
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => [
                f64::NAN,
                f64::NAN,
                heading.value,
                f64::NAN,
                f64::NAN,
                f64::NAN,
            ],
            DifferentialTarget::TurnToPoint { target }
            | DifferentialTarget::DriveToPoint { target, .. } => {
                [target.x, target.y, f64::NAN, f64::NAN, f64::NAN, f64::NAN]
            }
            DifferentialTarget::DriveToPose { target, .. } => [
                target.position.x,
                target.position.y,
                target.heading.value,
                f64::NAN,
                f64::NAN,
                f64::NAN,
            ],
            DifferentialTarget::DriveDistance {
                meters, heading, ..
            } => [
                f64::NAN,
                f64::NAN,
                heading.map_or(f64::NAN, |h| h.value),
                meters.value,
                f64::NAN,
                f64::NAN,
            ],
            DifferentialTarget::DriveArc { radius, sweep, .. } => [
                f64::NAN,
                f64::NAN,
                f64::NAN,
                f64::NAN,
                radius.value,
                sweep.value,
            ],
        };
        log_row!(
            Debug,
            "MOTION_TARGET",
            "command={status},x_m={x:.5},y_m={y:.5},heading_rad={heading:.5},travel_m={travel:.5},radius_m={radius:.5},sweep_rad={sweep:.5}"
        );
        let result = self.run_stage(target, timeout, status, arrival, held).await;
        match &result {
            Ok(()) => {
                log_row!(Debug, "MOTION_COMMAND", "state=complete,command={status}");
                if arrival == Arrival::Continue {
                    log_event!(Info, "motion", "{status}: transit reached");
                } else {
                    log_event!(Info, "motion", "{status}: settled");
                }
            }
            Err(error) => log_row!(
                Debug,
                "MOTION_COMMAND",
                "state=failed,command={status},reason={}",
                error.reason()
            ),
        }
        result
    }

    /// Run every autonomous controller on the same fresh-feedback, actuator
    /// and settling lifecycle. The controller supplies only its wheel command.
    async fn execute(
        &mut self,
        config: crate::MotionConfig,
        options: DriveOptions,
        timeout: Duration,
        step: impl FnMut(
            &mut DifferentialFeedback,
            &mut ControlTick<'_>,
        ) -> Result<MotionOutput, PoseMotionError<D::Error>>,
    ) -> Result<(), PoseMotionError<D::Error>> {
        let started = Instant::now();
        self.config = config;
        if !self.running {
            self.previous_tick = started;
            self.fresh_at = started;
            self.last_feedback = read_feedback(self.drive)
                .map_err(PoseMotionError::Tracking)?
                .map(|f| f.time);
            self.running = true;
        }
        let mut controller = ActiveStage {
            feedback: DifferentialFeedback::new(config.tuning).with_config(config),
            step,
            warnings: MotionWarnings::default(),
            settled: Duration::ZERO,
            settle: options.settle,
            started,
        };
        controller
            .feedback
            .record_applied_wheels(self.applied_wheels);
        loop {
            let tick = self.tick().await?;
            let _span = ozton_diagnostics::profile::Span::new(
                ozton_diagnostics::profile::Stage::MotionTick,
            );
            if started.elapsed() >= timeout {
                return Err(PoseMotionError::StageTimeout);
            }
            let Some(feedback) = read_feedback(self.drive).map_err(PoseMotionError::Tracking)?
            else {
                return Err(PoseMotionError::InvalidFeedback);
            };
            if self.last_feedback.is_some_and(|time| feedback.time <= time) {
                if self.fresh_at.elapsed() > config.timing.maximum_gap {
                    return Err(PoseMotionError::ControlGap);
                }
                continue;
            }
            let dt = self
                .last_feedback
                .map_or(tick, |time| feedback.time.saturating_sub(time));
            if dt > config.timing.maximum_gap {
                return Err(PoseMotionError::ControlGap);
            }
            if !valid_feedback(feedback) {
                return Err(PoseMotionError::InvalidFeedback);
            }
            self.last_feedback = Some(feedback.time);
            self.fresh_at = Instant::now();
            controller
                .warnings
                .pose(self.drive.localization().pose_trusted());
            let command = controller.step(
                (),
                &RobotState {
                    feedback: Some(feedback),
                },
                dt,
            )?;
            if command.complete && !matches!(command.command, ChassisCommand::Brake(_)) {
                // Transit does not write a zero command or release actuator ownership.
                return Ok(());
            }
            if matches!(command.command, ChassisCommand::Brake(_)) {
                self.drive.brake().map_err(PoseMotionError::StopFailed)?;
                self.applied_wheels = [0.0; 2];
            } else {
                self.drive
                    .apply_motion_command(command.command)
                    .map_err(PoseMotionError::Drive)?;
                self.applied_wheels = applied_wheels(command.command, options.track_width);
            }
            controller
                .feedback
                .record_applied_wheels(self.applied_wheels);
            self.drive.log_step(self.started.elapsed(), dt);
            if command.complete {
                return Ok(());
            }
        }
    }

    async fn run_stage(
        &mut self,
        target: DifferentialTarget,
        timeout: Duration,
        status: &str,
        arrival: Arrival,
        held: Option<usize>,
    ) -> Result<(), PoseMotionError<D::Error>> {
        let config = self.config;
        let options = self.options;
        let mut progress = Progress::default();
        self.execute(config, options, timeout, |controller, tick| {
            let feedback = tick.feedback;
            let dt = tick.dt;
            let (wheels, ready) = controller.step(target, feedback, dt, options);
            let transit = arrival == Arrival::Continue
                && controller.transit_reached(target, feedback, options);
            let complete = match arrival {
                Arrival::Continue => transit,
                Arrival::Reverse => ready,
                Arrival::Stop => tick.arrived(ready),
            };
            if progress.stalled(target, feedback, ready, dt, config) {
                tick.warnings.progress();
            } else {
                tick.warnings.progress_reported = false;
            }
            log_fields!(
                Trace,
                "MOTION_STEP",
                [
                    ("command", Value::Text(status)),
                    (
                        "sample_us",
                        Value::Unsigned(feedback.time.as_micros() as u64)
                    ),
                    (
                        "elapsed_ms",
                        Value::Unsigned(tick.elapsed.as_millis() as u64)
                    ),
                    ("dt_us", Value::Unsigned(dt.as_micros() as u64)),
                    ("x_m", Value::measurement(feedback.pose.position.x)),
                    ("y_m", Value::measurement(feedback.pose.position.y)),
                    (
                        "heading_rad",
                        Value::measurement(feedback.pose.heading.value)
                    ),
                    (
                        "forward_mps",
                        Value::measurement(feedback.forward_velocity.value)
                    ),
                    (
                        "lateral_mps",
                        Value::measurement(feedback.lateral_velocity.value)
                    ),
                    (
                        "yaw_radps",
                        Value::measurement(feedback.angular_velocity.value)
                    ),
                    (
                        "travel_m",
                        Value::measurement(feedback.forward_travel.value)
                    ),
                    ("left_target_mps", Value::measurement(wheels[0])),
                    ("right_target_mps", Value::measurement(wheels[1])),
                    ("complete", Value::Bool(complete)),
                ]
            );
            Ok(differential_output(
                wheels,
                options.track_width,
                complete,
                arrival != Arrival::Continue && ready,
                held,
            ))
        })
        .await
    }

    /// Execute a shared path profile, switching tracking laws at measured
    /// transit gates. The feedback loop and wheel limiter never restart there.
    pub(super) async fn follow_group(
        &mut self,
        trajectory: Trajectory<'_>,
        stages: &mut [PathStage<'_>],
        arrival: Arrival,
    ) -> Result<(), PoseMotionError<D::Error>> {
        let Trajectory {
            path,
            reverse,
            target,
            timeout,
        } = trajectory;
        use crate::pursuit::profiled::ProfiledFollower;
        let width = self.options.track_width;
        let configs: Vec<_> = stages
            .iter()
            .map(|stage| {
                stage
                    .config
                    .constrained_for_path(stage.config.options(width), path.limits())
            })
            .collect();
        let mut followers = Vec::with_capacity(stages.len());
        for (index, &(config, _)) in configs.iter().enumerate() {
            if index > 0 && config == configs[index - 1].0 {
                followers.push(None);
                continue;
            }
            let follower = ProfiledFollower::new(path, config.path.lookahead.nominal())
                .with_config(config.path)
                .and_then(|follower| follower.prepare(config.timing.period, reverse))
                .ok_or(PoseMotionError::Configuration)?;
            followers.push(Some(follower));
        }
        let mut follower = followers[0].take().ok_or(PoseMotionError::Configuration)?;
        let mut stage_index = 0;
        let (mut config, mut options) = configs[0];
        let initial_config = config;
        let final_options = configs.last().ok_or(PoseMotionError::Configuration)?.1;
        let mut best = f64::INFINITY;
        let mut no_progress = Duration::ZERO;
        let mut terminal = false;
        log_event!(Info, "motion", "Trajectory: started");
        let end = path.end();
        let planned_duration = follower.planned_duration();
        #[cfg(feature = "logging")]
        let path_id = {
            use std::sync::atomic::{AtomicU32, Ordering};
            static NEXT_PATH: AtomicU32 = AtomicU32::new(1);
            u64::from(NEXT_PATH.fetch_add(1, Ordering::Relaxed))
        };
        #[cfg(not(feature = "logging"))]
        let path_id = 0u64;
        log_row!(
            Debug,
            "PATH_PLAN",
            "path_id={path_id},duration_s={:.5},length_m={:.5},reverse={reverse},x_m={:.5},y_m={:.5},heading_rad={:.5},samples={},lookahead_m={:.5},guidance={:?}",
            planned_duration,
            end.distance,
            target.position.x,
            target.position.y,
            target.heading.value,
            path.samples().len(),
            config.path.lookahead.nominal().value,
            config.path.guidance
        );
        // Record the intended trajectory separately from measured motion.
        // Bounded preview: include both endpoints, at most 129 samples.
        #[cfg(feature = "logging")]
        if ozton_diagnostics::serial::recording_enabled() {
            let samples = path.samples();
            let stride = samples.len().div_ceil(128).max(1);
            for (index, sample) in samples.iter().enumerate() {
                if index % stride != 0 && index + 1 != samples.len() {
                    continue;
                }
                log_fields!(
                    Debug,
                    "PATH_SAMPLE",
                    [
                        ("path_id", Value::Unsigned(path_id)),
                        ("sample_index", Value::Unsigned(index as u64)),
                        ("x_m", Value::measurement(sample.pose.position.x)),
                        ("y_m", Value::measurement(sample.pose.position.y)),
                        ("heading_rad", Value::measurement(sample.pose.heading.value)),
                        ("progress_m", Value::measurement(sample.distance)),
                        ("speed_mps", Value::measurement(sample.speed)),
                        ("speed_cap_mps", Value::measurement(sample.speed_cap)),
                        ("curvature_inv_m", Value::measurement(sample.curvature)),
                        ("planned_time_s", Value::measurement(sample.time)),
                    ]
                );
            }
        }
        let started = Instant::now();
        let execution = self.execute(
            initial_config,
            final_options,
            timeout,
            |controller, tick| {
                let feedback = tick.feedback;
                let dt = tick.dt;
                let observation = follower.observe(
                    feedback.pose,
                    ozton_math::qty!((options.maximum_wheel_speed.value * dt.as_secs_f64() * config.path.progress_window_scale) m),
                );
                while stage_index + 1 < stages.len()
                    && observation.distance >= stages[stage_index].end_distance - 1e-7
                {
                    let stage = &mut stages[stage_index];
                    let junction = path.at_distance(ozton_math::qty!((stage.end_distance) m)).pose;
                    log_checkpoint(stage.name, "blend", junction, reverse, feedback.pose, feedback.forward_velocity.value);
                    stage_index += 1;
                    (config, options) = configs[stage_index];
                    log_row!(Info, "MOTION_GUIDANCE", "index={stage_index},guidance={:?},reverse={reverse},progress_m={:.5}", config.path.guidance, observation.distance);
                    if let Some(mut next) = followers[stage_index].take() {
                        next.seek(observation.distance);
                        follower = next;
                        controller.reconfigure(config);
                    }
                }
                let cross = observation.cross_track;
                tick.warnings.cross_track(cross, config.path.maximum_cross_track_error.value, config.path.cross_track_clear_fraction);
                let nominal_progress_time = observation.nominal_progress_time;
                let distance = feedback.pose.position.distance(target.position);
                let heading_error = wrap_heading(target.heading - feedback.pose.heading)
                    .value
                    .abs();
                let final_stage = stage_index + 1 == stages.len();
                let remaining = (end.distance - observation.distance).max(0.0);
                let reached = final_stage && distance <= options.position_tolerance.value;
                let slow = feedback.forward_velocity.value.powi(2) + feedback.lateral_velocity.value.powi(2)
                    <= options.speed_tolerance.value.powi(2)
                    && feedback.angular_velocity.value.abs() <= options.angular_speed_tolerance.value;
                // Geometric progress is monotonic, but arrival is not: a robot
                // can pass the final projection while still far from its pose.
                // Hand the final approach to the existing pose PID before the
                // zero-speed profile runs out. Continuous transit is unchanged.
                if !terminal && final_stage && arrival != Arrival::Continue
                    && terminal_capture(remaining, distance, config.path.lookahead.nominal().value)
                {
                    terminal = true;
                    best = f64::INFINITY;
                    no_progress = Duration::ZERO;
                    log_event!(Info, "motion", "Trajectory: terminal pose feedback");
                }
                let (requested, wheels, ready) = if terminal {
                    controller.step_with_desired(
                        DifferentialTarget::DriveToPose {
                            target,
                            reverse,
                            maximum_speed: options.maximum_wheel_speed,
                        },
                        feedback,
                        dt,
                        options,
                    )
                } else {
                    let ready = reached && slow
                        && (arrival == Arrival::Continue || heading_error <= options.heading_tolerance.value);
                    let requested = if reached && arrival == Arrival::Continue {
                        [0.0; 2]
                    } else {
                        follower.command(feedback.pose, reverse, dt)
                    };
                    let (wheels, _) = controller.limit_step(requested, ready, dt, options);
                    (requested, wheels, ready)
                };
                let objective = if terminal {
                    distance + config.path.progress_heading_weight.value * heading_error
                } else {
                    remaining
                };
                if ready || objective < best - config.path.progress_distance.value {
                    best = objective;
                    no_progress = Duration::ZERO;
                    tick.warnings.progress_reported = false;
                } else {
                    no_progress = no_progress.saturating_add(dt);
                }
                if no_progress >= config.timing.progress_timeout {
                    tick.warnings.progress();
                }
                let complete = match arrival {
                    Arrival::Continue => reached,
                    Arrival::Reverse => ready,
                    Arrival::Stop => tick.arrived(ready),
                };
                log_fields!(
                    Trace,
                    "PATH_TICK",
                    [
                        ("path_id", Value::Unsigned(path_id)),
                        ("sample_us", Value::Unsigned(feedback.time.as_micros() as u64)),
                        ("sample_ms", Value::Unsigned(feedback.time.as_millis() as u64)),
                        ("nominal_progress_s", Value::measurement(nominal_progress_time)),
                        ("progress_m", Value::measurement(observation.distance)),
                        ("cross_m", Value::measurement(cross)),
                        ("x_m", Value::measurement(feedback.pose.position.x)),
                        ("y_m", Value::measurement(feedback.pose.position.y)),
                        ("heading_rad", Value::measurement(feedback.pose.heading.value)),
                        ("error_m", Value::measurement(distance)),
                        ("heading_error_rad", Value::measurement(heading_error)),
                        ("left_mps", Value::measurement(wheels[0])),
                        ("right_mps", Value::measurement(wheels[1])),
                        ("complete", Value::Bool(complete)),
                        ("dt_us", Value::Unsigned(dt.as_micros() as u64)),
                        ("requested_left_mps", Value::measurement(requested[0])),
                        ("requested_right_mps", Value::measurement(requested[1])),
                        ("forward_mps", Value::measurement(feedback.forward_velocity.value)),
                        ("lateral_mps", Value::measurement(feedback.lateral_velocity.value)),
                        ("yaw_radps", Value::measurement(feedback.angular_velocity.value)),
                    ]
                );
                Ok(differential_output(wheels, options.track_width, complete, arrival != Arrival::Continue && ready, None))
            },
        )
        .await;
        if let Err(error) = &execution {
            log_row!(
                Info,
                "PATH_END",
                "path_id={path_id},state=failed,reason={}",
                error.reason()
            );
        }
        execution?;
        log_row!(Info, "PATH_END", "path_id={path_id},state=complete");
        let elapsed = started.elapsed();
        let pose = self.drive.localization().pose();
        let error = pose.position.distance(target.position);
        let heading_error = wrap_heading(target.heading - pose.heading).value.abs();
        let passed = error <= options.position_tolerance.value;
        log_row!(
            Info,
            "PATH_RESULT",
            "path_id={path_id},elapsed_us={},target_x_m={:.6},target_y_m={:.6},target_heading_rad={:.6},actual_x_m={:.6},actual_y_m={:.6},actual_heading_rad={:.6},error_m={error:.6},heading_error_rad={heading_error:.6},passed={passed}",
            elapsed.as_micros(),
            target.position.x,
            target.position.y,
            target.heading.value,
            pose.position.x,
            pose.position.y,
            pose.heading.value
        );
        log_row!(
            Info,
            "PATH_TIMING",
            "path_id={path_id},planned_s={:.5},actual_s={:.5},ratio={:.5}",
            planned_duration,
            elapsed.as_secs_f64(),
            elapsed.as_secs_f64() / planned_duration
        );
        let final_name = stages[stage_index].name;
        let forward = read_feedback(self.drive)
            .ok()
            .flatten()
            .map_or(f64::NAN, |feedback| feedback.forward_velocity.value);
        log_checkpoint(
            final_name,
            match arrival {
                Arrival::Reverse => "reverse",
                Arrival::Stop => "stop",
                Arrival::Continue => "continue",
            },
            end.pose,
            reverse,
            pose,
            forward,
        );
        log_event!(Info, "motion", "Trajectory: settled");
        Ok(())
    }

    pub(super) async fn try_distance_reset(
        &mut self,
        timeout: Duration,
    ) -> Result<bool, PoseMotionError<D::Error>>
    where
        D: RangeResetDrive,
    {
        self.drive.brake().map_err(PoseMotionError::StopFailed)?;
        let started = Instant::now();
        self.previous_tick = started;
        self.drive.localization_mut().request_distance_reset();
        log_event!(
            Info,
            "localization",
            "Stationary distance correction: requested"
        );
        loop {
            let dt = self.tick().await?;
            if started.elapsed() >= timeout {
                log_event!(
                    Warn,
                    "localization",
                    "Stationary distance correction: no accepted fix before timeout"
                );
                return Ok(false);
            }
            let feedback = read_feedback(self.drive).map_err(PoseMotionError::Tracking)?;
            self.drive.log_step(self.started.elapsed(), dt);
            if let Some(feedback) = feedback {
                if !valid_feedback(feedback) {
                    return Err(PoseMotionError::InvalidFeedback);
                }
                if feedback.reset_accepted {
                    log_event!(
                        Info,
                        "localization",
                        "Stationary distance correction: accepted"
                    );
                    return Ok(true);
                }
            }
        }
    }

    pub(super) fn finish<T>(
        mut self,
        outcome: Result<T, PoseMotionError<D::Error>>,
    ) -> Result<T, PoseMotionError<D::Error>> {
        self.drive.localization_mut().cancel_distance_reset();
        let stop = if outcome.is_ok() {
            self.drive.brake()
        } else {
            self.drive.emergency_brake()
        };
        let result = match (outcome, stop) {
            (outcome, Ok(())) => outcome,
            (Ok(_), Err(stop)) => Err(PoseMotionError::StopFailed(stop)),
            (Err(cause), Err(stop)) => Err(PoseMotionError::StopFailedAfter {
                cause: Box::new(cause),
                stop,
            }),
        };
        self.finished = true;
        if let Err(error) = &result {
            log_event!(Warn, "motion", "Motion ended: {}", error.reason());
        }
        result
    }
}

fn log_checkpoint(
    name: Option<&str>,
    junction: &str,
    target: ozton_math::geometry::Pose,
    reverse: bool,
    actual: ozton_math::geometry::Pose,
    speed: f64,
) {
    let name = name.unwrap_or("path");
    let heading = target.heading + ozton_math::qty!((if reverse { 180.0 } else { 0.0 }) deg);
    let error = target.position.distance(actual.position);
    let heading_error = wrap_heading(heading - actual.heading).value;
    log_row!(
        Info,
        "MOTION_CHECKPOINT",
        "stage={name},junction={junction},target_x_m={:.6},target_y_m={:.6},target_heading_rad={:.6},x_m={:.6},y_m={:.6},heading_rad={:.6},error_m={error:.6},heading_error_rad={heading_error:.6},forward_mps={speed:.5}",
        target.position.x,
        target.position.y,
        heading.value,
        actual.position.x,
        actual.position.y,
        actual.heading.value
    );
    let _ = (name, junction, error, heading_error, speed);
}

/// Fresh feedback and arrival state shared by every autonomous controller.
struct ControlTick<'a> {
    feedback: Feedback,
    dt: Duration,
    elapsed: Duration,
    warnings: &'a mut MotionWarnings,
    settled: &'a mut Duration,
    settle: Duration,
}

impl ControlTick<'_> {
    fn arrived(&mut self, ready: bool) -> bool {
        *self.settled = if ready {
            self.settled.saturating_add(self.dt)
        } else {
            Duration::ZERO
        };
        ready && *self.settled >= self.settle
    }
}

/// Bind the stateful control law to the same step contract as driver controllers.
struct ActiveStage<F> {
    feedback: DifferentialFeedback,
    step: F,
    warnings: MotionWarnings,
    settled: Duration,
    settle: Duration,
    started: Instant,
}

impl<F, E> MotionController for ActiveStage<F>
where
    F: FnMut(
        &mut DifferentialFeedback,
        &mut ControlTick<'_>,
    ) -> Result<MotionOutput, PoseMotionError<E>>,
{
    type Input = ();
    type Error = PoseMotionError<E>;

    fn step(
        &mut self,
        _: (),
        state: &RobotState,
        dt: Duration,
    ) -> Result<MotionOutput, Self::Error> {
        let feedback = state.feedback.ok_or(PoseMotionError::InvalidFeedback)?;
        (self.step)(
            &mut self.feedback,
            &mut ControlTick {
                feedback,
                dt,
                elapsed: self.started.elapsed(),
                warnings: &mut self.warnings,
                settled: &mut self.settled,
                settle: self.settle,
            },
        )
    }
}

fn differential_output(
    wheels: [f64; 2],
    width: Length,
    complete: bool,
    brake: bool,
    held: Option<usize>,
) -> MotionOutput {
    let command = if brake {
        ChassisCommand::Brake(BrakeMode::Coast)
    } else if let Some(held) = held {
        let mut commands =
            wheels.map(|speed| WheelCommand::Velocity(Velocity::new::<meter_per_second>(speed)));
        commands[held] = WheelCommand::Brake(BrakeMode::Hold);
        ChassisCommand::Wheels(commands)
    } else {
        ChassisCommand::Velocity {
            lateral: ozton_math::qty!(0 m/s),
            forward: ozton_math::qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
            yaw: ozton_math::qty!(((wheels[1] - wheels[0]) / width.value) rad/s),
        }
    };
    MotionOutput { command, complete }
}

fn applied_wheels(command: ChassisCommand, width: Length) -> [f64; 2] {
    match command {
        ChassisCommand::Velocity { forward, yaw, .. } => {
            ozton_math::geometry::wheel_speeds(forward, yaw, width).map(|speed| speed.value)
        }
        ChassisCommand::Wheels(commands) => commands.map(|command| command.velocity().value),
        _ => [0.0; 2],
    }
}

impl<D: MotionExecution> Drop for PoseSession<'_, D> {
    fn drop(&mut self) {
        if !self.finished {
            self.drive.localization_mut().cancel_distance_reset();
            let stopped = self.drive.emergency_brake();
            if stopped.is_ok() {
                log_event!(Info, "motion", "Motion interrupted; brake requested");
            } else {
                log_event!(Error, "motion", "Motion interrupted; brake request failed");
            }
        }
    }
}

fn read_feedback<D: MotionExecution>(
    drive: &D,
) -> Result<Option<Feedback>, ozton_localization::Fault> {
    drive.localization().feedback()
}

fn valid_feedback(feedback: Feedback) -> bool {
    feedback.pose.is_finite()
        && [
            feedback.forward_travel.value,
            feedback.forward_velocity.value,
            feedback.lateral_velocity.value,
            feedback.angular_velocity.value,
        ]
        .into_iter()
        .all(f64::is_finite)
}

#[derive(Default)]
struct Progress {
    start: Option<Feedback>,
    best: Option<f64>,
    elapsed: Duration,
}

impl Progress {
    fn stalled(
        &mut self,
        target: DifferentialTarget,
        feedback: Feedback,
        ready: bool,
        dt: Duration,
        config: crate::MotionConfig,
    ) -> bool {
        let start = *self.start.get_or_insert(feedback);
        let pose = feedback.pose;
        let error = match target {
            DifferentialTarget::DriveToPoint { target, .. } => pose.position.distance(target),
            DifferentialTarget::DriveToPose { target, .. } => {
                pose.position.distance(target.position)
                    + config.path.progress_heading_weight.value
                        * wrap_heading(target.heading - pose.heading).value.abs()
            }
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
                wrap_heading(heading - pose.heading).value.abs()
            }
            DifferentialTarget::TurnToPoint { target } => {
                let delta = target - pose.position;
                if delta.length() <= config.settling.position_tolerance.value {
                    0.0
                } else {
                    wrap_heading(ozton_math::geometry::bearing(delta) - pose.heading)
                        .value
                        .abs()
                }
            }
            DifferentialTarget::DriveDistance { meters, .. } => {
                (meters.value - (feedback.forward_travel.value - start.forward_travel.value)).abs()
            }
            DifferentialTarget::DriveArc { radius, sweep, .. } => {
                let remaining = (radius.value * sweep.value.abs()
                    - (feedback.forward_travel.value - start.forward_travel.value))
                    .abs();
                remaining
                    + radius.value
                        * wrap_heading(start.pose.heading + sweep - pose.heading)
                            .value
                            .abs()
            }
        };
        let improvement = match target {
            DifferentialTarget::Turn { .. }
            | DifferentialTarget::Swing { .. }
            | DifferentialTarget::TurnToPoint { .. } => config.path.progress_heading.value,
            _ => config.path.progress_distance.value,
        };
        let best = self.best.get_or_insert(error);
        if ready || error < *best - improvement {
            *best = error;
            self.elapsed = Duration::ZERO;
        } else {
            self.elapsed += dt;
        }
        self.elapsed >= config.timing.progress_timeout
    }
}

// Monitoring thresholds never change wheel output or terminate a valid motion.
#[derive(Default)]
struct MotionWarnings {
    progress_reported: bool,
    cross_track_reported: bool,
    pose_reported: bool,
}

impl MotionWarnings {
    fn progress(&mut self) {
        if !self.progress_reported {
            self.progress_reported = true;
            log_event!(Warn, "motion", "Low progress; continuing feedback");
        }
    }

    fn cross_track(&mut self, error: f64, threshold: f64, clear_fraction: f64) {
        if error > threshold && !self.cross_track_reported {
            log_event!(
                Warn,
                "motion",
                "Cross-track error above tuning threshold; continuing feedback"
            );
            self.cross_track_reported = true;
        } else if error <= threshold * clear_fraction {
            self.cross_track_reported = false;
        }
    }

    fn pose(&mut self, trusted: bool) {
        if !trusted && !self.pose_reported {
            log_event!(
                Warn,
                "motion",
                "Low pose confidence; continuing with finite feedback"
            );
        }
        self.pose_reported = !trusted;
    }
}
