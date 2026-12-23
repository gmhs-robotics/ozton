//! Unified `Motion` + `Mirrorable` execution for `Basic`, `Boomerang`, `PurePursuit`,
//! `Ramsete`, and `LtvLqr`.
use std::time::{Duration, Instant};

use ozton_diagnostics::{log_event, log_fields, log_row};
use ozton_drivetrain::{BrakeMode, ChassisCommand, Drivetrain, WheelCommand};
use ozton_field::FieldTransform;
use ozton_localization::{Feedback, LocalizationEstimate};
use ozton_log::Value;
use ozton_math::{
    geometry::{DVec2, Pose, bearing, direction, wrap_heading},
    path::Path,
    qty,
    uom::si::{
        f64::{Angle, Length, Velocity},
        velocity::meter_per_second,
    },
};

use super::{DifferentialModel, Engine, TravelDirection};
use crate::{
    Handoff, Mirrorable, Motion, MotionConfig, MotionContext, MotionError,
    basic::differential::{DifferentialFeedback, DifferentialTarget, DriveOptions},
    motion::MotionDrive,
    pursuit::profiled::ProfiledFollower,
};

#[derive(Clone, Copy)]
pub(super) enum Command<'a> {
    Path(&'a Path),
    Distance(Length),
    ForwardTo(DVec2),
    StraightPoint(DVec2),
    Heading(Angle),
    TurnPoint(DVec2),
    Point(DVec2),
    StraightPose(Pose),
    Pose(Pose),
    Arc(Length, Angle),
    Swing(Angle),
}

/// Any bound closed-loop or trajectory-following command.
pub struct SeekMotion<'a> {
    engine: Engine,
    command: Command<'a>,
    path_transform: FieldTransform,
}

impl<'a> SeekMotion<'a> {
    pub(super) const fn new(engine: Engine, command: Command<'a>) -> Self {
        Self {
            engine,
            command,
            path_transform: FieldTransform::Identity,
        }
    }

    fn valid(&self) -> bool {
        self.engine.config.valid()
            && match self.command {
                Command::Path(_) => true,
                Command::Distance(d) => d.value.is_finite(),
                Command::Heading(h) | Command::Swing(h) => h.value.is_finite(),
                Command::Point(p)
                | Command::TurnPoint(p)
                | Command::ForwardTo(p)
                | Command::StraightPoint(p) => p.is_finite(),
                Command::Pose(p) | Command::StraightPose(p) => p.is_finite(),
                Command::Arc(r, s) => {
                    r.value.is_finite()
                        && r.value > 0.0
                        && s.value.is_finite()
                        && s.value.abs() <= core::f64::consts::TAU
                }
            }
    }
}

impl Mirrorable for SeekMotion<'_> {
    fn mirrored(mut self, transform: FieldTransform) -> Self {
        self.command = match self.command {
            Command::Path(path) => {
                self.path_transform = transform.compose(self.path_transform);
                Command::Path(path)
            }
            Command::Distance(d) => Command::Distance(d),
            Command::ForwardTo(p) => Command::ForwardTo(transform.point(p)),
            Command::StraightPoint(p) => Command::StraightPoint(transform.point(p)),
            Command::Heading(h) => Command::Heading(transform.heading(h)),
            Command::TurnPoint(p) => Command::TurnPoint(transform.point(p)),
            Command::Point(p) => Command::Point(transform.point(p)),
            Command::StraightPose(p) => Command::StraightPose(transform.pose(p)),
            Command::Pose(p) => Command::Pose(transform.pose(p)),
            Command::Arc(r, s) => Command::Arc(r, transform.sweep(s)),
            Command::Swing(h) => Command::Swing(transform.heading(h)),
        };
        self
    }
}

impl<'p> crate::MotionOps for SeekMotion<'p> {}

impl<'p, M: DifferentialModel, T, L: LocalizationEstimate> Motion<Drivetrain<M, T, L>>
    for SeekMotion<'p>
{
    type Error = MotionError<M::Error>;

    fn entry_handoff(&self) -> Handoff {
        match self.command {
            Command::StraightPoint(_)
            | Command::StraightPose(_)
            | Command::Heading(_)
            | Command::TurnPoint(_)
            | Command::Swing(_)
            | Command::ForwardTo(_) => Handoff::Stop,
            Command::Point(_) | Command::Pose(_) if self.engine.travel.is_none() => Handoff::Stop,
            _ => Handoff::Continuous,
        }
    }

    fn handoff(&self) -> Handoff {
        match self.command {
            Command::Heading(_)
            | Command::TurnPoint(_)
            | Command::Swing(_)
            | Command::StraightPose(_)
            | Command::ForwardTo(_) => Handoff::Stop,
            Command::Point(_) | Command::Pose(_) if self.engine.travel.is_none() => Handoff::Stop,
            _ => Handoff::Continuous,
        }
    }

    fn entry_direction(&self) -> Option<TravelDirection> {
        match self.command {
            Command::Distance(d) if d.value > 0.0 => Some(TravelDirection::Forward),
            Command::Distance(d) if d.value < 0.0 => Some(TravelDirection::Backward),
            Command::StraightPoint(_) => {
                Some(self.engine.travel.unwrap_or(TravelDirection::Forward))
            }
            Command::Arc(_, _) => Some(TravelDirection::Forward),
            Command::Path(_) => Some(self.engine.travel.unwrap_or(TravelDirection::Forward)),
            Command::Point(_) | Command::Pose(_) => self.engine.travel,
            _ => None,
        }
    }

    async fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        if !self.valid() {
            return Err(MotionError::Configuration);
        }
        let width = ctx
            .drive
            .model
            .track_width()
            .ok_or(MotionError::Configuration)?;
        let config = self.engine.config;
        let options = config.options(width);
        let timeout = ctx.stage_timeout.unwrap_or(config.timing.stage_timeout);
        let handoff = ctx.handoff;

        if !ctx.drive.localization.pose_trusted() {
            return Err(MotionError::Unlocalized);
        }
        let start = ctx
            .drive
            .localization
            .pose()
            .ok_or(MotionError::Unlocalized)?;
        ctx.drive.localization.release_wall_contact();

        let reverse_for = |point: DVec2| {
            self.engine.travel.map_or_else(
                || {
                    wrap_heading(bearing(point - start.position) - start.heading)
                        .value
                        .abs()
                        > core::f64::consts::FRAC_PI_2
                },
                |dir| dir == TravelDirection::Backward,
            )
        };
        let speed = options.maximum_wheel_speed;

        match self.command {
            Command::Path(path) => {
                run_path(
                    ctx,
                    path,
                    self.path_transform,
                    self.engine,
                    options,
                    timeout,
                    handoff,
                )
                .await
            }
            Command::Distance(meters) => {
                run_target(
                    ctx,
                    DifferentialTarget::DriveDistance {
                        meters,
                        heading: Some(start.heading),
                        maximum_speed: speed,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::ForwardTo(point) => {
                let delta = point - start.position;
                let signed = delta.dot(direction(start.heading));
                run_target(
                    ctx,
                    DifferentialTarget::DriveDistance {
                        meters: qty!((signed) m),
                        heading: Some(start.heading),
                        maximum_speed: speed,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::StraightPoint(point) => {
                let delta = point - start.position;
                if delta.length() <= options.position_tolerance.value {
                    return Ok(());
                }
                let reverse = self.engine.travel == Some(TravelDirection::Backward);
                let heading = if reverse {
                    wrap_heading(bearing(delta) + qty!(180 deg))
                } else {
                    bearing(delta)
                };
                if wrap_heading(heading - start.heading).value.abs()
                    > options.heading_tolerance.value
                {
                    run_target(
                        ctx,
                        DifferentialTarget::Turn { heading },
                        config,
                        options,
                        timeout,
                        Handoff::Stop,
                        None,
                    )
                    .await?;
                }
                run_target(
                    ctx,
                    DifferentialTarget::DriveToPoint {
                        target: point,
                        reverse,
                        maximum_speed: speed,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::Heading(heading) => {
                run_target(
                    ctx,
                    DifferentialTarget::Turn { heading },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::TurnPoint(target) => {
                run_target(
                    ctx,
                    DifferentialTarget::TurnToPoint { target },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::Point(target) => {
                run_target(
                    ctx,
                    DifferentialTarget::DriveToPoint {
                        target,
                        reverse: reverse_for(target),
                        maximum_speed: speed,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::StraightPose(pose) => {
                let delta = pose.position - start.position;
                if delta.length() > options.position_tolerance.value {
                    let reverse = reverse_for(pose.position);
                    let heading = if reverse {
                        wrap_heading(bearing(delta) + qty!(180 deg))
                    } else {
                        bearing(delta)
                    };
                    if wrap_heading(heading - start.heading).value.abs()
                        > options.heading_tolerance.value
                    {
                        run_target(
                            ctx,
                            DifferentialTarget::Turn { heading },
                            config,
                            options,
                            timeout,
                            Handoff::Stop,
                            None,
                        )
                        .await?;
                    }
                    run_target(
                        ctx,
                        DifferentialTarget::DriveToPoint {
                            target: pose.position,
                            reverse,
                            maximum_speed: speed,
                        },
                        config,
                        options,
                        timeout,
                        Handoff::Stop,
                        None,
                    )
                    .await?;
                }
                run_target(
                    ctx,
                    DifferentialTarget::Turn {
                        heading: pose.heading,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::Pose(target) => {
                run_target(
                    ctx,
                    DifferentialTarget::DriveToPose {
                        target,
                        reverse: reverse_for(target.position),
                        maximum_speed: speed,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::Arc(radius, sweep) => {
                run_target(
                    ctx,
                    DifferentialTarget::DriveArc {
                        radius,
                        sweep,
                        maximum_speed: speed,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::Swing(heading) => {
                let sweep = wrap_heading(heading - start.heading);
                let hold_left = sweep.value >= 0.0;
                run_target(
                    ctx,
                    DifferentialTarget::Swing { heading, hold_left },
                    config,
                    options,
                    timeout,
                    Handoff::Stop,
                    Some(usize::from(!hold_left)),
                )
                .await
            }
        }
    }
}

async fn next_fresh_feedback<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    last_time: &mut Option<Duration>,
    timeout: Duration,
    max_gap: Duration,
) -> Result<(Feedback, Duration), MotionError<M::Error>> {
    let waiting_since = std::time::Instant::now();
    loop {
        ctx.check_hooks()?;
        if ctx.stage_elapsed() >= timeout {
            return Err(MotionError::StageTimeout);
        }
        let dt = ctx.wait_tick().await;
        ctx.check_hooks()?;
        if !ctx.drive.localization.pose_trusted() {
            return Err(MotionError::Unlocalized);
        }
        let Some(fb) = ctx.drive.localization.feedback()? else {
            if waiting_since.elapsed() >= max_gap {
                return Err(MotionError::ControlGap);
            }
            continue;
        };
        if !valid_feedback(fb) {
            return Err(MotionError::InvalidFeedback);
        }
        if last_time.is_some_and(|t| fb.time <= t) {
            if waiting_since.elapsed() >= max_gap {
                return Err(MotionError::ControlGap);
            }
            continue;
        }
        let sample_dt = last_time
            .map_or(dt, |t| fb.time.saturating_sub(t))
            .max(Duration::from_millis(1));
        if sample_dt > max_gap {
            return Err(MotionError::ControlGap);
        }
        *last_time = Some(fb.time);
        return Ok((fb, sample_dt));
    }
}

fn target_label(target: &DifferentialTarget) -> &'static str {
    match target {
        DifferentialTarget::Turn { .. } => "turn",
        DifferentialTarget::TurnToPoint { .. } => "turn_to_point",
        DifferentialTarget::Swing { .. } => "swing",
        DifferentialTarget::DriveToPoint { .. } => "drive_to_point",
        DifferentialTarget::DriveToPose { .. } => "drive_to_pose",
        DifferentialTarget::DriveDistance { .. } => "drive_distance",
        DifferentialTarget::DriveArc { .. } => "drive_arc",
    }
}

#[cfg(feature = "logging")]
mod intent;

#[derive(Default)]
struct MotionWarnings {
    cross_track_reported: bool,
    progress_reported: bool,
}

impl MotionWarnings {
    fn cross_track(&mut self, error: f64, maximum: f64, clear_fraction: f64) {
        if error > maximum {
            if !self.cross_track_reported {
                self.cross_track_reported = true;
                log_event!(
                    Warn,
                    "motion",
                    "Cross-track error {:.3} m exceeds {:.3} m",
                    error,
                    maximum
                );
            }
        } else if error <= maximum * clear_fraction {
            self.cross_track_reported = false;
        }
    }

    fn progress(&mut self) {
        if !self.progress_reported {
            self.progress_reported = true;
            log_event!(Warn, "motion", "Motion progress stalled");
        }
    }
}

#[derive(Default)]
struct StageProgress {
    best: Option<f64>,
    stalled: Duration,
}

impl StageProgress {
    fn update(
        &mut self,
        objective: Option<f64>,
        ready: bool,
        dt: Duration,
        threshold: f64,
        timeout: Duration,
    ) -> bool {
        if ready {
            self.stalled = Duration::ZERO;
            return false;
        }
        let Some(value) = objective.filter(|v| v.is_finite()) else {
            return false;
        };
        let improved = match self.best {
            None => {
                self.best = Some(value);
                true
            }
            Some(best) if value < best - threshold => {
                self.best = Some(value);
                true
            }
            Some(_) => false,
        };
        if improved {
            self.stalled = Duration::ZERO;
            false
        } else {
            self.stalled = self.stalled.saturating_add(dt);
            self.stalled >= timeout
        }
    }
}

fn target_objective(
    target: &DifferentialTarget,
    controller: &DifferentialFeedback,
    feedback: Feedback,
    heading_weight: f64,
) -> Option<f64> {
    match target {
        DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
            Some(wrap_heading(*heading - feedback.pose.heading).value.abs())
        }
        DifferentialTarget::TurnToPoint { target } => {
            let delta = *target - feedback.pose.position;
            Some(
                wrap_heading(bearing(delta) - feedback.pose.heading)
                    .value
                    .abs(),
            )
        }
        DifferentialTarget::DriveToPoint { target, .. } => {
            Some(feedback.pose.position.distance(*target))
        }
        DifferentialTarget::DriveToPose { target, .. } => {
            let dist = feedback.pose.position.distance(target.position);
            let hdg = wrap_heading(target.heading - feedback.pose.heading)
                .value
                .abs();
            Some(dist + heading_weight * hdg)
        }
        DifferentialTarget::DriveDistance { .. } => {
            controller.remaining_stopping_distance(target, feedback)
        }
        DifferentialTarget::DriveArc { .. } => None,
    }
}

fn target_progress_threshold(target: &DifferentialTarget, config: MotionConfig) -> f64 {
    match target {
        DifferentialTarget::Turn { .. }
        | DifferentialTarget::TurnToPoint { .. }
        | DifferentialTarget::Swing { .. } => config.path.progress_heading.value,
        _ => config.path.progress_distance.value,
    }
}

async fn run_target<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    target: DifferentialTarget,
    config: MotionConfig,
    options: DriveOptions,
    timeout: Duration,
    handoff: Handoff,
    held: Option<usize>,
) -> Result<(), MotionError<M::Error>> {
    ctx.reset_stage();
    let label = target_label(&target);
    let _ = label;
    log_row!(
        Debug,
        "MOTION_COMMAND",
        "state=start,command={label},timeout_ms={}",
        timeout.as_millis()
    );
    #[cfg(feature = "logging")]
    if let Some(start_pose) = ctx.drive.localization.pose() {
        intent::log_motion_target(label, start_pose, &target);
    }
    let mut controller = DifferentialFeedback::new(config.tuning).with_config(config);
    controller.continuous_handoff = handoff == Handoff::Continuous;

    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let mut settled = Duration::ZERO;
    let mut released_brake: Option<BrakeMode> = None;
    let mut seed_slew = true;
    let mut progress = StageProgress::default();
    let mut warnings = MotionWarnings::default();
    let progress_threshold = target_progress_threshold(&target, config);

    let result: Result<(), MotionError<M::Error>> =
        loop {
            let (feedback, dt) =
                match next_fresh_feedback(ctx, &mut last_time, timeout, config.timing.maximum_gap)
                    .await
                {
                    Ok(sample) => sample,
                    Err(error) => break Err(error),
                };
            if seed_slew {
                if let Some(wheels) = ctx.last_wheels {
                    controller.seed_wheels(wheels);
                } else {
                    controller.seed_velocity(feedback, options);
                }
                seed_slew = false;
            } else if released_brake.is_some() {
                controller.seed_velocity(feedback, options);
            }
            let (requested, wheels, ready) =
                controller.step_with_desired(target, feedback, dt, options);

            let objective = target_objective(
                &target,
                &controller,
                feedback,
                config.path.progress_heading_weight.value,
            );
            if progress.update(
                objective,
                ready,
                dt,
                progress_threshold,
                config.timing.progress_timeout,
            ) {
                warnings.progress();
            } else {
                warnings.progress_reported = false;
            }

            log_fields!(
                Trace,
                "MOTION_STEP",
                [
                    ("command", Value::Text(label)),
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
                    ("requested_left_mps", Value::measurement(requested[0])),
                    ("requested_right_mps", Value::measurement(requested[1])),
                    ("left_mps", Value::measurement(wheels[0])),
                    ("right_mps", Value::measurement(wheels[1])),
                    ("ready", Value::Bool(ready)),
                    ("dt_us", Value::Unsigned(dt.as_micros() as u64)),
                ]
            );

            if handoff == Handoff::Continuous
                && (ready || controller.transit_reached(target, feedback, options))
            {
                break Ok(());
            }

            if handoff == Handoff::Stop
                && released_brake.is_none()
                && let Some(rem) = controller.remaining_stopping_distance(&target, feedback)
                && config
                    .settling
                    .should_release_coast(rem, feedback.forward_velocity.value)
            {
                let mode = config
                    .settling
                    .release_brake_mode(rem, feedback.forward_velocity.value);
                released_brake = Some(mode);
                ctx.last_wheels = None;
                if let Err(err) = ctx.drive.brake_drive(mode).map_err(MotionError::StopFailed) {
                    break Err(err);
                }
                log_row!(
                    Debug,
                    "COAST_RELEASE",
                    "remaining_m={rem:.5},speed_mps={:.4}",
                    feedback.forward_velocity.value
                );
            }

            if ready {
                settled = settled.saturating_add(dt);
            } else {
                settled = Duration::ZERO;
            }

            let slow = feedback.forward_velocity.value.abs() <= options.speed_tolerance.value
                && feedback.angular_velocity.value.abs() <= options.angular_speed_tolerance.value;

            if handoff == Handoff::Stop && ready && settled >= options.settle {
                ctx.last_wheels = None;
                ctx.end_brake_mode = released_brake.unwrap_or(config.settling.brake_mode);
                if let Err(err) = ctx
                    .drive
                    .brake_drive(ctx.end_brake_mode)
                    .map_err(MotionError::StopFailed)
                {
                    break Err(err);
                }
                break Ok(());
            }

            // A glide is not arrival. Resume feedback control if stopped outside tolerance.
            if released_brake.is_some() && slow && !ready {
                released_brake = None;
            }
            if released_brake.is_some() || (handoff == Handoff::Stop && ready) {
                ctx.last_wheels = None;
                if let Err(err) = ctx
                    .drive
                    .brake_drive(released_brake.unwrap_or(config.settling.brake_mode))
                    .map_err(MotionError::StopFailed)
                {
                    break Err(err);
                }
            } else if let Some(held_side) = held {
                let mut cmds =
                    wheels.map(|s| WheelCommand::Velocity(Velocity::new::<meter_per_second>(s)));
                cmds[held_side] = WheelCommand::Brake(BrakeMode::Hold);
                if let Err(err) = ctx.drive.model.apply_command(ChassisCommand::Wheels(cmds)) {
                    break Err(err.into());
                }
                let mut applied = wheels;
                applied[held_side] = 0.0;
                ctx.last_wheels = Some(applied);
            } else {
                if let Err(err) = ctx.drive.model.apply_command(ChassisCommand::Velocity {
                    lateral: qty!(0 m/s),
                    forward: qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
                    yaw: qty!(((wheels[1] - wheels[0]) / options.track_width.value) rad/s),
                }) {
                    break Err(err.into());
                }
                ctx.last_wheels = Some(wheels);
            }
        };

    match &result {
        Ok(()) => log_row!(Debug, "MOTION_COMMAND", "state=complete,command={label}"),
        Err(error) => {
            let _ = error;
            log_row!(
                Debug,
                "MOTION_COMMAND",
                "state=failed,command={label},reason={}",
                error.reason()
            );
        }
    }
    result
}

async fn run_path<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    path: &Path,
    transform: FieldTransform,
    engine: Engine,
    raw_options: DriveOptions,
    timeout: Duration,
    handoff: Handoff,
) -> Result<(), MotionError<M::Error>> {
    ctx.reset_stage();
    let reverse = engine.travel == Some(TravelDirection::Backward);
    let (config, options) = engine
        .config
        .constrained_for_path(raw_options, path.limits());
    let mut follower = ProfiledFollower::new(path, config.path.lookahead.nominal())
        .with_config(config.path)
        .and_then(|f| f.prepare(config.timing.period, reverse))
        .ok_or(MotionError::Configuration)?;

    let mut slew = DifferentialFeedback::new(config.tuning).with_config(config);
    let mut seed_slew = true;

    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let end = path.end();
    let mut target_pose = transform.pose(end.pose);
    if reverse {
        target_pose.heading = wrap_heading(target_pose.heading + qty!(180 deg));
    }
    let planned_duration = follower.planned_duration();
    let mut terminal = false;
    let mut warnings = MotionWarnings::default();
    let mut best_remaining = end.distance;
    let mut no_progress = Duration::ZERO;

    #[cfg(feature = "logging")]
    let path_id = {
        use std::sync::atomic::{AtomicU32, Ordering};
        static NEXT_PATH: AtomicU32 = AtomicU32::new(1);
        u64::from(NEXT_PATH.fetch_add(1, Ordering::Relaxed))
    };
    #[cfg(not(feature = "logging"))]
    let path_id = 0u64;
    let _ = (path_id, planned_duration);

    log_event!(Info, "motion", "Path follower started");
    log_row!(
        Debug,
        "PATH_PLAN",
        "path_id={path_id},duration_s={:.5},length_m={:.5},reverse={reverse},x_m={:.5},y_m={:.5},heading_rad={:.5},samples={},lookahead_m={:.5},guidance={:?}",
        planned_duration,
        end.distance,
        target_pose.position.x,
        target_pose.position.y,
        target_pose.heading.value,
        path.samples().len(),
        config.path.lookahead.nominal().value,
        config.path.guidance
    );
    log_row!(
        Info,
        "MOTION_GUIDANCE",
        "index=0,guidance={:?},reverse={reverse},progress_m=0.00000",
        config.path.guidance
    );
    #[cfg(feature = "logging")]
    if ozton_diagnostics::serial::recording_enabled() {
        let samples = path.samples();
        let stride = samples.len().div_ceil(128).max(1);
        for (index, sample) in samples.iter().enumerate() {
            if index % stride != 0 && index + 1 != samples.len() {
                continue;
            }
            let world_pose = transform.pose(sample.pose);
            let curvature = if transform.flips_chirality() {
                -sample.curvature
            } else {
                sample.curvature
            };
            log_fields!(
                Debug,
                "PATH_SAMPLE",
                [
                    ("path_id", Value::Unsigned(path_id)),
                    ("sample_index", Value::Unsigned(index as u64)),
                    ("x_m", Value::measurement(world_pose.position.x)),
                    ("y_m", Value::measurement(world_pose.position.y)),
                    ("heading_rad", Value::measurement(world_pose.heading.value)),
                    ("progress_m", Value::measurement(sample.distance)),
                    ("speed_mps", Value::measurement(sample.speed)),
                    ("speed_cap_mps", Value::measurement(sample.speed_cap)),
                    ("curvature_inv_m", Value::measurement(curvature)),
                    ("planned_time_s", Value::measurement(sample.time)),
                ]
            );
        }
    }

    let started = Instant::now();
    let execution: Result<(), MotionError<M::Error>> = loop {
        let (feedback, dt) = match next_fresh_feedback(
            ctx,
            &mut last_time,
            timeout,
            config.timing.maximum_gap,
        )
        .await
        {
            Ok(sample) => sample,
            Err(error) => break Err(error),
        };
        if seed_slew {
            if let Some(wheels) = ctx.last_wheels {
                slew.seed_wheels(wheels);
            } else {
                slew.seed_velocity(feedback, options);
            }
            seed_slew = false;
        }

        // Mirror pose cleanly into the authored path frame when mirrored across alliance/side.
        let path_pose = invert_transform(transform).pose(feedback.pose);
        let obs = follower.observe(
            path_pose,
            qty!((options.maximum_wheel_speed.value * dt.as_secs_f64() * config.path.progress_window_scale) m),
        );
        warnings.cross_track(
            obs.cross_track,
            config.path.maximum_cross_track_error.value,
            config.path.cross_track_clear_fraction,
        );
        let remaining = (end.distance - obs.distance).max(0.0);
        let distance_to_end = feedback.pose.position.distance(target_pose.position);
        let heading_error = wrap_heading(target_pose.heading - feedback.pose.heading)
            .value
            .abs();

        if remaining < best_remaining - config.path.progress_distance.value {
            best_remaining = remaining;
            no_progress = Duration::ZERO;
            warnings.progress_reported = false;
        } else {
            no_progress = no_progress.saturating_add(dt);
            if no_progress >= config.timing.progress_timeout {
                warnings.progress();
            }
        }

        let continuous_done = handoff == Handoff::Continuous
            && remaining <= options.position_tolerance.value
            && distance_to_end <= options.position_tolerance.value
            && heading_error <= options.heading_tolerance.value;

        let is_pure_pursuit = matches!(config.path.guidance, crate::PathGuidance::PurePursuit);
        let handoff_distance = if is_pure_pursuit {
            (config.path.lookahead.nominal().value * 0.5).max(options.position_tolerance.value)
        } else {
            options.position_tolerance.value
        };
        let end_distance_cap = if is_pure_pursuit {
            config.path.lookahead.nominal().value
        } else {
            (options.position_tolerance.value * 2.0).max(0.04)
        };

        // Progress alone is not an arrival certificate. Preserve a rolling
        // handoff only after reaching the actual endpoint pose.
        if !continuous_done
            && !terminal
            && (remaining <= 1e-6
                || follower.trajectory_finished()
                || (remaining <= handoff_distance && distance_to_end <= end_distance_cap))
        {
            terminal = true;
            log_event!(Info, "motion", "Trajectory: terminal pose feedback");
        }

        if terminal {
            break run_target(
                ctx,
                DifferentialTarget::DriveToPose {
                    target: target_pose,
                    reverse,
                    maximum_speed: options.maximum_wheel_speed,
                },
                config,
                options,
                timeout.saturating_sub(ctx.stage_elapsed()),
                handoff,
                None,
            )
            .await;
        }

        let mut requested = follower.command(path_pose, reverse, dt);
        if transform.flips_chirality() {
            requested.swap(0, 1);
        }
        let (wheels, _) = slew.limit_step(requested, false, dt, options);

        log_fields!(
            Trace,
            "PATH_TICK",
            [
                ("path_id", Value::Unsigned(path_id)),
                (
                    "sample_us",
                    Value::Unsigned(feedback.time.as_micros() as u64)
                ),
                (
                    "sample_ms",
                    Value::Unsigned(feedback.time.as_millis() as u64)
                ),
                (
                    "nominal_progress_s",
                    Value::measurement(obs.nominal_progress_time)
                ),
                ("progress_m", Value::measurement(obs.distance)),
                ("cross_m", Value::measurement(obs.cross_track)),
                ("x_m", Value::measurement(feedback.pose.position.x)),
                ("y_m", Value::measurement(feedback.pose.position.y)),
                (
                    "heading_rad",
                    Value::measurement(feedback.pose.heading.value)
                ),
                ("error_m", Value::measurement(distance_to_end)),
                ("heading_error_rad", Value::measurement(heading_error)),
                ("left_mps", Value::measurement(wheels[0])),
                ("right_mps", Value::measurement(wheels[1])),
                ("complete", Value::Bool(continuous_done)),
                ("dt_us", Value::Unsigned(dt.as_micros() as u64)),
                ("requested_left_mps", Value::measurement(requested[0])),
                ("requested_right_mps", Value::measurement(requested[1])),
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
            ]
        );

        if continuous_done {
            break Ok(());
        }

        if let Err(err) = ctx.drive.model.apply_command(ChassisCommand::Velocity {
            lateral: qty!(0 m/s),
            forward: qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
            yaw: qty!(((wheels[1] - wheels[0]) / options.track_width.value) rad/s),
        }) {
            break Err(err.into());
        }
        ctx.last_wheels = Some(wheels);
    };

    if let Err(error) = &execution {
        let _ = error;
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
    if let Some(pose) = ctx.drive.localization.pose() {
        let error = pose.position.distance(target_pose.position);
        let heading_error = wrap_heading(target_pose.heading - pose.heading).value.abs();
        let passed = error <= options.position_tolerance.value;
        let _ = (elapsed, error, heading_error, passed);
        log_row!(
            Info,
            "PATH_RESULT",
            "path_id={path_id},elapsed_us={},target_x_m={:.6},target_y_m={:.6},target_heading_rad={:.6},actual_x_m={:.6},actual_y_m={:.6},actual_heading_rad={:.6},error_m={error:.6},heading_error_rad={heading_error:.6},passed={passed}",
            elapsed.as_micros(),
            target_pose.position.x,
            target_pose.position.y,
            target_pose.heading.value,
            pose.position.x,
            pose.position.y,
            pose.heading.value
        );
    }
    if planned_duration > 0.0 {
        log_row!(
            Info,
            "PATH_TIMING",
            "path_id={path_id},planned_s={:.5},actual_s={:.5},ratio={:.5}",
            planned_duration,
            elapsed.as_secs_f64(),
            elapsed.as_secs_f64() / planned_duration
        );
    }
    Ok(())
}

const fn invert_transform(t: FieldTransform) -> FieldTransform {
    // All supported transforms (`Identity`, `Rotate180`, reflections) are involutions!
    t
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
