//! Unified `Motion` + `Mirrorable` execution for `Basic`, `Boomerang`, `PurePursuit`,
//! `Ramsete`, and `LtvLqr`.
use std::time::Duration;

use ozton_diagnostics::{log_event, log_row};
use ozton_drivetrain::{BrakeMode, ChassisCommand, Drivetrain, WheelCommand};
use ozton_field::FieldTransform;
use ozton_localization::{Feedback, LocalizationEstimate};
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
            Command::StraightPoint(_) | Command::Arc(_, _) => Some(TravelDirection::Forward),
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
                let heading = bearing(delta);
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
                        reverse: false,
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
                    run_target(
                        ctx,
                        DifferentialTarget::TurnToPoint {
                            target: pose.position,
                        },
                        config,
                        options,
                        timeout,
                        Handoff::Stop,
                        None,
                    )
                    .await?;
                    run_target(
                        ctx,
                        DifferentialTarget::DriveToPoint {
                            target: pose.position,
                            reverse: reverse_for(pose.position),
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
    let mut controller = DifferentialFeedback::new(config.tuning).with_config(config);
    controller.continuous_handoff = handoff == Handoff::Continuous;

    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let mut settled = Duration::ZERO;
    let mut released_brake: Option<BrakeMode> = None;
    let mut seed_slew = true;

    loop {
        let (feedback, dt) =
            next_fresh_feedback(ctx, &mut last_time, timeout, config.timing.maximum_gap).await?;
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
        let (wheels, ready) = controller.step(target, feedback, dt, options);

        if handoff == Handoff::Continuous && controller.transit_reached(target, feedback, options) {
            return Ok(());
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
            ctx.drive
                .brake_drive(mode)
                .map_err(MotionError::StopFailed)?;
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
            ctx.drive
                .brake_drive(ctx.end_brake_mode)
                .map_err(MotionError::StopFailed)?;
            return Ok(());
        }

        // A glide is not arrival. Resume feedback control if stopped outside tolerance.
        if released_brake.is_some() && slow && !ready {
            released_brake = None;
        }
        if released_brake.is_some() || (handoff == Handoff::Stop && ready) {
            ctx.last_wheels = None;
            ctx.drive
                .brake_drive(released_brake.unwrap_or(config.settling.brake_mode))
                .map_err(MotionError::StopFailed)?;
        } else if let Some(held_side) = held {
            let mut cmds =
                wheels.map(|s| WheelCommand::Velocity(Velocity::new::<meter_per_second>(s)));
            cmds[held_side] = WheelCommand::Brake(BrakeMode::Hold);
            ctx.drive
                .model
                .apply_command(ChassisCommand::Wheels(cmds))?;
            let mut applied = wheels;
            applied[held_side] = 0.0;
            ctx.last_wheels = Some(applied);
        } else {
            ctx.drive.model.apply_command(ChassisCommand::Velocity {
                lateral: qty!(0 m/s),
                forward: qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
                yaw: qty!(((wheels[1] - wheels[0]) / options.track_width.value) rad/s),
            })?;
            ctx.last_wheels = Some(wheels);
        }
    }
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

    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let end = path.end();
    let mut target_pose = transform.pose(end.pose);
    if reverse {
        target_pose.heading = wrap_heading(target_pose.heading + qty!(180 deg));
    }
    let mut terminal = false;

    log_event!(Info, "motion", "Path follower started");

    loop {
        let (feedback, dt) =
            next_fresh_feedback(ctx, &mut last_time, timeout, config.timing.maximum_gap).await?;

        // Mirror pose cleanly into the authored path frame when mirrored across alliance/side.
        let path_pose = invert_transform(transform).pose(feedback.pose);
        let obs = follower.observe(
            path_pose,
            qty!((options.maximum_wheel_speed.value * dt.as_secs_f64()) m),
        );
        let remaining = (end.distance - obs.distance).max(0.0);
        let distance_to_end = feedback.pose.position.distance(target_pose.position);

        let heading_error = wrap_heading(target_pose.heading - feedback.pose.heading)
            .value
            .abs();
        if handoff == Handoff::Continuous
            && remaining <= options.position_tolerance.value
            && distance_to_end <= options.position_tolerance.value
            && heading_error <= options.heading_tolerance.value
        {
            return Ok(());
        }

        // Progress alone is not an arrival certificate. Preserve a rolling
        // handoff only after reaching the actual endpoint pose.
        if !terminal
            && (remaining <= 1e-6
                || (remaining <= config.path.lookahead.nominal().value
                    && distance_to_end <= config.path.lookahead.nominal().value))
        {
            terminal = true;
        }

        if terminal {
            return run_target(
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

        let mut wheels = follower.command(path_pose, reverse, dt);
        if transform.flips_chirality() {
            wheels.swap(0, 1);
        }
        ctx.drive.model.apply_command(ChassisCommand::Velocity {
            lateral: qty!(0 m/s),
            forward: qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
            yaw: qty!(((wheels[1] - wheels[0]) / options.track_width.value) rad/s),
        })?;
        ctx.last_wheels = Some(wheels);
    }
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
