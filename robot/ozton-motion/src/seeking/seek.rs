//! Unified `Motion` + `Mirrorable` execution for `Basic`, `Boomerang`, `PurePursuit`,
//! `Ramsete`, and `LtvLqr`.
use std::time::Duration;

use ozton_diagnostics::{log_event, log_fields, log_row};
use ozton_drivetrain::{BrakeMode, Drivetrain};
use ozton_game::FieldTransform;
use ozton_localization::{Feedback, LocalizationEstimate};
use ozton_log::Value;
#[cfg(feature = "logging")]
use ozton_math::path::Path;
use ozton_math::{
    geometry::{DVec2, Pose, bearing, direction, wrap_heading},
    qty,
    uom::si::f64::{Angle, Length},
};

use super::{DifferentialModel, Engine, FollowPath, TravelDirection};
use crate::{
    Handoff, Mirrorable, Motion, MotionConfig, MotionContext, MotionError,
    basic::differential::{DifferentialFeedback, DifferentialTarget, DriveOptions, point_heading},
    pursuit::profiled::ProfiledFollower,
};

pub(super) enum Command<'a> {
    Path(FollowPath<'a>),
    Distance(Length),
    Travel(Length, TravelDirection),
    Relative(Angle),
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
    straight_direction: TravelDirection,
}

impl<'a> SeekMotion<'a> {
    pub(super) const fn new(engine: Engine, command: Command<'a>) -> Self {
        Self {
            engine,
            command,
            path_transform: FieldTransform::Identity,
            straight_direction: TravelDirection::Forward,
        }
    }

    fn prepare<M: DifferentialModel>(
        &mut self,
        model: &M,
        offset: DVec2,
        period: Option<Duration>,
    ) -> Result<DriveOptions, MotionError<M::Error>> {
        let config = self.engine.config;
        let width = model.track_width().ok_or(MotionError::Configuration)?;
        let period = period.unwrap_or(config.timing.period);
        let options = config.options(width);
        if !offset.is_finite()
            || !self.valid(offset)
            || !options.valid()
            || period.is_zero()
            || std::time::Instant::now().checked_add(period).is_none()
        {
            return Err(MotionError::Configuration);
        }
        // Chains decide whether to brake for a reversal after preflight.
        self.straight_direction = self.engine.travel.unwrap_or(if offset.y < 0. {
            TravelDirection::Backward
        } else {
            TravelDirection::Forward
        });
        if let Command::Path(path) = &mut self.command {
            path.prepare(self.engine, width, period)?;
        }
        Ok(options)
    }

    fn valid(&self, offset: DVec2) -> bool {
        self.engine.config.valid()
            && match self.command {
                Command::Path(_) => true,
                Command::Distance(d) => d.value.is_finite(),
                Command::Travel(d, _) => d.value.is_finite() && d.value >= 0.0,
                Command::Relative(s) => s.value.is_finite(),
                Command::Heading(h) | Command::Swing(h) => h.value.is_finite(),
                Command::Point(p) | Command::StraightPoint(p) => {
                    p.is_finite()
                        && (offset == DVec2::ZERO
                            || (offset.y != 0.
                                && self.engine.travel.is_none_or(|dir| {
                                    (dir == TravelDirection::Backward) == (offset.y < 0.)
                                })))
                }
                Command::TurnPoint(p) | Command::ForwardTo(p) => p.is_finite(),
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
            Command::Distance(_) | Command::Travel(..) => self.command,
            Command::Relative(s) => Command::Relative(transform.sweep(s)),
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
            | Command::Relative(_)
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
            | Command::Relative(_)
            | Command::StraightPose(_)
            | Command::ForwardTo(_) => Handoff::Stop,
            Command::Point(_) | Command::Pose(_) if self.engine.travel.is_none() => Handoff::Stop,
            _ => Handoff::Continuous,
        }
    }

    fn entry_direction(&self) -> Option<TravelDirection> {
        match self.command {
            Command::Travel(_, dir) => Some(dir),
            Command::Distance(d) if d.value > 0.0 => Some(TravelDirection::Forward),
            Command::Distance(d) if d.value < 0.0 => Some(TravelDirection::Backward),
            Command::StraightPoint(_) => Some(self.straight_direction),
            Command::Arc(_, _) => Some(TravelDirection::Forward),
            Command::Path(_) => Some(self.engine.travel.unwrap_or(TravelDirection::Forward)),
            Command::Point(_) | Command::Pose(_) => self.engine.travel,
            _ => None,
        }
    }

    fn preflight(
        &mut self,
        drive: &Drivetrain<M, T, L>,
        period: Option<Duration>,
        offset: DVec2,
    ) -> Result<(), Self::Error> {
        self.prepare(&drive.model, offset, period).map(|_| ())
    }

    async fn execute<'c, 'a>(
        mut self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        let offset = ctx.offset;
        let options = self.prepare(&ctx.drive.model, offset, ctx.period_override)?;
        let config = self.engine.config;
        ctx.reset_stage();
        ctx.period = ctx.period_override.unwrap_or(config.timing.period);
        ctx.check_hooks()?;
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
            Command::Path(mut path) => {
                run_path(
                    ctx,
                    path.follower(config.path, offset)
                        .ok_or(MotionError::Configuration)?,
                    self.path_transform,
                    self.engine,
                    options,
                    timeout,
                    handoff,
                )
                .await
            }
            Command::Relative(sweep) => {
                run_target(
                    ctx,
                    DifferentialTarget::TurnBy {
                        start: start.heading,
                        sweep,
                    },
                    config,
                    options,
                    timeout,
                    handoff,
                    None,
                )
                .await
            }
            Command::Distance(meters) | Command::Travel(meters, _) => {
                let meters =
                    if matches!(self.command, Command::Travel(_, TravelDirection::Backward)) {
                        -meters
                    } else {
                        meters
                    };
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
                let signed = delta.dot(direction(start.heading)) - offset.y;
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
                if start.transform_point(offset).distance(point) <= options.position_tolerance.value
                {
                    return Ok(());
                }
                let reverse = self.straight_direction == TravelDirection::Backward;
                let heading = point_heading(delta, offset, reverse);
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
                        offset,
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
                    DifferentialTarget::TurnToPoint { target, offset },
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
                        offset,
                        reverse: if offset == DVec2::ZERO {
                            reverse_for(target)
                        } else {
                            offset.y < 0.0
                        },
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
                let pose = drive_target(pose, offset);
                let options = options.for_pose_offset(offset);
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
                            offset: DVec2::ZERO,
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
                let target = drive_target(target, offset);
                let options = options.for_pose_offset(offset);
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

// Resolve after mirroring so the offset stays on the same physical side.
fn drive_target(goal: Pose, offset: DVec2) -> Pose {
    Pose::new(goal.transform_point(-offset), goal.heading)
}

#[test]
fn offset_stays_robot_local_when_the_field_is_mirrored() {
    let offset = DVec2::new(-0.02, 0.18);
    let goal = Pose::new(DVec2::new(1., 0.4), qty!(60 deg));
    for transform in [
        FieldTransform::Identity,
        FieldTransform::FlipX,
        FieldTransform::Rotate180,
    ] {
        let mirrored = transform.pose(goal);
        let drive = drive_target(mirrored, offset);
        assert!(drive.transform_point(offset).distance(mirrored.position) < 1e-12);
        let heading = point_heading(mirrored.position - drive.position, offset, false);
        assert!(wrap_heading(heading - mirrored.heading).value.abs() < 1e-12);
    }
}

mod feedback {
    use super::*;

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

    /// One schedule for target and path feedback. The controller is synchronous,
    /// consumes each timestamp once, and can finish or request another sample.
    pub(super) async fn run_feedback<M: DifferentialModel, T, L: LocalizationEstimate>(
        ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
        timeout: Duration,
        maximum_gap: Duration,
        mut update: impl FnMut(
            &mut MotionContext<'_, Drivetrain<M, T, L>>,
            Feedback,
            Duration,
            f64,
        ) -> Result<bool, MotionError<M::Error>>,
    ) -> Result<(), MotionError<M::Error>> {
        let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
        let mut received = Duration::ZERO;
        ctx.ticks(true, |ctx, tick| {
            if tick.elapsed >= timeout {
                return Err(MotionError::StageTimeout);
            }
            if !ctx.drive.localization.pose_trusted() {
                return Err(MotionError::Unlocalized);
            }
            if tick.elapsed.saturating_sub(received) > maximum_gap {
                return Err(MotionError::ControlGap);
            }
            let Some(fb) = ctx.drive.localization.feedback()? else {
                return Ok(false);
            };
            if !valid_feedback(fb) {
                return Err(MotionError::InvalidFeedback);
            }
            if last_time.is_some_and(|last| fb.time <= last) {
                return Ok(false);
            }
            let dt = last_time
                .map_or(tick.dt, |t| fb.time.saturating_sub(t))
                .max(Duration::from_millis(1));
            if dt > maximum_gap {
                return Err(MotionError::ControlGap);
            }
            last_time = Some(fb.time);
            received = tick.elapsed;
            let scale = ctx.limits()?.scale;
            if scale == 0.0 {
                ctx.brake(BrakeMode::Brake)?;
                return Ok(false);
            }
            update(ctx, fb, dt, scale)
        })
        .await
    }
}
use feedback::run_feedback;
#[cfg(feature = "logging")]
mod warnings {
    use super::*;

    #[derive(Default)]
    pub(super) struct MotionWarnings {
        cross_track_reported: bool,
        pub(super) progress_reported: bool,
    }

    impl MotionWarnings {
        pub(super) fn cross_track(&mut self, error: f64, maximum: f64, clear_fraction: f64) {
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

        pub(super) fn progress(&mut self) {
            if !self.progress_reported {
                self.progress_reported = true;
                log_event!(Warn, "motion", "Motion progress stalled");
            }
        }
    }
}
#[cfg(feature = "logging")]
use warnings::MotionWarnings;
#[cfg(feature = "logging")]
mod progress {
    use super::*;

    #[derive(Default)]
    pub(super) struct StageProgress {
        best: Option<f64>,
        stalled: Duration,
    }

    impl StageProgress {
        pub(super) fn update(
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

    pub(super) fn target_objective(
        target: &DifferentialTarget,
        controller: &DifferentialFeedback,
        feedback: Feedback,
        heading_weight: f64,
    ) -> Option<f64> {
        match target {
            DifferentialTarget::TurnBy { sweep, .. } => {
                Some(controller.remaining_turn(*sweep).abs())
            }
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
                Some(wrap_heading(*heading - feedback.pose.heading).value.abs())
            }
            DifferentialTarget::TurnToPoint { target, offset } => {
                let delta = *target - feedback.pose.position;
                Some(
                    wrap_heading(point_heading(delta, *offset, false) - feedback.pose.heading)
                        .value
                        .abs(),
                )
            }
            DifferentialTarget::DriveToPoint { target, offset, .. } => {
                Some(feedback.pose.transform_point(*offset).distance(*target))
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

    pub(super) fn target_progress_threshold(
        target: &DifferentialTarget,
        config: MotionConfig,
    ) -> f64 {
        match target {
            DifferentialTarget::Turn { .. }
            | DifferentialTarget::TurnBy { .. }
            | DifferentialTarget::TurnToPoint { .. }
            | DifferentialTarget::Swing { .. } => config.path.progress_heading.value,
            _ => config.path.progress_distance.value,
        }
    }
}
#[cfg(feature = "logging")]
use progress::{StageProgress, target_objective, target_progress_threshold};
mod target;
use target::run_target;
mod path;
use path::run_path;
#[cfg(feature = "logging")]
mod intent {
    //! Reference geometry for direct commands, in the registered field frame.
    use super::*;

    pub(super) fn log_motion_target(label: &'static str, start: Pose, target: &DifferentialTarget) {
        let (tx, ty, th, radius_m, sweep_rad) = match *target {
            DifferentialTarget::TurnBy {
                start: origin,
                sweep,
            } => (
                start.position.x,
                start.position.y,
                wrap_heading(origin + sweep).value,
                0.,
                sweep.value,
            ),
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
                (start.position.x, start.position.y, heading.value, 0.0, 0.0)
            }
            DifferentialTarget::TurnToPoint { target, offset } => {
                let heading = point_heading(target - start.position, offset, false).value;
                (target.x, target.y, heading, 0.0, 0.0)
            }
            DifferentialTarget::DriveToPoint {
                target,
                offset,
                reverse,
                ..
            } => {
                let h = point_heading(target - start.position, offset, reverse).value;
                (target.x, target.y, h, 0.0, 0.0)
            }
            DifferentialTarget::DriveToPose { target, .. } => (
                target.position.x,
                target.position.y,
                target.heading.value,
                0.0,
                0.0,
            ),
            DifferentialTarget::DriveDistance {
                meters, heading, ..
            } => {
                let h = heading.unwrap_or(start.heading);
                let end = start.position + direction(h) * meters.value;
                (end.x, end.y, h.value, 0.0, 0.0)
            }
            DifferentialTarget::DriveArc { radius, sweep, .. } => {
                // direction(h) = (-sin(h), cos(h)); left normal = (-cos(h), -sin(h)).
                let sign = if sweep.value >= 0.0 { 1.0 } else { -1.0 };
                let r = radius.value * sign;
                let (s0, c0) = start.heading.value.sin_cos();
                let cx = start.position.x - c0 * r;
                let cy = start.position.y - s0 * r;
                let h1 = start.heading.value + sweep.value;
                let (s1, c1) = h1.sin_cos();
                let ex = cx + c1 * r;
                let ey = cy + s1 * r;
                (ex, ey, h1, radius.value, sweep.value)
            }
        };
        log_fields!(
            Debug,
            "MOTION_TARGET",
            [
                ("command", Value::Text(label)),
                ("start_x_m", Value::measurement(start.position.x)),
                ("start_y_m", Value::measurement(start.position.y)),
                ("start_heading_rad", Value::measurement(start.heading.value)),
                ("target_x_m", Value::measurement(tx)),
                ("target_y_m", Value::measurement(ty)),
                ("target_heading_rad", Value::measurement(th)),
                ("radius_m", Value::measurement(radius_m)),
                ("sweep_rad", Value::measurement(sweep_rad)),
            ]
        );
    }
}
#[cfg(feature = "logging")]
mod path_report;
