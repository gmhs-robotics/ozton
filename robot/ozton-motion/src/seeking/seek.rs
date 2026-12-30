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
    basic::differential::{DifferentialFeedback, DifferentialTarget, DriveOptions},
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
}

impl<'a> SeekMotion<'a> {
    pub(super) const fn new(engine: Engine, command: Command<'a>) -> Self {
        Self {
            engine,
            command,
            path_transform: FieldTransform::Identity,
        }
    }

    fn prepare<M: DifferentialModel>(
        &mut self,
        model: &M,
        period: Option<Duration>,
    ) -> Result<DriveOptions, MotionError<M::Error>> {
        let config = self.engine.config;
        let width = model.track_width().ok_or(MotionError::Configuration)?;
        let period = period.unwrap_or(config.timing.period);
        let options = config.options(width);
        if !self.valid()
            || !options.valid()
            || period.is_zero()
            || std::time::Instant::now().checked_add(period).is_none()
        {
            return Err(MotionError::Configuration);
        }
        if let Command::Path(path) = &mut self.command {
            path.prepare(self.engine, width, period)?;
        }
        Ok(options)
    }

    fn valid(&self) -> bool {
        self.engine.config.valid()
            && match self.command {
                Command::Path(_) => true,
                Command::Distance(d) => d.value.is_finite(),
                Command::Travel(d, _) => d.value.is_finite() && d.value >= 0.0,
                Command::Relative(s) => s.value.is_finite(),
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
            Command::StraightPoint(_) => {
                Some(self.engine.travel.unwrap_or(TravelDirection::Forward))
            }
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
    ) -> Result<(), Self::Error> {
        self.prepare(&drive.model, period).map(|_| ())
    }

    async fn execute<'c, 'a>(
        mut self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        let options = self.prepare(&ctx.drive.model, ctx.period_override)?;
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
                    path.follower(config.path)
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

mod feedback;
use feedback::run_feedback;
#[cfg(feature = "logging")]
mod warnings;
#[cfg(feature = "logging")]
use warnings::MotionWarnings;
#[cfg(feature = "logging")]
mod progress;
#[cfg(feature = "logging")]
use progress::{StageProgress, target_objective, target_progress_threshold};
mod target;
use target::run_target;
mod path;
use path::run_path;
#[cfg(feature = "logging")]
mod intent;
#[cfg(feature = "logging")]
mod path_report;
