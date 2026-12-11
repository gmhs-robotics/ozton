//! Canonical command composition and trajectory junction planning.
use std::time::{Duration, Instant};

use ozton_localization::LocalizationEstimate;
use ozton_math::{
    geometry::{DVec2, Pose, wrap_heading},
    path::{MAX_POINTS, Path},
    uom::si::f64::{Angle, Length},
};

use super::{
    Engine, MotionExecution, PathActions, PoseMotionError, TravelDirection,
    session::{Arrival, PathStage, PoseSession, Trajectory},
};
use crate::{MotionResult, config::blended_limits};

#[derive(Clone, Copy)]
pub(in crate::seeking) enum Command<'a> {
    Path(&'a Path),
    Distance(Length),
    Heading(Angle),
    TurnPoint(DVec2),
    Point(DVec2),
    StraightPose(Pose),
    Pose(Pose),
    Arc(Length, Angle),
}

/// A bound controller command; usable alone or as one step in MotionChain.
pub struct MotionSegment<'a> {
    engine: Engine,
    command: Command<'a>,
    stop: bool,
    name: Option<&'a str>,
    actions: PathActions<'a>,
}

impl<'a> MotionSegment<'a> {
    pub(in crate::seeking) fn new(engine: Engine, command: Command<'a>) -> Self {
        Self {
            engine,
            command,
            stop: false,
            name: None,
            actions: PathActions::new(),
        }
    }

    #[must_use]
    pub fn named(mut self, name: &'a str) -> Self {
        self.name = Some(name);
        self
    }

    /// Attach one-shot mechanism actions to a path segment.
    #[must_use]
    pub fn with_actions(mut self, actions: PathActions<'a>) -> Self {
        self.actions = actions;
        self
    }

    pub async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D> {
        RunMotion::run(self, drive).await
    }

    fn reverse(&self) -> bool {
        self.engine.travel == Some(TravelDirection::Backward)
    }

    fn path(&self) -> Option<&'a Path> {
        match self.command {
            Command::Path(path) => Some(path),
            _ => None,
        }
    }

    fn valid(&self) -> bool {
        self.engine.config.valid()
            && match self.command {
                Command::Path(path) => self.actions.valid(path),
                Command::Distance(d) => self.actions.is_empty() && d.value.is_finite(),
                Command::Heading(h) => self.actions.is_empty() && h.value.is_finite(),
                Command::Point(p) | Command::TurnPoint(p) => {
                    self.actions.is_empty() && p.is_finite()
                }
                Command::Pose(p) | Command::StraightPose(p) => {
                    self.actions.is_empty() && p.is_finite()
                }
                Command::Arc(r, s) => {
                    self.actions.is_empty()
                        && r.value.is_finite()
                        && r.value > 0.0
                        && s.value.is_finite()
                        && s.value.abs() <= core::f64::consts::TAU
                }
            }
    }

    async fn direct<D: MotionExecution>(&self, drive: &mut D) -> MotionResult<D> {
        match self.command {
            Command::Path(_) => unreachable!("path uses shared trajectory executor"),
            Command::Distance(d) => self.engine.drive_distance(drive, d).await,
            Command::Heading(h) => self.engine.turn_to_heading(drive, h).await,
            Command::TurnPoint(p) => self.engine.turn_to_point(drive, p).await,
            Command::Point(p) => self.engine.move_to_point(drive, p).await,
            Command::StraightPose(p) => self.engine.move_to_pose_straight(drive, p).await,
            Command::Pose(p) => self.engine.move_to_pose(drive, p).await,
            Command::Arc(r, s) => self.engine.drive_arc(drive, r, s).await,
        }
    }
}

/// The common execution trait for any bound command or composed chain.
#[allow(async_fn_in_trait)]
pub trait RunMotion {
    async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D>;
}

impl RunMotion for MotionSegment<'_> {
    async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D> {
        execute(drive, &mut [self]).await
    }
}

/// Compose commands with automatic compatible path blending and reversal cusps.
#[derive(Default)]
pub struct MotionChain<'a> {
    segments: Vec<MotionSegment<'a>>,
}

impl<'a> MotionChain<'a> {
    pub const fn new() -> Self {
        Self {
            segments: Vec::new(),
        }
    }

    #[must_use]
    pub fn then(mut self, segment: MotionSegment<'a>) -> Self {
        self.segments.push(segment);
        self
    }

    /// Require full settling at this segment's end even if the next can blend.
    #[must_use]
    pub fn then_stop(mut self, mut segment: MotionSegment<'a>) -> Self {
        segment.stop = true;
        self.segments.push(segment);
        self
    }

    pub async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D> {
        RunMotion::run(self, drive).await
    }
}

impl RunMotion for MotionChain<'_> {
    async fn run<D: MotionExecution>(mut self, drive: &mut D) -> MotionResult<D> {
        execute(drive, &mut self.segments).await
    }
}

fn body_pose(mut pose: Pose, reverse: bool) -> Pose {
    if reverse {
        pose.heading += ozton_math::qty!(180 deg);
    }
    pose
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Junction {
    Blend,
    Reverse,
    Stop,
}

fn junction(a: &MotionSegment<'_>, b: &MotionSegment<'_>) -> Junction {
    if a.stop {
        return Junction::Stop;
    }
    let (Some(p), Some(q)) = (a.path(), b.path()) else {
        return Junction::Stop;
    };
    let end = body_pose(p.end().pose, a.reverse());
    let start = body_pose(q.start().pose, b.reverse());
    if end.position.distance(start.position) > a.engine.config.path.junction_position_tolerance.value.min(b.engine.config.path.junction_position_tolerance.value)
        || wrap_heading(end.heading - start.heading).value.abs() > a.engine.config.path.junction_heading_tolerance.value.min(b.engine.config.path.junction_heading_tolerance.value)
    {
        return Junction::Stop;
    }
    if a.reverse() != b.reverse() {
        return Junction::Reverse;
    }
    if a.engine.config.timing.period != b.engine.config.timing.period
        || a.engine.config.timing.maximum_gap != b.engine.config.timing.maximum_gap
        || (p.limits().track_width.value - q.limits().track_width.value).abs() > 1e-8
    {
        return Junction::Stop;
    }
    Junction::Blend
}

struct PathPlan {
    start: usize,
    end: usize,
    arrival: Arrival,
    joined: Option<Path>,
    uniform_scale: bool,
}

enum PlannedMotion {
    Direct(usize),
    Path(PathPlan),
}

async fn execute<D: MotionExecution>(
    drive: &mut D,
    segments: &mut [MotionSegment<'_>],
) -> MotionResult<D> {
    if segments.iter().any(|s| {
        !s.valid()
            || s.path().is_some_and(|p| {
                (p.limits().track_width.value - drive.track_width().value).abs() > 1e-8
            })
    }) {
        return Err(PoseMotionError::Configuration);
    }
    // Plan all compatible groups before output starts. No path joining or
    // allocation-heavy reparameterization at a physical reversal.
    let mut plan = Vec::new();
    let mut index = 0;
    while index < segments.len() {
        if !drive.motion_active() {
            return Err(PoseMotionError::Cancelled);
        }
        if let Some(path) = segments[index].path() {
            let mut end = index + 1;
            let mut count = path.samples().len();
            while end < segments.len()
                && junction(&segments[end - 1], &segments[end]) == Junction::Blend
            {
                let next = segments[end].path().ok_or(PoseMotionError::Configuration)?;
                count += next.samples().len() - 1;
                if count > MAX_POINTS {
                    break;
                }
                end += 1;
            }
            let arrival = if end < segments.len()
                && junction(&segments[end - 1], &segments[end]) == Junction::Reverse
            {
                Arrival::Reverse
            } else {
                Arrival::Stop
            };
            let (joined, uniform_scale) = plan_paths(drive, &segments[index..end]).await?;
            plan.push(PlannedMotion::Path(PathPlan {
                start: index,
                end,
                arrival,
                joined,
                uniform_scale,
            }));
            index = end;
        } else {
            plan.push(PlannedMotion::Direct(index));
            index += 1;
        }
    }
    for step in plan {
        if !drive.motion_active() {
            return Err(PoseMotionError::Cancelled);
        }
        match step {
            PlannedMotion::Path(group) => {
                run_paths(drive, &mut segments[group.start..group.end], &group).await?;
            }
            PlannedMotion::Direct(index) => {
                let segment = &segments[index];
                segment.direct(drive).await?;
                if let Some(name) = segment.name {
                    let pose = drive.localization().pose();
                    ozton_diagnostics::log_row!(
                        Info,
                        "MOTION_DIRECT_RESULT",
                        "stage={name},x_m={:.6},y_m={:.6},heading_rad={:.6}",
                        pose.position.x,
                        pose.position.y,
                        pose.heading.value
                    );
                    let _ = (name, pose);
                }
            }
        }
    }
    Ok(())
}

async fn plan_paths<D: MotionExecution>(
    drive: &mut D,
    segments: &[MotionSegment<'_>],
) -> MotionResult<D, (Option<Path>, bool)> {
    if segments.len() == 1 {
        return Ok((None, true));
    }
    drive.brake().map_err(PoseMotionError::StopFailed)?;
    let paths: Vec<_> = segments
        .iter()
        .map(MotionSegment::path)
        .collect::<Option<_>>()
        .ok_or(PoseMotionError::Configuration)?;
    let (limits, uniform_scale) = blended_limits(
        paths
            .iter()
            .copied()
            .zip(segments.iter().map(|s| s.engine.config)),
    )
    .ok_or(PoseMotionError::Configuration)?;
    let joined = Path::join_cooperative(&paths, limits, async || {
        drive
            .wait_until(Instant::now() + Duration::from_millis(1))
            .await;
        drive.motion_active()
    })
    .await
    .map_err(|e| {
        if e == ozton_math::path::PathError::Cancelled {
            PoseMotionError::Cancelled
        } else {
            PoseMotionError::Configuration
        }
    })?;
    Ok((Some(joined), uniform_scale))
}

async fn run_paths<D: MotionExecution>(
    drive: &mut D,
    segments: &mut [MotionSegment<'_>],
    plan: &PathPlan,
) -> MotionResult<D> {
    let first = segments.first().ok_or(PoseMotionError::Configuration)?;
    let reverse = first.reverse();
    let path = plan
        .joined
        .as_ref()
        .or_else(|| first.path())
        .ok_or(PoseMotionError::Configuration)?;
    let start = body_pose(path.start().pose, reverse);
    let target = body_pose(path.end().pose, reverse);
    let actual = drive.localization().pose();
    if !actual.is_finite() {
        return Err(PoseMotionError::Configuration);
    }
    if actual.position.distance(start.position) > first.engine.config.path.initial_position_tolerance.value
        || wrap_heading(start.heading - actual.heading).value.abs() > first.engine.config.path.initial_heading_tolerance.value
    {
        ozton_diagnostics::log_event!(
            Warn,
            "motion",
            "Trajectory start offset exceeds tuning threshold; continuing feedback"
        );
    }
    let options = first
        .engine
        .options(drive)
        .ok_or(PoseMotionError::Configuration)?;
    let mut distance = 0.0;
    let mut timeout = Duration::ZERO;
    let mut stages = Vec::with_capacity(segments.len());
    for segment in segments.iter_mut() {
        distance += segment
            .path()
            .ok_or(PoseMotionError::Configuration)?
            .end()
            .distance;
        let mut config = segment.engine.config;
        if !plan.uniform_scale {
            config.path.reference_speed_scale = 1.0;
        }
        timeout = timeout.saturating_add(config.timing.stage_timeout);
        stages.push(PathStage {
            config,
            end_distance: distance.min(path.end().distance),
            name: segment.name,
            actions: &mut segment.actions,
        });
    }
    stages
        .last_mut()
        .ok_or(PoseMotionError::Configuration)?
        .end_distance = path.end().distance;
    drive.localization_mut().release_wall_contact();
    let mut session = PoseSession::new(drive, options, stages[0].config)?;
    let started = std::time::Instant::now();
    let result = session
        .follow_group(
            Trajectory {
                path,
                reverse,
                target,
                timeout,
            },
            &mut stages,
            plan.arrival,
        )
        .await;
    let result = session.finish(result);
    let actual = drive.localization().pose();
    let elapsed = started.elapsed().as_secs_f64();
    let error = actual.position.distance(target.position);
    let heading_error = wrap_heading(actual.heading - target.heading).value;
    ozton_diagnostics::log_row!(
        Info,
        "PATH_RESULT",
        "complete={},length_m={:.6},planned_s={:.6},actual_s={elapsed:.6},end_error_m={error:.6},heading_error_rad={heading_error:.6}",
        result.is_ok(),
        path.end().distance,
        path.end().time
    );
    let _ = (elapsed, error, heading_error);
    result
}
