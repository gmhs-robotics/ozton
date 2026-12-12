//! Canonical command composition and trajectory junction planning.
use std::time::{Duration, Instant};

use ozton_localization::LocalizationEstimate;
use ozton_math::{
    geometry::{DVec2, Pose, wrap_heading},
    path::{MAX_POINTS, Path},
    uom::si::f64::{Angle, Length},
};

use super::{
    Engine, MotionExecution, PoseMotionError, TravelDirection,
    session::{Arrival, PathStage, PoseSession, Trajectory},
};
use crate::{MotionResult, basic::differential::DifferentialTarget, config::blended_limits};

#[derive(Clone, Copy)]
pub(in crate::seeking) enum Command<'a> {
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
}

/// A bound controller command; usable alone or as one step in MotionChain.
pub struct MotionSegment<'a> {
    engine: Engine,
    command: Command<'a>,
    stop: bool,
    name: Option<&'a str>,
}

impl<'a> MotionSegment<'a> {
    pub(in crate::seeking) fn new(engine: Engine, command: Command<'a>) -> Self {
        Self {
            engine,
            command,
            stop: false,
            name: None,
        }
    }

    #[must_use]
    pub fn named(mut self, name: &'a str) -> Self {
        self.name = Some(name);
        self
    }

    /// Compose directly from a single bound motion.
    #[must_use]
    pub fn then<'b>(self, next: MotionSegment<'b>) -> MotionChain<'b>
    where
        'a: 'b,
    {
        MotionChain::new().then(self).then(next)
    }

    /// Append a custom motion that can take over from a moving drivetrain.
    pub fn then_custom<R: RunMotion>(self, next: R) -> ChainedMotion<'a, R> {
        MotionChain::new().then(self).then_custom(next)
    }

    /// Require full settling before transferring to the next motion.
    #[must_use]
    pub fn stop(mut self) -> Self {
        self.stop = true;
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
                Command::Path(_) => true,
                Command::Distance(d) => d.value.is_finite(),
                Command::Heading(h) => h.value.is_finite(),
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

    async fn direct<D: MotionExecution>(
        &self,
        session: &mut PoseSession<'_, D>,
        arrival: Arrival,
    ) -> MotionResult<D> {
        session.configure(self.engine.config)?;
        let options = session.options;
        let timeout = self.engine.config.timing.stage_timeout;
        let pose = session.drive.localization().pose();
        if !pose.is_finite() {
            return Err(PoseMotionError::InvalidFeedback);
        }
        let speed = options.maximum_wheel_speed;
        let reverse_for = |point: DVec2| {
            self.engine.travel.map_or_else(
                || {
                    wrap_heading(
                        ozton_math::geometry::bearing(point - pose.position) - pose.heading,
                    )
                    .value
                    .abs()
                        > core::f64::consts::FRAC_PI_2
                },
                |direction| direction == TravelDirection::Backward,
            )
        };
        session.drive.localization_mut().release_wall_contact();
        let target = match self.command {
            Command::Path(_) => return Err(PoseMotionError::Configuration),
            Command::Distance(meters) => DifferentialTarget::DriveDistance {
                meters,
                heading: Some(pose.heading),
                maximum_speed: speed,
            },
            Command::ForwardTo(target) | Command::StraightPoint(target) => {
                let mut pose = pose;
                if matches!(self.command, Command::StraightPoint(_)) {
                    let delta = target - pose.position;
                    if delta.length() <= options.position_tolerance.value {
                        return Ok(());
                    }
                    let heading = ozton_math::geometry::bearing(delta);
                    if wrap_heading(heading - pose.heading).value.abs()
                        > options.heading_tolerance.value
                    {
                        session
                            .run_arrival(
                                DifferentialTarget::Turn { heading },
                                timeout,
                                Arrival::Stop,
                            )
                            .await?;
                        pose = session.drive.localization().pose();
                    }
                }
                let distance = pose.to_local(target).y;
                if !distance.is_finite() || distance < -options.position_tolerance.value {
                    return Err(PoseMotionError::InvalidFeedback);
                }
                if distance <= options.position_tolerance.value {
                    return Ok(());
                }
                DifferentialTarget::DriveDistance {
                    meters: ozton_math::qty!((distance) m),
                    heading: Some(pose.heading),
                    maximum_speed: speed,
                }
            }
            Command::Heading(heading) => DifferentialTarget::Turn { heading },
            Command::TurnPoint(target) => DifferentialTarget::TurnToPoint { target },
            Command::Point(target) => DifferentialTarget::DriveToPoint {
                target,
                reverse: reverse_for(target),
                maximum_speed: speed,
            },
            Command::Pose(target) => DifferentialTarget::DriveToPose {
                target,
                reverse: reverse_for(target.position),
                maximum_speed: speed,
            },
            Command::Arc(radius, sweep) => DifferentialTarget::DriveArc {
                radius,
                sweep,
                maximum_speed: speed,
            },
            Command::StraightPose(target) => {
                let displacement = target.position - pose.position;
                if displacement.length() > options.position_tolerance.value {
                    let reverse = reverse_for(target.position);
                    let heading = ozton_math::geometry::bearing(displacement)
                        + if reverse {
                            ozton_math::qty!(180 deg)
                        } else {
                            ozton_math::qty!(0 deg)
                        };
                    session
                        .run_arrival(DifferentialTarget::Turn { heading }, timeout, Arrival::Stop)
                        .await?;
                    session
                        .run_arrival(
                            DifferentialTarget::DriveToPoint {
                                target: target.position,
                                reverse,
                                maximum_speed: speed,
                            },
                            timeout,
                            Arrival::Stop,
                        )
                        .await?;
                }
                DifferentialTarget::Turn {
                    heading: target.heading,
                }
            }
        };
        session.run_arrival(target, timeout, arrival).await
    }
}

/// The common execution trait for any bound command or composed chain.
#[allow(async_fn_in_trait)]
pub trait RunMotion: Sized {
    #[doc(hidden)]
    fn with_execution_timing(self, period: Duration, gap: Duration) -> Self;
    async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D>;

    /// Run another complete motion after this one succeeds.
    fn then_motion<R: RunMotion>(self, next: R) -> SequentialMotion<Self, R> {
        SequentialMotion { first: self, next }
    }
}

/// Complete motions executed in order, including custom motions and motion chains.
pub struct SequentialMotion<A, B> {
    first: A,
    next: B,
}

impl<A: RunMotion, B: RunMotion> RunMotion for SequentialMotion<A, B> {
    fn with_execution_timing(self, period: Duration, gap: Duration) -> Self {
        Self {
            first: self.first.with_execution_timing(period, gap),
            next: self.next.with_execution_timing(period, gap),
        }
    }

    async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D> {
        self.first.run(drive).await?;
        if !drive.motion_active() {
            return Err(PoseMotionError::Cancelled);
        }
        self.next.run(drive).await
    }
}

impl RunMotion for MotionSegment<'_> {
    fn with_execution_timing(mut self, period: Duration, gap: Duration) -> Self {
        self.engine.config.timing.period = period;
        self.engine.config.timing.maximum_gap = gap;
        self
    }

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

    /// Append a custom motion. A forward distance or path hands off in motion
    /// unless explicitly stopped. Other commands settle before the handoff.
    pub fn then_custom<R: RunMotion>(self, next: R) -> ChainedMotion<'a, R> {
        ChainedMotion { chain: self, next }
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
    fn with_execution_timing(mut self, period: Duration, gap: Duration) -> Self {
        for segment in &mut self.segments {
            segment.engine.config.timing.period = period;
            segment.engine.config.timing.maximum_gap = gap;
        }
        self
    }

    async fn run<D: MotionExecution>(mut self, drive: &mut D) -> MotionResult<D> {
        execute(drive, &mut self.segments).await
    }
}

/// A chain ending in a motion implemented outside the built-in controllers.
pub struct ChainedMotion<'a, R> {
    chain: MotionChain<'a>,
    next: R,
}

impl<R: RunMotion> ChainedMotion<'_, R> {
    pub async fn run<D: MotionExecution>(self, drive: &mut D) -> MotionResult<D> {
        RunMotion::run(self, drive).await
    }
}

impl<R: RunMotion> RunMotion for ChainedMotion<'_, R> {
    fn with_execution_timing(self, period: Duration, gap: Duration) -> Self {
        Self {
            chain: self.chain.with_execution_timing(period, gap),
            next: self.next.with_execution_timing(period, gap),
        }
    }

    async fn run<D: MotionExecution>(mut self, drive: &mut D) -> MotionResult<D> {
        if self.chain.segments.is_empty() {
            return self.next.run(drive).await;
        }
        let mut session = start_session(drive, &self.chain.segments)?;
        let outcome = match execute_owned(&mut session, &mut self.chain.segments, true).await {
            Ok(()) if session.drive.motion_active() => self.next.run(session.drive).await,
            Ok(()) => Err(PoseMotionError::Cancelled),
            Err(error) => Err(error),
        };
        session.finish(outcome)
    }
}

fn terminal_arrival(segment: &MotionSegment<'_>, has_custom_tail: bool) -> Arrival {
    if has_custom_tail
        && !segment.stop
        && (matches!(segment.command, Command::Distance(distance) if distance.value > 0.0)
            || matches!(
                segment.command,
                Command::ForwardTo(_) | Command::StraightPoint(_)
            )
            || (segment.path().is_some() && !segment.reverse()))
    {
        Arrival::Continue
    } else {
        Arrival::Stop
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
    Continue,
    Stop,
}

fn junction(a: &MotionSegment<'_>, b: &MotionSegment<'_>) -> Junction {
    if a.stop
        || matches!(
            a.command,
            Command::Heading(_) | Command::TurnPoint(_) | Command::StraightPose(_)
        )
        || matches!(
            b.command,
            Command::Heading(_)
                | Command::TurnPoint(_)
                | Command::StraightPose(_)
                | Command::StraightPoint(_)
        )
    {
        return Junction::Stop;
    }
    let direction = |segment: &MotionSegment<'_>| match segment.command {
        Command::Path(_) => Some(segment.reverse()),
        Command::Distance(d) if d.value != 0.0 => Some(d.value < 0.0),
        Command::Arc(_, _) | Command::ForwardTo(_) | Command::StraightPoint(_) => Some(false),
        Command::Point(_) | Command::Pose(_) => segment
            .engine
            .travel
            .map(|d| d == TravelDirection::Backward),
        _ => None,
    };
    if let (Some(a), Some(b)) = (direction(a), direction(b))
        && a != b
    {
        return Junction::Reverse;
    }
    let (Some(p), Some(q)) = (a.path(), b.path()) else {
        return Junction::Continue;
    };
    let end = body_pose(p.end().pose, a.reverse());
    let start = body_pose(q.start().pose, b.reverse());
    if end.position.distance(start.position)
        > a.engine
            .config
            .path
            .junction_position_tolerance
            .value
            .min(b.engine.config.path.junction_position_tolerance.value)
        || wrap_heading(end.heading - start.heading).value.abs()
            > a.engine
                .config
                .path
                .junction_heading_tolerance
                .value
                .min(b.engine.config.path.junction_heading_tolerance.value)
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
    Direct(usize, Arrival),
    Path(PathPlan),
}

async fn execute<D: MotionExecution>(
    drive: &mut D,
    segments: &mut [MotionSegment<'_>],
) -> MotionResult<D> {
    if segments.is_empty() {
        return Ok(());
    }
    let mut session = start_session(drive, segments)?;
    let outcome = execute_owned(&mut session, segments, false).await;
    session.finish(outcome)
}

fn start_session<'d, D: MotionExecution>(
    drive: &'d mut D,
    segments: &[MotionSegment<'_>],
) -> MotionResult<D, PoseSession<'d, D>> {
    let first = segments.first().ok_or(PoseMotionError::Configuration)?;
    if segments.iter().any(|s| {
        !s.valid()
            || s.path().is_some_and(|p| {
                (p.limits().track_width.value - drive.track_width().value).abs() > 1e-8
            })
    }) {
        return Err(PoseMotionError::Configuration);
    }
    let options = first
        .engine
        .options(drive)
        .ok_or(PoseMotionError::Configuration)?;
    PoseSession::new(drive, options, first.engine.config)
}

async fn execute_owned<D: MotionExecution>(
    session: &mut PoseSession<'_, D>,
    segments: &mut [MotionSegment<'_>],
    has_custom_tail: bool,
) -> MotionResult<D> {
    // Plan all compatible groups before output starts. No path joining or
    // allocation-heavy reparameterization at a physical reversal.
    let mut plan = Vec::new();
    let mut index = 0;
    while index < segments.len() {
        if !session.drive.motion_active() {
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
            let arrival = if end == segments.len() {
                terminal_arrival(&segments[end - 1], has_custom_tail)
            } else {
                match junction(&segments[end - 1], &segments[end]) {
                    Junction::Reverse => Arrival::Reverse,
                    Junction::Continue | Junction::Blend => Arrival::Continue,
                    Junction::Stop => Arrival::Stop,
                }
            };
            let (joined, uniform_scale) = plan_paths(session.drive, &segments[index..end]).await?;
            plan.push(PlannedMotion::Path(PathPlan {
                start: index,
                end,
                arrival,
                joined,
                uniform_scale,
            }));
            index = end;
        } else {
            let arrival = if index + 1 == segments.len() {
                terminal_arrival(&segments[index], has_custom_tail)
            } else {
                match junction(&segments[index], &segments[index + 1]) {
                    Junction::Stop => Arrival::Stop,
                    Junction::Reverse => Arrival::Reverse,
                    Junction::Continue | Junction::Blend => Arrival::Continue,
                }
            };
            plan.push(PlannedMotion::Direct(index, arrival));
            index += 1;
        }
    }
    for step in plan {
        if !session.drive.motion_active() {
            return Err(PoseMotionError::Cancelled);
        }
        match step {
            PlannedMotion::Path(group) => {
                run_paths(session, &mut segments[group.start..group.end], &group).await?;
            }
            PlannedMotion::Direct(index, arrival) => {
                let segment = &segments[index];
                segment.direct(session, arrival).await?;
                if let Some(name) = segment.name {
                    let pose = session.drive.localization().pose();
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
    session: &mut PoseSession<'_, D>,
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
    let actual = session.drive.localization().pose();
    if !actual.is_finite() {
        return Err(PoseMotionError::Configuration);
    }
    if actual.position.distance(start.position)
        > first.engine.config.path.initial_position_tolerance.value
        || wrap_heading(start.heading - actual.heading).value.abs()
            > first.engine.config.path.initial_heading_tolerance.value
    {
        ozton_diagnostics::log_event!(
            Warn,
            "motion",
            "Trajectory start offset exceeds tuning threshold; continuing feedback"
        );
    }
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
        });
    }
    stages
        .last_mut()
        .ok_or(PoseMotionError::Configuration)?
        .end_distance = path.end().distance;
    session.drive.localization_mut().release_wall_contact();
    session.configure(stages[0].config)?;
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
    let actual = session.drive.localization().pose();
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

#[cfg(test)]
mod tests {
    use ozton_math::qty;

    use super::*;
    use crate::Basic;

    #[test]
    fn straight_approach_hands_off_to_custom_motion_without_settling() {
        let basic = Basic::new();
        let clear_wall = basic.forward_to(DVec2::new(0.0, 0.1));
        let approach = basic.straight_to(DVec2::new(0.2, 0.3));

        assert_eq!(junction(&clear_wall, &approach), Junction::Stop);
        assert!(matches!(
            terminal_arrival(&approach, true),
            Arrival::Continue
        ));
        assert!(matches!(terminal_arrival(&approach, false), Arrival::Stop));
        assert!(matches!(
            terminal_arrival(&approach.stop(), true),
            Arrival::Stop
        ));
        assert!(matches!(
            terminal_arrival(&basic.distance(qty!(-1 in)), true),
            Arrival::Stop
        ));
    }
}
