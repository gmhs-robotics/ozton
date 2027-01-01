//! Bounded, distance-monitored effort. Select the travel source before starting.
use std::time::Duration;

use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking};
use ozton_game::FieldTransform;
use ozton_localization::LocalizationEstimate;
use ozton_math::uom::si::f64::Length;
use ozton_tracking::ProvidesDriveEncoders;

use crate::{
    Decision, Demand, Handoff, Mirrorable, Motion, MotionContext, MotionController, MotionError,
    Tick, TravelDirection,
};

#[derive(Clone, Copy, Debug)]
pub struct Stroke<S = Localized> {
    effort: f64,
    distance: Length,
    timeout: Duration,
    source: S,
}
impl Stroke {
    pub const fn effort(effort: f64, distance: Length) -> Self {
        Self {
            effort,
            distance,
            timeout: crate::MotionTiming::DEFAULT.stage_timeout,
            source: Localized,
        }
    }
    /// Use only wheel travel. A missing encoder is a fault.
    pub const fn encoder_only(self) -> Stroke<Encoders> {
        Stroke {
            effort: self.effort,
            distance: self.distance,
            timeout: self.timeout,
            source: Encoders,
        }
    }
    pub const fn forward_back(advance: Length, reverse: Length) -> StrokePair {
        StrokePair::new(advance, reverse)
    }
}
impl<S> Stroke<S> {
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }
}
impl<S> Mirrorable for Stroke<S> {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<S> crate::MotionOps for Stroke<S> {}

#[derive(Default)]
struct TravelState {
    feedback: crate::motion::Freshness,
    start: Option<f64>,
    best: Option<f64>,
    progressed: Duration,
}
struct Leg<F> {
    effort: f64,
    distance: f64,
    timeout: Duration,
    state: TravelState,
    read: F,
}
fn localized<M, T, L: LocalizationEstimate, E>(
    d: &Drivetrain<M, T, L>,
    state: &mut TravelState,
    elapsed: Duration,
) -> Result<Option<f64>, MotionError<E>> {
    Ok(state
        .feedback
        .read(&d.localization, elapsed)?
        .map(|fb| fb.forward_travel.value))
}
impl<D: crate::MotionDrive, F> MotionController<D> for Leg<F>
where
    F: FnMut(&D, &mut TravelState, Duration) -> Result<Option<f64>, MotionError<D::Fault>>,
{
    fn update(&mut self, d: &D, tick: Tick<'_, '_>) -> Result<Decision, MotionError<D::Fault>> {
        if tick.elapsed >= self.timeout {
            return Err(MotionError::StageTimeout);
        }
        let Some(travel) = (self.read)(d, &mut self.state, tick.elapsed)? else {
            return Ok(Decision::AwaitFeedback);
        };
        if !travel.is_finite() {
            return Err(MotionError::InvalidFeedback);
        }
        let start = *self.state.start.get_or_insert(travel);
        let progress = (travel - start) * self.effort.signum();
        if progress >= self.distance * self.effort.signum() {
            return Ok(Decision::Complete);
        }
        if self.state.best.is_none_or(|best| progress > best) {
            self.state.best = Some(progress);
            self.state.progressed = tick.elapsed;
        }
        if tick.elapsed.saturating_sub(self.state.progressed)
            >= crate::MotionTiming::DEFAULT.progress_timeout
        {
            return Err(MotionError::NoProgress);
        }
        Ok(Decision::Drive(Demand::forward(self.effort)))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Localized;
#[derive(Clone, Copy, Debug)]
pub struct Encoders;

trait Source<T, L> {
    fn travel<M, E>(
        &self,
        drive: &Drivetrain<M, T, L>,
        state: &mut TravelState,
        elapsed: Duration,
    ) -> Result<Option<f64>, MotionError<E>>;
}
impl<T, L: LocalizationEstimate> Source<T, L> for Localized {
    fn travel<M, E>(
        &self,
        drive: &Drivetrain<M, T, L>,
        state: &mut TravelState,
        elapsed: Duration,
    ) -> Result<Option<f64>, MotionError<E>> {
        localized(drive, state, elapsed)
    }
}
impl<T: ProvidesDriveEncoders, L> Source<T, L> for Encoders {
    fn travel<M, E>(
        &self,
        drive: &Drivetrain<M, T, L>,
        _: &mut TravelState,
        _: Duration,
    ) -> Result<Option<f64>, MotionError<E>> {
        let [Some(left), Some(right)] = drive.tracking.read_drive_positions() else {
            return Err(MotionError::InvalidFeedback);
        };
        Ok(Some((left.value + right.value) * 0.5))
    }
}
impl<
    M: Drive + HasBraking<BrakeError = M::Error>,
    T,
    L: ozton_localization::Travel,
    S: Source<T, L>,
> Motion<Drivetrain<M, T, L>> for Stroke<S>
{
    type Error = MotionError<M::Error>;
    fn entry_direction(&self) -> Option<TravelDirection> {
        Some(if self.effort < 0. {
            TravelDirection::Backward
        } else {
            TravelDirection::Forward
        })
    }
    fn preflight(
        &mut self,
        _drive: &Drivetrain<M, T, L>,
        _period: Option<Duration>,
        _offset: ozton_math::geometry::DVec2,
    ) -> Result<(), Self::Error> {
        if !self.distance.value.is_finite()
            || !self.effort.is_finite()
            || self.effort.abs() > 1.
            || self.effort == 0.
            || self.distance.value * self.effort < 0.
            || self.timeout.is_zero()
        {
            return Err(MotionError::Configuration);
        }
        Ok(())
    }
    async fn execute<'c, 'a>(
        mut self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        self.preflight(ctx.drive, ctx.period_override, ctx.offset)?;
        let read = |d: &Drivetrain<M, T, L>, state: &mut TravelState, elapsed| {
            self.source.travel(d, state, elapsed)
        };
        ctx.run_controller(Leg {
            effort: self.effort,
            distance: self.distance.value,
            timeout: self.timeout,
            read,
            state: Default::default(),
        })
        .await?;
        if ctx.handoff == Handoff::Stop {
            ctx.brake(ctx.end_brake_mode)?;
        }
        Ok(())
    }
}

#[cfg(test)]
#[test]
fn stroke_uses_only_the_selected_source() {
    use crate::tests::Fake;
    let drive = Drivetrain::new(Fake::default(), Fake::default(), Fake::default());
    let stroke = Stroke::effort(0.5, ozton_math::qty!(1 m));
    let mut state = TravelState::default();
    assert!(matches!(
        stroke
            .source
            .travel::<_, ()>(&drive, &mut state, Duration::ZERO),
        Err(MotionError::Tracking(ozton_localization::Fault::Time))
    ));
    assert_eq!(
        stroke
            .encoder_only()
            .source
            .travel::<_, ()>(&drive, &mut state, Duration::ZERO)
            .unwrap(),
        Some(0.)
    );
}

/// Both endpoints refer to the same measured baseline.
#[derive(Clone, Copy, Debug)]
pub struct StrokePair {
    advance: Length,
    reverse: Length,
    forward_effort: f64,
    reverse_effort: f64,
    timeout: Duration,
    settle: Duration,
}
impl StrokePair {
    pub const fn new(advance: Length, reverse: Length) -> Self {
        Self {
            advance,
            reverse,
            forward_effort: 0.324,
            reverse_effort: 0.45,
            timeout: Duration::from_secs(1),
            settle: Duration::from_millis(40),
        }
    }
    pub fn displacement(self) -> Length {
        self.advance - self.reverse
    }

    pub const fn with_effort(mut self, forward: f64, reverse: f64) -> Self {
        self.forward_effort = forward;
        self.reverse_effort = reverse;
        self
    }
    pub const fn with_leg_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }
    pub const fn with_settle(mut self, settle: Duration) -> Self {
        self.settle = settle;
        self
    }
}
impl crate::MotionOps for StrokePair {}
impl Mirrorable for StrokePair {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<M, T, L> Motion<Drivetrain<M, T, L>> for StrokePair
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: LocalizationEstimate,
{
    type Error = MotionError<M::Error>;
    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn preflight(
        &mut self,
        _drive: &Drivetrain<M, T, L>,
        _period: Option<Duration>,
        _offset: ozton_math::geometry::DVec2,
    ) -> Result<(), Self::Error> {
        if ![
            self.advance.value,
            self.reverse.value,
            self.forward_effort,
            self.reverse_effort,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.0)
            || self.forward_effort > 1.0
            || self.reverse_effort > 1.0
            || self.timeout.is_zero()
        {
            return Err(MotionError::Configuration);
        }
        Ok(())
    }
    async fn execute<'c, 'a>(
        mut self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        self.preflight(ctx.drive, ctx.period_override, ctx.offset)?;
        let mut baseline = None;
        for (distance, effort) in [
            (self.advance.value, self.forward_effort),
            (
                self.advance.value - self.reverse.value,
                -self.reverse_effort,
            ),
        ] {
            let read = |d: &Drivetrain<M, T, L>, state: &mut TravelState, elapsed| {
                let travel = localized(d, state, elapsed)?;
                if let Some(value) = travel {
                    state.start = Some(*baseline.get_or_insert(value));
                }
                Ok(travel)
            };
            ctx.run_controller(Leg {
                effort,
                distance,
                timeout: self.timeout,
                state: Default::default(),
                read,
            })
            .await?;
            ctx.brake(BrakeMode::Brake)?;
        }
        crate::Wait::new(self.settle).execute(ctx).await
    }
}
