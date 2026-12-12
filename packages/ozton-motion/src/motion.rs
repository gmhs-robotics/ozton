//! Unified trait system for single-step controllers, multi-step motions,
//! continuous chains, non-blocking subsystem triggers, cancellation, and mirroring.

mod combinators;

use std::{
    future::Future,
    time::{Duration, Instant},
};

pub use combinators::{
    Action, AsyncAction, AtDistance, AtTime, CancelWhen, Chain, Deferred, OnEnd, OnStart,
    StopAfter, Wait, When, WithPeriod, WithTimeout,
};
use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking};
use ozton_field::FieldTransform;
use ozton_localization::LocalizationEstimate;
use ozton_math::uom::si::f64::Length;

use crate::MotionError;

/// Single-tick outcome returned by any [`MotionStep`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StepStatus {
    Running,
    Done,
}

/// How a completed motion hands off to the next motion in a chain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Handoff {
    /// Keep moving continuously into the next motion without braking.
    Continuous,
    /// Come to a smooth coasting/settled stop before handing off.
    Stop,
}

/// Control decision returned by tick hooks inside [`MotionContext`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TickControl {
    Continue,
    Cancel,
}

/// Trait implemented by drivetrains that support safe motion braking and travel measurement.
pub trait MotionDrive {
    type Fault;
    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault>;
    fn motion_active(&self) -> bool;
    fn traveled_meters(&self) -> Option<f64>;
}

impl<M, T, L> MotionDrive for Drivetrain<M, T, L>
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: LocalizationEstimate,
{
    type Fault = M::Error;

    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault> {
        if let Err(error) = self.model.apply_brake(mode) {
            let _ = self.model.stop_now();
            return Err(error);
        }
        Ok(())
    }

    fn motion_active(&self) -> bool {
        #[cfg(target_os = "vexos")]
        {
            vexide::competition::mode() != vexide::competition::CompetitionMode::Disabled
        }
        #[cfg(not(target_os = "vexos"))]
        {
            true
        }
    }

    fn traveled_meters(&self) -> Option<f64> {
        self.localization
            .feedback()
            .ok()
            .flatten()
            .map(|fb| fb.forward_travel.value)
    }
}

/// Core single-tick controller interface.
/// Implemented by BOTH single-update driver controllers (`Arcade`) and multi-tick autonomous controllers.
pub trait MotionStep<D>: Sized {
    type Error;

    fn step(&mut self, drive: &mut D, dt: Duration) -> Result<StepStatus, Self::Error>;
    fn reset(&mut self) {}
    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }

    fn into_motion(self) -> StepMotion<Self> {
        StepMotion(self)
    }
}

/// Mirror a motion, target, or chain across alliances/sides using a [`FieldTransform`].
pub trait Mirrorable: Sized {
    #[must_use]
    fn mirrored(self, transform: FieldTransform) -> Self;
}

type TickHook<'a, D> = Box<dyn FnMut(&D, Duration, f64) -> TickControl + 'a>;

/// Execution context shared across chained motions so continuous handoffs skip braking.
pub struct MotionContext<'a, D: MotionDrive> {
    pub drive: &'a mut D,
    pub period: Duration,
    pub handoff: Handoff,
    pub end_brake_mode: BrakeMode,
    pub stage_timeout: Option<Duration>,
    pub stage_started: Instant,
    pub(crate) last_wheels: Option<[f64; 2]>,
    last_tick: Instant,
    start_travel: Option<f64>,
    hooks: Vec<TickHook<'a, D>>,
}

impl<'a, D: MotionDrive> MotionContext<'a, D> {
    pub fn new(drive: &'a mut D) -> Self {
        let now = Instant::now();
        let start_travel = drive.traveled_meters();
        Self {
            drive,
            period: Duration::from_millis(10),
            handoff: Handoff::Stop,
            end_brake_mode: BrakeMode::Coast,
            stage_timeout: None,
            stage_started: now,
            last_wheels: None,
            last_tick: now,
            start_travel,
            hooks: Vec::new(),
        }
    }

    pub fn reset_stage(&mut self) {
        let now = Instant::now();
        self.stage_started = now;
        self.last_tick = now;
        self.start_travel = self.drive.traveled_meters();
    }

    pub fn stage_elapsed(&self) -> Duration {
        self.stage_started.elapsed()
    }

    pub fn stage_distance(&self) -> f64 {
        match (self.start_travel, self.drive.traveled_meters()) {
            (Some(start), Some(now)) => (now - start).abs(),
            _ => 0.0,
        }
    }

    pub fn check_hooks(&mut self) -> Result<(), MotionError<D::Fault>> {
        if !self.drive.motion_active() {
            return Err(MotionError::Cancelled);
        }
        if let Some(timeout) = self.stage_timeout
            && self.stage_started.elapsed() >= timeout
        {
            return Err(MotionError::StageTimeout);
        }
        let elapsed = self.stage_elapsed();
        let dist = self.stage_distance();
        for hook in &mut self.hooks {
            if hook(self.drive, elapsed, dist) == TickControl::Cancel {
                return Err(MotionError::Cancelled);
            }
        }
        Ok(())
    }

    pub async fn wait_tick(&mut self) -> Duration {
        let deadline = self.last_tick + self.period;
        #[cfg(target_os = "vexos")]
        vexide::time::sleep_until(deadline).await;
        #[cfg(not(target_os = "vexos"))]
        {
            let rem = deadline.saturating_duration_since(Instant::now());
            if !rem.is_zero() {
                std::thread::sleep(rem);
            }
        }
        let now = Instant::now();
        let dt = now
            .saturating_duration_since(self.last_tick)
            .max(Duration::from_millis(1));
        self.last_tick = now;
        dt
    }

    pub(crate) fn push_hook(&mut self, hook: TickHook<'a, D>) {
        self.hooks.push(hook);
    }

    pub(crate) fn pop_hook(&mut self) {
        self.hooks.pop();
    }

    /// Execute any [`MotionStep`] inside this context until it returns [`StepStatus::Done`].
    pub async fn run_step<S>(&mut self, mut step: S) -> Result<(), MotionError<D::Fault>>
    where
        S: MotionStep<D, Error = MotionError<D::Fault>>,
    {
        self.reset_stage();
        step.reset();
        loop {
            self.check_hooks()?;
            let dt = self.wait_tick().await;
            self.check_hooks()?;
            match step.step(self.drive, dt)? {
                StepStatus::Running => {}
                StepStatus::Done => return Ok(()),
            }
        }
    }
}

struct RunGuard<'a, D: MotionDrive> {
    drive: &'a mut D,
    finished: bool,
}

impl<D: MotionDrive> Drop for RunGuard<'_, D> {
    fn drop(&mut self) {
        if !self.finished {
            let _ = self.drive.brake_drive(BrakeMode::Brake);
        }
    }
}

/// Drive-independent fluent combinators for building continuous motion chains.
/// Supertrait of [`Motion`] so `.then()`, `.on_start()`, `.cancel_when()`, etc. never require
/// turbofish drivetrain annotations before `.run(&mut drivetrain)`.
pub trait MotionOps: Sized {
    fn then<N>(self, next: N) -> Chain<Self, N> {
        Chain {
            first: self,
            second: next,
        }
    }

    /// Run a fallible, nonblocking subsystem command at a junction.
    fn then_action<F>(self, action: F) -> Chain<Self, Action<F>> {
        self.then(Action(action))
    }

    /// Wait for a fallible subsystem operation while the drivetrain is stopped.
    fn then_async<F, Fut>(self, action: F) -> Chain<Self, AsyncAction<F, Fut>>
    where
        F: FnOnce() -> Fut,
    {
        self.then(AsyncAction(action, core::marker::PhantomData))
    }

    /// Resolve a motion at execution time. The callback receives the field transform
    /// and must return a motion in the actual (already transformed) field frame.
    fn then_deferred<F>(self, resolve: F) -> Chain<Self, Deferred<F>> {
        self.then(Deferred {
            resolve,
            transform: FieldTransform::Identity,
        })
    }

    fn stop(self) -> StopAfter<Self> {
        StopAfter { inner: self }
    }

    fn on_start<F: FnOnce()>(self, f: F) -> OnStart<Self, F> {
        OnStart {
            inner: self,
            callback: f,
        }
    }

    fn on_end<F: FnOnce()>(self, f: F) -> OnEnd<Self, F> {
        OnEnd {
            inner: self,
            callback: f,
        }
    }

    fn at_time<F: FnOnce()>(self, delay: Duration, f: F) -> AtTime<Self, F> {
        AtTime {
            inner: self,
            delay,
            callback: f,
        }
    }

    fn at_distance<F: FnOnce()>(self, distance: Length, f: F) -> AtDistance<Self, F> {
        AtDistance {
            inner: self,
            distance,
            callback: f,
        }
    }

    fn cancel_when<P: FnMut() -> bool>(self, predicate: P) -> CancelWhen<Self, P> {
        CancelWhen {
            inner: self,
            predicate,
        }
    }

    fn with_period(self, period: Duration) -> WithPeriod<Self> {
        WithPeriod {
            inner: self,
            period,
        }
    }

    fn with_timeout(self, timeout: Duration) -> WithTimeout<Self> {
        WithTimeout {
            inner: self,
            timeout,
        }
    }
}

/// Unified asynchronous Motion trait for all controllers, commands, custom motions, and chains.
#[allow(async_fn_in_trait)]
pub trait Motion<D: MotionDrive>: MotionOps {
    type Error;

    fn entry_handoff(&self) -> Handoff {
        Handoff::Continuous
    }

    /// Known longitudinal direction at the entry/exit of a motion, when available.
    fn entry_direction(&self) -> Option<crate::TravelDirection> {
        None
    }
    fn exit_direction(&self) -> Option<crate::TravelDirection> {
        self.entry_direction()
    }

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }

    fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, D>,
    ) -> impl Future<Output = Result<(), Self::Error>> + 'a
    where
        Self: 'c,
        'c: 'a;

    fn when<P: FnMut(&D) -> bool, F: FnOnce()>(self, predicate: P, f: F) -> When<Self, P, F> {
        When {
            inner: self,
            predicate,
            callback: f,
        }
    }

    /// Execute this motion (or chain) on `drive` to completion, braking safely on drop or error.
    async fn run(self, drive: &mut D) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        self.run_with(drive, Duration::from_millis(10)).await
    }

    async fn run_with(self, drive: &mut D, period: Duration) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        let mut guard = RunGuard {
            drive,
            finished: false,
        };
        let mut ctx = MotionContext::new(guard.drive);
        ctx.period = period;
        ctx.handoff = Handoff::Stop;
        let result = self.execute(&mut ctx).await;
        let brake_mode = if result.is_ok() {
            ctx.end_brake_mode
        } else {
            BrakeMode::Brake
        };
        let stop = ctx.drive.brake_drive(brake_mode);
        drop(ctx);
        guard.finished = stop.is_ok();
        match (result, stop) {
            (result, Ok(())) => result,
            (Ok(()), Err(stop)) => Err(MotionError::StopFailed(stop)),
            (Err(cause), Err(stop)) => Err(MotionError::StopFailedAfter {
                cause: Box::new(cause),
                stop,
            }),
        }
    }
}

/// Adapter turning any [`MotionStep`] into a full composable [`Motion`].
pub struct StepMotion<S>(pub S);

impl<S> MotionOps for StepMotion<S> {}

impl<D: MotionDrive, S: MotionStep<D, Error = MotionError<D::Fault>>> Motion<D> for StepMotion<S> {
    type Error = MotionError<D::Fault>;

    fn handoff(&self) -> Handoff {
        self.0.handoff()
    }

    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.run_step(self.0).await
    }
}

impl<S: Mirrorable> Mirrorable for StepMotion<S> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self(self.0.mirrored(transform))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct TestDrive {
        brakes: usize,
        fail_stop: bool,
        active: bool,
    }

    impl MotionDrive for TestDrive {
        type Fault = &'static str;

        fn brake_drive(&mut self, _: BrakeMode) -> Result<(), Self::Fault> {
            self.brakes += 1;
            if self.fail_stop { Err("brake") } else { Ok(()) }
        }
        fn motion_active(&self) -> bool {
            self.active
        }
        fn traveled_meters(&self) -> Option<f64> {
            Some(0.0)
        }
    }

    fn run<F: Future>(future: F) -> F::Output {
        let mut future = std::pin::pin!(future);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        loop {
            if let std::task::Poll::Ready(result) = future.as_mut().poll(&mut cx) {
                return result;
            }
            std::thread::yield_now();
        }
    }

    struct Probe(Handoff);
    impl MotionOps for Probe {}
    impl Motion<TestDrive> for Probe {
        type Error = MotionError<&'static str>;
        async fn execute<'c, 'a>(
            self,
            ctx: &'a mut MotionContext<'c, TestDrive>,
        ) -> Result<(), Self::Error>
        where
            Self: 'c,
            'c: 'a,
        {
            assert_eq!(ctx.handoff, self.0);
            ctx.check_hooks()
        }
    }

    #[test]
    fn compatible_chain_has_only_final_brake() {
        let mut drive = TestDrive {
            active: true,
            ..Default::default()
        };
        run(Probe(Handoff::Continuous)
            .then(Probe(Handoff::Stop))
            .run(&mut drive))
        .unwrap();
        assert_eq!(drive.brakes, 1);
    }

    #[test]
    fn final_brake_failure_is_reported() {
        let mut drive = TestDrive {
            active: true,
            fail_stop: true,
            ..Default::default()
        };
        assert!(matches!(
            run(Probe(Handoff::Stop).run(&mut drive)),
            Err(MotionError::StopFailed("brake"))
        ));
    }

    #[test]
    fn pending_action_respects_timeout() {
        let mut drive = TestDrive {
            active: true,
            ..Default::default()
        };
        let action = Probe(Handoff::Stop)
            .then_async(|| std::future::pending::<Result<(), std::io::Error>>())
            .with_timeout(Duration::from_millis(20));
        assert!(matches!(
            run(action.run_with(&mut drive, Duration::from_millis(1))),
            Err(MotionError::StageTimeout)
        ));
    }
}
