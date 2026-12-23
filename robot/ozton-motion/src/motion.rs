//! Unified trait system for single-step controllers, multi-step motions,
//! continuous chains, non-blocking subsystem triggers, cancellation, and mirroring.

mod combinators;
mod context;
mod drive;
mod ops;
#[cfg(test)]
mod tests;

use std::{future::Future, time::Duration};

pub use combinators::{
    Action, AsyncAction, AtDistance, AtTime, CancelWhen, Chain, Deferred, OnEnd, OnStart,
    StopAfter, Wait, When, WithPeriod, WithTimeout,
};
pub use context::{MotionContext, TickControl};
pub use drive::MotionDrive;
pub use ops::MotionOps;
use ozton_drivetrain::BrakeMode;
use ozton_field::FieldTransform;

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
