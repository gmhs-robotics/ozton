//! Unified trait system for single-step controllers, multi-step motions,
//! continuous chains, non-blocking subsystem triggers, cancellation, and mirroring.

mod combinators;
mod context;
mod drive;
mod executor;
mod ops;
pub use executor::{ControllerMotion, Decision, MotionController, Tick};
mod assist;
use std::{future::Future, time::Duration};

pub use assist::{AssistSet, Assisted, Demand, Limits, MotionAssist};
pub use combinators::{
    Action, AsyncAction, AtDistance, AtTime, CancelWhen, Chain, Deferred, OnEnd, OnStart, Stop,
    StopAfter, Wait, When, WithPeriod, WithTimeout, Within,
};
pub use context::{MotionContext, TickControl};
pub use drive::MotionDrive;
pub use ops::MotionOps;
use ozton_drivetrain::BrakeMode;
use ozton_game::FieldTransform;

use crate::MotionError;

/// How a completed motion hands off to the next motion in a chain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Handoff {
    /// Keep moving continuously into the next motion without braking.
    Continuous,
    /// Come to a smooth coasting/settled stop before handing off.
    Stop,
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
        if !self.finished && self.drive.brake_drive(BrakeMode::Brake).is_err() {
            crate::activation::record_stop_failure();
            ozton_diagnostics::log_event!(
                Error,
                "motion",
                "Emergency brake failed during cancellation"
            );
        }
    }
}

/// Unified asynchronous Motion trait for all controllers, commands, custom motions, and chains.
#[allow(async_fn_in_trait)]
pub trait Motion<D: MotionDrive>: MotionOps {
    type Error;

    /// Prepare all statically known stages without actuating or running callbacks.
    /// Composite motions forward this to their children. Deferred motions prepare
    /// their resolved subtree immediately before executing it.
    fn preflight(&mut self, _drive: &D, _period: Option<Duration>) -> Result<(), Self::Error> {
        Ok(())
    }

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
        self.execute_guarded(drive, None).await
    }

    async fn run_with(self, drive: &mut D, period: Duration) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        self.execute_guarded(drive, Some(period)).await
    }
    #[doc(hidden)]
    async fn execute_guarded(
        mut self,
        drive: &mut D,
        period: Option<Duration>,
    ) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        let mut guard = RunGuard {
            drive,
            finished: false,
        };
        let mut ctx = MotionContext::new(guard.drive);
        ctx.period_override = period;
        if let Some(period) = period {
            ctx.period = period;
        }
        ctx.handoff = Handoff::Stop;
        let result = match ctx
            .check_active()
            .and_then(|()| self.preflight(ctx.drive, period))
        {
            Ok(()) => self.execute(&mut ctx).await,
            Err(error) => Err(error),
        };
        let brake_mode = if result.is_ok() {
            ctx.end_brake_mode
        } else {
            BrakeMode::Brake
        };
        let stop = if result.is_ok() && ctx.stopped == Some(brake_mode) {
            Ok(())
        } else {
            ctx.drive.brake_drive(brake_mode)
        };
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

pub(crate) use executor::Freshness;
