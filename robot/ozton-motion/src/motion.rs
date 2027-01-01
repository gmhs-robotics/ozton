//! Unified trait system for single-step controllers, multi-step motions,
//! continuous chains, non-blocking subsystem triggers, cancellation, and mirroring.

mod combinators;
mod context;
mod drive {
    use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking};
    use ozton_localization::Travel;
    use ozton_math::geometry::DVec2;

    /// Resolve the borrowed reference once so chains, assists and stop guards
    /// all operate on the original drive.
    pub trait MotionInput {
        type Drive: MotionDrive;
        fn motion_parts(&mut self) -> (&mut Self::Drive, DVec2);
    }

    impl<D: MotionDrive> MotionInput for D {
        type Drive = D;
        fn motion_parts(&mut self) -> (&mut D, DVec2) {
            (self, DVec2::ZERO)
        }
    }

    impl<M, T, L> MotionInput for ozton_drivetrain::OffsetDrivetrain<'_, M, T, L>
    where
        Drivetrain<M, T, L>: MotionDrive,
    {
        type Drive = Drivetrain<M, T, L>;
        fn motion_parts(&mut self) -> (&mut Self::Drive, DVec2) {
            (self.drive, self.offset)
        }
    }

    /// Trait implemented by drivetrains that support safe motion braking and travel measurement.
    pub trait MotionDrive {
        type Fault;
        fn output(
            &mut self,
            command: ozton_drivetrain::ChassisCommand,
        ) -> Result<(), ozton_drivetrain::ChassisFault<Self::Fault>>;
        fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault>;
        fn motion_active(&self) -> bool;
        fn activation(&self) -> Option<crate::activation::Token> {
            None
        }
        fn still_active(&self, _token: Option<crate::activation::Token>) -> bool {
            self.motion_active()
        }
        fn traveled_meters(&self) -> Option<f64>;
    }

    impl<M, T, L> MotionDrive for Drivetrain<M, T, L>
    where
        M: Drive + HasBraking<BrakeError = M::Error>,
        L: Travel,
    {
        type Fault = M::Error;
        fn output(
            &mut self,
            command: ozton_drivetrain::ChassisCommand,
        ) -> Result<(), ozton_drivetrain::ChassisFault<Self::Fault>> {
            self.model.apply_command(command)
        }

        fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault> {
            if let Err(error) = self.model.apply_brake(mode) {
                let _ = self.model.stop_now();
                return Err(error);
            }
            Ok(())
        }

        fn activation(&self) -> Option<crate::activation::Token> {
            Some(crate::activation::Token::capture(
                vexide::competition::mode(),
            ))
        }
        fn still_active(&self, token: Option<crate::activation::Token>) -> bool {
            token.is_some_and(|token| token.active()) && self.motion_active()
        }
        fn motion_active(&self) -> bool {
            vexide::competition::mode() != vexide::competition::CompetitionMode::Disabled
        }

        fn traveled_meters(&self) -> Option<f64> {
            self.localization.forward_meters()
        }
    }
}
mod executor;
mod ops {
    use std::time::Duration;

    use ozton_game::FieldTransform;
    use ozton_math::uom::si::f64::Length;

    use super::{
        Action, AsyncAction, AtDistance, AtTime, CancelWhen, Chain, Deferred, OnEnd, OnStart,
        StopAfter, WithPeriod, WithTimeout,
    };

    /// Drive-independent fluent combinators for building continuous motion chains.
    /// Supertrait of [`super::Motion`] so `.then()`, `.on_start()`, `.cancel_when()`, etc. never require
    /// explicit drivetrain annotations before `.run(&mut drivetrain)`.
    pub trait MotionOps: Sized {
        /// Scope an independent assist to this motion or an entire chain.
        fn with_assist<A>(self, assist: A) -> super::Assisted<Self, A> {
            super::Assisted(self, assist)
        }
        /// Bound the entire operation, including all stage transitions.
        fn within(self, duration: Duration) -> super::Within<Self> {
            super::Within {
                inner: self,
                timeout: duration,
            }
        }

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
}
pub use executor::{ControllerMotion, Decision, MotionController, Tick};
mod assist;
use std::{future::Future, time::Duration};

pub use assist::{AssistSet, Assisted, Demand, Limits, MotionAssist};
pub use combinators::{
    Action, AsyncAction, AtDistance, AtTime, CancelWhen, Chain, Deferred, OnEnd, OnStart, Stop,
    StopAfter, Wait, When, WithPeriod, WithTimeout, Within,
};
pub use context::{MotionContext, TickControl};
pub use drive::{MotionDrive, MotionInput};
pub use ops::MotionOps;
use ozton_drivetrain::BrakeMode;
use ozton_game::FieldTransform;
use ozton_math::geometry::DVec2;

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
    /// their resolved subtree immediately before executing it. Pass the robot-local
    /// offset unchanged to each child, including mirrored motions.
    fn preflight(
        &mut self,
        _drive: &D,
        _period: Option<Duration>,
        _offset: DVec2,
    ) -> Result<(), Self::Error> {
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
    async fn run(self, drive: &mut impl MotionInput<Drive = D>) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        self.execute_guarded(drive, None).await
    }

    async fn run_with(
        self,
        drive: &mut impl MotionInput<Drive = D>,
        period: Duration,
    ) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        self.execute_guarded(drive, Some(period)).await
    }
    #[doc(hidden)]
    async fn execute_guarded(
        mut self,
        input: &mut impl MotionInput<Drive = D>,
        period: Option<Duration>,
    ) -> Result<(), MotionError<D::Fault>>
    where
        Self: Motion<D, Error = MotionError<D::Fault>>,
    {
        let (drive, offset) = input.motion_parts();
        let mut guard = RunGuard {
            drive,
            finished: false,
        };
        let mut ctx = MotionContext::new(guard.drive);
        ctx.offset = offset;
        ctx.period_override = period;
        if let Some(period) = period {
            ctx.period = period;
        }
        ctx.handoff = Handoff::Stop;
        let result = match ctx
            .check_active()
            .and_then(|()| self.preflight(ctx.drive, period, offset))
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
