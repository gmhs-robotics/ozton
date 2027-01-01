//! Composable combinators for chaining, subsystem triggers, cancellation, and mirroring.
use std::{future::Future, time::Duration};

use ozton_drivetrain::BrakeMode;
use ozton_game::FieldTransform;
use ozton_math::uom::si::f64::Length;

use super::{
    DVec2, Handoff, Mirrorable, Motion, MotionContext, MotionDrive, MotionOps, TickControl,
};
use crate::MotionError;

pub struct Chain<A, B> {
    pub(super) first: A,
    pub(super) second: B,
}

impl<A, B> MotionOps for Chain<A, B> {}

impl<A, B> Chain<A, B> {
    pub const fn new(first: A, second: B) -> Self {
        Self { first, second }
    }
}

impl<D: MotionDrive, A: Motion<D>, B: Motion<D, Error = A::Error>> Motion<D> for Chain<A, B> {
    type Error = A::Error;

    fn preflight(
        &mut self,
        drive: &D,
        period: Option<Duration>,
        offset: DVec2,
    ) -> Result<(), Self::Error> {
        self.first.preflight(drive, period, offset)?;
        self.second.preflight(drive, period, offset)
    }

    fn entry_handoff(&self) -> Handoff {
        self.first.entry_handoff()
    }
    fn entry_direction(&self) -> Option<crate::TravelDirection> {
        self.first
            .entry_direction()
            .or_else(|| self.second.entry_direction())
    }
    fn exit_direction(&self) -> Option<crate::TravelDirection> {
        self.second
            .exit_direction()
            .or_else(|| self.first.exit_direction())
    }

    fn handoff(&self) -> Handoff {
        self.second.handoff()
    }

    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        let outer = ctx.handoff;
        let reverses = self
            .first
            .exit_direction()
            .zip(self.second.entry_direction())
            .is_some_and(|(a, b)| a != b);
        ctx.handoff = if reverses
            || self.first.handoff() == Handoff::Stop
            || self.second.entry_handoff() == Handoff::Stop
        {
            Handoff::Stop
        } else {
            Handoff::Continuous
        };
        self.first.execute(ctx).await?;
        ctx.handoff = outer;
        self.second.execute(ctx).await
    }
}

impl<A: Mirrorable, B: Mirrorable> Mirrorable for Chain<A, B> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            first: self.first.mirrored(transform),
            second: self.second.mirrored(transform),
        }
    }
}

pub struct StopAfter<M> {
    pub(super) inner: M,
}

impl<D: MotionDrive, M: Motion<D>> Motion<D> for StopAfter<M> {
    type Error = M::Error;

    fn preflight(
        &mut self,
        drive: &D,
        period: Option<Duration>,
        offset: DVec2,
    ) -> Result<(), Self::Error> {
        self.inner.preflight(drive, period, offset)
    }

    fn entry_handoff(&self) -> Handoff {
        self.inner.entry_handoff()
    }
    fn entry_direction(&self) -> Option<crate::TravelDirection> {
        self.inner.entry_direction()
    }
    fn exit_direction(&self) -> Option<crate::TravelDirection> {
        self.inner.exit_direction()
    }

    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }

    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        let outer = ctx.handoff;
        ctx.handoff = Handoff::Stop;
        let res = self.inner.execute(ctx).await;
        ctx.handoff = outer;
        res
    }
}

impl<M: Mirrorable> Mirrorable for StopAfter<M> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
        }
    }
}

mod hooks {
    use super::*;

    pub struct OnStart<M, F> {
        pub(in crate::motion) inner: M,
        pub(in crate::motion) callback: F,
    }

    impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for OnStart<M, F> {
        type Error = M::Error;

        fn preflight(
            &mut self,
            drive: &D,
            period: Option<Duration>,
            offset: DVec2,
        ) -> Result<(), Self::Error> {
            self.inner.preflight(drive, period, offset)
        }

        fn entry_handoff(&self) -> Handoff {
            self.inner.entry_handoff()
        }
        fn entry_direction(&self) -> Option<crate::TravelDirection> {
            self.inner.entry_direction()
        }
        fn exit_direction(&self) -> Option<crate::TravelDirection> {
            self.inner.exit_direction()
        }

        fn handoff(&self) -> Handoff {
            self.inner.handoff()
        }

        async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
        where
            Self: 'c,
            'c: 'a,
        {
            // Delay until inner cancellation/deadline scopes have been installed.
            let mut callback = Some(self.callback);
            ctx.push_hook(Box::new(move |_, _, _| {
                if let Some(f) = callback.take() {
                    f();
                }
                TickControl::Continue
            }));
            let result = self.inner.execute(ctx).await;
            ctx.pop_hook();
            result
        }
    }

    impl<M: Mirrorable, F> Mirrorable for OnStart<M, F> {
        fn mirrored(self, transform: FieldTransform) -> Self {
            Self {
                inner: self.inner.mirrored(transform),
                callback: self.callback,
            }
        }
    }

    pub struct OnEnd<M, F> {
        pub(in crate::motion) inner: M,
        pub(in crate::motion) callback: F,
    }

    impl<D: MotionDrive, M: Motion<D, Error = MotionError<D::Fault>>, F: FnOnce()> Motion<D>
        for OnEnd<M, F>
    {
        type Error = M::Error;

        fn preflight(
            &mut self,
            drive: &D,
            period: Option<Duration>,
            offset: DVec2,
        ) -> Result<(), Self::Error> {
            self.inner.preflight(drive, period, offset)
        }

        fn entry_handoff(&self) -> Handoff {
            self.inner.entry_handoff()
        }
        fn entry_direction(&self) -> Option<crate::TravelDirection> {
            self.inner.entry_direction()
        }
        fn exit_direction(&self) -> Option<crate::TravelDirection> {
            self.inner.exit_direction()
        }

        fn handoff(&self) -> Handoff {
            self.inner.handoff()
        }

        async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
        where
            Self: 'c,
            'c: 'a,
        {
            self.inner.execute(ctx).await?;
            ctx.check_active()?;
            (self.callback)();
            Ok(())
        }
    }

    impl<M: Mirrorable, F> Mirrorable for OnEnd<M, F> {
        fn mirrored(self, transform: FieldTransform) -> Self {
            Self {
                inner: self.inner.mirrored(transform),
                callback: self.callback,
            }
        }
    }
}
pub use hooks::{OnEnd, OnStart};
mod triggers;
pub use triggers::{AtDistance, AtTime, When};
mod cancel {
    use super::*;

    pub struct CancelWhen<M, P> {
        pub(in crate::motion) inner: M,
        pub(in crate::motion) predicate: P,
    }

    impl<D: MotionDrive, M: Motion<D, Error = MotionError<D::Fault>>, P: FnMut() -> bool> Motion<D>
        for CancelWhen<M, P>
    {
        type Error = M::Error;

        fn preflight(
            &mut self,
            drive: &D,
            period: Option<Duration>,
            offset: DVec2,
        ) -> Result<(), Self::Error> {
            self.inner.preflight(drive, period, offset)
        }

        fn entry_handoff(&self) -> Handoff {
            self.inner.entry_handoff()
        }
        fn entry_direction(&self) -> Option<crate::TravelDirection> {
            self.inner.entry_direction()
        }
        fn exit_direction(&self) -> Option<crate::TravelDirection> {
            self.inner.exit_direction()
        }

        fn handoff(&self) -> Handoff {
            self.inner.handoff()
        }

        async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
        where
            Self: 'c,
            'c: 'a,
        {
            ctx.cancel.push(Box::new(self.predicate));
            let res = self.inner.execute(ctx).await;
            ctx.cancel.pop();
            res
        }
    }

    impl<M: Mirrorable, P> Mirrorable for CancelWhen<M, P> {
        fn mirrored(self, transform: FieldTransform) -> Self {
            Self {
                inner: self.inner.mirrored(transform),
                predicate: self.predicate,
            }
        }
    }
}
pub use cancel::CancelWhen;
mod timing;
pub use timing::{WithPeriod, WithTimeout, Within};
mod actions;
pub use actions::{Action, AsyncAction, Deferred, Stop, Wait};
impl<M> MotionOps for StopAfter<M> {}
impl<M, F> MotionOps for OnStart<M, F> {}
impl<M, F> MotionOps for OnEnd<M, F> {}
impl<M, F> MotionOps for AtTime<M, F> {}
impl<M, F> MotionOps for AtDistance<M, F> {}
impl<M, P, F> MotionOps for When<M, P, F> {}
impl<M, P> MotionOps for CancelWhen<M, P> {}
impl<M> MotionOps for WithPeriod<M> {}
impl<M> MotionOps for WithTimeout<M> {}
impl<M> MotionOps for Within<M> {}
