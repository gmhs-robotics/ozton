//! Composable combinators for chaining, subsystem triggers, cancellation, and mirroring.
use std::{future::Future, time::Duration};

use ozton_drivetrain::BrakeMode;
use ozton_field::FieldTransform;
use ozton_math::uom::si::f64::Length;

use super::{Handoff, Mirrorable, Motion, MotionContext, MotionDrive, MotionOps, TickControl};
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

pub struct OnStart<M, F> {
    pub(super) inner: M,
    pub(super) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for OnStart<M, F> {
    type Error = M::Error;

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
        (self.callback)();
        self.inner.execute(ctx).await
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
    pub(super) inner: M,
    pub(super) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for OnEnd<M, F> {
    type Error = M::Error;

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

pub struct AtTime<M, F> {
    pub(super) inner: M,
    pub(super) delay: Duration,
    pub(super) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for AtTime<M, F> {
    type Error = M::Error;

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
        let delay = self.delay;
        let mut cb = Some(self.callback);
        ctx.push_hook(Box::new(move |_, elapsed, _| {
            if elapsed >= delay
                && let Some(f) = cb.take()
            {
                f();
            }
            TickControl::Continue
        }));
        let res = self.inner.execute(ctx).await;
        ctx.pop_hook();
        res
    }
}

impl<M: Mirrorable, F> Mirrorable for AtTime<M, F> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
            delay: self.delay,
            callback: self.callback,
        }
    }
}

pub struct AtDistance<M, F> {
    pub(super) inner: M,
    pub(super) distance: Length,
    pub(super) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for AtDistance<M, F> {
    type Error = M::Error;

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
        let threshold = self.distance.value.abs();
        let mut cb = Some(self.callback);
        ctx.push_hook(Box::new(move |_, _, traveled| {
            if traveled >= threshold
                && let Some(f) = cb.take()
            {
                f();
            }
            TickControl::Continue
        }));
        let res = self.inner.execute(ctx).await;
        ctx.pop_hook();
        res
    }
}

impl<M: Mirrorable, F> Mirrorable for AtDistance<M, F> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
            distance: self.distance,
            callback: self.callback,
        }
    }
}

pub struct When<M, P, F> {
    pub(super) inner: M,
    pub(super) predicate: P,
    pub(super) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, P: FnMut(&D) -> bool, F: FnOnce()> Motion<D> for When<M, P, F> {
    type Error = M::Error;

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
        let mut pred = self.predicate;
        let mut cb = Some(self.callback);
        ctx.push_hook(Box::new(move |drive, _, _| {
            if cb.is_some()
                && pred(drive)
                && let Some(f) = cb.take()
            {
                f();
            }
            TickControl::Continue
        }));
        let res = self.inner.execute(ctx).await;
        ctx.pop_hook();
        res
    }
}

impl<M: Mirrorable, P, F> Mirrorable for When<M, P, F> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
            predicate: self.predicate,
            callback: self.callback,
        }
    }
}

pub struct CancelWhen<M, P> {
    pub(super) inner: M,
    pub(super) predicate: P,
}

impl<D: MotionDrive, M: Motion<D, Error = MotionError<D::Fault>>, P: FnMut() -> bool> Motion<D>
    for CancelWhen<M, P>
{
    type Error = M::Error;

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
        let mut pred = self.predicate;
        ctx.push_hook(Box::new(move |_, _, _| {
            if pred() {
                TickControl::Cancel
            } else {
                TickControl::Continue
            }
        }));
        let res = self.inner.execute(ctx).await;
        ctx.pop_hook();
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

impl<M> MotionOps for StopAfter<M> {}
impl<M, F> MotionOps for OnStart<M, F> {}
impl<M, F> MotionOps for OnEnd<M, F> {}
impl<M, F> MotionOps for AtTime<M, F> {}
impl<M, F> MotionOps for AtDistance<M, F> {}
impl<M, P, F> MotionOps for When<M, P, F> {}
impl<M, P> MotionOps for CancelWhen<M, P> {}
impl<M> MotionOps for WithPeriod<M> {}
impl<M> MotionOps for WithTimeout<M> {}

pub struct WithPeriod<M> {
    pub(super) inner: M,
    pub(super) period: Duration,
}

impl<D: MotionDrive, M: Motion<D>> Motion<D> for WithPeriod<M> {
    type Error = M::Error;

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
        let prev = ctx.period;
        ctx.period = self.period;
        let res = self.inner.execute(ctx).await;
        ctx.period = prev;
        res
    }
}

impl<M: Mirrorable> Mirrorable for WithPeriod<M> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
            period: self.period,
        }
    }
}

pub struct WithTimeout<M> {
    pub(super) inner: M,
    pub(super) timeout: Duration,
}

impl<D: MotionDrive, M: Motion<D>> Motion<D> for WithTimeout<M> {
    type Error = M::Error;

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
        let prev = ctx.stage_timeout;
        ctx.stage_timeout = Some(self.timeout);
        let res = self.inner.execute(ctx).await;
        ctx.stage_timeout = prev;
        res
    }
}

impl<M: Mirrorable> Mirrorable for WithTimeout<M> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
            timeout: self.timeout,
        }
    }
}

pub struct Action<F>(pub(super) F);
impl<F> MotionOps for Action<F> {}
impl<F> Mirrorable for Action<F> {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<D, F, E> Motion<D> for Action<F>
where
    D: MotionDrive,
    F: FnOnce() -> Result<(), E>,
    E: core::error::Error + 'static,
{
    type Error = MotionError<D::Fault>;
    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.reset_stage();
        ctx.check_hooks()?;
        (self.0)().map_err(|e| MotionError::Action(Box::new(e)))
    }
}

pub struct AsyncAction<F, Fut>(pub(super) F, pub(super) core::marker::PhantomData<Fut>);
impl<F, Fut> MotionOps for AsyncAction<F, Fut> {}
impl<F, Fut> Mirrorable for AsyncAction<F, Fut> {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<D, F, Fut, E> Motion<D> for AsyncAction<F, Fut>
where
    D: MotionDrive,
    F: FnOnce() -> Fut,
    Fut: Future<Output = Result<(), E>>,
    E: core::error::Error + 'static,
{
    type Error = MotionError<D::Fault>;
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }
    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.reset_stage();
        ctx.check_hooks()?;
        ctx.drive
            .brake_drive(BrakeMode::Brake)
            .map_err(MotionError::StopFailed)?;
        ctx.last_wheels = None;
        let mut action = std::pin::pin!((self.0)());
        let result = std::future::poll_fn(|cx| {
            if let Err(error) = ctx.check_hooks() {
                return std::task::Poll::Ready(Err(error));
            }
            match action.as_mut().poll(cx) {
                std::task::Poll::Ready(result) => std::task::Poll::Ready(
                    result.map_err(|e| MotionError::Action(Box::new(e))),
                ),
                std::task::Poll::Pending => std::task::Poll::Pending,
            }
        }).await;
        result?;
        ctx.check_hooks()
    }
}

pub struct Deferred<F> {
    pub(super) resolve: F,
    pub(super) transform: FieldTransform,
}
impl<F> MotionOps for Deferred<F> {}
impl<F> Mirrorable for Deferred<F> {
    fn mirrored(mut self, transform: FieldTransform) -> Self {
        self.transform = transform.compose(self.transform);
        self
    }
}
impl<D, F, M> Motion<D> for Deferred<F>
where
    D: MotionDrive,
    F: FnOnce(&D, FieldTransform) -> Result<M, MotionError<D::Fault>>,
    M: Motion<D, Error = MotionError<D::Fault>> + 'static,
{
    type Error = MotionError<D::Fault>;
    // The direction cannot be known until resolution, so stop conservatively.
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.check_hooks()?;
        let next = (self.resolve)(ctx.drive, self.transform)?;
        next.execute(ctx).await
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Wait(Duration);

impl Wait {
    pub const fn new(duration: Duration) -> Self {
        Self(duration)
    }
}

impl MotionOps for Wait {}
impl Mirrorable for Wait {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<D: MotionDrive> Motion<D> for Wait {
    type Error = MotionError<D::Fault>;
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }
    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.reset_stage();
        ctx.last_wheels = None;
        ctx.check_hooks()?;
        ctx.drive
            .brake_drive(BrakeMode::Coast)
            .map_err(MotionError::StopFailed)?;
        while ctx.stage_elapsed() < self.0 {
            ctx.check_hooks()?;
            ctx.wait_tick().await;
        }
        ctx.check_hooks()
    }
}
