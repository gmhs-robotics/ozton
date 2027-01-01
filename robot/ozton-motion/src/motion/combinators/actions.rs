use super::*;

pub struct Action<F>(pub(in crate::motion) F);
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

pub struct AsyncAction<F, Fut>(
    pub(in crate::motion) F,
    pub(in crate::motion) core::marker::PhantomData<Fut>,
);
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
        ctx.brake(BrakeMode::Brake)?;
        let mut action = std::pin::pin!((self.0)());
        loop {
            ctx.check_hooks()?;
            // Poll once per control tick even if the action does not wake us.
            let result =
                std::future::poll_fn(|cx| std::task::Poll::Ready(action.as_mut().poll(cx))).await;
            if let std::task::Poll::Ready(result) = result {
                result.map_err(|e| MotionError::Action(Box::new(e)))?;
                return ctx.check_hooks();
            }
            ctx.wait_tick().await;
        }
    }
}

pub struct Deferred<F> {
    pub(in crate::motion) resolve: F,
    pub(in crate::motion) transform: FieldTransform,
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
        ctx.reset_stage();
        ctx.check_hooks()?;
        let mut next = (self.resolve)(ctx.drive, self.transform)?;
        next.preflight(ctx.drive, ctx.period_override, ctx.offset)?;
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
        ctx.end_brake_mode = BrakeMode::Coast;
        ctx.brake(BrakeMode::Coast)?;
        while ctx.stage_elapsed() < self.0 {
            ctx.check_hooks()?;
            ctx.wait_tick().await;
        }
        ctx.check_hooks()
    }
}

/// Explicit stationary handoff, including active motor position hold.
#[derive(Clone, Copy)]
pub struct Stop(BrakeMode);
impl Stop {
    pub const fn brake() -> Self {
        Self(BrakeMode::Brake)
    }
    pub const fn hold() -> Self {
        Self(BrakeMode::Hold)
    }
    pub const fn coast() -> Self {
        Self(BrakeMode::Coast)
    }
}
impl Mirrorable for Stop {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl MotionOps for Stop {}
impl<D: MotionDrive> Motion<D> for Stop {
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
        ctx.end_brake_mode = self.0;
        ctx.brake(self.0)
    }
}
