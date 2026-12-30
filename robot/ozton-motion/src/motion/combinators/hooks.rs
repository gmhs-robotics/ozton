use super::*;

pub struct OnStart<M, F> {
    pub(in crate::motion) inner: M,
    pub(in crate::motion) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for OnStart<M, F> {
    type Error = M::Error;

    fn preflight(&mut self, drive: &D, period: Option<Duration>) -> Result<(), Self::Error> {
        self.inner.preflight(drive, period)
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

    fn preflight(&mut self, drive: &D, period: Option<Duration>) -> Result<(), Self::Error> {
        self.inner.preflight(drive, period)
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
