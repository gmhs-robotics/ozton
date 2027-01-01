use super::*;

pub struct AtTime<M, F> {
    pub(in crate::motion) inner: M,
    pub(in crate::motion) delay: Duration,
    pub(in crate::motion) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for AtTime<M, F> {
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
    pub(in crate::motion) inner: M,
    pub(in crate::motion) distance: Length,
    pub(in crate::motion) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, F: FnOnce()> Motion<D> for AtDistance<M, F> {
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
    pub(in crate::motion) inner: M,
    pub(in crate::motion) predicate: P,
    pub(in crate::motion) callback: F,
}

impl<D: MotionDrive, M: Motion<D>, P: FnMut(&D) -> bool, F: FnOnce()> Motion<D> for When<M, P, F> {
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
