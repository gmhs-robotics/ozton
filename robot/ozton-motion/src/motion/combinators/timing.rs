use super::*;

pub struct WithPeriod<M> {
    pub(in crate::motion) inner: M,
    pub(in crate::motion) period: Duration,
}

impl<D: MotionDrive, M: Motion<D>> Motion<D> for WithPeriod<M> {
    type Error = M::Error;

    fn preflight(
        &mut self,
        drive: &D,
        _period: Option<Duration>,
        offset: DVec2,
    ) -> Result<(), Self::Error> {
        self.inner.preflight(drive, Some(self.period), offset)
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
        let prev = ctx.period;
        let prior = ctx.period_override.replace(self.period);
        ctx.period = self.period;
        let res = self.inner.execute(ctx).await;
        ctx.period = prev;
        ctx.period_override = prior;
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
    pub(in crate::motion) inner: M,
    pub(in crate::motion) timeout: Duration,
}

impl<D: MotionDrive, M: Motion<D>> Motion<D> for WithTimeout<M> {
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
pub struct Within<M> {
    pub(in crate::motion) inner: M,
    pub(in crate::motion) timeout: Duration,
}

impl<D: MotionDrive, M: Motion<D, Error = MotionError<D::Fault>>> Motion<D> for Within<M> {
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
        let prev = ctx.deadline;
        let end = std::time::Instant::now()
            .checked_add(self.timeout)
            .ok_or(MotionError::Configuration)?;
        ctx.deadline = Some(prev.map_or(end, |outer| outer.min(end)));
        let res = self.inner.execute(ctx).await;
        ctx.deadline = prev;
        res
    }
}

impl<M: Mirrorable> Mirrorable for Within<M> {
    fn mirrored(self, transform: FieldTransform) -> Self {
        Self {
            inner: self.inner.mirrored(transform),
            timeout: self.timeout,
        }
    }
}
