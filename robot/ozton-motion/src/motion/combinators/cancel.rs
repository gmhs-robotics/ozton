use super::*;

pub struct CancelWhen<M, P> {
    pub(in crate::motion) inner: M,
    pub(in crate::motion) predicate: P,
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
