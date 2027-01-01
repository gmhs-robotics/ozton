//! Controller-independent limits and corrections, scoped by the motion tree.
use ozton_math::geometry::DVec2;

use super::*;

/// Fractions of available output. Positive turn steers right, as on the sticks.
#[derive(Clone, Copy, Debug, Default)]
pub struct Demand {
    pub translation: DVec2,
    pub turn: f64,
    /// False when yaw is controlled by an autonomous target or trajectory.
    pub manual: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub scale: f64,
    pub normalize: bool,
}
impl Default for Limits {
    fn default() -> Self {
        Self {
            scale: 1.,
            normalize: false,
        }
    }
}

/// Limits are sampled once before calculation. Corrections precede final saturation.
pub trait MotionAssist<D> {
    fn constrain(&mut self, _drive: &D, _limits: &mut Limits) {}
    fn adjust(&mut self, _drive: &D, _request: &mut Demand, _dt: Duration) {}
    fn reset(&mut self) {}
}

/// A reusable, allocation-free group in declaration order.
#[derive(Clone, Copy, Default)]
pub struct AssistSet<A = ()>(A);
impl AssistSet {
    pub const fn new() -> Self {
        Self(())
    }
}
impl<A> AssistSet<A> {
    pub const fn with<B>(self, next: B) -> AssistSet<(Self, B)> {
        AssistSet((self, next))
    }
}
impl<D> MotionAssist<D> for AssistSet {}
impl<D, A, B> MotionAssist<D> for AssistSet<(A, B)>
where
    A: MotionAssist<D>,
    B: MotionAssist<D>,
{
    fn constrain(&mut self, d: &D, l: &mut Limits) {
        let (a, b) = &mut self.0;
        a.constrain(d, l);
        b.constrain(d, l);
    }
    fn adjust(&mut self, d: &D, r: &mut Demand, t: Duration) {
        let (a, b) = &mut self.0;
        a.adjust(d, r, t);
        b.adjust(d, r, t);
    }
    fn reset(&mut self) {
        let (a, b) = &mut self.0;
        a.reset();
        b.reset();
    }
}

pub struct Assisted<M, A>(pub(super) M, pub(super) A);
impl<M, A> MotionOps for Assisted<M, A> {}
impl<M: Mirrorable, A> Mirrorable for Assisted<M, A> {
    fn mirrored(self, t: FieldTransform) -> Self {
        Self(self.0.mirrored(t), self.1)
    }
}
impl<D: MotionDrive, M: Motion<D>, A: MotionAssist<D>> Motion<D> for Assisted<M, A> {
    type Error = M::Error;
    fn preflight(
        &mut self,
        drive: &D,
        period: Option<Duration>,
        offset: DVec2,
    ) -> Result<(), Self::Error> {
        self.0.preflight(drive, period, offset)
    }

    fn entry_handoff(&self) -> Handoff {
        self.0.entry_handoff()
    }
    fn handoff(&self) -> Handoff {
        self.0.handoff()
    }
    fn entry_direction(&self) -> Option<crate::TravelDirection> {
        self.0.entry_direction()
    }
    fn exit_direction(&self) -> Option<crate::TravelDirection> {
        self.0.exit_direction()
    }
    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.assists.push(Box::new(self.1));
        let result = self.0.execute(ctx).await;
        ctx.assists.pop();
        result
    }
}

impl<D: MotionDrive> MotionContext<'_, D> {
    pub(crate) fn limits(&mut self) -> Result<Limits, MotionError<D::Fault>> {
        let mut limits = Limits::default();
        for assist in self.assists.iter_mut().rev() {
            assist.constrain(self.drive, &mut limits);
        }
        if !(0.0..=1.0).contains(&limits.scale) {
            return Err(MotionError::Configuration);
        }
        Ok(limits)
    }

    pub(crate) fn adjusted(
        &mut self,
        mut request: Demand,
        dt: Duration,
    ) -> Result<Demand, MotionError<D::Fault>> {
        for assist in self.assists.iter_mut().rev() {
            assist.adjust(self.drive, &mut request, dt);
        }
        if !request.translation.is_finite() || !request.turn.is_finite() {
            return Err(MotionError::InvalidFeedback);
        }
        Ok(request)
    }

    /// Convert differential speeds to normalized demand before applying corrections.
    /// Final limits and slew are applied in physical units by DifferentialFeedback.
    pub(crate) fn correct_wheels(
        &mut self,
        w: [f64; 2],
        max: f64,
        dt: Duration,
    ) -> Result<[f64; 2], MotionError<D::Fault>> {
        if self.assists.is_empty() {
            return Ok(w);
        }
        let mut request = Demand::default();
        request.translation.y = (w[0] + w[1]) / (2. * max);
        request.turn = (w[0] - w[1]) / (2. * max);
        let adjusted = self.adjusted(request, dt)?;
        if adjusted.translation.x != 0.0 {
            return Err(MotionError::Configuration);
        }
        Ok([
            (adjusted.translation.y + adjusted.turn) * max,
            (adjusted.translation.y - adjusted.turn) * max,
        ])
    }
}
