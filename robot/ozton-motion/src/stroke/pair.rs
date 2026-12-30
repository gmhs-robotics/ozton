use super::*;

/// Both endpoints refer to the same measured baseline.
#[derive(Clone, Copy, Debug)]
pub struct StrokePair {
    advance: Length,
    reverse: Length,
    forward_effort: f64,
    reverse_effort: f64,
    timeout: Duration,
    settle: Duration,
}
impl StrokePair {
    pub const fn new(advance: Length, reverse: Length) -> Self {
        Self {
            advance,
            reverse,
            forward_effort: 0.324,
            reverse_effort: 0.45,
            timeout: Duration::from_secs(1),
            settle: Duration::from_millis(40),
        }
    }
    pub fn displacement(self) -> Length {
        self.advance - self.reverse
    }

    pub const fn with_effort(mut self, forward: f64, reverse: f64) -> Self {
        self.forward_effort = forward;
        self.reverse_effort = reverse;
        self
    }
    pub const fn with_leg_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }
    pub const fn with_settle(mut self, settle: Duration) -> Self {
        self.settle = settle;
        self
    }
}
impl crate::MotionOps for StrokePair {}
impl Mirrorable for StrokePair {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<M, T, L> Motion<Drivetrain<M, T, L>> for StrokePair
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: LocalizationEstimate,
{
    type Error = MotionError<M::Error>;
    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn preflight(
        &mut self,
        _drive: &Drivetrain<M, T, L>,
        _period: Option<Duration>,
    ) -> Result<(), Self::Error> {
        if ![
            self.advance.value,
            self.reverse.value,
            self.forward_effort,
            self.reverse_effort,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.0)
            || self.forward_effort > 1.0
            || self.reverse_effort > 1.0
            || self.timeout.is_zero()
        {
            return Err(MotionError::Configuration);
        }
        Ok(())
    }
    async fn execute<'c, 'a>(
        mut self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        self.preflight(ctx.drive, ctx.period_override)?;
        let mut baseline = None;
        for (distance, effort) in [
            (self.advance.value, self.forward_effort),
            (
                self.advance.value - self.reverse.value,
                -self.reverse_effort,
            ),
        ] {
            let read = |d: &Drivetrain<M, T, L>, state: &mut TravelState, elapsed| {
                let travel = localized(d, state, elapsed)?;
                if let Some(value) = travel {
                    state.start = Some(*baseline.get_or_insert(value));
                }
                Ok(travel)
            };
            ctx.run_controller(Leg {
                effort,
                distance,
                timeout: self.timeout,
                state: Default::default(),
                read,
            })
            .await?;
            ctx.brake(BrakeMode::Brake)?;
        }
        crate::Wait::new(self.settle).execute(ctx).await
    }
}
