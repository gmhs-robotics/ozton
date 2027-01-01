//! Bounded contact-seeking motion independent of game-specific geometry.
use std::time::Duration;

use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking};
use ozton_game::FieldTransform;
use ozton_localization::LocalizationEstimate;

use crate::{
    Decision, Demand, Handoff, Mirrorable, Motion, MotionContext, MotionController, MotionError,
    MotionOps, Tick,
};

#[derive(Clone, Copy, Debug)]
pub struct Contact {
    effort: f64,
    timeout: Duration,
    dwell: Duration,
}
impl Contact {
    pub const fn new() -> Self {
        Self {
            effort: 0.32,
            timeout: Duration::from_secs(2),
            dwell: Duration::from_millis(60),
        }
    }
    pub const fn with_effort(mut self, effort: f64) -> Self {
        self.effort = effort;
        self
    }
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }
    pub const fn with_dwell(mut self, dwell: Duration) -> Self {
        self.dwell = dwell;
        self
    }
}
impl Default for Contact {
    fn default() -> Self {
        Self::new()
    }
}
impl MotionOps for Contact {}
impl Mirrorable for Contact {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}
impl<M, T, L> Motion<Drivetrain<M, T, L>> for Contact
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: LocalizationEstimate,
{
    type Error = MotionError<M::Error>;
    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn preflight(
        &mut self,
        _drive: &Drivetrain<M, T, L>,
        _period: Option<Duration>,
        _offset: ozton_math::geometry::DVec2,
    ) -> Result<(), Self::Error> {
        if !self.effort.is_finite()
            || self.effort <= 0.
            || self.effort > 1.
            || self.timeout.is_zero()
            || self.dwell.is_zero()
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
        self.preflight(ctx.drive, ctx.period_override, ctx.offset)?;
        ctx.run_controller(SeekContact {
            settings: self,
            feedback: Default::default(),
            peak: 0.,
            stopped_since: None,
        })
        .await?;
        ctx.brake(BrakeMode::Brake)
    }
}
struct SeekContact {
    settings: Contact,
    feedback: crate::motion::Freshness,
    peak: f64,
    stopped_since: Option<Duration>,
}
impl<M, T, L> MotionController<Drivetrain<M, T, L>> for SeekContact
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: LocalizationEstimate,
{
    fn update(
        &mut self,
        d: &Drivetrain<M, T, L>,
        tick: Tick<'_, '_>,
    ) -> Result<Decision, MotionError<M::Error>> {
        if tick.elapsed >= self.settings.timeout {
            return Err(MotionError::StageTimeout);
        }
        let Some(fb) = self.feedback.read(&d.localization, tick.elapsed)? else {
            return Ok(Decision::AwaitFeedback);
        };
        let velocity = fb.forward_velocity.value;
        if !velocity.is_finite() {
            return Err(MotionError::InvalidFeedback);
        }
        self.peak = self.peak.max(velocity);
        // Sustained resistance after a measured approach, independent of field pose.
        let threshold = (self.peak * 0.5).clamp(0.05, 0.28);
        if self.peak >= 0.05 && velocity.abs() <= threshold {
            let since = self.stopped_since.get_or_insert(fb.time);
            if fb.time.saturating_sub(*since) >= self.settings.dwell {
                return Ok(Decision::Complete);
            }
        } else {
            self.stopped_since = None;
        }
        if self.peak < 0.05 && tick.elapsed >= Duration::from_millis(400) {
            return Err(MotionError::NoProgress);
        }
        Ok(Decision::Drive(Demand::forward(self.settings.effort)))
    }
}
