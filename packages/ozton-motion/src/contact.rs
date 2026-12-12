//! Bounded contact-seeking motion independent of game-specific geometry.
use std::time::{Duration, Instant};

use ozton_drivetrain::{BrakeMode, ChassisCommand, Drive, Drivetrain, HasBraking};
use ozton_field::FieldTransform;
use ozton_localization::LocalizationEstimate;

use crate::{Handoff, Mirrorable, Motion, MotionContext, MotionDrive, MotionError, MotionOps};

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
    async fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        if !self.effort.is_finite()
            || self.effort <= 0.0
            || self.effort > 1.0
            || self.timeout.is_zero()
            || self.dwell.is_zero()
        {
            return Err(MotionError::Configuration);
        }
        ctx.reset_stage();
        ctx.last_wheels = None;
        let started = Instant::now();
        let mut last_fresh = Instant::now();
        let mut last_time = None;
        let mut peak: f64 = 0.0;
        let mut stopped_since = None;
        loop {
            ctx.check_hooks()?;
            if started.elapsed() >= self.timeout {
                return Err(MotionError::StageTimeout);
            }
            let Some(fb) = ctx.drive.localization.feedback()? else {
                if last_fresh.elapsed() >= Duration::from_millis(80) {
                    return Err(MotionError::ControlGap);
                }
                ctx.wait_tick().await;
                continue;
            };
            if last_time.is_some_and(|t| fb.time <= t) {
                if last_fresh.elapsed() >= Duration::from_millis(80) {
                    return Err(MotionError::ControlGap);
                }
            } else {
                last_time = Some(fb.time);
                last_fresh = Instant::now();
                let velocity = fb.forward_velocity.value;
                if !velocity.is_finite() {
                    return Err(MotionError::InvalidFeedback);
                }
                peak = peak.max(velocity);
                // Detect sustained resistance from the fall in forward speed,
                // independently of the estimated field position.
                let threshold = (peak * 0.5).clamp(0.05, 0.10);
                if peak >= 0.05 && velocity.abs() <= threshold {
                    let since = stopped_since.get_or_insert(fb.time);
                    if fb.time.saturating_sub(*since) >= self.dwell {
                        ctx.drive
                            .brake_drive(BrakeMode::Brake)
                            .map_err(MotionError::StopFailed)?;
                        return Ok(());
                    }
                } else {
                    stopped_since = None;
                }
                if peak < 0.05 && started.elapsed() >= Duration::from_millis(400) {
                    return Err(MotionError::NoProgress);
                }
            }
            ctx.drive
                .model
                .apply_command(ChassisCommand::effort(0.0, self.effort, 0.0))?;
            ctx.wait_tick().await;
        }
    }
}
