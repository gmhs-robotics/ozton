//! Bounded contact-seeking motion independent of game-specific geometry.
use std::time::{Duration, Instant};

use ozton_drivetrain::{BrakeMode, ChassisCommand, Drive, Drivetrain, HasBraking};
use ozton_field::FieldTransform;
use ozton_localization::LocalizationEstimate;
use ozton_math::{geometry::direction, qty, uom::si::f64::Length};

use crate::{Handoff, Mirrorable, Motion, MotionContext, MotionDrive, MotionError, MotionOps};

#[derive(Clone, Copy, Debug)]
pub struct Contact {
    expected: Length,
    effort: f64,
    overtravel: Length,
    window: Length,
    timeout: Duration,
    dwell: Duration,
}
impl Contact {
    pub const fn new(expected: Length) -> Self {
        Self {
            expected,
            effort: 0.32,
            overtravel: qty!(2.5 in),
            window: qty!(1.25 in),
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
    pub const fn with_window(mut self, window: Length, overtravel: Length) -> Self {
        self.window = window;
        self.overtravel = overtravel;
        self
    }
    pub const fn with_dwell(mut self, dwell: Duration) -> Self {
        self.dwell = dwell;
        self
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
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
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
        if ![
            self.expected.value,
            self.effort,
            self.window.value,
            self.overtravel.value,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.0)
            || self.effort > 1.0
            || self.timeout.is_zero()
            || self.dwell.is_zero()
        {
            return Err(MotionError::Configuration);
        }
        ctx.reset_stage();
        ctx.last_wheels = None;
        if !ctx.drive.localization.pose_trusted() {
            return Err(MotionError::Unlocalized);
        }
        let start = ctx
            .drive
            .localization
            .pose()
            .ok_or(MotionError::Unlocalized)?;
        let forward = direction(start.heading);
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
            if !ctx.drive.localization.pose_trusted() {
                return Err(MotionError::Unlocalized);
            }
            let fb = ctx
                .drive
                .localization
                .feedback()?
                .ok_or(MotionError::InvalidFeedback)?;
            if last_time.is_some_and(|t| fb.time <= t) {
                if last_fresh.elapsed() >= Duration::from_millis(80) {
                    return Err(MotionError::ControlGap);
                }
            } else {
                last_time = Some(fb.time);
                last_fresh = Instant::now();
                let progress = (fb.pose.position - start.position).dot(forward);
                let velocity = fb.forward_velocity.value;
                if !progress.is_finite() || !velocity.is_finite() {
                    return Err(MotionError::InvalidFeedback);
                }
                if progress > self.expected.value + self.overtravel.value {
                    return Err(MotionError::NoProgress);
                }
                peak = peak.max(velocity);
                let near = progress + self.window.value >= self.expected.value;
                // A fast rolling entry must not make normal forward travel
                // look like a seated contact.
                let threshold = if near {
                    (peak * 0.5).clamp(0.05, 0.10)
                } else {
                    0.05
                };
                if peak >= 0.05 && velocity.abs() <= threshold {
                    let since = stopped_since.get_or_insert(fb.time);
                    if fb.time.saturating_sub(*since) >= self.dwell {
                        if !near {
                            return Err(MotionError::NoProgress);
                        }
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
