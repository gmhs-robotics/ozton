//! Open-loop distance-monitored strokes that chain seamlessly with zero dead stops.
use std::time::{Duration, Instant};

use ozton_drivetrain::{BrakeMode, ChassisCommand, Drive, Drivetrain, HasBraking};
use ozton_field::FieldTransform;
use ozton_localization::LocalizationEstimate;
use ozton_math::uom::si::f64::Length;
use ozton_tracking::ProvidesDriveEncoders;

use crate::{
    Handoff, Mirrorable, Motion, MotionContext, MotionDrive, MotionError, MotionStep, StepStatus,
};

/// Bounded open-loop effort drive until measured forward travel reaches `distance`.
/// Uses `Handoff::Continuous` so consecutive toggle strokes fuse seamlessly.
#[derive(Clone, Copy, Debug)]
pub struct Stroke {
    effort: f64,
    distance: Length,
    start_travel: Option<f64>,
}

impl Stroke {
    pub const fn effort(effort: f64, distance: Length) -> Self {
        Self {
            effort,
            distance,
            start_travel: None,
        }
    }

    /// Standard forward-then-reverse toggle stroke pair at safe 32% forward / 45% reverse effort.
    pub const fn forward_back(advance: Length, reverse: Length) -> StrokePair {
        StrokePair::new(advance, reverse)
    }
}

impl Mirrorable for Stroke {
    fn mirrored(self, _: FieldTransform) -> Self {
        self
    }
}

fn travel_m<M, T: ProvidesDriveEncoders, L: LocalizationEstimate>(
    drive: &Drivetrain<M, T, L>,
) -> Option<f64> {
    if let Some(fb) = drive.localization.feedback().ok().flatten()
        && fb.forward_travel.value.is_finite()
    {
        return Some(fb.forward_travel.value);
    }
    let [Some(l), Some(r)] = drive.tracking.read_drive_positions() else {
        return None;
    };
    let avg = (l.value + r.value) * 0.5;
    avg.is_finite().then_some(avg)
}

impl<M: Drive + HasBraking, T: ProvidesDriveEncoders, L: LocalizationEstimate>
    MotionStep<Drivetrain<M, T, L>> for Stroke
{
    type Error = MotionError<M::Error>;

    fn reset(&mut self) {
        self.start_travel = None;
    }

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }

    fn step(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        _: Duration,
    ) -> Result<StepStatus, Self::Error> {
        if !self.effort.is_finite() || !self.distance.value.is_finite() {
            return Err(MotionError::Configuration);
        }
        let now = travel_m(drive).ok_or(MotionError::InvalidFeedback)?;
        let start = *self.start_travel.get_or_insert(now);
        let delta = now - start;
        let done = if self.distance.value >= 0.0 {
            delta >= self.distance.value
        } else {
            delta <= self.distance.value
        };
        if done {
            return Ok(StepStatus::Done);
        }
        drive
            .model
            .apply_command(ChassisCommand::effort(0.0, self.effort, 0.0))?;
        Ok(StepStatus::Running)
    }
}

impl crate::MotionOps for Stroke {}

impl<M: Drive + HasBraking, T: ProvidesDriveEncoders, L: LocalizationEstimate>
    Motion<Drivetrain<M, T, L>> for Stroke
where
    Drivetrain<M, T, L>: MotionDrive<Fault = M::Error>,
{
    type Error = MotionError<M::Error>;

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }

    async fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.last_wheels = None;
        ctx.run_step(self).await
    }
}

/** A press/release cycle. Both endpoints refer to the same measured baseline. */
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
    async fn execute<'c, 'a>(
        self,
        ctx: &'a mut MotionContext<'c, Drivetrain<M, T, L>>,
    ) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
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
        ctx.reset_stage();
        const MAX_FEEDBACK_GAP: Duration = Duration::from_millis(80);
        ctx.last_wheels = None;
        let wait_baseline = Instant::now();
        let (baseline, mut last_time) = loop {
            ctx.check_hooks()?;
            if let Some(fb) = ctx.drive.localization.feedback()? {
                if !fb.forward_travel.value.is_finite() {
                    return Err(MotionError::InvalidFeedback);
                }
                break (fb.forward_travel.value, Some(fb.time));
            }
            if wait_baseline.elapsed() >= MAX_FEEDBACK_GAP {
                return Err(MotionError::ControlGap);
            }
            ctx.wait_tick().await;
        };
        let mut last_fresh = Instant::now();
        for (target, effort) in [
            (baseline + self.advance.value, self.forward_effort),
            (
                baseline + self.advance.value - self.reverse.value,
                -self.reverse_effort,
            ),
        ] {
            let started = Instant::now();
            loop {
                ctx.check_hooks()?;
                if started.elapsed() >= self.timeout {
                    return Err(MotionError::StageTimeout);
                }
                let Some(fb) = ctx.drive.localization.feedback()? else {
                    if last_fresh.elapsed() >= MAX_FEEDBACK_GAP {
                        return Err(MotionError::ControlGap);
                    }
                    ctx.wait_tick().await;
                    continue;
                };
                if !fb.forward_travel.value.is_finite() {
                    return Err(MotionError::InvalidFeedback);
                }
                if last_time.is_some_and(|t| fb.time <= t) {
                    if last_fresh.elapsed() >= MAX_FEEDBACK_GAP {
                        return Err(MotionError::ControlGap);
                    }
                } else {
                    last_time = Some(fb.time);
                    last_fresh = Instant::now();
                    let travel = fb.forward_travel.value;
                    if (effort > 0.0 && travel >= target) || (effort < 0.0 && travel <= target) {
                        break;
                    }
                }
                ctx.drive
                    .model
                    .apply_command(ChassisCommand::effort(0.0, effort, 0.0))?;
                ctx.wait_tick().await;
            }
            ctx.drive
                .brake_drive(BrakeMode::Brake)
                .map_err(MotionError::StopFailed)?;
        }
        ctx.drive
            .brake_drive(BrakeMode::Coast)
            .map_err(MotionError::StopFailed)?;
        let started = Instant::now();
        while started.elapsed() < self.settle {
            ctx.check_hooks()?;
            ctx.wait_tick().await;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use ozton_math::qty;

    use super::*;

    #[test]
    fn toggle_cycles_preserve_surveyed_wall_gap() {
        let first = Stroke::forward_back(qty!(3 in), qty!(5 in));
        let second = Stroke::forward_back(qty!(6 in), qty!(6 in));
        let final_gap = qty!(3 in) + first.displacement() + second.displacement();
        assert!((final_gap - qty!(1 in)).value.abs() < 1e-9);
    }
}
