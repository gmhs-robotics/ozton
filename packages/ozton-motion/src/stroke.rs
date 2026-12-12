//! Open-loop distance-monitored strokes that chain seamlessly with zero dead stops.
use std::time::Duration;

use ozton_drivetrain::{ChassisCommand, Drive, Drivetrain, HasBraking};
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
    pub fn forward_back(advance: Length, reverse: Length) -> crate::motion::Chain<Self, Self> {
        crate::motion::Chain::new(Self::effort(0.324, advance), Self::effort(-0.45, -reverse))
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
        ctx.run_step(self).await
    }
}
