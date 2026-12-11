//! Bounded low-level contact moves. Explicitly bypass geometric avoidance.
use std::time::{Duration, Instant};

use ozton_drivetrain::{ChassisCommand, MotionExecution};
use ozton_math::uom::si::f64::Length;

use crate::PoseMotionError;

/// Mean wheel travel, not a measurement of field-relative displacement.
pub fn forward_wheel_travel<D>(drive: &mut D) -> Result<Length, PoseMotionError<D::Error>>
where
    D: MotionExecution + ozton_drivetrain::model::DriveEncoders,
{
    let [Some(left), Some(right)] = drive.tracking_positions() else {
        return Err(PoseMotionError::InvalidFeedback);
    };
    let travel = (left + right) / 2.0;
    if travel.value.is_finite() {
        Ok(travel)
    } else {
        Err(PoseMotionError::InvalidFeedback)
    }
}

struct StopGuard<'a, D: MotionExecution> {
    drive: &'a mut D,
    active: bool,
}

impl<D: MotionExecution> Drop for StopGuard<'_, D> {
    fn drop(&mut self) {
        if self.active {
            let _ = self.drive.emergency_brake();
        }
    }
}

/// Run an explicit contact command until the caller's measured condition,
/// cancellation, or deadline. Always brake on completion or interruption.
pub async fn drive_until<D: MotionExecution>(
    drive: &mut D,
    command: ChassisCommand,
    period: Duration,
    timeout: Duration,
    mut reached: impl FnMut(&mut D) -> Result<bool, PoseMotionError<D::Error>>,
) -> Result<(), PoseMotionError<D::Error>> {
    if period.is_zero() || timeout.is_zero() {
        return Err(PoseMotionError::Configuration);
    }
    let mut guard = StopGuard {
        drive,
        active: true,
    };
    let deadline = Instant::now() + timeout;
    let started = Instant::now();
    let mut previous = started;
    let result = loop {
        if !guard.drive.motion_active() {
            break Err(PoseMotionError::Cancelled);
        }
        let now = Instant::now();
        guard.drive.log_step(now - started, now - previous);
        previous = now;
        match reached(guard.drive) {
            Ok(true) => break Ok(()),
            Err(error) => break Err(error),
            Ok(false) => {}
        }
        if now >= deadline {
            break Err(PoseMotionError::StageTimeout);
        }
        if let Err(error) = guard.drive.apply_motion_command(command) {
            break Err(PoseMotionError::Drive(error));
        }
        guard.drive.wait_until((now + period).min(deadline)).await;
    };
    let stop = guard.drive.emergency_brake();
    guard.active = stop.is_err();
    match (result, stop) {
        (Ok(()), Ok(())) => Ok(()),
        (Err(error), Ok(())) => Err(error),
        (Ok(()), Err(error)) => Err(PoseMotionError::StopFailed(error)),
        (Err(cause), Err(stop)) => Err(PoseMotionError::StopFailedAfter {
            cause: Box::new(cause),
            stop,
        }),
    }
}
