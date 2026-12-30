use super::*;

fn valid_feedback(feedback: Feedback) -> bool {
    feedback.pose.is_finite()
        && [
            feedback.forward_travel.value,
            feedback.forward_velocity.value,
            feedback.lateral_velocity.value,
            feedback.angular_velocity.value,
        ]
        .into_iter()
        .all(f64::is_finite)
}

/// One schedule for target and path feedback. The controller is synchronous,
/// consumes each timestamp once, and can finish or request another sample.
pub(super) async fn run_feedback<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    timeout: Duration,
    maximum_gap: Duration,
    mut update: impl FnMut(
        &mut MotionContext<'_, Drivetrain<M, T, L>>,
        Feedback,
        Duration,
        f64,
    ) -> Result<bool, MotionError<M::Error>>,
) -> Result<(), MotionError<M::Error>> {
    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let mut received = Duration::ZERO;
    ctx.ticks(true, |ctx, tick| {
        if tick.elapsed >= timeout {
            return Err(MotionError::StageTimeout);
        }
        if !ctx.drive.localization.pose_trusted() {
            return Err(MotionError::Unlocalized);
        }
        if tick.elapsed.saturating_sub(received) > maximum_gap {
            return Err(MotionError::ControlGap);
        }
        let Some(fb) = ctx.drive.localization.feedback()? else {
            return Ok(false);
        };
        if !valid_feedback(fb) {
            return Err(MotionError::InvalidFeedback);
        }
        if last_time.is_some_and(|last| fb.time <= last) {
            return Ok(false);
        }
        let dt = last_time
            .map_or(tick.dt, |t| fb.time.saturating_sub(t))
            .max(Duration::from_millis(1));
        if dt > maximum_gap {
            return Err(MotionError::ControlGap);
        }
        last_time = Some(fb.time);
        received = tick.elapsed;
        let scale = ctx.limits()?.scale;
        if scale == 0.0 {
            ctx.brake(BrakeMode::Brake)?;
            return Ok(false);
        }
        update(ctx, fb, dt, scale)
    })
    .await
}
