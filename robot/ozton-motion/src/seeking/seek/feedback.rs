use super::*;

pub(super) async fn next_fresh_feedback<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    last_time: &mut Option<Duration>,
    timeout: Duration,
    max_gap: Duration,
) -> Result<(Feedback, Duration), MotionError<M::Error>> {
    let waiting_since = std::time::Instant::now();
    loop {
        ctx.check_hooks()?;
        if ctx.stage_elapsed() >= timeout {
            return Err(MotionError::StageTimeout);
        }
        let dt = ctx.wait_tick().await;
        ctx.check_hooks()?;
        if !ctx.drive.localization.pose_trusted() {
            return Err(MotionError::Unlocalized);
        }
        let Some(fb) = ctx.drive.localization.feedback()? else {
            if waiting_since.elapsed() >= max_gap {
                return Err(MotionError::ControlGap);
            }
            continue;
        };
        if !valid_feedback(fb) {
            return Err(MotionError::InvalidFeedback);
        }
        if last_time.is_some_and(|t| fb.time <= t) {
            if waiting_since.elapsed() >= max_gap {
                return Err(MotionError::ControlGap);
            }
            continue;
        }
        let sample_dt = last_time
            .map_or(dt, |t| fb.time.saturating_sub(t))
            .max(Duration::from_millis(1));
        if sample_dt > max_gap {
            return Err(MotionError::ControlGap);
        }
        *last_time = Some(fb.time);
        return Ok((fb, sample_dt));
    }
}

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
