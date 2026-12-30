use super::*;

fn target_label(target: &DifferentialTarget) -> &'static str {
    match target {
        DifferentialTarget::Turn { .. } | DifferentialTarget::TurnBy { .. } => "turn",
        DifferentialTarget::TurnToPoint { .. } => "turn_to_point",
        DifferentialTarget::Swing { .. } => "swing",
        DifferentialTarget::DriveToPoint { .. } => "drive_to_point",
        DifferentialTarget::DriveToPose { .. } => "drive_to_pose",
        DifferentialTarget::DriveDistance { .. } => "drive_distance",
        DifferentialTarget::DriveArc { .. } => "drive_arc",
    }
}

pub(super) async fn run_target<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    target: DifferentialTarget,
    config: MotionConfig,
    options: DriveOptions,
    timeout: Duration,
    handoff: Handoff,
    held: Option<usize>,
) -> Result<(), MotionError<M::Error>> {
    ctx.reset_stage();
    log_row!(
        Debug,
        "MOTION_COMMAND",
        "state=start,command={},timeout_ms={}",
        target_label(&target),
        timeout.as_millis()
    );
    #[cfg(feature = "logging")]
    if const { ozton_diagnostics::channel_enabled("MOTION_TARGET") }
        && let Some(start_pose) = ctx.drive.localization.pose()
    {
        intent::log_motion_target(target_label(&target), start_pose, &target);
    }
    let mut controller = DifferentialFeedback::new(config.tuning).with_config(config);
    controller.continuous_handoff = handoff == Handoff::Continuous;

    let mut settled = Duration::ZERO;
    let mut released_brake: Option<BrakeMode> = None;
    let mut seed_slew = true;
    #[cfg(feature = "logging")]
    let (mut progress, mut warnings, progress_threshold) = (
        StageProgress::default(),
        MotionWarnings::default(),
        target_progress_threshold(&target, config),
    );

    let result = run_feedback(
        ctx,
        timeout,
        config.timing.maximum_gap,
        |ctx, feedback, dt, scale| {
            let mut options = options;
            options.maximum_wheel_speed *= scale;
            if seed_slew {
                if let Some(wheels) = ctx.last_wheels {
                    controller.seed_wheels(wheels);
                } else {
                    controller.seed_velocity(feedback, options);
                }
                seed_slew = false;
            } else if released_brake.is_some() {
                controller.seed_velocity(feedback, options);
            }
            let (requested, ready) = controller.desired(target, feedback, dt, options);
            let demand = if held.is_none() && !ready {
                ctx.correct_wheels(requested, options.maximum_wheel_speed.value, dt)?
            } else {
                requested
            };
            let wheels = if held.is_some() {
                controller.last_wheels()
            } else {
                controller.limit_step(demand, ready, dt, options).0
            };

            #[cfg(feature = "logging")]
            {
                let objective = target_objective(
                    &target,
                    &controller,
                    feedback,
                    config.path.progress_heading_weight.value,
                );
                if progress.update(
                    objective,
                    ready,
                    dt,
                    progress_threshold,
                    config.timing.progress_timeout,
                ) {
                    warnings.progress();
                } else {
                    warnings.progress_reported = false;
                }
            }
            log_fields!(
                Trace,
                "MOTION_STEP",
                [
                    ("command", Value::Text(target_label(&target))),
                    ("x_m", Value::measurement(feedback.pose.position.x)),
                    ("y_m", Value::measurement(feedback.pose.position.y)),
                    (
                        "heading_rad",
                        Value::measurement(feedback.pose.heading.value)
                    ),
                    (
                        "forward_mps",
                        Value::measurement(feedback.forward_velocity.value)
                    ),
                    (
                        "lateral_mps",
                        Value::measurement(feedback.lateral_velocity.value)
                    ),
                    (
                        "yaw_radps",
                        Value::measurement(feedback.angular_velocity.value)
                    ),
                    ("requested_left_mps", Value::measurement(requested[0])),
                    ("requested_right_mps", Value::measurement(requested[1])),
                    ("left_mps", Value::measurement(wheels[0])),
                    ("right_mps", Value::measurement(wheels[1])),
                    ("ready", Value::Bool(ready)),
                    ("dt_us", Value::Unsigned(dt.as_micros() as u64)),
                ]
            );

            if handoff == Handoff::Continuous
                && (ready || controller.transit_reached(target, feedback, options))
            {
                return Ok(true);
            }

            if handoff == Handoff::Stop
                && released_brake.is_none()
                && let Some(rem) = controller.remaining_stopping_distance(&target, feedback)
                && config
                    .settling
                    .should_release_coast(rem, feedback.forward_velocity.value)
            {
                let mode = config
                    .settling
                    .release_brake_mode(rem, feedback.forward_velocity.value);
                released_brake = Some(mode);
                log_row!(
                    Debug,
                    "COAST_RELEASE",
                    "remaining_m={rem:.5},speed_mps={:.4}",
                    feedback.forward_velocity.value
                );
            }

            if ready {
                settled = settled.saturating_add(dt);
            } else {
                settled = Duration::ZERO;
            }

            let slow = feedback.forward_velocity.value.abs() <= options.speed_tolerance.value
                && feedback.angular_velocity.value.abs() <= options.angular_speed_tolerance.value;

            if handoff == Handoff::Stop && ready && settled >= options.settle {
                ctx.last_wheels = None;
                ctx.end_brake_mode = released_brake.unwrap_or(config.settling.brake_mode);
                ctx.brake(ctx.end_brake_mode)?;
                return Ok(true);
            }

            // A glide is not arrival. Resume feedback control if stopped outside tolerance.
            if released_brake.is_some() && slow && !ready {
                released_brake = None;
            }
            if released_brake.is_some() || (handoff == Handoff::Stop && ready) {
                ctx.brake(released_brake.unwrap_or(config.settling.brake_mode))?;
            } else {
                ctx.wheels(wheels, options.track_width.value, held)?;
            }
            Ok(false)
        },
    )
    .await;

    match &result {
        Ok(()) => log_row!(
            Debug,
            "MOTION_COMMAND",
            "state=complete,command={}",
            target_label(&target)
        ),
        Err(error) => {
            let _ = error;
            log_row!(
                Debug,
                "MOTION_COMMAND",
                "state=failed,command={},reason={}",
                target_label(&target),
                error.reason()
            );
        }
    }
    result
}
