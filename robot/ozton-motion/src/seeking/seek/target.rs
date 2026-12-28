use super::*;

fn target_label(target: &DifferentialTarget) -> &'static str {
    match target {
        DifferentialTarget::Turn { .. } => "turn",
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

    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let mut settled = Duration::ZERO;
    let mut released_brake: Option<BrakeMode> = None;
    let mut seed_slew = true;
    #[cfg(feature = "logging")]
    let (mut progress, mut warnings, progress_threshold) = (
        StageProgress::default(),
        MotionWarnings::default(),
        target_progress_threshold(&target, config),
    );

    let result: Result<(), MotionError<M::Error>> =
        loop {
            let (feedback, dt) =
                match next_fresh_feedback(ctx, &mut last_time, timeout, config.timing.maximum_gap)
                    .await
                {
                    Ok(sample) => sample,
                    Err(error) => break Err(error),
                };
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
            let (requested, wheels, ready) =
                controller.step_with_desired(target, feedback, dt, options);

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
                break Ok(());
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
                ctx.last_wheels = None;
                if let Err(err) = ctx.drive.brake_drive(mode).map_err(MotionError::StopFailed) {
                    break Err(err);
                }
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
                if let Err(err) = ctx
                    .drive
                    .brake_drive(ctx.end_brake_mode)
                    .map_err(MotionError::StopFailed)
                {
                    break Err(err);
                }
                break Ok(());
            }

            // A glide is not arrival. Resume feedback control if stopped outside tolerance.
            if released_brake.is_some() && slow && !ready {
                released_brake = None;
            }
            if released_brake.is_some() || (handoff == Handoff::Stop && ready) {
                ctx.last_wheels = None;
                if let Err(err) = ctx
                    .drive
                    .brake_drive(released_brake.unwrap_or(config.settling.brake_mode))
                    .map_err(MotionError::StopFailed)
                {
                    break Err(err);
                }
            } else if let Some(held_side) = held {
                let mut cmds =
                    wheels.map(|s| WheelCommand::Velocity(Velocity::new::<meter_per_second>(s)));
                cmds[held_side] = WheelCommand::Brake(BrakeMode::Hold);
                if let Err(err) = ctx.drive.model.apply_command(ChassisCommand::Wheels(cmds)) {
                    break Err(err.into());
                }
                let mut applied = wheels;
                applied[held_side] = 0.0;
                ctx.last_wheels = Some(applied);
            } else {
                if let Err(err) = ctx.drive.model.apply_command(ChassisCommand::Velocity {
                    lateral: qty!(0 m/s),
                    forward: qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
                    yaw: qty!(((wheels[1] - wheels[0]) / options.track_width.value) rad/s),
                }) {
                    break Err(err.into());
                }
                ctx.last_wheels = Some(wheels);
            }
        };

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
