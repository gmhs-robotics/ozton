use super::*;

pub(super) async fn run_path<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    mut follower: ProfiledFollower<'_>,
    transform: FieldTransform,
    engine: Engine,
    raw_options: DriveOptions,
    timeout: Duration,
    handoff: Handoff,
) -> Result<(), MotionError<M::Error>> {
    ctx.reset_stage();
    let path = follower.path();
    let reverse = engine.travel == Some(TravelDirection::Backward);
    let (config, options) = engine
        .config
        .constrained_for_path(raw_options, path.limits());

    let mut slew = DifferentialFeedback::new(config.tuning).with_config(config);
    let mut seed_slew = true;
    let mut starting = true;

    let end = path.end();
    let mut target_pose = transform.pose(end.pose);
    if reverse {
        target_pose.heading = wrap_heading(target_pose.heading + qty!(180 deg));
    }
    let mut terminal = false;
    let mut settled = Duration::ZERO;
    #[cfg(feature = "logging")]
    let (mut warnings, mut best_remaining, mut no_progress) =
        (MotionWarnings::default(), end.distance, Duration::ZERO);

    #[cfg(feature = "logging")]
    let report =
        path_report::PathReport::begin(path, &follower, &config, transform, target_pose, reverse);

    let mut execution = run_feedback(
        ctx,
        timeout,
        config.timing.maximum_gap,
        |ctx, feedback, dt, scale| {
            let mut options = options;
            options.maximum_wheel_speed *= scale;
            if seed_slew {
                if let Some(wheels) = ctx.last_wheels {
                    slew.seed_wheels(wheels);
                } else {
                    slew.seed_velocity(feedback, options);
                }
                seed_slew = false;
            }

            // Mirror pose cleanly into the authored path frame when mirrored across alliance/side.
            let path_pose = invert_transform(transform).pose(feedback.pose);
            let obs = follower.observe(
                path_pose,
                qty!((options.maximum_wheel_speed.value * dt.as_secs_f64() * config.path.progress_window_scale) m),
            );
            let remaining = (end.distance - obs.distance).max(0.0);
            let distance_to_end = follower.arrival_error(feedback.pose, target_pose);
            let heading_error = wrap_heading(target_pose.heading - feedback.pose.heading)
                .value
                .abs();

            #[cfg(feature = "logging")]
            {
                warnings.cross_track(
                    obs.cross_track,
                    config.path.maximum_cross_track_error.value,
                    config.path.cross_track_clear_fraction,
                );
                if remaining < best_remaining - config.path.progress_distance.value {
                    best_remaining = remaining;
                    no_progress = Duration::ZERO;
                    warnings.progress_reported = false;
                } else {
                    no_progress = no_progress.saturating_add(dt);
                    if no_progress >= config.timing.progress_timeout {
                        warnings.progress();
                    }
                }
            }
            let arrived = remaining <= options.position_tolerance.value
                && distance_to_end <= options.position_tolerance.value
                && heading_error <= options.heading_tolerance.value;
            let continuous_done = handoff == Handoff::Continuous && arrived;
            if !config.path.terminal_pose_correction && handoff == Handoff::Stop {
                if arrived
                    && feedback.forward_velocity.value.abs() <= config.settling.velocity_tolerance.value
                    && feedback.angular_velocity.value.abs() <= config.settling.angular_velocity_tolerance.value
                {
                    ctx.brake(config.settling.brake_mode)?;
                    settled += dt;
                    return Ok(settled >= config.settling.settle);
                }
                settled = Duration::ZERO;
            }

            // Progress alone is not an arrival certificate. Preserve a rolling
            // handoff only after reaching the actual endpoint pose.
            if !continuous_done
                && !terminal
                && follower.needs_terminal(remaining, distance_to_end, options.position_tolerance)
            {
                terminal = true;
                log_event!(Info, "motion", "Trajectory: terminal pose feedback");
            }

            if terminal {
                return Ok(true);
            }
            // A preceding stroke can still be rolling the other way. Slew out
            // of that reversal before advancing a timed reference into its bend.
            let travel_speed = if reverse { -feedback.forward_velocity } else { feedback.forward_velocity };
            let behind_start = matches!(config.path.guidance, crate::PathGuidance::Lqr { .. })
                && path.start().pose.to_local(path_pose.position).y < -config.path.initial_position_tolerance.value;
            starting &= behind_start || travel_speed < -config.settling.velocity_tolerance;
            let reference_dt = if starting { Duration::ZERO } else { dt };
            let mut requested = follower.command(path_pose, reverse, reference_dt, scale);
            if transform.flips_chirality() {
                requested.swap(0, 1);
            }
            let demand = ctx.correct_wheels(requested, options.maximum_wheel_speed.value, dt)?;
            let (wheels, _) = slew.limit_step(demand, false, dt, options);

            #[cfg(feature = "logging")]
            log_fields!(
                Trace,
                "PATH_TICK",
                [
                    ("path_id", Value::Unsigned(report.path_id)),
                    (
                        "sample_us",
                        Value::Unsigned(feedback.time.as_micros() as u64)
                    ),
                    (
                        "sample_ms",
                        Value::Unsigned(feedback.time.as_millis() as u64)
                    ),
                    (
                        "nominal_progress_s",
                        Value::measurement(obs.nominal_progress_time)
                    ),
                    ("progress_m", Value::measurement(obs.distance)),
                    ("cross_m", Value::measurement(obs.cross_track)),
                    ("x_m", Value::measurement(feedback.pose.position.x)),
                    ("y_m", Value::measurement(feedback.pose.position.y)),
                    (
                        "heading_rad",
                        Value::measurement(feedback.pose.heading.value)
                    ),
                    ("error_m", Value::measurement(distance_to_end)),
                    ("heading_error_rad", Value::measurement(heading_error)),
                    ("left_mps", Value::measurement(wheels[0])),
                    ("right_mps", Value::measurement(wheels[1])),
                    ("complete", Value::Bool(continuous_done)),
                    ("dt_us", Value::Unsigned(dt.as_micros() as u64)),
                    ("requested_left_mps", Value::measurement(requested[0])),
                    ("requested_right_mps", Value::measurement(requested[1])),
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
                ]
            );

            if continuous_done {
                return Ok(true);
            }
            ctx.wheels(wheels, options.track_width.value, None)?;
            Ok(false)
        },
    )
    .await;
    if execution.is_ok() && terminal {
        execution = run_target(
            ctx,
            DifferentialTarget::DriveToPose {
                target: target_pose,
                reverse,
                maximum_speed: options.maximum_wheel_speed,
            },
            config,
            options.for_pose_offset(follower.arrival_reference()),
            timeout.saturating_sub(ctx.stage_elapsed()),
            handoff,
            None,
        )
        .await;
    }

    #[cfg(feature = "logging")]
    if let Err(error) = &execution {
        log_row!(
            Info,
            "PATH_END",
            "path_id={},state=failed,reason={}",
            report.path_id,
            error.reason()
        );
    }
    execution?;
    #[cfg(feature = "logging")]
    report.complete(&ctx.drive.localization, target_pose, &options, &follower);
    Ok(())
}

const fn invert_transform(t: FieldTransform) -> FieldTransform {
    // All supported transforms (`Identity`, `Rotate180`, reflections) are involutions!
    t
}
