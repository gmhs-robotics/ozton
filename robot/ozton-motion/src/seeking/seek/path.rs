use super::*;

pub(super) async fn run_path<M: DifferentialModel, T, L: LocalizationEstimate>(
    ctx: &mut MotionContext<'_, Drivetrain<M, T, L>>,
    path: &Path,
    transform: FieldTransform,
    engine: Engine,
    raw_options: DriveOptions,
    timeout: Duration,
    handoff: Handoff,
) -> Result<(), MotionError<M::Error>> {
    ctx.reset_stage();
    let reverse = engine.travel == Some(TravelDirection::Backward);
    let (config, options) = engine
        .config
        .constrained_for_path(raw_options, path.limits());
    let mut follower = ProfiledFollower::new(path, config.path.lookahead.nominal())
        .with_config(config.path)
        .and_then(|f| f.prepare(config.timing.period, reverse))
        .ok_or(MotionError::Configuration)?;

    let mut slew = DifferentialFeedback::new(config.tuning).with_config(config);
    let mut seed_slew = true;

    let mut last_time = ctx.drive.localization.feedback()?.map(|f| f.time);
    let end = path.end();
    let mut target_pose = transform.pose(end.pose);
    if reverse {
        target_pose.heading = wrap_heading(target_pose.heading + qty!(180 deg));
    }
    let planned_duration = follower.planned_duration();
    let mut terminal = false;
    let mut warnings = MotionWarnings::default();
    let mut best_remaining = end.distance;
    let mut no_progress = Duration::ZERO;

    #[cfg(feature = "logging")]
    let path_id = {
        use std::sync::atomic::{AtomicU32, Ordering};
        static NEXT_PATH: AtomicU32 = AtomicU32::new(1);
        u64::from(NEXT_PATH.fetch_add(1, Ordering::Relaxed))
    };
    #[cfg(not(feature = "logging"))]
    let path_id = 0u64;
    let _ = (path_id, planned_duration);

    log_event!(Info, "motion", "Path follower started");
    log_row!(
        Debug,
        "PATH_PLAN",
        "path_id={path_id},duration_s={:.5},length_m={:.5},reverse={reverse},x_m={:.5},y_m={:.5},heading_rad={:.5},samples={},lookahead_m={:.5},guidance={:?}",
        planned_duration,
        end.distance,
        target_pose.position.x,
        target_pose.position.y,
        target_pose.heading.value,
        path.samples().len(),
        config.path.lookahead.nominal().value,
        config.path.guidance
    );
    log_row!(
        Info,
        "MOTION_GUIDANCE",
        "index=0,guidance={:?},reverse={reverse},progress_m=0.00000",
        config.path.guidance
    );
    #[cfg(feature = "logging")]
    if ozton_diagnostics::serial::recording_enabled() {
        let samples = path.samples();
        let stride = samples.len().div_ceil(128).max(1);
        for (index, sample) in samples.iter().enumerate() {
            if index % stride != 0 && index + 1 != samples.len() {
                continue;
            }
            let world_pose = transform.pose(sample.pose);
            let curvature = if transform.flips_chirality() {
                -sample.curvature
            } else {
                sample.curvature
            };
            log_fields!(
                Debug,
                "PATH_SAMPLE",
                [
                    ("path_id", Value::Unsigned(path_id)),
                    ("sample_index", Value::Unsigned(index as u64)),
                    ("x_m", Value::measurement(world_pose.position.x)),
                    ("y_m", Value::measurement(world_pose.position.y)),
                    ("heading_rad", Value::measurement(world_pose.heading.value)),
                    ("progress_m", Value::measurement(sample.distance)),
                    ("speed_mps", Value::measurement(sample.speed)),
                    ("speed_cap_mps", Value::measurement(sample.speed_cap)),
                    ("curvature_inv_m", Value::measurement(curvature)),
                    ("planned_time_s", Value::measurement(sample.time)),
                ]
            );
        }
    }

    let started = Instant::now();
    let execution: Result<(), MotionError<M::Error>> = loop {
        let (feedback, dt) = match next_fresh_feedback(
            ctx,
            &mut last_time,
            timeout,
            config.timing.maximum_gap,
        )
        .await
        {
            Ok(sample) => sample,
            Err(error) => break Err(error),
        };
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
        warnings.cross_track(
            obs.cross_track,
            config.path.maximum_cross_track_error.value,
            config.path.cross_track_clear_fraction,
        );
        let remaining = (end.distance - obs.distance).max(0.0);
        let distance_to_end = feedback.pose.position.distance(target_pose.position);
        let heading_error = wrap_heading(target_pose.heading - feedback.pose.heading)
            .value
            .abs();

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

        let continuous_done = handoff == Handoff::Continuous
            && remaining <= options.position_tolerance.value
            && distance_to_end <= options.position_tolerance.value
            && heading_error <= options.heading_tolerance.value;

        let is_pure_pursuit = matches!(config.path.guidance, crate::PathGuidance::PurePursuit);
        let handoff_distance = if is_pure_pursuit {
            (config.path.lookahead.nominal().value * 0.5).max(options.position_tolerance.value)
        } else {
            options.position_tolerance.value
        };
        let end_distance_cap = if is_pure_pursuit {
            config.path.lookahead.nominal().value
        } else {
            (options.position_tolerance.value * 2.0).max(0.04)
        };

        // Progress alone is not an arrival certificate. Preserve a rolling
        // handoff only after reaching the actual endpoint pose.
        if !continuous_done
            && !terminal
            && (remaining <= 1e-6
                || follower.trajectory_finished()
                || (remaining <= handoff_distance && distance_to_end <= end_distance_cap))
        {
            terminal = true;
            log_event!(Info, "motion", "Trajectory: terminal pose feedback");
        }

        if terminal {
            break run_target(
                ctx,
                DifferentialTarget::DriveToPose {
                    target: target_pose,
                    reverse,
                    maximum_speed: options.maximum_wheel_speed,
                },
                config,
                options,
                timeout.saturating_sub(ctx.stage_elapsed()),
                handoff,
                None,
            )
            .await;
        }

        let mut requested = follower.command(path_pose, reverse, dt);
        if transform.flips_chirality() {
            requested.swap(0, 1);
        }
        let (wheels, _) = slew.limit_step(requested, false, dt, options);

        log_fields!(
            Trace,
            "PATH_TICK",
            [
                ("path_id", Value::Unsigned(path_id)),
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
            break Ok(());
        }

        if let Err(err) = ctx.drive.model.apply_command(ChassisCommand::Velocity {
            lateral: qty!(0 m/s),
            forward: qty!(((wheels[0] + wheels[1]) * 0.5) m/s),
            yaw: qty!(((wheels[1] - wheels[0]) / options.track_width.value) rad/s),
        }) {
            break Err(err.into());
        }
        ctx.last_wheels = Some(wheels);
    };

    if let Err(error) = &execution {
        let _ = error;
        log_row!(
            Info,
            "PATH_END",
            "path_id={path_id},state=failed,reason={}",
            error.reason()
        );
    }
    execution?;
    log_row!(Info, "PATH_END", "path_id={path_id},state=complete");
    let elapsed = started.elapsed();
    if let Some(pose) = ctx.drive.localization.pose() {
        let error = pose.position.distance(target_pose.position);
        let heading_error = wrap_heading(target_pose.heading - pose.heading).value.abs();
        let passed = error <= options.position_tolerance.value;
        let _ = (elapsed, error, heading_error, passed);
        log_row!(
            Info,
            "PATH_RESULT",
            "path_id={path_id},elapsed_us={},target_x_m={:.6},target_y_m={:.6},target_heading_rad={:.6},actual_x_m={:.6},actual_y_m={:.6},actual_heading_rad={:.6},error_m={error:.6},heading_error_rad={heading_error:.6},passed={passed}",
            elapsed.as_micros(),
            target_pose.position.x,
            target_pose.position.y,
            target_pose.heading.value,
            pose.position.x,
            pose.position.y,
            pose.heading.value
        );
    }
    if planned_duration > 0.0 {
        log_row!(
            Info,
            "PATH_TIMING",
            "path_id={path_id},planned_s={:.5},actual_s={:.5},ratio={:.5}",
            planned_duration,
            elapsed.as_secs_f64(),
            elapsed.as_secs_f64() / planned_duration
        );
    }
    Ok(())
}

const fn invert_transform(t: FieldTransform) -> FieldTransform {
    // All supported transforms (`Identity`, `Rotate180`, reflections) are involutions!
    t
}
