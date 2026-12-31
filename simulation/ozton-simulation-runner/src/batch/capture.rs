use super::*;

#[allow(clippy::too_many_arguments)]
pub(super) fn analyze_rollout_capture(
    seed: u64,
    field_id: &str,
    session: &log::Session,
    truth: &[TruthSnapshot],
    score: Option<ScoreRecord>,
    completed_event: Option<String>,
    execution_s: Option<f64>,
    stop_reason: Option<String>,
    duration_s: f64,
    log_path: Option<PathBuf>,
    robot_spec: Option<&SimRobotSpec>,
) -> RolloutOutcome {
    let mut max_slip_mps = 0.0_f64;
    let mut collision_time_s = 0.0_f64;
    let mut max_step_jump_mm = 0.0_f64;
    let mut yaw_reversals = 0u32;
    let mut last_omega_sign = 0i8;

    for pair in truth.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let dt = ((b.time_us.saturating_sub(a.time_us)) as f64 * 1e-6).max(0.0);
        if b.colliding {
            collision_time_s += dt;
        }
        max_slip_mps = max_slip_mps
            .max(b.slip_left_mps.abs())
            .max(b.slip_right_mps.abs());
        if dt > 0.0 && dt < 0.1 {
            let actual_step = (b.x_m - a.x_m).hypot(b.y_m - a.y_m);
            let speed = |s: TruthSnapshot| s.vx_mps.hypot(s.vy_mps);
            let max_physical_step = (speed(a).max(speed(b)) + 0.5) * dt;
            let excess_mm = (actual_step - max_physical_step).max(0.0) * 1000.0;
            if excess_mm > max_step_jump_mm {
                max_step_jump_mm = excess_mm;
            }
        }
        if b.vy_mps > 0.25 && b.omega_radps.abs() > 0.45 {
            let sign = if b.omega_radps > 0.0 { 1 } else { -1 };
            if last_omega_sign != 0 && sign != last_omega_sign {
                yaw_reversals += 1;
            }
            last_omega_sign = sign;
        } else if b.vy_mps.abs() < 0.08 {
            last_omega_sign = 0;
        }
    }

    let truth_at = |time_s: f64| -> Option<TruthSnapshot> {
        if truth.is_empty() {
            return None;
        }
        let target_us = (time_s.max(0.0) * 1e6).round() as u64;
        let idx = truth
            .partition_point(|s| s.time_us < target_us)
            .min(truth.len() - 1);
        let mut b = truth[idx];
        if idx > 0 && target_us < b.time_us {
            let a = truth[idx - 1];
            let u = (target_us - a.time_us) as f64 / (b.time_us - a.time_us) as f64;
            b.x_m = a.x_m + (b.x_m - a.x_m) * u;
            b.y_m = a.y_m + (b.y_m - a.y_m) * u;
            // PhysicsWorld reports continuous, unwrapped yaw.
            b.heading_rad = a.heading_rad + (b.heading_rad - a.heading_rad) * u;
        }
        Some(b)
    };

    let mut max_loc_error_mm = 0.0_f64;
    let mut sum_loc_err_mm = 0.0_f64;
    let mut loc_count = 0usize;
    let mut max_heading_error_deg = 0.0_f64;
    let mut ranges = crate::RangeMetrics::default();
    let mut events = Vec::new();

    // General-purpose distance sensor mounts from SimRobotSpec & field half-extents.
    let sensors = robot_spec.map_or(&[][..], |s| s.sensors.as_slice());
    let mut distance_mounts = BTreeMap::new();
    let bounds = FieldRegistry::resolve(field_id)
        .ok()
        .map(|(_, f)| (f.half_extents_m[0] + 0.03, f.half_extents_m[1] + 0.03));

    // Firmware indices follow registration order, which can differ from YAML order.
    for row in session.rows.iter().filter(|r| r.kind == "DISTANCE_PACKET") {
        if let (Some(index), Some(port)) = (row.num("index"), row.num("port"))
            && let Some(sensor) = sensors
                .iter()
                .find(|s| s.port == port as u8 && matches!(s.kind, SensorKind::Distance))
        {
            distance_mounts.insert(index as usize, sensor);
        }
    }
    let origin_s = session.origin * 0.001;
    for row in &session.rows {
        ranges.observe(row);
        if matches!(row.kind.as_str(), "ROUTE_START" | "ROUTE_END") {
            events.push(RolloutEvent {
                t_s: row.time,
                source: "autonomous".into(),
                message: ozton_analysis::analysis::event_title(row),
            });
        } else if row.kind == "EVENT" {
            events.push(RolloutEvent {
                t_s: row.time,
                source: row.text("source").to_owned(),
                message: row
                    .label("message")
                    .or_else(|| row.label("text"))
                    .unwrap_or_default()
                    .to_owned(),
            });
        }

        if let Some(pose) = row
            .robot_pose()
            .filter(|pose| pose.method == ozton_log::PoseMethod::Estimated)
        {
            if let Some(tr) = row.time.and_then(|t_s| truth_at(t_s + origin_s)) {
                let err_mm = (pose.x_m - tr.x_m).hypot(pose.y_m - tr.y_m) * 1000.0;
                max_loc_error_mm = max_loc_error_mm.max(err_mm);
                sum_loc_err_mm += err_mm;
                loc_count += 1;
                let dh = ((pose.heading_rad - tr.heading_rad).to_degrees() + 180.0)
                    .rem_euclid(360.0)
                    - 180.0;
                max_heading_error_deg = max_heading_error_deg.max(dh.abs());
            }
        } else if row.kind == "LOCALIZATION_RANGE"
            && let (Some(idx), Some(d_m)) = (row.num("index"), row.num("distance_m"))
        {
            let st = row
                .num("sample_ms")
                .map(|ms| (ms + session.tracking_offset_ms.unwrap_or_default()) * 0.001)
                .or_else(|| row.time.map(|t| t + origin_s));
            if (0.02..=2.0).contains(&d_m)
                && let (Some(st), Some(sensor)) = (st, distance_mounts.get(&(idx as usize)))
                && let Some((field_hx, field_hy)) = bounds
                && let Some(tr) = truth_at(st)
            {
                let [mr, mf, _] = sensor.mount_m;
                let myaw = sensor.mount_rpy_rad[2];
                let (s, c) = tr.heading_rad.sin_cos();
                let ox = tr.x_m + mr * c - mf * s;
                let oy = tr.y_m + mr * s + mf * c;
                let (bs, bc) = (tr.heading_rad + myaw).sin_cos();
                let hx = ox - bs * d_m;
                let hy = oy + bc * d_m;
                ranges.projected_hits += 1;
                if hx.abs() > field_hx || hy.abs() > field_hy {
                    ranges.out_of_field += 1;
                }
            }
        }
    }

    let completed = stop_reason.is_none();

    let mean_loc_error_mm = if loc_count > 0 {
        sum_loc_err_mm / loc_count as f64
    } else {
        0.0
    };
    let final_pose = truth
        .last()
        .map(|t| [t.x_m, t.y_m, t.heading_rad.to_degrees()]);

    RolloutOutcome {
        trial: None,
        success: None,
        behavior: None,
        failed_criteria: vec![],
        seed,
        completed,
        duration_s,
        max_loc_error_mm: (loc_count > 0).then_some(max_loc_error_mm),
        mean_loc_error_mm: (loc_count > 0).then_some(mean_loc_error_mm),
        max_heading_error_deg: (loc_count > 0).then_some(max_heading_error_deg),
        max_step_jump_mm,
        max_slip_mps,
        yaw_reversals,
        collision_time_s,
        dsr_samples: ranges.raw_in_range,
        dsr_accepted: ranges.accepted,
        dsr_out_of_field: ranges.out_of_field,
        dsr_max_residual_mm: ranges.max_accepted_residual_mm,
        ranges: Some(ranges),
        final_pose,
        completed_event,
        execution_s,
        events,
        score,
        log_path,
        stop_reason,
    }
}
