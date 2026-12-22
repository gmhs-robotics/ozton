//! Physical parameter calibration against real robot binary `.log` recordings.
//!
//! Extracts dynamic excitation segments from `MOTOR`, `DRIVE`, `IMU`, `LOCALIZATION`,
//! and `CALIBRATION_PULSE` telemetry, splits them chronologically into train and holdout
//! windows, and calibrates `PhysicsParams` using an in-process `PhysicsWorld` rollout
//! evaluator coupled with Nelder-Mead simplex + bounded coordinate refinement.

mod observations;
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    path::PathBuf,
};

pub use observations::CameraReference;
use ozton_analysis::{
    log::{self, Row, Session},
    pose_comparison::CameraTrack,
};
use ozton_sim_core::{
    ColliderSurface, MotorBrakeMode, MotorControlMode, PhysicsParams, PhysicsWorld, SimRobotSpec,
};

use crate::{CalibrationConfig, CalibrationReport, OptError};

const MAX_CALIBRATION_STEPS: usize = 800;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DriveSide {
    Left,
    Right,
    Other,
}

#[derive(Clone, Debug)]
struct DriveMotorInfo {
    port: u8,
    side: DriveSide,
    ratio_out_per_motor: f64,
}

#[derive(Clone, Debug)]
struct MotorObs {
    t_s: f64,
    voltage_v: Option<f64>,
    velocity_rpm: Option<f64>,
    brake_mode: MotorBrakeMode,
    is_idle: bool,
}

#[derive(Clone, Copy, Debug)]
struct DriveObs {
    t_s: f64,
    left_mps: f64,
    right_mps: f64,
    wheel_dia_m: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct YawObs {
    t_s: f64,
    yaw_rate_radps: f64,
}

#[derive(Clone, Copy, Debug)]
struct PulseObs {
    start_s: f64,
    stop_s: f64,
    volts: f64,
    coast: bool,
}

#[derive(Clone, Debug)]
struct MotorDriveCommand {
    port: u8,
    voltage_v: Option<f64>,
    velocity_rpm: Option<f64>,
    brake_mode: MotorBrakeMode,
}

#[derive(Clone, Debug)]
struct CalibrationStep {
    radius_m: f64,
    camera_velocity: Option<[f64; 2]>,
    dt_s: f64,
    left_mps: f64,
    right_mps: f64,
    fwd_mps: f64,
    yaw_rate_radps: Option<f64>,
    is_coast: bool,
    motor_cmds: Vec<MotorDriveCommand>,
    fallback_left_v: Option<f64>,
    fallback_right_v: Option<f64>,
    in_holdout: bool,
}

#[derive(Clone, Debug)]
struct CalibrationSegment {
    steps: Vec<CalibrationStep>,
}

/// Calibrate `PhysicsParams` against one or more real robot binary `.log` recordings.
pub fn calibrate_from_logs(
    spec: &SimRobotSpec,
    log_paths: &[PathBuf],
    cfg: &CalibrationConfig,
) -> Result<CalibrationReport, OptError> {
    if log_paths.is_empty() {
        return Err(OptError::Calibration(
            "at least one log path is required for calibration".into(),
        ));
    }

    let mut sessions = Vec::new();
    for path in log_paths {
        let mut parsed = log::read(path).map_err(|e| {
            OptError::Calibration(format!("failed to read log {}: {e}", path.display()))
        })?;
        sessions.append(&mut parsed);
    }

    calibrate_from_sessions(spec, &sessions, cfg)
}

/// Calibrate `PhysicsParams` directly from pre-parsed telemetry sessions.
pub fn calibrate_from_sessions(
    spec: &SimRobotSpec,
    sessions: &[Session],
    cfg: &CalibrationConfig,
) -> Result<CalibrationReport, OptError> {
    fit(spec, sessions, cfg, None)
}

fn fit(
    spec: &SimRobotSpec,
    sessions: &[Session],
    cfg: &CalibrationConfig,
    camera: Option<&CameraTrack>,
) -> Result<CalibrationReport, OptError> {
    if sessions.is_empty() {
        return Err(OptError::Calibration(
            "no decoded sessions found in input logs".into(),
        ));
    }

    let drive_motors = extract_drive_motors(spec);
    if drive_motors.is_empty() {
        return Err(OptError::Calibration(
            "CAD SimRobotSpec has no motors mechanically coupled to wheel bodies".into(),
        ));
    }

    let default_wheel_r_m = infer_wheel_radius_m(spec);

    let mut all_segments = Vec::new();
    let mut used_motor_rows = false;
    let mut used_yaw_rows = false;
    let mut used_pulse_rows = false;

    for session in sessions {
        let (mut segs, has_m, has_y, has_p) =
            extract_segments_from_session(session, &drive_motors, camera, default_wheel_r_m);
        used_motor_rows |= has_m;
        used_yaw_rows |= has_y;
        used_pulse_rows |= has_p;
        all_segments.append(&mut segs);
    }

    if all_segments.is_empty() {
        return Err(OptError::Calibration(
            "no dynamic excitation segments (DRIVE/MOTOR motion) found in logs".into(),
        ));
    }

    let mut segments = cap_segments_chronologically(all_segments, MAX_CALIBRATION_STEPS);
    let (train_count, holdout_count) =
        apply_chronological_holdout_split(&mut segments, cfg.holdout_fraction);
    let samples_used = train_count + holdout_count;

    let camera_counts = segments
        .iter()
        .flat_map(|s| &s.steps)
        .filter(|s| s.camera_velocity.is_some())
        .fold([0usize; 2], |mut totals, s| {
            totals[usize::from(s.in_holdout)] += 1;
            totals
        });
    let missing_commands = segments.iter().flat_map(|s| &s.steps).any(|s| {
        s.motor_cmds.len() != drive_motors.len()
            && !(s.motor_cmds.is_empty()
                && s.fallback_left_v.is_some()
                && s.fallback_right_v.is_some())
    });
    if camera.is_some()
        && (camera_counts.contains(&0) || missing_commands || !(used_motor_rows || used_pulse_rows))
    {
        return Err(OptError::Calibration("camera fitting requires recorded inputs and trusted aligned camera intervals in training and holdout".into()));
    }
    let initial_params = spec.physics;
    let x0 = params_to_vec(&initial_params);
    let bounds = param_bounds();

    let mut world = PhysicsWorld::new(spec.clone(), "empty", (0.0, 0.0, 0.0), cfg.seed)
        .map_err(OptError::Calibration)?;

    let (train_rmse_before, holdout_rmse_before) =
        evaluate_segments_with_world(&mut world, &initial_params, &segments);

    let (best_x, _, _, iterations) =
        optimize_bounded_nelder_mead(&x0, &bounds, cfg.max_iterations.max(1), |x| {
            let cand = vec_to_params(x, &initial_params);
            evaluate_segments_with_world(&mut world, &cand, &segments).0
        });

    let fitted_params = vec_to_params(&best_x, &initial_params);
    let (train_rmse_after, holdout_rmse_after) =
        evaluate_segments_with_world(&mut world, &fitted_params, &segments);

    let mut notes = vec![
        format!(
            "Extracted {} excitation segments ({} train, {} holdout samples; total {} samples).",
            segments.len(),
            train_count,
            holdout_count,
            samples_used
        ),
        format!(
            "Telemetry sources: DRIVE=true, MOTOR={}, IMU/LOCALIZATION_YAW={}, CALIBRATION_PULSE={}.",
            used_motor_rows, used_yaw_rows, used_pulse_rows
        ),
        format!(
            "Fitted mass={:.3} kg, izz={:.4} kg*m^2, c_rr={:.3}, eff={:.3}, mu_long={:.3}, mu_lat_omni={:.3}.",
            fitted_params.mass_kg,
            fitted_params.inertia_diag_kg_m2[2],
            fitted_params.rolling_resistance_coeff,
            fitted_params.transmission_efficiency,
            fitted_params.mu_long_peak,
            fitted_params.mu_lat_omni,
        ),
    ];
    if camera.is_some() {
        notes.push(format!(
            "Independent camera velocity intervals include {} training and {} holdout samples.",
            camera_counts[0], camera_counts[1]
        ));
    } else {
        notes.push("No independent translation reference. Encoder agreement alone cannot validate slip or chassis travel.".into());
    }
    if !used_motor_rows && !used_pulse_rows {
        notes.push("DRIVE-only reconstruction uses feedback as the velocity target. Treat this fit as diagnostic only.".into());
    }
    if (train_rmse_after - train_rmse_before).abs() < 1e-9 && train_rmse_before > 1e-3 {
        notes.push(
            "Objective remained flat across candidate PhysicsParams perturbations; check that PhysicsWorld::step advances chassis dynamics."
                .into(),
        );
    }

    Ok(CalibrationReport {
        initial_params,
        fitted_params,
        train_rmse_before,
        train_rmse_after,
        holdout_rmse_before,
        holdout_rmse_after,
        samples_used,
        iterations,
        notes,
    })
}

fn wheel_joint_positions(spec: &SimRobotSpec) -> BTreeMap<String, ([f64; 3], f64)> {
    let mut wheel_bodies: BTreeMap<&str, ([f64; 3], f64)> = BTreeMap::new();
    for b in &spec.bodies {
        for c in &b.colliders {
            if let ColliderSurface::AnisotropicWheel { radius_m, .. } = c.surface {
                wheel_bodies.insert(b.id.as_str(), (b.initial_pos_local_m, radius_m));
                break;
            }
        }
    }
    let mut out = BTreeMap::new();
    for j in &spec.joints {
        if let Some(&info) = wheel_bodies.get(j.child_body.as_str()) {
            out.insert(j.id.clone(), info);
        }
    }
    out
}

fn extract_drive_motors(spec: &SimRobotSpec) -> Vec<DriveMotorInfo> {
    let wheel_joints = wheel_joint_positions(spec);
    let mut adj: BTreeMap<&str, Vec<(&str, f64)>> = BTreeMap::new();
    for c in &spec.connections {
        if let Some(r) = c.kind.signed_ratio_b_per_a() {
            adj.entry(c.joint_a.as_str())
                .or_default()
                .push((c.joint_b.as_str(), r));
            adj.entry(c.joint_b.as_str())
                .or_default()
                .push((c.joint_a.as_str(), 1.0 / r));
        }
    }

    let mut out = Vec::new();
    let mut seen_ports = BTreeSet::new();
    for m in &spec.motors {
        if !(1..=21).contains(&m.port) || !seen_ports.insert(m.port) {
            continue;
        }
        let Some(root_joint) = m.joint_id.as_deref() else {
            continue;
        };
        let mut visited = BTreeSet::new();
        let mut queue = VecDeque::new();
        visited.insert(root_joint);
        queue.push_back((root_joint, 1.0_f64));
        let mut wheel_x_sum = 0.0;
        let mut wheel_count = 0usize;
        let mut ratio_sum = 0.0;
        while let Some((cur, ratio)) = queue.pop_front() {
            if let Some(&(pos, _)) = wheel_joints.get(cur) {
                wheel_x_sum += pos[0];
                wheel_count += 1;
                ratio_sum += ratio.abs();
            }
            if let Some(neighbors) = adj.get(cur) {
                for &(nxt, edge_r) in neighbors {
                    if visited.insert(nxt) {
                        queue.push_back((nxt, ratio * edge_r));
                    }
                }
            }
        }
        if wheel_count > 0 {
            let mean_x = wheel_x_sum / wheel_count as f64;
            let side = if mean_x < -0.02 {
                DriveSide::Left
            } else if mean_x > 0.02 {
                DriveSide::Right
            } else {
                DriveSide::Other
            };
            out.push(DriveMotorInfo {
                port: m.port,
                side,
                ratio_out_per_motor: (ratio_sum / wheel_count as f64).max(1e-6),
            });
        }
    }
    out
}

fn infer_wheel_radius_m(spec: &SimRobotSpec) -> f64 {
    let mut sum = 0.0;
    let mut count = 0usize;
    for (_, (_, radius_m)) in wheel_joint_positions(spec) {
        if radius_m > 0.005 {
            sum += radius_m;
            count += 1;
        }
    }
    if count > 0 {
        sum / count as f64
    } else {
        0.0508
    }
}

fn parse_brake_mode(row: &Row) -> MotorBrakeMode {
    let text = row.text("brake_mode").to_ascii_lowercase();
    if text.contains("brake") || text == "sdk_1" || text == "1" {
        MotorBrakeMode::Brake
    } else if text.contains("hold") || text == "sdk_2" || text == "2" {
        MotorBrakeMode::Hold
    } else {
        MotorBrakeMode::Coast
    }
}

fn extract_motor_obs(session: &Session, drive_ports: &BTreeSet<u8>) -> BTreeMap<u8, Vec<MotorObs>> {
    let mut by_port: BTreeMap<u8, Vec<MotorObs>> = BTreeMap::new();
    for row in &session.rows {
        if row.kind != "MOTOR" {
            continue;
        }
        let (Some(t_s), Some(port_f)) = (row.time, row.num("port")) else {
            continue;
        };
        let port = port_f.round() as u8;
        if !drive_ports.contains(&port) {
            continue;
        }
        let cmd_mode = row.text("command_mode").to_ascii_lowercase();
        let brake_mode = parse_brake_mode(row);
        let req_v = row.num("applied_v").or_else(|| row.num("request_v"));
        let meas_v = row.num("measured_v");
        let req_rpm = row.num("request_rpm");

        let (voltage_v, velocity_rpm, is_idle) = if cmd_mode == "brake" {
            (Some(0.0), None, true)
        } else if let Some(v) = req_v {
            let idle = v.abs() < 0.08 && meas_v.is_none_or(|mv| mv.abs() < 0.12);
            (Some(meas_v.unwrap_or(v)), None, idle)
        } else if let Some(mv) = meas_v {
            if mv.abs() < 0.08 && req_rpm.is_none_or(|r| r.abs() < 1.0) {
                (Some(0.0), None, true)
            } else {
                (Some(mv), req_rpm, false)
            }
        } else if let Some(rpm) = req_rpm {
            (None, Some(rpm), rpm.abs() < 1.0)
        } else {
            continue;
        };

        by_port.entry(port).or_default().push(MotorObs {
            t_s,
            voltage_v,
            velocity_rpm,
            brake_mode,
            is_idle,
        });
    }
    for list in by_port.values_mut() {
        list.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    }
    by_port
}

fn extract_drive_obs(
    session: &Session,
    drive_motors: &[DriveMotorInfo],
    wheel_r_m: f64,
) -> Vec<DriveObs> {
    let mut raw: Vec<DriveObs> = Vec::new();

    let mut rows: Vec<_> = session
        .rows
        .iter()
        .filter(|r| r.kind == "DRIVE")
        .filter_map(|r| {
            let t_s = r.time?;
            let left_m = r.num("left_m").unwrap_or(0.0);
            let right_m = r.num("right_m").unwrap_or(0.0);
            let left_mps = r.num("left_mps");
            let right_mps = r.num("right_mps");
            let wheel_dia_m = r.num("wheel_dia_m").filter(|d| d.is_finite() && *d > 0.01);
            if !t_s.is_finite() || !left_m.is_finite() || !right_m.is_finite() {
                return None;
            }
            Some((t_s, left_m, right_m, left_mps, right_mps, wheel_dia_m))
        })
        .collect();
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    rows.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-4);

    for i in 0..rows.len() {
        let (t_s, left_m, right_m, l_opt, r_opt, wheel_dia_m) = rows[i];
        let (left_mps, right_mps) = match (l_opt, r_opt) {
            (Some(l), Some(r)) if l.is_finite() && r.is_finite() => (l, r),
            _ if i > 0 => {
                let dt = (t_s - rows[i - 1].0).max(1e-4);
                (
                    (left_m - rows[i - 1].1) / dt,
                    (right_m - rows[i - 1].2) / dt,
                )
            }
            _ => (0.0, 0.0),
        };
        if left_mps.is_finite() && right_mps.is_finite() {
            raw.push(DriveObs {
                t_s,
                left_mps,
                right_mps,
                wheel_dia_m,
            });
        }
    }

    if !raw.is_empty() {
        return raw;
    }

    // Fallback when a log has MOTOR + LOCALIZATION/IMU without DRIVE rows.
    let mut by_ms: BTreeMap<i64, (Vec<f64>, Vec<f64>)> = BTreeMap::new();
    let motor_side: BTreeMap<u8, &DriveMotorInfo> =
        drive_motors.iter().map(|m| (m.port, m)).collect();
    for row in &session.rows {
        if row.kind != "MOTOR" {
            continue;
        }
        let (Some(t_s), Some(port_f), Some(rpm)) = (row.time, row.num("port"), row.num("rpm"))
        else {
            continue;
        };
        let port = port_f.round() as u8;
        let Some(info) = motor_side.get(&port) else {
            continue;
        };
        let speed_mps = rpm * info.ratio_out_per_motor * core::f64::consts::TAU * wheel_r_m / 60.0;
        let entry = by_ms.entry((t_s * 1000.0).round() as i64).or_default();
        match info.side {
            DriveSide::Left => entry.0.push(speed_mps),
            DriveSide::Right => entry.1.push(speed_mps),
            DriveSide::Other => {
                entry.0.push(speed_mps);
                entry.1.push(speed_mps);
            }
        }
    }
    for (t_ms, (ls, rs)) in by_ms {
        if ls.is_empty() || rs.is_empty() {
            continue;
        }
        let t_s = t_ms as f64 * 0.001;
        let lv = ls.iter().sum::<f64>() / ls.len() as f64;
        let rv = rs.iter().sum::<f64>() / rs.len() as f64;
        raw.push(DriveObs {
            t_s,
            left_mps: lv,
            right_mps: rv,
            wheel_dia_m: None,
        });
    }
    raw
}

fn wrap_angle_rad(mut angle: f64) -> f64 {
    while angle > core::f64::consts::PI {
        angle -= core::f64::consts::TAU;
    }
    while angle < -core::f64::consts::PI {
        angle += core::f64::consts::TAU;
    }
    angle
}

fn extract_yaw_obs(session: &Session) -> Vec<YawObs> {
    let mut direct = Vec::new();
    let mut headings = Vec::new();

    for row in &session.rows {
        let Some(t_s) = row.time else {
            continue;
        };
        if row.kind == "IMU" {
            if let Some(dps) = row.num("rate_z_dps").or_else(|| row.num("gyro_z_dps")) {
                if dps.is_finite() {
                    direct.push(YawObs {
                        t_s,
                        yaw_rate_radps: dps.to_radians(),
                    });
                }
            } else if let Some(yaw) = row.num("yaw_rad").or_else(|| row.num("heading_rad"))
                && yaw.is_finite()
            {
                headings.push((t_s, yaw));
            }
        } else if row.kind == "LOCALIZATION"
            && let Some(w) = row.num("yaw_radps")
            && w.is_finite()
        {
            direct.push(YawObs {
                t_s,
                yaw_rate_radps: w,
            });
        }
    }

    if !direct.is_empty() {
        direct.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
        return direct;
    }

    headings.sort_by(|a, b| a.0.total_cmp(&b.0));
    headings.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-4);
    let mut derived = Vec::new();
    for win in headings.windows(2) {
        let dt = win[1].0 - win[0].0;
        if dt > 1e-4 && dt < 0.2 {
            derived.push(YawObs {
                t_s: win[1].0,
                yaw_rate_radps: wrap_angle_rad(win[1].1 - win[0].1) / dt,
            });
        }
    }
    derived
}

fn extract_pulse_obs(session: &Session) -> Vec<PulseObs> {
    let mut events: Vec<(f64, &Row)> = session
        .rows
        .iter()
        .filter(|r| r.kind == "CALIBRATION_PULSE")
        .filter_map(|r| Some((r.time?, r)))
        .collect();
    events.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut pulses = Vec::new();
    for (idx, win) in events.windows(2).enumerate() {
        let [(start_s, a), (stop_s, b)] = [win[0], win[1]];
        if a.text("phase") != "drive" || b.text("phase") != "stop" || stop_s <= start_s {
            continue;
        }
        let Some(volts) = a.num("volts") else {
            continue;
        };
        if !volts.is_finite() || volts.abs() < 0.05 {
            continue;
        }
        let coast = a.text("stop").eq_ignore_ascii_case("coast")
            || b.text("stop").eq_ignore_ascii_case("coast");
        let end_s = events
            .get(idx + 2)
            .map_or(stop_s + 0.5, |e| e.0)
            .min(stop_s + 0.5);
        pulses.push(PulseObs {
            start_s,
            stop_s,
            volts,
            coast,
        });
        if end_s > stop_s {
            pulses.push(PulseObs {
                start_s: stop_s,
                stop_s: end_s,
                volts: 0.0,
                coast,
            });
        }
    }
    pulses
}

fn nearest_motor_obs(obs: &[MotorObs], t_s: f64, max_age_s: f64) -> Option<&MotorObs> {
    if obs.is_empty() {
        return None;
    }
    let idx = obs.partition_point(|m| m.t_s <= t_s);
    let cand = if idx == 0 {
        &obs[0]
    } else if idx >= obs.len() {
        &obs[obs.len() - 1]
    } else if (obs[idx].t_s - t_s).abs() < (t_s - obs[idx - 1].t_s).abs() {
        &obs[idx]
    } else {
        &obs[idx - 1]
    };
    ((cand.t_s - t_s).abs() <= max_age_s).then_some(cand)
}

fn nearest_yaw_rate(yaw_obs: &[YawObs], t_s: f64, max_age_s: f64) -> Option<f64> {
    if yaw_obs.is_empty() {
        return None;
    }
    let idx = yaw_obs.partition_point(|y| y.t_s <= t_s);
    let cand = if idx == 0 {
        yaw_obs[0]
    } else if idx >= yaw_obs.len() {
        yaw_obs[yaw_obs.len() - 1]
    } else if (yaw_obs[idx].t_s - t_s).abs() < (t_s - yaw_obs[idx - 1].t_s).abs() {
        yaw_obs[idx]
    } else {
        yaw_obs[idx - 1]
    };
    ((cand.t_s - t_s).abs() <= max_age_s).then_some(cand.yaw_rate_radps)
}

fn extract_segments_from_session(
    session: &Session,
    drive_motors: &[DriveMotorInfo],
    camera: Option<&CameraTrack>,
    default_wheel_r_m: f64,
) -> (Vec<CalibrationSegment>, bool, bool, bool) {
    let drive_obs = extract_drive_obs(session, drive_motors, default_wheel_r_m);
    if drive_obs.len() < 6 {
        return (Vec::new(), false, false, false);
    }

    let drive_ports: BTreeSet<u8> = drive_motors.iter().map(|m| m.port).collect();
    let motor_obs = extract_motor_obs(session, &drive_ports);
    let yaw_obs = extract_yaw_obs(session);
    let pulse_obs = extract_pulse_obs(session);
    let has_motor_rows = !motor_obs.is_empty();
    let has_yaw_rows = !yaw_obs.is_empty();
    let has_pulse_rows = !pulse_obs.is_empty();

    let mut raw_segments: Vec<Vec<CalibrationStep>> = Vec::new();
    let mut current: Vec<CalibrationStep> = Vec::new();

    for i in 1..drive_obs.len() {
        let prev = drive_obs[i - 1];
        let curr = drive_obs[i];
        let dt_s = curr.t_s - prev.t_s;
        if dt_s <= 1e-4 || dt_s > 0.15 {
            if current.len() >= 5 {
                raw_segments.push(std::mem::take(&mut current));
            } else {
                current.clear();
            }
            continue;
        }

        let fwd_mps = 0.5 * (curr.left_mps + curr.right_mps);
        let prev_fwd_mps = 0.5 * (prev.left_mps + prev.right_mps);
        let yaw_rate_radps = nearest_yaw_rate(&yaw_obs, curr.t_s, 0.05);

        let mut motor_cmds = Vec::new();
        let mut all_idle = true;
        let mut any_coast_brake = false;

        if has_motor_rows {
            for info in drive_motors {
                if let Some(list) = motor_obs.get(&info.port)
                    && let Some(m) = nearest_motor_obs(list, curr.t_s, 0.06)
                {
                    all_idle &= m.is_idle;
                    any_coast_brake |= m.brake_mode == MotorBrakeMode::Coast;
                    motor_cmds.push(MotorDriveCommand {
                        port: info.port,
                        voltage_v: m.voltage_v,
                        velocity_rpm: m.velocity_rpm,
                        brake_mode: m.brake_mode,
                    });
                }
            }
        }

        let pulse_match = pulse_obs
            .iter()
            .find(|p| curr.t_s >= p.start_s && curr.t_s <= p.stop_s);
        let fallback_left_v = pulse_match.map(|p| p.volts);
        let fallback_right_v = pulse_match.map(|p| p.volts);

        let decelerating_cleanly = prev_fwd_mps.abs() > 0.15
            && curr.left_mps.abs() <= prev.left_mps.abs() + 0.02
            && curr.right_mps.abs() <= prev.right_mps.abs() + 0.02
            && (fwd_mps.abs() < prev_fwd_mps.abs() - 0.005);

        let is_coast = if !motor_cmds.is_empty() {
            all_idle && any_coast_brake && fwd_mps.abs() > 0.05
        } else if let Some(p) = pulse_match {
            p.volts.abs() < 0.05 && p.coast && fwd_mps.abs() > 0.05
        } else {
            decelerating_cleanly
        };

        let is_active = fwd_mps.abs() > 0.04
            || curr.left_mps.abs() > 0.04
            || curr.right_mps.abs() > 0.04
            || yaw_rate_radps.is_some_and(|w| w.abs() > 0.08)
            || !all_idle
            || pulse_match.is_some();

        if is_active {
            // If DRIVE-only without MOTOR/PULSE, still synthesize velocity/coast steps

            current.push(CalibrationStep {
                radius_m: curr.wheel_dia_m.map_or(default_wheel_r_m, |d| d * 0.5),
                camera_velocity: camera.and_then(|track| track.velocity(prev.t_s, curr.t_s)),
                dt_s,
                left_mps: curr.left_mps,
                right_mps: curr.right_mps,
                fwd_mps,
                yaw_rate_radps,
                is_coast,
                motor_cmds,
                fallback_left_v,
                fallback_right_v,
                in_holdout: false,
            });
        } else if current.len() >= 5 {
            raw_segments.push(std::mem::take(&mut current));
        } else {
            current.clear();
        }
    }

    if current.len() >= 5 {
        raw_segments.push(current);
    }

    let segments = raw_segments
        .into_iter()
        .filter(|steps| {
            let max_speed = steps
                .iter()
                .map(|s| s.fwd_mps.abs().max(s.left_mps.abs()).max(s.right_mps.abs()))
                .fold(0.0_f64, f64::max);
            let max_yaw = steps
                .iter()
                .filter_map(|s| s.yaw_rate_radps.map(f64::abs))
                .fold(0.0_f64, f64::max);
            max_speed > 0.06 || max_yaw > 0.12
        })
        .map(|steps| CalibrationSegment { steps })
        .collect();

    (segments, has_motor_rows, has_yaw_rows, has_pulse_rows)
}

fn cap_segments_chronologically(
    segments: Vec<CalibrationSegment>,
    max_steps: usize,
) -> Vec<CalibrationSegment> {
    let total: usize = segments.iter().map(|s| s.steps.len()).sum();
    if total <= max_steps {
        return segments;
    }

    // Score each segment by dynamic excitation energy (acceleration + yaw + coast)
    // and select top segments while preserving original chronological order.
    let mut scored: Vec<(usize, f64)> = segments
        .iter()
        .enumerate()
        .map(|(idx, seg)| {
            let energy: f64 = seg
                .steps
                .windows(2)
                .map(|w| {
                    let dv = (w[1].fwd_mps - w[0].fwd_mps).abs() / w[1].dt_s.max(1e-3);
                    let yaw = w[1].yaw_rate_radps.unwrap_or(0.0).abs();
                    let coast_bonus = if w[1].is_coast { 2.0 } else { 0.0 };
                    w[1].fwd_mps.abs() + 0.3 * dv + 0.5 * yaw + coast_bonus
                })
                .sum();
            (idx, energy / (seg.steps.len() as f64).sqrt().max(1.0))
        })
        .collect();
    scored.sort_by(|a, b| b.1.total_cmp(&a.1));

    let mut chosen = BTreeSet::new();
    let mut count = 0usize;
    for (idx, _) in scored {
        let len = segments[idx].steps.len();
        if count + len <= max_steps || chosen.is_empty() {
            chosen.insert(idx);
            count += len;
        }
        if count >= max_steps {
            break;
        }
    }

    segments
        .into_iter()
        .enumerate()
        .filter(|(idx, _)| chosen.contains(idx))
        .map(|(_, mut seg)| {
            if seg.steps.len() > max_steps {
                seg.steps.truncate(max_steps);
            }
            seg
        })
        .collect()
}

fn apply_chronological_holdout_split(
    segments: &mut [CalibrationSegment],
    holdout_fraction: f64,
) -> (usize, usize) {
    let frac = holdout_fraction.clamp(0.0, 0.5);
    let total: usize = segments.iter().map(|s| s.steps.len()).sum();
    if frac <= 0.0 || total < 4 {
        return (total, 0);
    }

    if segments.len() >= 2 {
        let split_seg = (((segments.len() as f64) * (1.0 - frac)).round() as usize)
            .clamp(1, segments.len() - 1);
        let mut train = 0usize;
        let mut holdout = 0usize;
        for (idx, seg) in segments.iter_mut().enumerate() {
            let is_holdout = idx >= split_seg;
            for step in &mut seg.steps {
                step.in_holdout = is_holdout;
                if is_holdout {
                    holdout += 1;
                } else {
                    train += 1;
                }
            }
        }
        (train, holdout)
    } else {
        let seg = &mut segments[0];
        let n = seg.steps.len();
        let split_step = (((n as f64) * (1.0 - frac)).round() as usize).clamp(1, n - 1);
        for (i, step) in seg.steps.iter_mut().enumerate() {
            step.in_holdout = i >= split_step;
        }
        (split_step, n - split_step)
    }
}

fn evaluate_segments_with_world(
    world: &mut PhysicsWorld,
    params: &PhysicsParams,
    segments: &[CalibrationSegment],
) -> (f64, f64) {
    world.set_physics_params(*params);
    let drive_motors = extract_drive_motors(&world.robot);

    let mut train_sq_sum = 0.0_f64;
    let mut train_w_sum = 0.0_f64;
    let mut holdout_sq_sum = 0.0_f64;
    let mut holdout_w_sum = 0.0_f64;

    for seg in segments {
        world.reset_world((0.0, 0.0, 0.0));
        let mut prev_sim_v = 0.0_f64;
        let mut prev_obs_v = seg.steps.first().map_or(0.0, |s| s.fwd_mps);

        for step in &seg.steps {
            apply_step_commands(world, step, &drive_motors, step.radius_m);
            let before = &world.chassis;
            let (x, y, h) = (before.x_m, before.y_m, before.heading_rad);
            world.step(step.dt_s, false);
            let [sim_left, sim_right] =
                observations::encoder_speeds(world, &drive_motors, step.radius_m);
            let sim_fwd = 0.5 * (sim_left + sim_right);
            let sim_omega = world.chassis.omega_radps;
            let err_camera = step.camera_velocity.map_or(0., |[right, fwd]| {
                let (sin, cos) = ((h + world.chassis.heading_rad) * 0.5).sin_cos();
                let dx = (world.chassis.x_m - x) / step.dt_s;
                let dy = (world.chassis.y_m - y) / step.dt_s;
                (dx * cos + dy * sin - right).powi(2) + (dy * cos - dx * sin - fwd).powi(2)
            });

            let err_wheel =
                0.5 * ((sim_left - step.left_mps).powi(2) + (sim_right - step.right_mps).powi(2));
            let err_fwd = (sim_fwd - step.fwd_mps).powi(2);
            let err_yaw = step
                .yaw_rate_radps
                .map_or(0.0, |obs_w| 0.20 * (sim_omega - obs_w).powi(2));

            let mut step_err = 0.6 * err_wheel + 0.4 * err_fwd + err_yaw + err_camera;
            let mut step_weight = 1.0_f64;

            if step.is_coast {
                let sim_decel = (sim_fwd - prev_sim_v) / step.dt_s.max(1e-4);
                let obs_decel = (step.fwd_mps - prev_obs_v) / step.dt_s.max(1e-4);
                step_err += 0.5 * err_fwd + 0.02 * (sim_decel - obs_decel).powi(2);
                step_weight = 1.5;
            }

            if step.in_holdout {
                holdout_sq_sum += step_err * step_weight;
                holdout_w_sum += step_weight;
            } else {
                train_sq_sum += step_err * step_weight;
                train_w_sum += step_weight;
            }

            prev_sim_v = sim_fwd;
            prev_obs_v = step.fwd_mps;
        }
    }

    let train_rmse = if train_w_sum > 0.0 {
        (train_sq_sum / train_w_sum).sqrt()
    } else {
        0.0
    };
    let holdout_rmse = if holdout_w_sum > 0.0 {
        (holdout_sq_sum / holdout_w_sum).sqrt()
    } else {
        train_rmse
    };

    (train_rmse, holdout_rmse)
}

fn apply_step_commands(
    world: &mut PhysicsWorld,
    step: &CalibrationStep,
    drive_motors: &[DriveMotorInfo],
    wheel_r_m: f64,
) {
    if !step.motor_cmds.is_empty() {
        for cmd in &step.motor_cmds {
            let idx = usize::from(cmd.port.saturating_sub(1));
            if let Some(m) = world.motors.get_mut(idx) {
                m.brake_mode = cmd.brake_mode;
                if step.is_coast && cmd.brake_mode == MotorBrakeMode::Coast {
                    m.mode = MotorControlMode::Off;
                    m.target_voltage_mv = 0;
                    m.target_velocity_rpm = 0;
                } else if let Some(v) = cmd.voltage_v {
                    m.mode = MotorControlMode::Voltage;
                    m.target_voltage_mv = (v * 1000.0).round() as i32;
                } else if let Some(rpm) = cmd.velocity_rpm {
                    m.mode = MotorControlMode::Velocity;
                    m.target_velocity_rpm = rpm.round() as i32;
                }
            }
        }
        return;
    }

    for info in drive_motors {
        let idx = usize::from(info.port.saturating_sub(1));
        let Some(m) = world.motors.get_mut(idx) else {
            continue;
        };
        if step.is_coast {
            m.brake_mode = MotorBrakeMode::Coast;
            m.mode = MotorControlMode::Off;
            m.target_voltage_mv = 0;
            m.target_velocity_rpm = 0;
            continue;
        }
        let fallback_v = match info.side {
            DriveSide::Left => step.fallback_left_v,
            DriveSide::Right => step.fallback_right_v,
            DriveSide::Other => step.fallback_left_v.or(step.fallback_right_v),
        };
        if let Some(v) = fallback_v {
            m.brake_mode = MotorBrakeMode::Coast;
            m.mode = MotorControlMode::Voltage;
            m.target_voltage_mv = (v * 1000.0).round() as i32;
        } else {
            let side_mps = match info.side {
                DriveSide::Left => step.left_mps,
                DriveSide::Right => step.right_mps,
                DriveSide::Other => step.fwd_mps,
            };
            let wheel_rpm = (side_mps / (core::f64::consts::TAU * wheel_r_m)) * 60.0;
            let motor_rpm = wheel_rpm / info.ratio_out_per_motor;
            m.brake_mode = MotorBrakeMode::Coast;
            m.mode = MotorControlMode::Velocity;
            m.target_velocity_rpm = motor_rpm.round() as i32;
        }
    }
}

/// Safe physical bounds for the 12 calibrated parameters.
pub fn param_bounds() -> Vec<(f64, f64)> {
    vec![
        (0.005, 0.35), // 0: rolling_resistance_coeff
        (0.0, 15.0),   // 1: viscous_lin_drag
        (0.01, 5.0),   // 2: viscous_yaw_drag
        (0.0, 0.05),   // 3: contact_scrub_radius_m
        (0.50, 0.98),  // 4: transmission_efficiency
        (0.0, 0.35),   // 5: bearing_stiction_nm
        (0.30, 1.50),  // 6: mu_long_peak
        (0.05, 1.00),  // 7: mu_lat_omni
        (1.5, 15.0),   // 8: mass_kg
        (0.03, 1.50),  // 9: inertia_diag_kg_m2[2] (izz)
        (0.65, 1.35),  // 10: motor_torque_scale
        (0.80, 1.20),  // 11: motor_speed_scale
    ]
}

pub fn params_to_vec(p: &PhysicsParams) -> Vec<f64> {
    vec![
        p.rolling_resistance_coeff,
        p.viscous_lin_drag,
        p.viscous_yaw_drag,
        p.contact_scrub_radius_m,
        p.transmission_efficiency,
        p.bearing_stiction_nm,
        p.mu_long_peak,
        p.mu_lat_omni,
        p.mass_kg,
        p.inertia_diag_kg_m2[2],
        p.motor_torque_scale,
        p.motor_speed_scale,
    ]
}

pub fn vec_to_params(v: &[f64], base: &PhysicsParams) -> PhysicsParams {
    let bounds = param_bounds();
    let c = |idx: usize| -> f64 {
        let (lo, hi) = bounds[idx];
        v.get(idx).copied().unwrap_or(lo).clamp(lo, hi)
    };
    let mut out = *base;
    out.rolling_resistance_coeff = c(0);
    out.viscous_lin_drag = c(1);
    out.viscous_yaw_drag = c(2);
    out.contact_scrub_radius_m = c(3);
    out.transmission_efficiency = c(4);
    out.bearing_stiction_nm = c(5);
    out.mu_long_peak = c(6);
    out.mu_lat_omni = c(7);
    out.mass_kg = c(8);
    out.inertia_diag_kg_m2[2] = c(9);
    out.motor_torque_scale = c(10);
    out.motor_speed_scale = c(11);
    out
}

/// Deterministic bounded Nelder-Mead simplex optimizer followed by coordinate refinement.
///
/// Returns `(best_x, initial_value, best_value, iterations_used)`.
pub fn optimize_bounded_nelder_mead<F>(
    x0: &[f64],
    bounds: &[(f64, f64)],
    max_iterations: usize,
    mut objective: F,
) -> (Vec<f64>, f64, f64, usize)
where
    F: FnMut(&[f64]) -> f64,
{
    let n = x0.len().min(bounds.len());
    if n == 0 || max_iterations == 0 {
        let v = objective(x0);
        return (x0.to_vec(), v, v, 0);
    }

    let to_norm = |x: &[f64]| -> Vec<f64> {
        (0..n)
            .map(|i| {
                let (lo, hi) = bounds[i];
                let span = (hi - lo).max(1e-12);
                ((x[i] - lo) / span).clamp(0.0, 1.0)
            })
            .collect()
    };
    let from_norm = |u: &[f64]| -> Vec<f64> {
        (0..n)
            .map(|i| {
                let (lo, hi) = bounds[i];
                lo + u[i].clamp(0.0, 1.0) * (hi - lo)
            })
            .collect()
    };
    let mut eval_norm = |u: &[f64]| -> f64 {
        let x = from_norm(u);
        let val = objective(&x);
        if val.is_finite() { val } else { 1e12 }
    };

    let u0 = to_norm(x0);
    let f0 = eval_norm(&u0);

    // Build initial (n + 1)-vertex simplex in normalized [0, 1]^n space.
    let mut simplex: Vec<(Vec<f64>, f64)> = Vec::with_capacity(n + 1);
    simplex.push((u0.clone(), f0));
    for i in 0..n {
        let mut v = u0.clone();
        v[i] = if v[i] + 0.14 <= 1.0 {
            v[i] + 0.14
        } else {
            (v[i] - 0.14).max(0.0)
        };
        let fv = eval_norm(&v);
        simplex.push((v, fv));
    }

    let nm_budget = ((max_iterations * 7) / 10).max(1);
    let mut iterations = 0usize;

    while iterations < nm_budget {
        simplex.sort_by(|a, b| a.1.total_cmp(&b.1));
        let f_best = simplex[0].1;
        let f_worst = simplex[n].1;
        let f_second_worst = simplex[n - 1].1;

        // Check simplex convergence.
        let max_span = simplex[1..]
            .iter()
            .map(|(v, _)| {
                v.iter()
                    .zip(&simplex[0].0)
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0_f64, f64::max)
            })
            .fold(0.0_f64, f64::max);
        if (f_worst - f_best).abs() < 1e-9 && max_span < 1e-5 {
            break;
        }

        iterations += 1;

        // Centroid of best n vertices.
        let mut centroid = vec![0.0_f64; n];
        for (v, _) in &simplex[..n] {
            for (c, val) in centroid.iter_mut().zip(v) {
                *c += *val;
            }
        }
        for c in &mut centroid {
            *c /= n as f64;
        }

        // Reflection: x_r = c + 1.0 * (c - x_worst)
        let xr: Vec<f64> = (0..n)
            .map(|i| (centroid[i] + (centroid[i] - simplex[n].0[i])).clamp(0.0, 1.0))
            .collect();
        let fr = eval_norm(&xr);

        if fr < f_best {
            // Expansion: x_e = c + 2.0 * (x_r - c)
            let xe: Vec<f64> = (0..n)
                .map(|i| (centroid[i] + 2.0 * (xr[i] - centroid[i])).clamp(0.0, 1.0))
                .collect();
            let fe = eval_norm(&xe);
            if fe < fr {
                simplex[n] = (xe, fe);
            } else {
                simplex[n] = (xr, fr);
            }
        } else if fr < f_second_worst {
            simplex[n] = (xr, fr);
        } else {
            // Contraction (outside or inside).
            let use_outside = fr < f_worst;
            let xc: Vec<f64> = if use_outside {
                (0..n)
                    .map(|i| (centroid[i] + 0.5 * (xr[i] - centroid[i])).clamp(0.0, 1.0))
                    .collect()
            } else {
                (0..n)
                    .map(|i| (centroid[i] + 0.5 * (simplex[n].0[i] - centroid[i])).clamp(0.0, 1.0))
                    .collect()
            };
            let fc = eval_norm(&xc);
            if (use_outside && fc <= fr) || (!use_outside && fc < f_worst) {
                simplex[n] = (xc, fc);
            } else {
                // Shrink toward best vertex.
                let best_u = simplex[0].0.clone();
                for vertex in &mut simplex[1..] {
                    for i in 0..n {
                        vertex.0[i] = (best_u[i] + 0.5 * (vertex.0[i] - best_u[i])).clamp(0.0, 1.0);
                    }
                    vertex.1 = eval_norm(&vertex.0);
                }
            }
        }
    }

    simplex.sort_by(|a, b| a.1.total_cmp(&b.1));
    let mut best_u = simplex[0].0.clone();
    let mut best_f = simplex[0].1;

    // Phase 2: Bounded coordinate refinement (Hooke-Jeeves pattern sweeps).
    let mut step = 0.06_f64;
    while iterations < max_iterations && step >= 0.002 {
        let mut improved = false;
        for i in 0..n {
            if iterations >= max_iterations {
                break;
            }
            iterations += 1;
            let orig = best_u[i];
            for dir in [1.0_f64, -1.0_f64] {
                let cand = (orig + dir * step).clamp(0.0, 1.0);
                if (cand - orig).abs() < 1e-9 {
                    continue;
                }
                best_u[i] = cand;
                let fc = eval_norm(&best_u);
                if fc + 1e-12 < best_f {
                    best_f = fc;
                    improved = true;
                    break;
                } else {
                    best_u[i] = orig;
                }
            }
        }
        if !improved {
            step *= 0.5;
        }
    }

    (from_norm(&best_u), f0, best_f, iterations)
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_diagnostics::wire::{self, Value as WireValue};

    use super::*;

    /// Simulate a synthetic 1-DOF + yaw drivetrain trajectory driven by `MotorState`
    /// and a subset of `PhysicsParams` so we can verify Nelder-Mead + coordinate
    /// refinement recovers ground-truth parameters cleanly.
    fn simulate_synthetic_trajectory(
        params: &PhysicsParams,
        commands: &[(f64, f64, f64)], // (dt_s, left_v, right_v)
    ) -> Vec<(f64, f64, f64)> {
        let wheel_r = 0.034925;
        let gear_ratio = 0.75;
        let half_track = 0.16;
        let mut v = 0.0_f64;
        let mut omega = 0.0_f64;
        let mut out = Vec::with_capacity(commands.len());

        for &(dt_s, lv, rv) in commands {
            let sub = 10;
            let dt = dt_s / sub as f64;
            for _ in 0..sub {
                let v_l = v - half_track * omega;
                let v_r = v + half_track * omega;
                // Simple DC motor torque model matching MotorState parameters
                let max_v = 12.0;
                let free_speed = 600.0
                    * params.motor_speed_scale
                    * gear_ratio
                    * core::f64::consts::TAU
                    * wheel_r
                    / 60.0;
                let stall_force_per_side = 3.0 * 0.35 * params.motor_torque_scale
                    / (gear_ratio * wheel_r)
                    * params.transmission_efficiency;

                let f_l = if lv.abs() < 0.05 {
                    0.0
                } else {
                    (lv / max_v - v_l / free_speed) * stall_force_per_side
                };
                let f_r = if rv.abs() < 0.05 {
                    0.0
                } else {
                    (rv / max_v - v_r / free_speed) * stall_force_per_side
                };

                let f_net = f_l + f_r;
                let f_rr = params.rolling_resistance_coeff * params.mass_kg * 9.80665;
                let drag = if v.abs() > 1e-4 {
                    v.signum() * f_rr + params.viscous_lin_drag * v
                } else if f_net.abs() <= f_rr {
                    f_net
                } else {
                    f_net.signum() * f_rr
                };
                let a = (f_net - drag) / params.mass_kg;

                let tau_net = (f_r - f_l) * half_track;
                let tau_scrub = params.contact_scrub_radius_m * params.mass_kg * 9.80665;
                let yaw_drag = if omega.abs() > 1e-4 {
                    omega.signum() * tau_scrub + params.viscous_yaw_drag * omega
                } else {
                    0.0
                };
                let alpha = (tau_net - yaw_drag) / params.inertia_diag_kg_m2[2];

                v += a * dt;
                omega += alpha * dt;
                if lv.abs() < 0.05 && rv.abs() < 0.05 && v.abs() < 0.01 {
                    v = 0.0;
                }
            }
            out.push((v - half_track * omega, v + half_track * omega, omega));
        }
        out
    }

    #[test]
    fn nelder_mead_converges_on_synthetic_trajectory() {
        let mut truth = PhysicsParams {
            mass_kg: 8.4,
            rolling_resistance_coeff: 0.16,
            viscous_lin_drag: 2.8,
            transmission_efficiency: 0.74,
            viscous_yaw_drag: 0.65,
            ..PhysicsParams::default()
        };
        truth.inertia_diag_kg_m2[2] = 0.52;

        let mut cmds = Vec::new();
        // Forward acceleration
        for _ in 0..40 {
            cmds.push((0.02, 10.0, 10.0));
        }
        // Coast down
        for _ in 0..35 {
            cmds.push((0.02, 0.0, 0.0));
        }
        // Differential turn
        for _ in 0..30 {
            cmds.push((0.02, -8.0, 8.0));
        }

        let target = simulate_synthetic_trajectory(&truth, &cmds);

        let initial = PhysicsParams::default();
        let x0 = params_to_vec(&initial);
        let bounds = param_bounds();

        let (best_x, rmse_before, rmse_after, iters) =
            optimize_bounded_nelder_mead(&x0, &bounds, 160, |x| {
                let p = vec_to_params(x, &initial);
                let pred = simulate_synthetic_trajectory(&p, &cmds);
                let sq: f64 = pred
                    .iter()
                    .zip(&target)
                    .map(|(a, b)| {
                        (a.0 - b.0).powi(2) + (a.1 - b.1).powi(2) + 0.25 * (a.2 - b.2).powi(2)
                    })
                    .sum();
                (sq / pred.len() as f64).sqrt()
            });

        let fitted = vec_to_params(&best_x, &initial);
        assert!(iters > 10);
        assert!(
            rmse_after < rmse_before * 0.25,
            "expected substantial RMSE drop: before={rmse_before}, after={rmse_after}"
        );
        assert!(
            rmse_after < 0.08,
            "expected converged RMSE < 0.08, got {rmse_after}"
        );
        // Verify fitted parameters stayed safely within bounds
        for (val, (lo, hi)) in params_to_vec(&fitted).into_iter().zip(&bounds) {
            assert!(val >= *lo && val <= *hi);
        }
    }

    fn test_component_robot_spec() -> SimRobotSpec {
        use ozton_sim_core::{
            BatteryDeviceSpec, BatteryModelSpec, BodySpec, BrainDeviceSpec, ColliderShape,
            ColliderSpec, DrivetrainOrigin, FootprintSpec, MotorGearset, MotorSpec,
            SIM_SPEC_SCHEMA_VERSION, SpecSource, WheelSurfaceKind, add_wheel_assembly,
        };
        let mut bodies = vec![BodySpec {
            id: "chassis".into(),
            name: "Chassis".into(),
            is_chassis: true,
            mass_kg: 5.5,
            com_local_m: [0.0, 0.0, 0.12],
            inertia_diag_kg_m2: [0.20, 0.22, 0.32],
            initial_pos_local_m: [0.0; 3],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0, 0.0, 0.16],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box {
                    half_extents_m: [0.18, 0.18, 0.12],
                },
                friction: 0.25,
                restitution: 0.12,
                is_sensor: false,
                surface: ColliderSurface::Standard,
            }],
            mesh_node: None,
        }];
        let mut joints = Vec::new();
        let mut motors = Vec::new();
        let r = 0.0508;
        for (id, port, pos, rev) in [
            ("fl", 11, [-0.16, 0.12, r], true),
            ("fr", 18, [0.16, 0.12, r], false),
        ] {
            let jid = add_wheel_assembly(
                &mut bodies,
                &mut joints,
                id,
                id,
                "chassis",
                pos,
                [-1.0, 0.0, 0.0],
                r,
                0.025,
                0.10,
                ColliderSurface::AnisotropicWheel {
                    kind: WheelSurfaceKind::Traction,
                    spin_axis_local: [-1.0, 0.0, 0.0],
                    radius_m: r,
                    mu_long: None,
                    mu_lat: None,
                },
            );
            motors.push(MotorSpec {
                id: format!("m_{port}"),
                name: id.into(),
                port,
                gearset: MotorGearset::Green,
                reversed: rev,
                firmware_reversed: rev,
                joint_id: Some(jid),
            });
        }
        for (id, pos) in [("rl", [-0.16, -0.12, r]), ("rr", [0.16, -0.12, r])] {
            add_wheel_assembly(
                &mut bodies,
                &mut joints,
                id,
                id,
                "chassis",
                pos,
                [-1.0, 0.0, 0.0],
                r,
                0.025,
                0.09,
                ColliderSurface::AnisotropicWheel {
                    kind: WheelSurfaceKind::Omni,
                    spin_axis_local: [-1.0, 0.0, 0.0],
                    radius_m: r,
                    mu_long: None,
                    mu_lat: None,
                },
            );
        }
        SimRobotSpec {
            components: Default::default(),
            schema_version: SIM_SPEC_SCHEMA_VERSION,
            name: "Calib Bot".into(),
            source: SpecSource::Custom,
            drivetrain_origin: DrivetrainOrigin::default(),
            footprint: FootprintSpec::default(),
            physics: PhysicsParams::default(),
            brain: Some(BrainDeviceSpec::default()),
            battery: Some(BatteryDeviceSpec {
                model: BatteryModelSpec::default(),
                ..Default::default()
            }),
            bodies,
            joints,
            motors,
            connections: Vec::new(),
            sensors: Vec::new(),
            device_bindings: Default::default(),
            cad: None,
            start_poses: BTreeMap::new(),
        }
    }

    #[test]
    fn calibrate_from_sessions_handles_motor_drive_imu_and_drive_only() {
        let spec = test_component_robot_spec();

        // Build synthetic binary log with MOTOR + DRIVE + IMU rows
        let mut bytes = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for step in 0..20 {
            let t = step as f64 * 0.01;
            let (volts, vel) = if step < 12 {
                (9.0, (step as f64 / 12.0) * 1.2)
            } else {
                (0.0, (1.2 - (step - 12) as f64 * 0.06).max(0.0))
            };
            let pos = vel * t * 0.5;
            wire::encode_typed(
                &mut frame,
                "DRIVE",
                Some(Duration::from_secs_f64(t)),
                [
                    ("left_m", WireValue::Number(pos)),
                    ("right_m", WireValue::Number(pos)),
                    ("left_mps", WireValue::Number(vel)),
                    ("right_mps", WireValue::Number(vel)),
                ],
            )
            .expect("encode DRIVE");
            bytes.extend_from_slice(&frame);

            wire::encode_typed(
                &mut frame,
                "IMU",
                Some(Duration::from_secs_f64(t)),
                [
                    ("port", WireValue::Unsigned(15)),
                    ("rate_z_dps", WireValue::Number(0.0)),
                ],
            )
            .expect("encode IMU");
            bytes.extend_from_slice(&frame);

            for port in [11u64, 12, 13, 18, 19, 20] {
                wire::encode_typed(
                    &mut frame,
                    "MOTOR",
                    Some(Duration::from_secs_f64(t)),
                    [
                        ("port", WireValue::Unsigned(port)),
                        ("measured_v", WireValue::Number(volts)),
                        ("brake_mode", WireValue::Text("sdk_0")),
                    ],
                )
                .expect("encode MOTOR");
                bytes.extend_from_slice(&frame);
            }
        }

        let sessions = log::parse(&bytes[..]).expect("parse full log");
        let cfg = CalibrationConfig {
            max_iterations: 4,
            holdout_fraction: 0.25,
            seed: 42,
        };
        let report = calibrate_from_sessions(&spec, &sessions, &cfg).expect("calibrate full log");
        assert!(report.samples_used >= 10);
        assert!(report.iterations > 0);
        assert!(report.train_rmse_before.is_finite());
        assert!(report.train_rmse_after <= report.train_rmse_before + 1e-9);
        assert!(report.holdout_rmse_after.is_finite());

        // Now test DRIVE-only log (no MOTOR, no IMU)
        let mut drive_only = wire::FILE_HEADER.to_vec();
        for step in 0..16 {
            let t = step as f64 * 0.01;
            let vel = if step < 9 {
                (step as f64 / 9.0) * 1.0
            } else {
                (1.0 - (step - 9) as f64 * 0.06).max(0.0)
            };
            wire::encode_typed(
                &mut frame,
                "DRIVE",
                Some(Duration::from_secs_f64(t)),
                [
                    ("left_m", WireValue::Number(vel * t * 0.5)),
                    ("right_m", WireValue::Number(vel * t * 0.5)),
                    ("left_mps", WireValue::Number(vel)),
                    ("right_mps", WireValue::Number(vel)),
                ],
            )
            .expect("encode DRIVE");
            drive_only.extend_from_slice(&frame);
        }
        let drive_sessions = log::parse(&drive_only[..]).expect("parse DRIVE-only");
        let drive_report =
            calibrate_from_sessions(&spec, &drive_sessions, &cfg).expect("calibrate DRIVE-only");
        assert!(drive_report.samples_used >= 8);
        assert!(drive_report.train_rmse_after <= drive_report.train_rmse_before + 1e-9);
    }
}
