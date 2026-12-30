//! Timing profiler aggregation and automated autonomous fault diagnostics.

use std::collections::BTreeMap;

use crate::{
    log::{FieldValue, Session},
    scene, sim_events,
};

pub(crate) const NOMINAL_INTERVAL_MS: f64 = 10.0;
const CROSS_TRACK_FAULT_M: f64 = 0.050;
const HEADING_FAULT_DEG: f64 = 10.0;
const LOC_DIVERGENCE_M: f64 = 0.075;
const LOC_JUMP_M: f64 = 0.100;
const WHEEL_SLIP_FAULT_MPS: f64 = 0.35;
const INTERVAL_WARNING_US: f64 = 15_000.0;
const STALE_SENSOR_GAP_S: f64 = 1.0;

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ProfileStageRow {
    pub(crate) stage: String,
    pub(crate) windows: Option<usize>,
    pub(crate) deadline: Option<(u64, u64)>,
    pub(crate) samples: u64,
    pub(crate) avg_ms: f64,
    pub(crate) p95_ms: f64,
    pub(crate) max_ms: f64,
    pub(crate) over_budget: u64,
    pub(crate) budget_pct: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum FaultSeverity {
    Error,
    Warning,
}

impl FaultSeverity {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Error => "ERR",
            Self::Warning => "WARN",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FaultKind {
    MotorCurrentLimit,
    MotorOverTemp,
    PathFailure,
    HighCrossTrackError,
    HighHeadingError,
    LocalizationJump,
    LocalizationDivergence,
    WheelSlip,
    Collision,
    PortReadFailure,
    StaleSensorDropout,
    LoopTimingOverrun,
}

impl FaultKind {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::MotorCurrentLimit => "Motor Current Limit",
            Self::MotorOverTemp => "Motor Over-Temp",
            Self::PathFailure => "Path Failure",
            Self::HighCrossTrackError => "Cross-Track Error",
            Self::HighHeadingError => "Heading Error",
            Self::LocalizationJump => "Localization Jump",
            Self::LocalizationDivergence => "Pose Divergence",
            Self::WheelSlip => "Wheel Slip",
            Self::Collision => "Collision",
            Self::PortReadFailure => "Port Read Error",
            Self::StaleSensorDropout => "Sensor Dropout",
            Self::LoopTimingOverrun => "Loop Overrun",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct AutonFault {
    pub(crate) timestamp_s: f64,
    pub(crate) end_s: Option<f64>,
    pub(crate) severity: FaultSeverity,
    pub(crate) kind: FaultKind,
    pub(crate) title: String,
    pub(crate) detail: String,
    pub(crate) source_stream: String,
}

/// Computes the `pct` (0..=100) percentile of a pre-sorted non-empty slice using
/// linear interpolation on the `[0, n-1]` index space.
pub(crate) fn percentile_sorted(sorted: &[f64], pct: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    if sorted.len() == 1 {
        return sorted[0];
    }
    let clamped = pct.clamp(0.0, 100.0) / 100.0;
    let pos = clamped * (sorted.len() - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let frac = pos - lo as f64;
    sorted[lo] + (sorted[hi] - sorted[lo]) * frac
}

pub(crate) fn extract_profile_rows(s: &Session) -> Vec<ProfileStageRow> {
    struct StageAcc {
        deadline: Option<(u64, u64)>,
        samples: u64,
        total_us: f64,
        p95_us: Vec<f64>,
        max_us: f64,
        over_budget: u64,
    }

    let mut stages: BTreeMap<String, StageAcc> = BTreeMap::new();
    let mut path_dt_ms: Vec<f64> = Vec::new();
    let mut path_over_budget: u64 = 0;

    for row in &s.rows {
        match row.kind.as_str() {
            "PROFILE" => {
                let stage = row.text("stage");
                if stage.is_empty() {
                    continue;
                }
                let Some(count) = row.unsigned("count").filter(|n| *n > 0) else {
                    continue;
                };
                let Some(total_us) = row
                    .num("total_us")
                    .or_else(|| row.num("mean_us").map(|v| v * count as f64))
                else {
                    continue;
                };
                let (Some(max_us), Some(p95_us)) = (row.num("max_us"), row.num("p95_upper_us"))
                else {
                    continue;
                };
                let range = row
                    .unsigned("budget_min_us")
                    .zip(row.unsigned("budget_max_us"));
                let over = row.unsigned("over_budget").unwrap_or(0);

                let acc = stages.entry(stage.to_owned()).or_insert_with(|| StageAcc {
                    deadline: range,
                    samples: 0,
                    total_us: 0.0,
                    p95_us: Vec::new(),
                    max_us: 0.0,
                    over_budget: 0,
                });
                acc.deadline = acc
                    .deadline
                    .zip(range)
                    .map(|((lo, hi), (min, max))| (lo.min(min), hi.max(max)));
                acc.samples = acc.samples.saturating_add(count);
                acc.total_us += total_us;
                acc.p95_us.push(p95_us);
                acc.max_us = acc.max_us.max(max_us);
                acc.over_budget = acc.over_budget.saturating_add(over);
            }
            "PATH_TICK" => {
                if let Some(dt_us) = row.num("dt_us").filter(|v| v.is_finite() && *v > 0.0) {
                    if dt_us > NOMINAL_INTERVAL_MS * 1000.0 {
                        path_over_budget += 1;
                    }
                    path_dt_ms.push(dt_us / 1000.0);
                }
            }
            _ => {}
        }
    }

    let mut rows: Vec<ProfileStageRow> = stages
        .into_iter()
        .map(|(stage, mut acc)| {
            acc.p95_us.sort_by(f64::total_cmp);
            let avg_ms = (acc.total_us / acc.samples.max(1) as f64) / 1000.0;
            let p95_ms = percentile_sorted(&acc.p95_us, 95.0) / 1000.0;
            let max_ms = acc.max_us / 1000.0;
            ProfileStageRow {
                stage,
                windows: Some(acc.p95_us.len()),
                deadline: acc.deadline,
                samples: acc.samples,
                avg_ms,
                p95_ms,
                max_ms,
                over_budget: acc.over_budget,
                budget_pct: (p95_ms / NOMINAL_INTERVAL_MS) * 100.0,
            }
        })
        .collect();

    if !path_dt_ms.is_empty() {
        let count = path_dt_ms.len() as u64;
        let avg_ms = path_dt_ms.iter().sum::<f64>() / count as f64;
        path_dt_ms.sort_by(f64::total_cmp);
        let p95_ms = percentile_sorted(&path_dt_ms, 95.0);
        let max_ms = *path_dt_ms.last().unwrap_or(&0.0);
        rows.push(ProfileStageRow {
            stage: "PATH_TICK.dt_us".into(),
            windows: None,
            deadline: None,
            samples: count,
            avg_ms,
            p95_ms,
            max_ms,
            over_budget: path_over_budget,
            budget_pct: (p95_ms / NOMINAL_INTERVAL_MS) * 100.0,
        });
    }

    rows.sort_by(|a, b| {
        b.budget_pct
            .total_cmp(&a.budget_pct)
            .then_with(|| b.max_ms.total_cmp(&a.max_ms))
    });
    rows
}

struct Episode {
    start_s: f64,
    end_s: f64,
    peak: f64,
    count: usize,
}

impl Episode {
    fn new(t: f64, val: f64) -> Self {
        Self {
            start_s: t,
            end_s: t,
            peak: val,
            count: 1,
        }
    }

    fn extend(&mut self, t: f64, val: f64) {
        self.end_s = self.end_s.max(t);
        self.peak = self.peak.max(val);
        self.count += 1;
    }
}

pub(crate) fn detect_auton_faults(s: &Session) -> Vec<AutonFault> {
    let mut faults = Vec::new();
    let auton_windows = auton_intervals(s);

    detect_motor_faults(s, &mut faults);
    detect_path_faults(s, &mut faults);
    detect_localization_faults(s, &mut faults);
    detect_physics_faults(s, &auton_windows, &mut faults);
    detect_port_and_sensor_faults(s, &mut faults);
    detect_timing_faults(s, &mut faults);

    faults.sort_by(|a, b| {
        a.timestamp_s
            .total_cmp(&b.timestamp_s)
            .then_with(|| a.severity.cmp(&b.severity))
    });
    faults
}

fn auton_intervals(s: &Session) -> Vec<(f64, f64)> {
    let comp_stream = s.competition_stream();
    let indices = s
        .streams
        .get(comp_stream)
        .or_else(|| s.streams.get("MODE"))
        .map(Vec::as_slice)
        .unwrap_or_default();
    let mut intervals = Vec::new();
    let mut open_start: Option<f64> = None;
    for &idx in indices {
        let row = &s.rows[idx];
        let Some(t) = row.time else { continue };
        let mode = if !row.text("mode").is_empty() {
            row.text("mode")
        } else {
            row.text("state")
        }
        .to_ascii_lowercase();
        if mode.contains("auton") {
            if open_start.is_none() {
                open_start = Some(t);
            }
        } else if let Some(start) = open_start.take() {
            intervals.push((start, t));
        }
    }
    if let Some(start) = open_start {
        intervals.push((start, s.duration.max(start)));
    }
    intervals
}

fn in_auton_or_unscoped(t: f64, auton_windows: &[(f64, f64)]) -> bool {
    if auton_windows.is_empty() {
        return true;
    }
    auton_windows
        .iter()
        .any(|&(start, end)| t >= start - 0.05 && t <= end + 0.05)
}

fn detect_motor_faults(s: &Session, out: &mut Vec<AutonFault>) {
    for (stream, indices) in &s.streams {
        if !stream.starts_with("MOTOR") {
            continue;
        }
        let mut limit_ep: Option<Episode> = None;
        let mut temp_ep: Option<Episode> = None;
        let mut port_label = stream.clone();

        for &idx in indices {
            let row = &s.rows[idx];
            let Some(t) = row.time else { continue };
            if let Some(port) = row.unsigned("port") {
                port_label = format!("Port {port:02}");
            }
            let current = row.num("current_a").unwrap_or(0.0).abs();
            let temp = row.num("temp_c").unwrap_or(0.0);
            let is_limited = row.num("current_limited") == Some(1.0)
                || row.value("current_limited") == Some(FieldValue::Bool(true));
            let is_hot = row.num("over_temp") == Some(1.0)
                || row.value("over_temp") == Some(FieldValue::Bool(true))
                || temp >= 55.0;

            if is_limited {
                match &mut limit_ep {
                    Some(ep) if t - ep.end_s <= 0.5 => ep.extend(t, current),
                    Some(ep) => {
                        push_motor_limit_fault(&port_label, stream, ep, out);
                        limit_ep = Some(Episode::new(t, current));
                    }
                    None => limit_ep = Some(Episode::new(t, current)),
                }
            }
            if is_hot {
                match &mut temp_ep {
                    Some(ep) if t - ep.end_s <= 1.0 => ep.extend(t, temp),
                    Some(ep) => {
                        push_motor_temp_fault(&port_label, stream, ep, out);
                        temp_ep = Some(Episode::new(t, temp));
                    }
                    None => temp_ep = Some(Episode::new(t, temp)),
                }
            }
        }
        if let Some(ep) = &limit_ep {
            push_motor_limit_fault(&port_label, stream, ep, out);
        }
        if let Some(ep) = &temp_ep {
            push_motor_temp_fault(&port_label, stream, ep, out);
        }
    }
}

fn push_motor_limit_fault(port: &str, stream: &str, ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: FaultSeverity::Warning,
        kind: FaultKind::MotorCurrentLimit,
        title: format!("{port} current limited ({:.2} A peak)", ep.peak),
        detail: format!(
            "{} samples over {:.2}s on {stream}",
            ep.count,
            ep.end_s - ep.start_s
        ),
        source_stream: stream.to_owned(),
    });
}

fn push_motor_temp_fault(port: &str, stream: &str, ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: if ep.peak >= 65.0 {
            FaultSeverity::Error
        } else {
            FaultSeverity::Warning
        },
        kind: FaultKind::MotorOverTemp,
        title: format!("{port} over-temperature ({:.1}°C peak)", ep.peak),
        detail: format!(
            "{} samples over {:.2}s on {stream}",
            ep.count,
            ep.end_s - ep.start_s
        ),
        source_stream: stream.to_owned(),
    });
}

fn detect_path_faults(s: &Session, out: &mut Vec<AutonFault>) {
    let mut planned: BTreeMap<u64, f64> = BTreeMap::new();
    let mut ended: BTreeMap<u64, (f64, String, String)> = BTreeMap::new();
    let mut cross_eps: BTreeMap<u64, Episode> = BTreeMap::new();
    let mut dt_ep: Option<Episode> = None;

    for row in &s.rows {
        let Some(t) = row.time else { continue };
        match row.kind.as_str() {
            "PATH_PLAN" => {
                if let Some(id) = row.unsigned("path_id") {
                    planned.entry(id).or_insert(t);
                }
            }
            "PATH_RESULT" => {
                let Some(id) = row.unsigned("path_id") else {
                    continue;
                };
                if row.flag("passed") == Some(false) {
                    out.push(AutonFault {
                        timestamp_s: t,
                        end_s: None,
                        severity: FaultSeverity::Error,
                        kind: FaultKind::PathFailure,
                        title: format!("Path #{id} outside position tolerance"),
                        detail: "Firmware reported passed=false".into(),
                        source_stream: row.identity(),
                    });
                }
                if let Some(angle) = row
                    .num("heading_error_rad")
                    .map(|r| r.abs().to_degrees())
                    .filter(|v| *v > HEADING_FAULT_DEG)
                {
                    out.push(AutonFault{timestamp_s:t,end_s:None,severity:FaultSeverity::Warning,kind:FaultKind::HighHeadingError,
                        title:format!("Path #{id} final heading off by {angle:.1}°"),detail:format!("Final angle exceeds the Hub advisory of {HEADING_FAULT_DEG}°. Firmware grades position separately."),source_stream:row.identity()});
                }
            }
            "PATH_END" => {
                if let Some(id) = row.unsigned("path_id") {
                    ended.insert(
                        id,
                        (
                            t,
                            row.text("state").to_owned(),
                            row.text("reason").to_owned(),
                        ),
                    );
                }
            }
            "PATH_TICK" => {
                let id = row.unsigned("path_id").unwrap_or(0);
                if let Some(cross) = row.num("cross_m").map(f64::abs) {
                    if cross > CROSS_TRACK_FAULT_M {
                        let mm = cross * 1000.0;
                        match cross_eps.get_mut(&id) {
                            Some(ep) if t - ep.end_s <= 0.5 => ep.extend(t, mm),
                            Some(ep) => {
                                push_cross_fault(id, ep, out);
                                *ep = Episode::new(t, mm);
                            }
                            None => {
                                cross_eps.insert(id, Episode::new(t, mm));
                            }
                        }
                    }
                }
                if let Some(dt_us) = row.num("dt_us") {
                    if dt_us > INTERVAL_WARNING_US {
                        let ms = dt_us / 1000.0;
                        match &mut dt_ep {
                            Some(ep) if t - ep.end_s <= 0.5 => ep.extend(t, ms),
                            Some(ep) => {
                                push_loop_dt_fault(ep, out);
                                dt_ep = Some(Episode::new(t, ms));
                            }
                            None => dt_ep = Some(Episode::new(t, ms)),
                        }
                    }
                }
            }
            _ => {}
        }
    }

    for (id, ep) in &cross_eps {
        push_cross_fault(*id, ep, out);
    }
    if let Some(ep) = &dt_ep {
        push_loop_dt_fault(ep, out);
    }

    for (id, start_s) in &planned {
        match ended.get(id) {
            Some((end_t, state, reason)) if state != "complete" => {
                out.push(AutonFault {
                    timestamp_s: *end_t,
                    end_s: None,
                    severity: FaultSeverity::Error,
                    kind: FaultKind::PathFailure,
                    title: format!("Path #{id} ended: {state}"),
                    detail: if reason.is_empty() {
                        format!("Started at {start_s:.3}s, ended with state={state}")
                    } else {
                        format!("Started at {start_s:.3}s, reason={reason}")
                    },
                    source_stream: "PATH_END".into(),
                });
            }
            None => {
                out.push(AutonFault {
                    timestamp_s: *start_s,
                    end_s: None,
                    severity: FaultSeverity::Warning,
                    kind: FaultKind::PathFailure,
                    title: format!("Path #{id} did not complete"),
                    detail: "PATH_PLAN recorded without a matching PATH_END".into(),
                    source_stream: "PATH_PLAN".into(),
                });
            }
            _ => {}
        }
    }
}

fn push_cross_fault(path_id: u64, ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: if ep.peak > 100.0 {
            FaultSeverity::Error
        } else {
            FaultSeverity::Warning
        },
        kind: FaultKind::HighCrossTrackError,
        title: format!("Path #{path_id} cross-track error {:.1} mm", ep.peak),
        detail: format!(
            "Exceeded 50 mm threshold for {} ticks ({:.2}s)",
            ep.count,
            ep.end_s - ep.start_s
        ),
        source_stream: "PATH_TICK".into(),
    });
}

fn push_loop_dt_fault(ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: if ep.peak > 25.0 {
            FaultSeverity::Error
        } else {
            FaultSeverity::Warning
        },
        kind: FaultKind::LoopTimingOverrun,
        title: format!("Long path interval ({:.1} ms peak dt)", ep.peak),
        detail: format!(
            "{} PATH_TICK samples exceeded the 15 ms warning threshold",
            ep.count
        ),
        source_stream: "PATH_TICK".into(),
    });
}

fn detect_localization_faults(s: &Session, out: &mut Vec<AutonFault>) {
    // Collect reset/registration timestamps so legitimate resets aren't flagged as jumps.
    let mut reset_times: Vec<f64> = s
        .rows
        .iter()
        .filter(|r| {
            matches!(
                r.kind.as_str(),
                "LOCALIZATION_REGISTER" | "LOCALIZATION_RESET" | "DSR"
            ) || (r.kind == "LOCALIZATION" && r.text("reset") == "applied")
        })
        .filter_map(|r| r.time)
        .collect();
    reset_times.sort_by(f64::total_cmp);

    // Suppress a displacement only if a reset occurred between its two samples.
    if let Some(samples) = s.pose_tracks.get("ROBOT_POSE [source=robot]") {
        let mut prev: Option<(f64, [f32; 2])> = None;
        for sample in samples {
            let Some(pos) = sample.position else { continue };
            if let Some((pt, ppos)) = prev {
                let dt = sample.time - pt;
                if dt > 0.0 && dt <= 0.15 {
                    let jump_m = ((pos[0] - ppos[0]).hypot(pos[1] - ppos[1])) as f64;
                    // Ignore physical high speed (>5 m/s implies a localization jump)
                    let expected_max_m = (dt * 4.0).max(LOC_JUMP_M);
                    let reset_after_previous = reset_times.partition_point(|&time| time <= pt);
                    let crossed_reset = reset_times
                        .get(reset_after_previous)
                        .is_some_and(|&time| time <= sample.time);
                    if jump_m > expected_max_m && !crossed_reset {
                        out.push(AutonFault {
                            timestamp_s: sample.time,
                            end_s: None,
                            severity: FaultSeverity::Error,
                            kind: FaultKind::LocalizationJump,
                            title: format!("Localization jump ({:.0} mm in {:.0} ms)", jump_m * 1000.0, dt * 1000.0),
                            detail: format!(
                                "Pose jumped from ({:.3}, {:.3}) to ({:.3}, {:.3}) m without a reset",
                                ppos[0], ppos[1], pos[0], pos[1]
                            ),
                            source_stream: "ROBOT_POSE [source=robot]".into(),
                        });
                    }
                }
            }
            prev = Some((sample.time, pos));
        }
    }

    // 2. Truth vs Estimate divergence (> 75 mm)
    if let Some(indices) = s.streams.get(sim_events::TRUTH_POSE_STREAM) {
        let mut div_ep: Option<Episode> = None;
        for &idx in indices {
            let row = &s.rows[idx];
            let Some(t) = row.time else { continue };
            let Some(tr) = row.robot_pose() else { continue };
            let Some(est) = scene::estimate_at(s, t) else {
                continue;
            };
            let err_m = (est.x as f64 - tr.x_m).hypot(est.y as f64 - tr.y_m);
            if err_m > LOC_DIVERGENCE_M {
                let mm = err_m * 1000.0;
                match &mut div_ep {
                    Some(ep) if t - ep.end_s <= 0.5 => ep.extend(t, mm),
                    Some(ep) => {
                        push_divergence_fault(ep, out);
                        div_ep = Some(Episode::new(t, mm));
                    }
                    None => div_ep = Some(Episode::new(t, mm)),
                }
            }
        }
        if let Some(ep) = &div_ep {
            push_divergence_fault(ep, out);
        }
    }
}

fn push_divergence_fault(ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: if ep.peak > 150.0 {
            FaultSeverity::Error
        } else {
            FaultSeverity::Warning
        },
        kind: FaultKind::LocalizationDivergence,
        title: format!("Est vs Truth divergence ({:.1} mm peak)", ep.peak),
        detail: format!(
            "Exceeded 75 mm for {:.2}s ({} samples)",
            ep.end_s - ep.start_s,
            ep.count
        ),
        source_stream: sim_events::TRUTH_POSE_STREAM.into(),
    });
}

fn detect_physics_faults(s: &Session, auton_windows: &[(f64, f64)], out: &mut Vec<AutonFault>) {
    let Some(indices) = s.streams.get(sim_events::TRUTH_POSE_STREAM) else {
        return;
    };
    let mut slip_ep: Option<Episode> = None;
    let mut coll_ep: Option<Episode> = None;

    for &idx in indices {
        let row = &s.rows[idx];
        let Some(t) = row.time else { continue };
        let in_auton = in_auton_or_unscoped(t, auton_windows);
        if !in_auton {
            continue;
        }
        let slip = row
            .num("slip_left_mps")
            .unwrap_or(0.0)
            .abs()
            .max(row.num("slip_right_mps").unwrap_or(0.0).abs());
        if slip > WHEEL_SLIP_FAULT_MPS {
            match &mut slip_ep {
                Some(ep) if t - ep.end_s <= 0.4 => ep.extend(t, slip),
                Some(ep) => {
                    push_slip_fault(ep, out);
                    slip_ep = Some(Episode::new(t, slip));
                }
                None => slip_ep = Some(Episode::new(t, slip)),
            }
        }
        let colliding = row.value("colliding") == Some(FieldValue::Bool(true))
            || row.text("colliding") == "true"
            || row.num("colliding").is_some_and(|v| v > 0.5);
        if colliding {
            match &mut coll_ep {
                Some(ep) if t - ep.end_s <= 0.4 => ep.extend(t, 1.0),
                Some(ep) => {
                    push_collision_fault(ep, out);
                    coll_ep = Some(Episode::new(t, 1.0));
                }
                None => coll_ep = Some(Episode::new(t, 1.0)),
            }
        }
    }
    if let Some(ep) = &slip_ep {
        push_slip_fault(ep, out);
    }
    if let Some(ep) = &coll_ep {
        push_collision_fault(ep, out);
    }
}

fn push_slip_fault(ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: FaultSeverity::Warning,
        kind: FaultKind::WheelSlip,
        title: format!("Wheel slip spike ({:.2} m/s peak)", ep.peak),
        detail: format!(
            "Exceeded 0.35 m/s during autonomous ({} samples, {:.2}s)",
            ep.count,
            ep.end_s - ep.start_s
        ),
        source_stream: sim_events::TRUTH_POSE_STREAM.into(),
    });
}

fn push_collision_fault(ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: FaultSeverity::Warning,
        kind: FaultKind::Collision,
        title: format!(
            "Collision contact ({:.2}s)",
            (ep.end_s - ep.start_s).max(0.01)
        ),
        detail: format!(
            "Physical contact detected during autonomous ({} ticks)",
            ep.count
        ),
        source_stream: sim_events::TRUTH_POSE_STREAM.into(),
    });
}

fn detect_port_and_sensor_faults(s: &Session, out: &mut Vec<AutonFault>) {
    for (&port, streams) in &s.port_streams {
        for stream in streams {
            let Some(indices) = s.streams.get(stream) else {
                continue;
            };
            let mut read_ep: Option<Episode> = None;
            let mut prev_t: Option<f64> = None;
            for &idx in indices {
                let row = &s.rows[idx];
                let Some(t) = row.time else { continue };
                let read_failed = row.value("read_ok") == Some(FieldValue::Bool(false))
                    || row.text("read_ok") == "false"
                    || row.num("read_ok") == Some(0.0);
                if read_failed {
                    match &mut read_ep {
                        Some(ep) if t - ep.end_s <= 0.5 => ep.extend(t, 1.0),
                        Some(ep) => {
                            push_port_read_fault(port, stream, ep, out);
                            read_ep = Some(Episode::new(t, 1.0));
                        }
                        None => read_ep = Some(Episode::new(t, 1.0)),
                    }
                }
                if let Some(pt) = prev_t {
                    let gap = t - pt;
                    if gap > STALE_SENSOR_GAP_S && indices.len() >= 3 {
                        out.push(AutonFault {
                            timestamp_s: pt,
                            end_s: Some(t),
                            severity: FaultSeverity::Warning,
                            kind: FaultKind::StaleSensorDropout,
                            title: format!("Port {port:02} sensor dropout ({gap:.2}s gap)"),
                            detail: format!("No packets on {stream} from {pt:.3}s to {t:.3}s"),
                            source_stream: stream.clone(),
                        });
                    }
                }
                prev_t = Some(t);
            }
            if let Some(ep) = &read_ep {
                push_port_read_fault(port, stream, ep, out);
            }
        }
    }
}

fn push_port_read_fault(port: u8, stream: &str, ep: &Episode, out: &mut Vec<AutonFault>) {
    out.push(AutonFault {
        timestamp_s: ep.start_s,
        end_s: (ep.end_s > ep.start_s).then_some(ep.end_s),
        severity: FaultSeverity::Error,
        kind: FaultKind::PortReadFailure,
        title: format!("Port {port:02} read_ok=false ({} failures)", ep.count),
        detail: format!("Smart Port read failure on {stream}"),
        source_stream: stream.to_owned(),
    });
}

fn detect_timing_faults(s: &Session, out: &mut Vec<AutonFault>) {
    for row in &s.rows {
        if row.kind != "PROFILE" {
            continue;
        }
        let Some(t) = row.time else { continue };
        let over = row.unsigned("over_budget").unwrap_or(0);
        let max_ms = row.num("max_us").map(|v| v / 1000.);
        if over > 0 {
            let stage = row.text("stage");
            out.push(AutonFault {
                timestamp_s: t,
                end_s: None,
                severity: if max_ms.is_some_and(|v| v > 20.) {
                    FaultSeverity::Error
                } else {
                    FaultSeverity::Warning
                },
                kind: FaultKind::LoopTimingOverrun,
                title: format!("{stage} exceeded its recorded deadline"),
                detail: format!("{over} over-budget samples reported in PROFILE window"),
                source_stream: row.identity(),
            });
        }
    }
}
