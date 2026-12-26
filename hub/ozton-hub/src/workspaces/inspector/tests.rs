//! Unit tests for trace span extraction, profiler percentile math, auton fault detection,
//! and console indexing/JSON export.

use std::{collections::BTreeSet, time::Duration};

use ozton_log as wire;

use super::{
    console_model::{
        build_console_entries, flatten_console_items, row_to_json, ConsoleCategory, ConsoleFlatItem,
    },
    profiler_model::{
        detect_auton_faults, extract_profile_rows, percentile_sorted, FaultKind, FaultSeverity,
    },
    trace_model::{extract_trace, SpanStatus, TraceLane},
};
use crate::log::{FieldValue, Row, Session};

fn make_row(kind: &str, time_ms: u64, fields: &[(&str, FieldValue<'_>)], ordinal: usize) -> Row {
    let mut frame = Vec::new();
    let time = Duration::from_millis(time_ms);
    if kind == "ROBOT_POSE" {
        let pose = wire::RobotPose::from_fields(|key| {
            fields
                .iter()
                .find_map(|(name, value)| (*name == key).then_some(*value))
        })
        .expect("robot pose fields");
        let extra = fields
            .iter()
            .copied()
            .filter(|(name, _)| !matches!(*name, "method" | "x_m" | "y_m" | "heading_rad"));
        pose.encode(&mut frame, time, extra)
            .expect("encode robot pose");
    } else {
        wire::encode(&mut frame, kind, Some(time), fields.iter().copied())
            .expect("encode wire frame");
    }
    let mut decoder = wire::Decoder::default();
    decoder.push(&frame);
    let packet = decoder.next().expect("decode wire frame");
    Row::from_packet(&packet, ordinal)
}

type RecordedRow<'a> = (&'a str, u64, Vec<(&'a str, FieldValue<'a>)>);

fn build_session(specs: Vec<RecordedRow<'_>>) -> Session {
    let rows = specs
        .into_iter()
        .enumerate()
        .map(|(i, (kind, t_ms, fields))| make_row(kind, t_ms, &fields, i + 1))
        .collect();
    Session::from_rows(rows, 0)
}

#[test]
fn percentile_sorted_handles_edge_cases_and_interpolation() {
    assert_eq!(percentile_sorted(&[], 95.0), 0.0);
    assert_eq!(percentile_sorted(&[4.2], 95.0), 4.2);

    let vals = [1.0, 2.0, 3.0, 4.0, 5.0];
    assert!((percentile_sorted(&vals, 0.0) - 1.0).abs() < 1e-9);
    assert!((percentile_sorted(&vals, 50.0) - 3.0).abs() < 1e-9);
    assert!((percentile_sorted(&vals, 100.0) - 5.0).abs() < 1e-9);
    // pos = 0.95 * 4 = 3.8 => 4.0 + 0.8 * (5.0 - 4.0) = 4.8
    assert!((percentile_sorted(&vals, 95.0) - 4.8).abs() < 1e-9);

    let hundred: Vec<f64> = (1..=100).map(|v| v as f64).collect();
    assert!((percentile_sorted(&hundred, 95.0) - 95.05).abs() < 1e-6);
}

#[test]
fn trace_extracts_mode_route_path_and_localization_spans() {
    let session = build_session(vec![
        (
            "COMPETITION_STATUS",
            0,
            vec![
                ("source", FieldValue::Text("field")),
                ("mode", FieldValue::Text("autonomous")),
            ],
        ),
        (
            "LOCALIZATION_REGISTER",
            100,
            vec![
                ("start_x_m", FieldValue::Number(0.5)),
                ("start_y_m", FieldValue::Number(-0.5)),
                ("start_heading_rad", FieldValue::Number(0.0)),
            ],
        ),
        (
            "ROUTE_START",
            200,
            vec![("route", FieldValue::Text("left_rush"))],
        ),
        (
            "PATH_PLAN",
            300,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("length_m", FieldValue::Number(1.5)),
                ("duration_s", FieldValue::Number(1.2)),
                ("guidance", FieldValue::Text("PurePursuit")),
            ],
        ),
        (
            "PATH_SAMPLE",
            300,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("sample_index", FieldValue::Unsigned(0)),
                ("progress_m", FieldValue::Number(0.0)),
                ("speed_mps", FieldValue::Number(1.6)),
            ],
        ),
        (
            "PATH_TICK",
            500,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("progress_m", FieldValue::Number(0.6)),
                ("forward_mps", FieldValue::Number(1.35)),
                ("cross_m", FieldValue::Number(0.032)),
                ("heading_error_rad", FieldValue::Number(0.08)),
                ("error_m", FieldValue::Number(0.9)),
                ("dt_us", FieldValue::Unsigned(10_000)),
            ],
        ),
        (
            "MOTOR",
            600,
            vec![
                ("port", FieldValue::Unsigned(1)),
                ("current_limited", FieldValue::Unsigned(1)),
                ("request_v", FieldValue::Number(12.0)),
            ],
        ),
        (
            "PATH_TICK",
            900,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("progress_m", FieldValue::Number(1.48)),
                ("forward_mps", FieldValue::Number(0.4)),
                ("cross_m", FieldValue::Number(0.015)),
                ("heading_error_rad", FieldValue::Number(0.02)),
                ("error_m", FieldValue::Number(0.02)),
                ("dt_us", FieldValue::Unsigned(10_000)),
            ],
        ),
        (
            "PATH_END",
            1000,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("state", FieldValue::Text("complete")),
            ],
        ),
        ("DSR", 1100, vec![("status", FieldValue::Text("applied"))]),
        (
            "ROUTE_END",
            1200,
            vec![
                ("route", FieldValue::Text("left_rush")),
                ("outcome", FieldValue::Text("complete")),
            ],
        ),
        (
            "COMPETITION_STATUS",
            1500,
            vec![
                ("source", FieldValue::Text("field")),
                ("mode", FieldValue::Text("driver_control")),
            ],
        ),
    ]);

    let trace = extract_trace(&session);
    assert!(trace.has_ozton_calls);

    let modes: Vec<_> = trace
        .spans
        .iter()
        .filter(|s| s.lane == TraceLane::Mode)
        .collect();
    assert_eq!(modes.len(), 2);
    assert_eq!(modes[0].label, "AUTON");
    assert_eq!(modes[1].label, "DRIVER");

    let routes: Vec<_> = trace
        .spans
        .iter()
        .filter(|s| s.lane == TraceLane::Route)
        .collect();
    assert_eq!(routes.len(), 1);
    assert_eq!(routes[0].label, "Route: left_rush");
    assert_eq!(routes[0].status, SpanStatus::Ok);
    assert!((routes[0].duration_s() - 1.0).abs() < 1e-6);

    let paths: Vec<_> = trace
        .spans
        .iter()
        .filter(|s| s.lane == TraceLane::Motion)
        .collect();
    assert_eq!(paths.len(), 1);
    let path = paths[0];
    assert_eq!(path.metrics.path_id, Some(1));
    assert_eq!(path.metrics.planned_peak_speed_mps, Some(1.6));
    assert_eq!(path.metrics.actual_peak_speed_mps, Some(1.35));
    assert!((path.metrics.peak_cross_track_mm.unwrap() - 32.0).abs() < 1e-6);
    assert_eq!(path.metrics.motor_sat_count, 1);
    assert_eq!(path.status, SpanStatus::Ok);

    // At t = 0.6s, span_for_timestamp should select the innermost Motion span over Route/Mode.
    let picked = trace.span_for_timestamp(0.6).expect("span at 0.6s");
    assert_eq!(trace.spans[picked].lane, TraceLane::Motion);

    let locs: Vec<_> = trace
        .spans
        .iter()
        .filter(|s| s.lane == TraceLane::Localization)
        .collect();
    assert_eq!(locs.len(), 2);
}

#[test]
fn trace_falls_back_cleanly_without_ozton_route_or_path_records() {
    let session = build_session(vec![
        (
            "ROBOT_POSE",
            0,
            vec![
                ("method", FieldValue::Text("truth")),
                ("x_m", FieldValue::Number(0.0)),
                ("y_m", FieldValue::Number(0.0)),
                ("heading_rad", FieldValue::Number(0.0)),
                ("vx_mps", FieldValue::Number(0.0)),
                ("vy_mps", FieldValue::Number(1.2)),
            ],
        ),
        (
            "ROBOT_POSE",
            200,
            vec![
                ("method", FieldValue::Text("truth")),
                ("x_m", FieldValue::Number(0.0)),
                ("y_m", FieldValue::Number(0.24)),
                ("heading_rad", FieldValue::Number(0.0)),
                ("vx_mps", FieldValue::Number(0.0)),
                ("vy_mps", FieldValue::Number(1.4)),
            ],
        ),
        (
            "MOTOR",
            100,
            vec![
                ("port", FieldValue::Unsigned(2)),
                ("request_v", FieldValue::Number(9.5)),
            ],
        ),
        (
            "MOTOR",
            300,
            vec![
                ("port", FieldValue::Unsigned(2)),
                ("request_v", FieldValue::Number(10.0)),
            ],
        ),
    ]);

    let trace = extract_trace(&session);
    assert!(!trace.has_ozton_calls);
    assert!(
        trace.spans.iter().any(|s| s.lane == TraceLane::Fallback),
        "expected fallback motion/motor spans when no Ozton path/route records exist"
    );
}

#[test]
fn profiler_aggregates_profile_stages_and_path_tick_dt() {
    let session = build_session(vec![
        (
            "PROFILE",
            1000,
            vec![
                ("stage", FieldValue::Text("Localization")),
                ("count", FieldValue::Unsigned(100)),
                ("total_us", FieldValue::Unsigned(650_000)),
                ("mean_us", FieldValue::Number(6500.0)),
                ("max_us", FieldValue::Unsigned(9200)),
                ("p95_upper_us", FieldValue::Unsigned(8000)),
                ("over_budget", FieldValue::Unsigned(0)),
            ],
        ),
        (
            "PROFILE",
            2000,
            vec![
                ("stage", FieldValue::Text("Localization")),
                ("count", FieldValue::Unsigned(100)),
                ("total_us", FieldValue::Unsigned(850_000)),
                ("mean_us", FieldValue::Number(8500.0)),
                ("max_us", FieldValue::Unsigned(12400)),
                ("p95_upper_us", FieldValue::Unsigned(11000)),
                ("over_budget", FieldValue::Unsigned(3)),
            ],
        ),
        (
            "PATH_TICK",
            100,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("dt_us", FieldValue::Unsigned(10_000)),
            ],
        ),
        (
            "PATH_TICK",
            110,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("dt_us", FieldValue::Unsigned(10_000)),
            ],
        ),
        (
            "PATH_TICK",
            130,
            vec![
                ("path_id", FieldValue::Unsigned(1)),
                ("dt_us", FieldValue::Unsigned(20_000)),
            ],
        ),
    ]);

    let rows = extract_profile_rows(&session);
    assert_eq!(rows.len(), 2);

    let dt_row = rows
        .iter()
        .find(|r| r.stage == "PATH_TICK.dt_us")
        .expect("PATH_TICK.dt_us row");
    assert_eq!(dt_row.samples, 3);
    assert_eq!(dt_row.over_budget, 1);
    assert!((dt_row.max_ms - 20.0).abs() < 1e-6);
    assert!(dt_row.budget_pct > 100.0);

    let loc_row = rows
        .iter()
        .find(|r| r.stage == "Localization")
        .expect("Localization stage row");
    assert_eq!(loc_row.samples, 200);
    assert!((loc_row.avg_ms - 7.5).abs() < 1e-6);
    assert!((loc_row.max_ms - 12.4).abs() < 1e-6);
    assert_eq!(loc_row.over_budget, 3);
}

#[test]
fn auton_fault_detector_identifies_all_fault_classes_and_ignores_legitimate_resets() {
    let session = build_session(vec![
        (
            "COMPETITION_STATUS",
            0,
            vec![
                ("source", FieldValue::Text("field")),
                ("mode", FieldValue::Text("autonomous")),
            ],
        ),
        // Motor current limit + over temp on Port 3
        (
            "MOTOR",
            100,
            vec![
                ("port", FieldValue::Unsigned(3)),
                ("current_a", FieldValue::Number(2.5)),
                ("temp_c", FieldValue::Number(66.0)),
                ("current_limited", FieldValue::Unsigned(1)),
                ("over_temp", FieldValue::Unsigned(1)),
            ],
        ),
        // Path #7: high cross-track (>50mm), high heading (>10 deg), loop overrun (>15ms), failed end
        ("PATH_PLAN", 200, vec![("path_id", FieldValue::Unsigned(7))]),
        (
            "PATH_TICK",
            250,
            vec![
                ("path_id", FieldValue::Unsigned(7)),
                ("cross_m", FieldValue::Number(0.085)),
                ("heading_error_rad", FieldValue::Number(0.30)), // ~17.2 deg
                ("dt_us", FieldValue::Unsigned(18_500)),
            ],
        ),
        (
            "PATH_END",
            300,
            vec![
                ("path_id", FieldValue::Unsigned(7)),
                ("state", FieldValue::Text("failed")),
                ("reason", FieldValue::Text("timeout")),
            ],
        ),
        // Legitimate registration jump at 400ms (must NOT trigger LocalizationJump)
        (
            "ROBOT_POSE",
            350,
            vec![
                ("method", FieldValue::Text("estimated")),
                ("x_m", FieldValue::Number(0.0)),
                ("y_m", FieldValue::Number(0.0)),
                ("heading_rad", FieldValue::Number(0.0)),
            ],
        ),
        (
            "LOCALIZATION_REGISTER",
            400,
            vec![
                ("start_x_m", FieldValue::Number(1.0)),
                ("start_y_m", FieldValue::Number(1.0)),
                ("start_heading_rad", FieldValue::Number(0.0)),
            ],
        ),
        (
            "ROBOT_POSE",
            400,
            vec![
                ("method", FieldValue::Text("estimated")),
                ("x_m", FieldValue::Number(1.0)),
                ("y_m", FieldValue::Number(1.0)),
                ("heading_rad", FieldValue::Number(0.0)),
            ],
        ),
        // Unexplained localization jump at 450ms (+0.40m in 50ms) -> MUST trigger LocalizationJump
        (
            "ROBOT_POSE",
            450,
            vec![
                ("method", FieldValue::Text("estimated")),
                ("x_m", FieldValue::Number(1.4)),
                ("y_m", FieldValue::Number(1.0)),
                ("heading_rad", FieldValue::Number(0.0)),
            ],
        ),
        // Truth pose at 450ms diverged > 75mm + wheel slip + collision
        (
            "ROBOT_POSE",
            450,
            vec![
                ("method", FieldValue::Text("truth")),
                ("x_m", FieldValue::Number(1.0)),
                ("y_m", FieldValue::Number(1.0)),
                ("heading_rad", FieldValue::Number(0.0)),
                ("slip_left_mps", FieldValue::Number(0.62)),
                ("colliding", FieldValue::Bool(true)),
            ],
        ),
        // Smart Port read_ok=false + stale dropout (>1.0s gap) on Port 12
        (
            "DISTANCE_PACKET",
            500,
            vec![
                ("port", FieldValue::Unsigned(12)),
                ("read_ok", FieldValue::Bool(false)),
            ],
        ),
        (
            "DISTANCE_PACKET",
            600,
            vec![
                ("port", FieldValue::Unsigned(12)),
                ("read_ok", FieldValue::Bool(true)),
            ],
        ),
        (
            "DISTANCE_PACKET",
            2200,
            vec![
                ("port", FieldValue::Unsigned(12)),
                ("read_ok", FieldValue::Bool(true)),
            ],
        ),
    ]);

    let faults = detect_auton_faults(&session);
    let kinds: Vec<FaultKind> = faults.iter().map(|f| f.kind).collect();

    assert!(kinds.contains(&FaultKind::MotorCurrentLimit));
    assert!(kinds.contains(&FaultKind::MotorOverTemp));
    assert!(kinds.contains(&FaultKind::PathFailure));
    assert!(kinds.contains(&FaultKind::HighCrossTrackError));
    assert!(kinds.contains(&FaultKind::HighHeadingError));
    assert!(kinds.contains(&FaultKind::LoopTimingOverrun));
    assert!(kinds.contains(&FaultKind::LocalizationDivergence));
    assert!(kinds.contains(&FaultKind::WheelSlip));
    assert!(kinds.contains(&FaultKind::Collision));
    assert!(kinds.contains(&FaultKind::PortReadFailure));
    assert!(kinds.contains(&FaultKind::StaleSensorDropout));

    // Exactly one LocalizationJump (at 0.45s), NOT at the 0.40s LOCALIZATION_REGISTER
    let jumps: Vec<_> = faults
        .iter()
        .filter(|f| f.kind == FaultKind::LocalizationJump)
        .collect();
    assert_eq!(jumps.len(), 1);
    assert!((jumps[0].timestamp_s - 0.45).abs() < 1e-6);
    assert_eq!(jumps[0].severity, FaultSeverity::Error);
}

#[test]
fn console_filters_expands_inline_and_serializes_json() {
    let session = build_session(vec![
        (
            "PATH_END",
            500,
            vec![
                ("path_id", FieldValue::Unsigned(2)),
                ("state", FieldValue::Text("failed")),
                ("reason", FieldValue::Text("stalled")),
            ],
        ),
        (
            "COMPETITION_STATUS",
            1000,
            vec![
                ("source", FieldValue::Text("field")),
                ("mode", FieldValue::Text("autonomous")),
            ],
        ),
    ]);

    let entries = build_console_entries(&session);
    assert_eq!(entries.len(), 2);

    let err_only = flatten_console_items(
        &session,
        &entries,
        ConsoleCategory::Errors,
        "",
        &BTreeSet::new(),
    );
    assert_eq!(err_only.len(), 1);

    let mut expanded = BTreeSet::new();
    expanded.insert(entries[0].row_index);
    let flat = flatten_console_items(
        &session,
        &entries,
        ConsoleCategory::Errors,
        "stalled",
        &expanded,
    );
    assert!(matches!(flat[0], ConsoleFlatItem::Entry(_)));
    assert!(matches!(flat[1], ConsoleFlatItem::Actions { .. }));
    assert!(flat.len() >= 4, "expanded fields must appear inline");

    let json_text = row_to_json(&session.rows[entries[0].row_index]);
    let parsed: serde_json::Value = serde_json::from_str(&json_text).expect("valid JSON");
    assert_eq!(parsed["kind"], "PATH_END");
    assert_eq!(parsed["fields"]["reason"], "stalled");
}
