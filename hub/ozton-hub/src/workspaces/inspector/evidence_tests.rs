use std::time::Duration;

use ozton_log::{Decoder, Value::*};

use super::{
    console_model::summarize_row,
    profiler_model::{detect_auton_faults, extract_profile_rows, FaultKind},
    trace_model::{extract_trace, SpanStatus},
};
use crate::log::{Row, Session};

fn packet<const N: usize>(ms: u64, kind: &str, fields: [(&str, ozton_log::Value<'_>); N]) -> Row {
    let mut frame = Vec::new();
    ozton_log::encode(&mut frame, kind, Some(Duration::from_millis(ms)), fields).unwrap();
    let mut decoder = Decoder::default();
    decoder.push(&frame);
    Row::from_packet(&decoder.next().unwrap(), ms as usize)
}

#[test]
fn a_turn_is_graded_by_the_terminal_result() {
    let id = ("path_id", Unsigned(1));
    for (passed, status) in [
        (Some(true), SpanStatus::Ok),
        (Some(false), SpanStatus::Failed),
        (None, SpanStatus::Ungraded),
    ] {
        let mut rows = vec![
            packet(0, "PATH_PLAN", [id, ("reverse", Bool(true))]),
            packet(
                1,
                "PATH_TICK",
                [
                    id,
                    ("heading_error_rad", Number(std::f64::consts::FRAC_PI_2)),
                ],
            ),
            packet(
                2,
                "MOTOR",
                [
                    ("port", Unsigned(1)),
                    ("request_v", Number(-12.)),
                    ("current_limited", Bool(false)),
                    ("over_temp", Bool(false)),
                ],
            ),
            packet(3, "PATH_END", [id, ("state", Text("complete"))]),
        ];
        if let Some(p) = passed {
            rows.push(packet(
                4,
                "PATH_RESULT",
                [id, ("passed", Bool(p)), ("heading_error_rad", Number(0.))],
            ));
        }
        let session = Session::from_rows(rows, 0);
        let analysis = extract_trace(&session);
        let span = analysis
            .spans
            .iter()
            .find(|s| s.metrics.path_id == Some(1))
            .unwrap();
        assert_eq!(span.status, status);
        assert_eq!(span.metrics.motor_samples, [Some(1), Some(0), Some(0)]);
        let faults = detect_auton_faults(&session);
        assert!(!faults.iter().any(|f| f.kind == FaultKind::HighHeadingError));
        assert_eq!(
            faults.iter().any(|f| f.kind == FaultKind::PathFailure),
            passed == Some(false)
        );
    }
}

#[test]
fn nonfinite_readings_are_distinct_from_zero() {
    for (status, value, expected) in [
        ("inactive", f64::NAN, "dist=— res=—"),
        ("rejected", f64::NAN, "dist=— res=—"),
        ("accepted", 0., "dist=0.000m res=0.0mm"),
    ] {
        let row = packet(
            0,
            "LOCALIZATION_RANGE",
            [
                ("status", Text(status)),
                ("distance_m", Number(value)),
                ("residual_m", Number(value)),
            ],
        );
        assert!(summarize_row(&row).contains(expected));
    }
}

#[test]
fn timing_separates_nominal_intervals_from_deadlines_and_warnings() {
    let mut rows: Vec<_> = [10500, 12000, 16000]
        .into_iter()
        .enumerate()
        .map(|(i, t)| packet(i as u64, "PATH_TICK", [("dt_us", Unsigned(t))]))
        .collect();
    for (count, p95) in [(1, 1000), (99, 5000)] {
        rows.push(packet(
            5,
            "PROFILE",
            [
                ("stage", Text("ControlInterval")),
                ("count", Unsigned(count)),
                ("mean_us", Unsigned(1000)),
                ("max_us", Unsigned(16000)),
                ("p95_upper_us", Unsigned(p95)),
                ("over_budget", Unsigned(0)),
                ("budget_min_us", Unsigned(21000)),
                ("budget_max_us", Unsigned(21000)),
            ],
        ));
    }
    let session = Session::from_rows(rows, 0);
    let profile = extract_profile_rows(&session);
    assert_eq!(
        profile
            .iter()
            .find(|r| r.windows.is_none())
            .unwrap()
            .over_budget,
        3
    );
    let window = profile.iter().find(|r| r.windows == Some(2)).unwrap();
    assert_eq!(window.deadline, Some((21000, 21000)));
    assert!((window.p95_ms - 4.8).abs() < 1e-6);
    let faults = detect_auton_faults(&session);
    assert_eq!(
        faults
            .iter()
            .filter(|f| f.kind == FaultKind::LoopTimingOverrun)
            .count(),
        1
    );
}

#[test]
fn mixed_route_evidence_produces_one_span_and_truncation_stays_ungraded() {
    use super::trace_model::TraceLane;
    let label = ("route", Text("A"));
    let source = ("source", Text("autonomous"));
    let id = ("run_id", Unsigned(7));
    let rows = vec![
        packet(0, "EVENT", [source, ("message", Text("Starting route A"))]),
        packet(0, "ROUTE_START", [id, label]),
        packet(10, "ROUTE_END", [id, label, ("outcome", Text("cancelled"))]),
        packet(10, "EVENT", [source, ("message", Text("Aborted route A"))]),
        packet(15, "ROUTE_START", [("run_id", Unsigned(8)), label]),
    ];
    let session = Session::from_rows(rows, 0);
    let trace = extract_trace(&session);
    let routes: Vec<_> = trace
        .spans
        .iter()
        .filter(|s| s.lane == TraceLane::Route)
        .collect();
    assert_eq!(routes.len(), 2);
    assert_eq!(routes[0].status, SpanStatus::Failed);
    assert_eq!(routes[1].status, SpanStatus::Ungraded);
    assert_eq!(
        routes[0]
            .metrics
            .details
            .iter()
            .filter(|(key, _)| key == "line")
            .count(),
        4
    );
}
