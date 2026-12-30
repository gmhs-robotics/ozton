use std::time::Duration;

use ozton_log::{encode, Decoder, Value};

use super::*;
use crate::{analysis, log::Session};

fn event(source: &str, message: &str, seconds: u64) -> Row {
    let mut data = Vec::new();
    encode(
        &mut data,
        "EVENT",
        Some(Duration::from_secs(seconds)),
        [
            ("source", Value::Text(source)),
            ("message", Value::Text(message)),
        ],
    )
    .unwrap();
    let mut decoder = Decoder::default();
    decoder.push(&data);
    Row::from_packet(&decoder.next().unwrap(), seconds as usize + 1)
}

#[test]
fn labels_match_even_with_metadata_and_quoted_punctuation() {
    let start = event(
        "autonomous",
        r#"Starting route "Left, \"A\"", alliance=Blue, side=Left"#,
        0,
    );
    let end = event("autonomous", r#"Completed route "Left, \"A\"""#, 1);
    let parsed = RouteEvent::read(&start).unwrap();
    assert_eq!(parsed.label(), RouteEvent::read(&end).unwrap().label());
    assert_eq!(parsed.display_name(), r#"Left, "A""#);
}

#[test]
fn summaries_keep_terminal_events_and_ignore_unrelated_sources() {
    for (end, expected) in [
        (
            r#"Route "Left" stopped (sensor disconnected)"#,
            RouteEvent::Failed,
        ),
        ("Failed route Left", RouteEvent::Failed),
        ("Route Left timed out", RouteEvent::Failed),
        ("Auton stopped", RouteEvent::Failed),
        ("Completed route Left", RouteEvent::Completed),
        ("Aborted route Left", RouteEvent::Aborted),
    ] {
        let terminal = event("autonomous", end, 2);
        let parsed = RouteEvent::read(&terminal).unwrap();
        assert_eq!((parsed.event, parsed.raw), (expected, end));
        let rows = vec![
            event("autonomous", "Starting route Left", 0),
            event("driver", "Completed route Other", 1),
            terminal,
        ];
        let summary = analysis::summary(&Session::from_rows(rows, 0));
        assert_eq!(summary["routes"][0]["outcome"], end);
        assert_eq!(summary["routes"][0]["duration_s"], 2.);
    }
}

fn structured(stream: u64, id: u64, label: &str, at: u64, outcome: Option<&str>) -> Row {
    let mut data = Vec::new();
    ozton_log::encode_in(
        &mut data,
        stream,
        if outcome.is_some() {
            "ROUTE_END"
        } else {
            "ROUTE_START"
        },
        Some(Duration::from_secs(at)),
        [
            ("route", Value::Text(label)),
            ("run_id", Value::Unsigned(id)),
            ("alliance", Value::Text("Blue")),
            ("side", Value::Text("Left")),
        ]
        .into_iter()
        .chain(outcome.map(|v| ("outcome", Value::Text(v)))),
    )
    .unwrap();
    let mut decoder = Decoder::default();
    decoder.push(&data);
    Row::from_packet(&decoder.next().unwrap(), at as usize + 1)
}

#[test]
fn mixed_representations_keep_both_sources_and_one_outcome_per_occurrence() {
    let name = r#"Left, "A""#;
    let rows = vec![
        event(
            "autonomous",
            &format!("Starting route {name:?}, alliance=Blue, side=Left"),
            0,
        ),
        structured(0, 11, name, 0, None),
        structured(0, 11, name, 2, Some("completed")),
        event("autonomous", &format!("Completed route {name:?}"), 2),
        structured(0, 12, name, 3, None),
        event("autonomous", &format!("Starting route {name:?}"), 3),
        event("autonomous", &format!("Aborted route {name:?}"), 4),
        structured(0, 12, name, 4, Some("cancelled")),
        structured(0, 13, name, 5, None),
    ];
    let history = History::read(&rows);
    assert_eq!(history.runs.len(), 3);
    assert_eq!(history.runs[0].evidence, [0, 1, 2, 3]);
    assert_eq!(history.runs[0].duration_s(&rows), Some(2.));
    assert_eq!(
        history.runs[0].description(&rows),
        format!("{name:?}, alliance=Blue, side=Left")
    );
    assert_eq!(history.runs[1].terminal, Some(RouteEvent::Aborted));
    assert_eq!(history.runs[1].duration_s(&rows), Some(1.));
    assert_eq!(history.runs[2].terminal, None);
    assert_eq!(history.runs[2].duration_s(&rows), None);
}

#[test]
fn stream_and_run_identity_win_over_label_and_row_order() {
    let rows = vec![
        structured(1, 1, "same", 0, None),
        structured(2, 1, "same", 1, None),
        structured(1, 2, "same", 2, None),
        structured(1, 1, "same", 3, Some("failed")),
        structured(1, 2, "", 4, Some("completed")),
        structured(2, 1, "same", 5, Some("unknown")),
    ];
    let history = History::read(&rows);
    assert_eq!(history.runs.len(), 3);
    assert_eq!(history.runs[0].terminal, Some(RouteEvent::Failed));
    assert_eq!(history.runs[1].terminal, Some(RouteEvent::Unknown));
    assert_eq!(history.runs[2].duration_s(&rows), Some(2.));
}

#[test]
fn repeated_legacy_starts_never_fill_in_a_missing_terminal() {
    let rows = vec![
        event("autonomous", "Starting route A", 0),
        event("autonomous", "Starting route A", 1),
        event("autonomous", "Completed route A", 2),
    ];
    let history = History::read(&rows);
    assert_eq!(history.runs.len(), 2);
    assert_eq!(history.runs[0].terminal, None);
    assert_eq!(history.runs[1].duration_s(&rows), Some(1.));
}

#[test]
fn another_legacy_start_after_a_mixed_pair_is_a_new_occurrence() {
    let rows = vec![
        structured(0, 1, "A", 0, None),
        event("autonomous", "Starting route A", 0),
        event("autonomous", "Starting route A", 2),
        event("autonomous", "Completed route A", 3),
    ];
    let history = History::read(&rows);
    assert_eq!(history.runs.len(), 2);
    assert_eq!(history.runs[0].duration_s(&rows), None);
    assert_eq!(history.runs[1].duration_s(&rows), Some(1.));
}
