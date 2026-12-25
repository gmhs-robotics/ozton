use std::time::Duration;

use ozton_log as wire;

use super::{export::json_record, parse, reader::scan, RecordingIntegrity};

#[test]
fn stream_range_includes_both_bounds_and_keeps_repeated_times() {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    for (kind, time_ms) in [
        ("POSE", 30),
        ("POSE", 20),
        ("OTHER", 20),
        ("POSE", 20),
        ("POSE", 10),
    ] {
        wire::encode(
            &mut frame,
            kind,
            Some(Duration::from_millis(time_ms)),
            std::iter::empty::<(&str, wire::Value<'_>)>(),
        )
        .unwrap();
        recording.extend_from_slice(&frame);
    }
    let sessions = parse(recording.as_slice()).unwrap();
    let session = &sessions[0];
    let lines: Vec<_> = session
        .rows_between("POSE", 0.01, 0.02)
        .map(|row| row.line)
        .collect();
    assert_eq!(lines, [2, 4, 1]);
    assert_eq!(session.rows_between("POSE", 0.02, 0.01).count(), 0);
    assert_eq!(session.rows_between("MISSING", 0.0, 0.02).count(), 0);
}

#[test]
fn reads_binary_frames_and_preserves_typed_json() {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::encode(
        &mut frame,
        "POSE",
        Some(Duration::from_micros(12345)),
        [
            ("serial", wire::Value::Text("0012")),
            ("trusted", wire::Value::Bool(true)),
        ],
    )
    .unwrap();
    recording.extend(&frame);
    let mut records = Vec::new();
    scan(recording.as_slice(), |packet| {
        records.push(json_record(&packet));
        Ok(())
    })
    .unwrap();
    assert_eq!(records[0]["serial"], "0012");
    assert_eq!(records[0]["trusted"], true);
    assert_eq!(records[0]["t_ms"], 12.345);
    let sessions = parse(recording.as_slice()).unwrap();
    assert_eq!(sessions[0].rows[0].text("serial"), "0012");
    assert_eq!(sessions[0].origin, 12.345);
    assert_eq!(
        sessions[0].recording_integrity,
        Some(RecordingIntegrity::default())
    );
    assert!(parse([wire::SCHEMA.wrapping_add(1)].as_slice()).is_err());
    assert_eq!(sessions[0].rows[0].num("trusted"), Some(1.0));
    assert_eq!(sessions[0].rows[0].num("serial"), None);
}

#[test]
fn inspection_reports_damaged_sync_and_truncated_tail() {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::encode(
        &mut frame,
        "POSE",
        Some(Duration::from_millis(20)),
        [("x", wire::Value::Number(1.0))],
    )
    .unwrap();
    let mut damaged = frame.clone();
    damaged[0] ^= 0x20;
    let tail = &frame[..frame.len() - 1];
    recording.extend_from_slice(&frame);
    recording.extend_from_slice(&damaged);
    recording.extend_from_slice(&frame);
    recording.extend_from_slice(tail);

    let sessions = parse(recording.as_slice()).unwrap();
    assert_eq!(sessions[0].rows.len(), 2);
    assert!(sessions[0].recording_integrity.unwrap().is_damaged());
    let summary = crate::analysis::summary(&sessions[0]);
    assert_eq!(
        summary["recording_integrity"],
        serde_json::json!({
            "rejected_frame_candidates": 0,
            "discarded_bytes": damaged.len(),
            "trailing_bytes": tail.len(),
        })
    );
}

#[test]
fn indexes_reference_by_path_and_sample_index() {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    for (i, path_id, sample_index) in [(0, 3, 1), (1, 4, 0), (2, 3, 0)] {
        wire::encode(
            &mut frame,
            "PATH_SAMPLE",
            Some(std::time::Duration::from_millis(i)),
            [
                ("path_id", wire::Value::Unsigned(path_id)),
                ("sample_index", wire::Value::Unsigned(sample_index)),
                ("x_m", wire::Value::Number(sample_index as f64)),
            ],
        )
        .unwrap();
        recording.extend_from_slice(&frame);
    }
    let sessions = parse(recording.as_slice()).unwrap();
    let samples = sessions[0].path_samples(3);
    assert_eq!(samples.len(), 2);
    assert_eq!(samples[0].num("sample_index"), Some(0.0));
    assert_eq!(samples[1].num("sample_index"), Some(1.0));
}

#[test]
fn pose_index_preserves_packet_order_at_inclusive_bounds() {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    for ms in [10, 0, 10, 20] {
        wire::RobotPose::new(wire::PoseMethod::Truth, [ms as f64, 1., 0.])
            .encode(&mut frame, Duration::from_millis(ms), [])
            .unwrap();
        recording.extend_from_slice(&frame);
    }
    let sessions = parse(recording.as_slice()).unwrap();
    let session = &sessions[0];
    let stream = session.rows[0].identity();
    let samples = session.pose_samples(&stream, 0.01, 0.01).unwrap();
    assert_eq!(samples.iter().map(|s| s.line).collect::<Vec<_>>(), [1, 3]);
    assert_eq!(samples[0].position, Some([10., 1.]));
    assert!(session.pose_samples(&stream, 0.02, 0.).unwrap().is_empty());
    assert!(session.pose_samples("MISSING", 0., 0.).is_none());
}
