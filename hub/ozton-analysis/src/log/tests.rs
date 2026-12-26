use std::{
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

use ozton_log as wire;

use super::{
    export::json_record, parse, read, read_streaming, reader::scan, RecordingFile,
    RecordingIntegrity, Session, StreamProgress,
};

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

fn assert_sessions_identical(actual: &Session, expected: &Session) {
    assert_eq!(actual.rows.len(), expected.rows.len(), "row count");
    for (i, (a, b)) in actual.rows.iter().zip(expected.rows.iter()).enumerate() {
        assert_eq!(a.kind, b.kind, "row {i} kind");
        assert_eq!(a.line, b.line, "row {i} line");
        assert_eq!(a.stream_id, b.stream_id, "row {i} stream_id");
        assert_eq!(a.timestamp_us, b.timestamp_us, "row {i} timestamp_us");
        assert_eq!(
            a.time.map(f64::to_bits),
            b.time.map(f64::to_bits),
            "row {i} time"
        );
        assert_eq!(a.json_fields(), b.json_fields(), "row {i} fields");
    }
    assert_eq!(
        actual.stream_sources, expected.stream_sources,
        "stream_sources"
    );
    assert_eq!(actual.skipped, expected.skipped, "skipped");
    assert_eq!(
        actual.recording_integrity, expected.recording_integrity,
        "integrity"
    );
    assert_eq!(actual.origin.to_bits(), expected.origin.to_bits(), "origin");
    assert_eq!(
        actual.tracking_offset_ms.map(f64::to_bits),
        expected.tracking_offset_ms.map(f64::to_bits),
        "tracking_offset_ms"
    );
    assert_eq!(
        actual.duration.to_bits(),
        expected.duration.to_bits(),
        "duration"
    );
    assert_eq!(actual.streams, expected.streams, "streams");
    assert_eq!(actual.port_streams, expected.port_streams, "port_streams");
    assert_eq!(
        actual.planned_paths, expected.planned_paths,
        "planned_paths"
    );
    assert_eq!(
        actual.event_indices, expected.event_indices,
        "event_indices"
    );
    assert_eq!(actual.series.len(), expected.series.len(), "series keys");
    for (key, b_points) in &expected.series {
        let a_points = actual
            .series
            .get(key)
            .unwrap_or_else(|| panic!("missing series {key}"));
        assert_eq!(a_points.len(), b_points.len(), "series {key} len");
        for (idx, (ap, bp)) in a_points.iter().zip(b_points.iter()).enumerate() {
            assert_eq!(
                [ap[0].to_bits(), ap[1].to_bits()],
                [bp[0].to_bits(), bp[1].to_bits()],
                "series {key}[{idx}]"
            );
        }
    }
    assert_eq!(
        actual.pose_tracks.len(),
        expected.pose_tracks.len(),
        "pose_tracks keys"
    );
    for (key, b_samples) in &expected.pose_tracks {
        let a_samples = actual
            .pose_tracks
            .get(key)
            .unwrap_or_else(|| panic!("missing pose track {key}"));
        assert_eq!(a_samples.len(), b_samples.len(), "pose track {key} len");
        for (idx, (a, b)) in a_samples.iter().zip(b_samples.iter()).enumerate() {
            assert_eq!(a.time.to_bits(), b.time.to_bits(), "pose {key}[{idx}] time");
            assert_eq!(a.line, b.line, "pose {key}[{idx}] line");
            assert_eq!(a.position, b.position, "pose {key}[{idx}] pos");
        }
    }
}

fn build_rich_recording(count: usize, include_damage: bool) -> Vec<u8> {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::Source::PhysicalHardware
        .encode(&mut frame, 0)
        .unwrap();
    recording.extend_from_slice(&frame);

    for i in 0..count {
        // Introduce mild local out-of-order jitter across packets and an early jump past chunk 1.
        let ms = if i == 600 {
            50
        } else {
            let base = 100 + (i as u64) * 10;
            if i % 7 == 3 {
                base.saturating_sub(25)
            } else {
                base
            }
        };
        if i % 5 == 0 {
            wire::RobotPose::new(wire::PoseMethod::Estimated, [i as f64 * 0.01, 0.5, 0.1])
                .encode(&mut frame, Duration::from_millis(ms), [])
                .unwrap();
            recording.extend_from_slice(&frame);
        } else if i % 5 == 1 {
            wire::encode(
                &mut frame,
                "MOTOR",
                Some(Duration::from_millis(ms)),
                [
                    ("port", wire::Value::Unsigned((i % 4 + 1) as u64)),
                    ("velocity_rpm", wire::Value::Number(i as f64)),
                ],
            )
            .unwrap();
            recording.extend_from_slice(&frame);
        } else if i % 5 == 2 {
            wire::encode(
                &mut frame,
                "TRACKING_UPDATE",
                Some(Duration::from_millis(ms)),
                [("snapshot_ms", wire::Value::Number(ms as f64 - 12.5))],
            )
            .unwrap();
            recording.extend_from_slice(&frame);
        } else if i % 5 == 3 {
            wire::encode(
                &mut frame,
                "PATH_SAMPLE",
                Some(Duration::from_millis(ms)),
                [
                    ("path_id", wire::Value::Unsigned(7)),
                    ("sample_index", wire::Value::Unsigned((count - i) as u64)),
                    ("x_m", wire::Value::Number(i as f64 * 0.02)),
                ],
            )
            .unwrap();
            recording.extend_from_slice(&frame);
        } else {
            let kind = if i % 50 == 4 {
                "WARNING"
            } else {
                "LOCALIZATION"
            };
            wire::encode(
                &mut frame,
                kind,
                Some(Duration::from_millis(ms)),
                [
                    ("forward_mps", wire::Value::Number(0.75)),
                    ("message", wire::Value::Text("tick")),
                ],
            )
            .unwrap();
            recording.extend_from_slice(&frame);
        }
    }
    if include_damage {
        let mut damaged = frame.clone();
        damaged[0] ^= 0x20;
        recording.extend_from_slice(&damaged);
        recording.extend_from_slice(&frame[..frame.len() - 1]);
    }
    recording
}

#[test]
fn read_streaming_matches_read_identically_and_emits_multiple_snapshots() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("rich.log");
    let bytes = build_rich_recording(1500, true);
    std::fs::write(&path, &bytes).unwrap();

    let expected = read(&path).unwrap();
    let cancel = AtomicBool::new(false);
    let mut snapshots: Vec<(Vec<Session>, StreamProgress)> = Vec::new();
    read_streaming(&path, &cancel, |sessions, progress| {
        snapshots.push((sessions, progress));
    })
    .unwrap();

    assert!(
        snapshots.len() > 1,
        "expected multiple snapshots on multi-chunk log, got {}",
        snapshots.len()
    );
    for (_, progress) in &snapshots[..snapshots.len() - 1] {
        assert!(!progress.complete);
        assert!(progress.bytes_read <= progress.total_bytes);
        assert_eq!(progress.total_bytes, bytes.len() as u64);
    }
    let (final_sessions, final_progress) = snapshots.last().unwrap();
    assert!(final_progress.complete);
    assert_eq!(final_progress.bytes_read, bytes.len() as u64);
    assert_eq!(final_progress.total_bytes, bytes.len() as u64);
    assert_eq!(final_sessions.len(), expected.len());
    assert_sessions_identical(&final_sessions[0], &expected[0]);
}

#[test]
fn read_streaming_stops_promptly_on_cancel() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cancel.log");
    std::fs::write(&path, build_rich_recording(2500, false)).unwrap();

    // Pre-cancelled emits nothing.
    let pre_cancel = AtomicBool::new(true);
    let mut pre_count = 0;
    read_streaming(&path, &pre_cancel, |_, _| pre_count += 1).unwrap();
    assert_eq!(pre_count, 0);

    // Cancelling during the first snapshot stops before reading the rest.
    let cancel = AtomicBool::new(false);
    let mut emitted = Vec::new();
    read_streaming(&path, &cancel, |sessions, progress| {
        emitted.push((sessions[0].rows.len(), progress));
        cancel.store(true, Ordering::Relaxed);
    })
    .unwrap();
    assert_eq!(emitted.len(), 1);
    assert!(!emitted[0].1.complete);
    assert!(emitted[0].0 < 2500);
}

#[test]
fn read_streaming_matches_read_for_compressed_recordings() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("compressed.log");
    let mut writer = RecordingFile::compact(&path, &[]).unwrap();
    let mut frame = Vec::new();
    for i in 0..1500_u64 {
        wire::RobotPose::new(wire::PoseMethod::Truth, [i as f64 * 0.01, 0.0, 0.0])
            .encode(&mut frame, Duration::from_millis(i * 10), [])
            .unwrap();
        writer.append(&frame).unwrap();
    }
    writer.flush().unwrap();

    let expected = read(&path).unwrap();
    let cancel = AtomicBool::new(false);
    let mut snapshots = Vec::new();
    read_streaming(&path, &cancel, |sessions, progress| {
        snapshots.push((sessions, progress));
    })
    .unwrap();
    assert!(snapshots.len() > 1);
    let (final_sessions, final_progress) = snapshots.last().unwrap();
    assert!(final_progress.complete);
    assert_sessions_identical(&final_sessions[0], &expected[0]);
}
