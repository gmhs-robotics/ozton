use std::{
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

use ozton_log::{self as wire, Value};

use super::*;

fn frames() -> Vec<u8> {
    let mut bytes = Vec::new();
    for (kind, time, field) in [
        ("LOCALIZATION", 5, ("x_m", 2.5)),
        ("TRACKING_UPDATE", 104, ("snapshot_ms", 4.0)),
        ("TRACKING_UPDATE", 106, ("snapshot_ms", 6.0)),
        ("TRACKING_UPDATE", 103, ("snapshot_ms", 2.75)),
        ("TRACKING_UPDATE", 107, ("snapshot_ms", 6.75)),
        ("FUTURE_EVENT", 101, ("value", -1.0)),
    ] {
        let mut frame = Vec::new();
        wire::encode(
            &mut frame,
            kind,
            Some(Duration::from_millis(time)),
            [(field.0, Value::Number(field.1))],
        )
        .unwrap();
        if kind == "FUTURE_EVENT" {
            let mut damaged = frame.clone();
            damaged[9] ^= 1;
            bytes.extend_from_slice(&damaged);
        }
        bytes.extend(frame);
    }
    let mut header = Vec::new();
    wire::Source::PhysicalHardware
        .encode(&mut header, 0)
        .unwrap();
    bytes.extend(&header);
    bytes.extend(&header[..5]);
    bytes
}

fn equivalent(a: &Session, b: &Session) {
    let ordering = |s: &Session| {
        s.rows
            .iter()
            .map(|r| (r.line, r.timestamp_us, r.time))
            .collect::<Vec<_>>()
    };
    assert_eq!(ordering(a), ordering(b));
    assert_eq!(a.stream_sources, b.stream_sources);
    assert_eq!(a.streams, b.streams);
    assert_eq!(a.series, b.series);
    assert_eq!(a.planned_paths, b.planned_paths);
    assert_eq!(a.event_indices, b.event_indices);
    assert_eq!(a.tracking_offset_ms, b.tracking_offset_ms);
    assert_eq!(a.origin, b.origin);
    assert_eq!(a.duration, b.duration);
    assert_eq!(a.skipped, b.skipped);
    assert_eq!(a.recording_integrity, b.recording_integrity);
}

#[test]
fn all_splits_preserve_late_anchors_and_only_report_truncation_at_eof() {
    let bytes = frames();
    let file = [wire::FILE_HEADER.as_slice(), &bytes].concat();
    let expected = &parse(&file[..]).unwrap()[0];
    assert_eq!(expected.tracking_offset_ms, Some(100.25));
    assert_eq!(expected.skipped, 2);
    assert_eq!(expected.recording_integrity.unwrap().trailing_bytes, 5);
    assert_eq!(expected.rows[1].kind, "FUTURE_EVENT");
    for split in 0..=bytes.len() {
        let mut builder = SessionBuilder::default();
        builder.push_bytes(&bytes[..split]).unwrap();
        let partial = builder.snapshot();
        assert_eq!(partial[0].recording_integrity.unwrap().trailing_bytes, 0);
        builder.push_bytes(&bytes[split..]).unwrap();
        equivalent(expected, &builder.finish().unwrap()[0]);
    }
    let rebuilt = Session::from_rows(expected.rows.clone(), 0);
    assert_eq!(rebuilt.series, expected.series);
}

#[test]
fn streaming_and_file_import_agree_and_progress_can_cancel() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("large.log");
    let mut file = RecordingFile::compact(&path, &[]).unwrap();
    let bytes = frames();
    for _ in 0..400 {
        file.append(&bytes[..bytes.len() - 5]).unwrap();
    }
    file.sync().unwrap();
    let expected = read(&path).unwrap();
    let cancel = AtomicBool::new(false);
    let mut complete = false;
    read_streaming(&path, &cancel, |sessions, progress| {
        if progress.complete {
            equivalent(&expected[0], &sessions[0]);
            complete = true;
        }
    })
    .unwrap();
    assert!(complete);
    let mut emitted = 0;
    read_streaming(&path, &cancel, |_, progress| {
        emitted += 1;
        assert!(!progress.complete);
        cancel.store(true, Ordering::Relaxed);
    })
    .unwrap();
    assert_eq!(emitted, 1);
}
