use std::time::Duration;

use super::*;
use crate::log::{self, RecordingIntegrity};

fn event(message: &str, timestamp_ms: u64) -> Vec<u8> {
    let mut frame = Vec::new();
    wire::encode(
        &mut frame,
        "EVENT",
        Some(Duration::from_millis(timestamp_ms)),
        [("message", wire::Value::Text(message))],
    )
    .unwrap();
    frame
}

#[test]
fn partial_write_preserves_completed_frames_and_allows_another_append() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("run.log");
    let mut capture = RecordingFile::create(&path, &[]).unwrap();
    let first = event("first", 1);
    let second = event("second", 2);
    capture.append(&first).unwrap();
    assert_eq!(
        std::fs::metadata(&path).unwrap().len(),
        wire::FILE_HEADER.len() as u64
    );
    capture.flush().unwrap();
    let original = std::fs::read(&path).unwrap();

    let error = capture
        .output
        .commit(second.len(), |file| {
            file.write_all(&second[..second.len() / 2])?;
            Err(io::Error::other("injected partial batch write"))
        })
        .unwrap_err();
    assert_eq!(error.to_string(), "injected partial batch write");
    assert_eq!(std::fs::read(&path).unwrap(), original);

    capture.append_now(&second).unwrap();
    capture.sync().unwrap();
    let sessions = log::read(&path).unwrap();
    assert_eq!(
        sessions[0].recording_integrity,
        Some(RecordingIntegrity::default())
    );
    let messages: Vec<_> = sessions[0]
        .rows
        .iter()
        .map(|row| row.text("message"))
        .collect();
    assert_eq!(messages, ["first", "second"]);
}

#[test]
fn create_never_replaces_an_existing_recording() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("run.log");
    let metadata = event("existing", 0);
    RecordingFile::create(&path, &metadata).unwrap();
    let error = RecordingFile::create(&path, &[]).err().unwrap();
    assert_eq!(error.kind(), io::ErrorKind::AlreadyExists);
    assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 1);
    assert_eq!(
        std::fs::read(&path).unwrap(),
        [wire::FILE_HEADER, metadata.as_slice()].concat()
    );
}

#[test]
fn match_replay_survives_archive_restore_and_interrupted_capture() {
    let dir = tempfile::tempdir().unwrap();
    let path = |name: &str| dir.path().join(name);
    let mut data = wire::FILE_HEADER.to_vec();
    for time in 0..5000 {
        data.extend(event("Driver input", time));
    }
    std::fs::write(path("input"), &data).unwrap();
    let bytes = log::convert(&path("input"), &path("compact"), true).unwrap();
    assert!(bytes < data.len() as u64);
    log::convert(&path("compact"), &path("restored"), false).unwrap();
    assert_eq!(std::fs::read(path("restored")).unwrap(), data);
    assert!(log::convert(&path("compact"), &path("input"), false).is_err());
    let mut encoded = std::fs::read(path("compact")).unwrap();
    let truncated = log::parse(&encoded[..encoded.len() - 1]).unwrap().remove(0);
    assert!(truncated.recording_integrity.unwrap().trailing_bytes > 0);
    assert!(!truncated.rows.is_empty());
    assert!(truncated.rows.len() < 5000);
    // Damage the first block's checksum. Later independent blocks still play.
    assert_eq!(zstd::stream::decode_all(encoded.as_slice()).unwrap(), data);
    let offset = zstd::zstd_safe::find_frame_compressed_size(&encoded).unwrap();
    let len = zstd::zstd_safe::find_frame_compressed_size(&encoded[offset..]).unwrap();
    encoded[offset + len - 1] ^= 1;
    std::fs::write(path("bad"), encoded).unwrap();
    let recovered = log::read(&path("bad")).unwrap().remove(0);
    assert!(recovered.recording_integrity.unwrap().discarded_bytes > 0);
    assert_eq!(recovered.rows.last().unwrap().timestamp_us, Some(4_999_000));
    assert!(log::convert(&path("bad"), &path("lossy"), false).is_err());
    assert!(!path("lossy").exists());
}

#[test]
fn changing_provenance_only_changes_the_stream_declaration() {
    let folder = tempfile::tempdir().unwrap();
    let mut expected = Vec::new();
    for source in [
        wire::Source::PhysicalHardware,
        wire::Source::ExternalObservation,
        wire::Source::Simulation,
    ] {
        let mut metadata = Vec::new();
        source.encode(&mut metadata, 7).unwrap();
        let mut packet = Vec::new();
        wire::RobotPose::new(wire::PoseMethod::Observed, [0.125, 0.75, -0.3])
            .encode_in(&mut packet, 7, Duration::from_micros(28_456), [])
            .unwrap();
        let file = folder.path().join(source.label());
        let mut writer = RecordingFile::compact(&file, &metadata).unwrap();
        writer.append(&packet).unwrap();
        wire::observation::encode_in(
            7,
            &mut packet,
            wire::observation::DISPLAY_FRAME,
            28_456,
            &wire::display::encode_display_rgb565(2, 1, &[0xffff, 0x1f]),
        )
        .unwrap();
        writer.append(&packet).unwrap();
        writer.sync().unwrap();
        let native = zstd::stream::decode_all(File::open(file).unwrap()).unwrap();
        let records = native
            .strip_prefix(wire::FILE_HEADER.as_slice())
            .unwrap()
            .strip_prefix(metadata.as_slice())
            .unwrap();
        if expected.is_empty() {
            expected.extend_from_slice(records);
        }
        assert_eq!(records, expected);
        let replay = log::parse(native.as_slice()).unwrap().remove(0);
        assert_eq!(replay.stream_sources[&7], Some(source));
        assert_eq!(replay.rows[1].timestamp_us, Some(28_456));
        assert_eq!(replay.rows[2].kind, wire::observation::DISPLAY_FRAME);
    }
}
