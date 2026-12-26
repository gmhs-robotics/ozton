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
    let offset = super::blocks::HEADER.len();
    let len = u32::from_le_bytes(encoded[offset..offset + 4].try_into().unwrap()) as usize;
    encoded[offset + 4 + len - 1] ^= 1;
    std::fs::write(path("bad"), encoded).unwrap();
    let recovered = log::read(&path("bad")).unwrap().remove(0);
    assert!(recovered.recording_integrity.unwrap().discarded_bytes > 0);
    assert_eq!(recovered.rows.last().unwrap().timestamp_us, Some(4_999_000));
    assert!(log::convert(&path("bad"), &path("lossy"), false).is_err());
    assert!(!path("lossy").exists());
}
