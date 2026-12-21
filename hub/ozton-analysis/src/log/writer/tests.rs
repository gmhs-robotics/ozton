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
