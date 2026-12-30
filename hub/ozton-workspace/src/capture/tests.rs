use ozton_analysis::{
    log::{self, SessionBuilder},
    recording::{SceneEncoder, SceneFrame},
    synchronized::ClockMap,
};
use ozton_simulator::TruthSnapshot;

use super::*;

fn sample() -> Arc<Session> {
    let mut builder = SessionBuilder::default();
    let mut encoder = SceneEncoder::default();
    for time_us in [20, 30] {
        let frame = SceneFrame::Truth(TruthSnapshot {
            time_us,
            ..Default::default()
        });
        builder.push_bytes(encoder.encode(&frame).unwrap()).unwrap();
    }
    Arc::new(builder.finish().unwrap().remove(0))
}

fn project() -> PathBuf {
    let root = std::env::temp_dir().join(crate::capture_name("test"));
    std::fs::create_dir(&root).unwrap();
    root
}

#[test]
fn slow_preview_and_other_projects_cannot_interfere_with_capture() {
    let root = project();
    let other_root = project();
    let mut owner = SessionOwner::new(&root).unwrap();
    let view = owner.subscribe();
    let input = InputInfo::new("sim", "reference", Some(ClockMap::identity()));
    let handle = owner.attach(input.clone(), Arc::default()).unwrap();
    let mut other = SessionOwner::new(&other_root).unwrap();
    let wrong = other.attach(input.clone(), sample()).unwrap();
    assert!(owner
        .start(&[wrong], NonZeroUsize::new(8).unwrap())
        .is_err());
    let selected = std::slice::from_ref(&handle);
    let file = owner
        .start(selected, NonZeroUsize::new(8).unwrap())
        .unwrap();
    let old = view.latest();
    let session = sample();
    for row in &session.rows {
        owner.record(&handle, row).unwrap();
    }
    owner.checkpoint().unwrap().recv().unwrap();
    assert_eq!(log::read(&file).unwrap()[0].rows.len(), session.rows.len());
    owner.publish(&handle, session.clone()).unwrap();
    owner.disconnect(&handle).unwrap();
    assert!(owner.record(&handle, &session.rows[0]).is_err());
    let second = owner
        .attach(InputInfo { epoch: 1, ..input }, session.clone())
        .unwrap();
    owner.include(&second).unwrap();
    owner.stop().unwrap();
    assert!(old.rows(0, 100).is_empty());
    assert_eq!(view.latest().rows(0, 100).len(), 2 * session.rows.len());
    assert_eq!(
        SynchronizedSession::open(&file).unwrap().rows(0, 100).len(),
        2 * session.rows.len()
    );
    assert!(owner.stop().is_err());
    let response = crate::synchronized::dispatch(
        "session",
        &serde_json::json!({
            "manifest": file, "start_us": 0, "end_us": 100
        }),
    )
    .unwrap();
    assert_eq!(response["inputs"][1]["epoch"], 1);
    assert_eq!(response["rows"][0]["entity"], "reference");
    assert_eq!(log::read(&file).unwrap().len(), 2);
    std::fs::remove_dir_all(root).unwrap();
    std::fs::remove_dir_all(other_root).unwrap();
}

#[test]
fn saving_mixed_history_again_preserves_original_damage() {
    let root = project();
    let mut owner = SessionOwner::new(&root).unwrap();
    let mut info = InputInfo::new("usb", "robot", Some(ClockMap::identity()));
    let original = log::RecordingIntegrity {
        trailing_bytes: 12,
        ..Default::default()
    };
    info.source_integrity = Some(original);
    let mut history = sample();
    Arc::make_mut(&mut history).recording_integrity = Some(Default::default());
    let input = owner.attach(info, history).unwrap();
    let path = owner.start(&[input], NonZeroUsize::MIN).unwrap();
    owner.stop().unwrap();
    let restored = log::read(&path).unwrap();
    assert_eq!(
        restored[0].input.as_ref().unwrap().source_integrity,
        Some(original)
    );
    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn producer_gap_fails_both_submission_and_stop() {
    let root = project();
    let mut owner = SessionOwner::new(&root).unwrap();
    let handle = owner
        .attach(InputInfo::new("sim", "reference", None), sample())
        .unwrap();
    owner
        .start(std::slice::from_ref(&handle), NonZeroUsize::new(1).unwrap())
        .unwrap();
    assert!(owner.record(&handle, &sample().rows[0]).is_err());
    assert!(owner.stop().is_err());
    std::fs::remove_dir_all(root).unwrap();
}

#[test]
fn published_offsets_follow_compressed_inputs_without_preview_or_duplicate_rows() {
    let root = project();
    let source = root.join("sim.log");
    let mut producer = log::RecordingFile::compact(&source, &[]).unwrap();
    let mut owner = SessionOwner::new(&root).unwrap();
    let handle = owner
        .attach(
            InputInfo::new("sim", "reference", Some(ClockMap::identity())),
            Arc::default(),
        )
        .unwrap();
    let path = owner
        .start(std::slice::from_ref(&handle), NonZeroUsize::new(8).unwrap())
        .unwrap();
    let mut encoder = SceneEncoder::default();
    let mut offset = log::RecordingFile::create(&root.join("header.log"), &[])
        .unwrap()
        .committed_bytes();
    for time_us in [20, 40, 60] {
        let frame = SceneFrame::Truth(TruthSnapshot {
            time_us,
            ..Default::default()
        });
        let bytes = encoder.encode(&frame).unwrap();
        producer.append_now(bytes).unwrap();
        offset += bytes.len() as u64;
        if time_us == 20 {
            owner.follow(&handle, &source, Some(offset)).unwrap();
            owner.checkpoint().unwrap().recv().unwrap();
            let prefix = log::read(&path).unwrap();
            assert_eq!(
                prefix[0].rows.len(),
                log::read(&source).unwrap()[0].rows.len()
            );
        }
    }
    producer.sync().unwrap();
    owner.follow(&handle, &source, None).unwrap();
    owner.stop().unwrap();
    let times = |p: &Path| {
        log::read(p).unwrap()[0]
            .rows
            .iter()
            .map(|r| (r.kind.clone(), r.timestamp_us))
            .collect::<Vec<_>>()
    };
    assert_eq!(times(&path), times(&source));
    std::fs::remove_dir_all(root).unwrap();
}
