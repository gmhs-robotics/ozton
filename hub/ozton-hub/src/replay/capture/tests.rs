use std::time::Duration;

use ozton_log::Value;

use super::*;

fn frame(bytes: &mut Vec<u8>, tick: u64) {
    wire::encode(
        bytes,
        "JOINT_POSITION",
        Some(Duration::from_millis(tick)),
        [
            ("name", Value::Text("lift")),
            ("position_m", Value::Number(tick as f64 * 0.001)),
        ],
    )
    .unwrap();
}

#[test]
fn reader_stops_at_the_flushed_checkpoint() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("live.log");
    let mut bytes = wire::FILE_HEADER.to_vec();
    let mut encoded = Vec::new();
    frame(&mut encoded, 0);
    bytes.extend_from_slice(&encoded);
    let checkpoint = Checkpoint {
        bytes: bytes.len() as u64,
        stored: bytes.len() as u64,
        rejected: 2,
    };
    frame(&mut encoded, 1);
    bytes.extend_from_slice(&encoded);
    std::fs::write(&path, bytes).unwrap();
    let progress = Arc::new((
        Mutex::new(Progress {
            latest: checkpoint,
            closed: true,
        }),
        Condvar::new(),
    ));
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    reader::follow(File::open(path).unwrap(), progress, view.clone()).unwrap();
    let view = view.lock().unwrap();
    assert_eq!(view.rows, 1);
    assert_eq!(view.bytes, checkpoint.bytes);
    assert_eq!(view.session.skipped, 2);
}

#[test]
fn producer_publishes_bursts_while_the_inspector_view_is_held() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("live.log");
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut writer = Recording::open(&path, Arc::clone(&view), "test", &[]).unwrap();
    let held_view = view.lock().unwrap();
    let mut bytes = Vec::new();
    let count = 12_000;
    for tick in 0..count {
        bytes.clear();
        frame(&mut bytes, tick);
        writer.append(&bytes).unwrap();
        if tick % 100 == 0 {
            writer.publish().unwrap();
        }
    }
    writer.publish().unwrap();
    assert_eq!(std::fs::metadata(&path).unwrap().len(), writer.bytes());
    drop(held_view);
    writer.finish().unwrap();
    let published = view.lock().unwrap();
    assert_eq!(published.rows, count);
    assert_eq!(published.bytes, writer.bytes());
    let replay = crate::log::read(&path).unwrap();
    assert_eq!(published.session.rows.len(), replay[0].rows.len());
    for (live, saved) in published.session.rows.iter().zip(&replay[0].rows) {
        assert_eq!((live.line, live.time), (saved.line, saved.time));
        assert_eq!(live.num("position_m"), saved.num("position_m"));
    }
}

#[test]
fn simulation_publishes_latest_pose_and_sparse_display_without_joint_history() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("sim.log");
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut source = Vec::new();
    ozton_sim_opt::recording::SimulationClock::new(None)
        .unwrap()
        .encode_source(&mut source)
        .unwrap();
    let mut writer = SimulationRecording::open(&path, Arc::clone(&view), &source).unwrap();
    let mut bytes = Vec::new();
    wire::encode(
        &mut bytes,
        "STREAM_CONTEXT",
        None,
        [("clock", Value::Text(wire::TRACKING_CLOCK))],
    )
    .unwrap();
    writer.append(&bytes).unwrap();
    frame(&mut bytes, 0);
    writer.append(&bytes).unwrap();
    let display = (0..12_000).map(|i| (i % 251) as u8).collect::<Vec<_>>();
    crate::sim_events::encode_display_frames(&mut bytes, 1, &display).unwrap();
    writer.append(&bytes).unwrap();

    for tick in 1..5_000 {
        frame(&mut bytes, tick);
        writer.append(&bytes).unwrap();
    }

    bytes.clear();
    wire::RobotPose::new(wire::PoseMethod::Truth, [0.25, 0.5, 0.0])
        .encode(&mut bytes, Duration::from_secs(5), [])
        .unwrap();
    writer.append(&bytes).unwrap();
    writer.finish().unwrap();

    let published = view.lock().unwrap();
    let history = &published.session;
    let scene = published.live_scene.as_deref().unwrap();
    assert!(history.rows.len() >= 5_000);
    assert!(scene.rows.len() < 20);
    assert_eq!(scene.origin, history.origin);
    assert_eq!(scene.duration, history.duration);
    assert_eq!(scene.tracking_offset_ms, Some(0.0));
    assert_eq!(scene.tracking_offset_ms, history.tracking_offset_ms);
    let truth = crate::sim_events::sim_truth_at(scene, 5.0).unwrap();
    assert_eq!(truth.pose.x, 0.25);
    let chunks = ozton_scene::simulation::display_chunks_at(scene, scene.duration).unwrap();
    assert_eq!(crate::sim_events::decode_chunks(chunks).unwrap(), display);
}

#[test]
fn interrupted_simulation_drains_queued_and_unpublished_native_frames() {
    use std::io::Read;

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("interrupted.log");
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut original = Vec::new();
    ozton_sim_opt::recording::SimulationClock::new(None)
        .unwrap()
        .encode_source(&mut original)
        .unwrap();
    let mut writer = SimulationRecording::open(&path, view.clone(), &original).unwrap();
    let mut encoded = Vec::new();
    for tick in 0..4096 {
        frame(&mut encoded, tick);
        writer.append(&encoded).unwrap();
        original.extend_from_slice(&encoded);
        if tick < 100 {
            writer.publish().unwrap();
        }
    }
    // The bridge can lose its transport between scene updates. Include the last
    // short batch after several storage blocks even without an explicit finish.
    drop(writer);
    let mut storage = crate::log::RecordingReader::new(File::open(&path).unwrap()).unwrap();
    let mut restored = Vec::new();
    storage.read_to_end(&mut restored).unwrap();
    assert_eq!(original.len(), restored.len());
    assert!(original == restored, "native record order or bytes changed");
    let inspected = crate::log::read(&path).unwrap();
    assert_eq!(view.lock().unwrap().rows as usize, inspected[0].rows.len());
}
