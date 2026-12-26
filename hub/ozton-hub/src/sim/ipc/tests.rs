use std::io::Write;

use ozton_sim_core::{
    local_socket::UnixStream,
    protocol::{
        decode_joints, decode_score, encode_frame, encode_joints, encode_score, ControllerInput,
        WireJoint, CMD_CONTROLLER, CMD_QUIT, CMD_SAMPLE_SCENE, CMD_SET_COMP, MSG_OZLOG, MSG_TRUTH,
    },
    MatchMode, ScoreRecord,
};

use super::*;

mod connection;

fn robot_output() -> ozton_sim_core::launch::Output {
    ozton_sim_core::launch::Output::redirect(&mut std::process::Command::new("unused")).unwrap()
}

#[test]
fn bridge_forwards_commands_while_the_inspector_is_blocked() {
    let dir = tempfile::tempdir().unwrap();
    let socket = dir.path().join("sim.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    let mut client = UnixStream::connect(&socket).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    client
        .set_write_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    let (tx, rx) = mpsc::channel();
    let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
    let held_view = view.lock().unwrap();
    let capture_path = dir.path().join("run.log");
    let bridge_path = capture_path.clone();
    let bridge_view = Arc::clone(&view);
    let bridge = thread::spawn(move || {
        run_bridge(
            listener,
            bridge_path,
            Default::default(),
            bridge_view,
            Arc::default(),
            rx,
            SimulationClock::new(None).map(|clock| {
                clock.with_field(
                    ozton_sim_core::games::ProjectGame::default()
                        .for_route("default")
                        .id,
                )
            }),
            robot_output(),
        )
    });

    let send_truth = |client: &mut UnixStream, tick: u64| {
        let snap = TruthSnapshot {
            time_us: tick * 10_000,
            ..Default::default()
        };
        client.write_all(&encode_frame(MSG_TRUTH, &snap.encode()))
    };
    send_truth(&mut client, 1).unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    let checkpoint_flushed = loop {
        // Opening the file already writes metadata. Wait for the robot pose
        // to reach disk while the inspector still holds the view.
        if crate::log::read(&capture_path).is_ok_and(|sessions| {
            sessions
                .iter()
                .any(|session| crate::sim_events::sim_truth_at(session, 0.).is_some())
        }) {
            break true;
        }
        if Instant::now() >= deadline {
            break false;
        }
        thread::sleep(SCENE_INTERVAL);
    };
    let sent = (2..=4_000).try_for_each(|tick| send_truth(&mut client, tick));
    let mut command = encode_frame(CMD_SET_COMP, &[3]);
    tx.send(SimCommand::SetCompetition(3)).unwrap();
    for input in [
        ControllerInput {
            left_y: 100,
            ..ControllerInput::idle(0)
        },
        ControllerInput {
            connected: true,
            right_y: -100,
            ..ControllerInput::idle(1)
        },
    ] {
        command.extend(encode_frame(CMD_CONTROLLER, &input.encode()));
        tx.send(SimCommand::Controller(input)).unwrap();
    }
    let mut received = vec![0; command.len()];
    let response = client.read_exact(&mut received);
    drop(client);
    drop(held_view);
    bridge.join().unwrap().unwrap();

    assert!(checkpoint_flushed);
    sent.unwrap();
    response.unwrap();
    assert_eq!(received, command);
    assert_eq!(view.lock().unwrap().rows, 4_004);
}

#[test]
fn capture_drains_final_frame_before_eof() {
    let dir = tempfile::tempdir().unwrap();
    let socket = dir.path().join("sim.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    let mut client = UnixStream::connect(&socket).unwrap();
    let snap = TruthSnapshot {
        time_us: 123_000,
        ..Default::default()
    };
    client
        .write_all(&encode_frame(MSG_TRUTH, &snap.encode()))
        .unwrap();
    drop(client);
    let (_tx, rx) = mpsc::channel();
    let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
    run_bridge(
        listener,
        dir.path().join("run.log"),
        Default::default(),
        view.clone(),
        Arc::default(),
        rx,
        SimulationClock::new(None).map(|clock| {
            clock.with_field(
                ozton_sim_core::games::ProjectGame::default()
                    .for_route("default")
                    .id,
            )
        }),
        robot_output(),
    )
    .unwrap();
    assert_eq!(view.lock().unwrap().rows, 5);
}

#[test]
fn stop_records_frames_flushed_by_the_peer_after_quit() {
    let dir = tempfile::tempdir().unwrap();
    let socket = dir.path().join("sim.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    let mut client = UnixStream::connect(&socket).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    let peer = thread::spawn(move || {
        let quit = encode_frame(CMD_QUIT, &[]);
        let mut request = vec![0; quit.len()];
        client.read_exact(&mut request).unwrap();
        assert_eq!(request, quit);
        let last = TruthSnapshot {
            time_us: 567_000,
            ..Default::default()
        };
        client
            .write_all(&encode_frame(MSG_TRUTH, &last.encode()))
            .unwrap();
    });
    let (tx, rx) = mpsc::channel();
    tx.send(SimCommand::Quit).unwrap();
    let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
    run_bridge(
        listener,
        dir.path().join("stop.log"),
        Default::default(),
        view.clone(),
        Arc::default(),
        rx,
        SimulationClock::new(None),
        robot_output(),
    )
    .unwrap();
    peer.join().unwrap();
    let recorded = crate::log::read(&dir.path().join("stop.log")).unwrap();
    assert!(crate::sim_events::sim_truth_at(&recorded[0], 0.).is_some());
}

#[test]
fn viewport_samples_arrive_without_a_recorded_piece_frame() {
    use ozton_sim_core::protocol::{LiveScene, WirePiece};

    let dir = tempfile::tempdir().unwrap();
    let socket = dir.path().join("sim.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    let mut client = UnixStream::connect(&socket).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    let (_tx, rx) = mpsc::channel();
    let viewport = Arc::new(LiveViewport::default());
    let worker_viewport = Arc::clone(&viewport);
    let capture_path = dir.path().join("live.log");
    let worker_path = capture_path.clone();
    let worker = thread::spawn(move || {
        run_bridge(
            listener,
            worker_path,
            Default::default(),
            Arc::default(),
            worker_viewport,
            rx,
            SimulationClock::new(None),
            robot_output(),
        )
    });

    assert!(viewport.sample().is_none());
    let request = encode_frame(CMD_SAMPLE_SCENE, &[]);
    let mut received = vec![0; request.len()];
    client.read_exact(&mut received).unwrap();
    assert_eq!(received, request);

    let truth = TruthSnapshot {
        time_us: 10_000,
        ..Default::default()
    };
    let pieces = [WirePiece {
        active: true,
        x_m: 0.5,
        ..Default::default()
    }];
    let payload = LiveScene::encode(truth, &pieces, &Default::default()).unwrap();
    client
        .write_all(&encode_frame(MSG_LIVE_SCENE, &payload))
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    let sample = loop {
        if let Some(sample) = viewport.sample() {
            break sample;
        }
        assert!(Instant::now() < deadline, "viewport did not receive sample");
        thread::sleep(Duration::from_millis(1));
    };
    assert_eq!(sample.truth.time_us, truth.time_us);
    assert_eq!(sample.pieces[0].x_m, pieces[0].x_m);

    client
        .write_all(&encode_frame(MSG_TRUTH, &truth.encode()))
        .unwrap();
    // sample() requested another frame while the last snapshot was in flight.
    ozton_sim_core::local_socket::finish_telemetry(client).unwrap();
    worker.join().unwrap().unwrap();
    let recorded = crate::log::read(&capture_path).unwrap();
    assert!(!recorded[0]
        .streams
        .contains_key(crate::sim_events::FIELD_OBJECTS));
}

#[test]
fn capture_records_sim_events_into_unified_session_and_log() {
    use ozton_analysis::pose_comparison::{compare, Alignment, Recording};
    use ozton_log::{self as wire, Value};

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("sim_capture.log");

    let mut snap = TruthSnapshot {
        time_us: 2_500_000,
        x_m: 1.2,
        y_m: -0.4,
        heading_rad: 0.75,
        z_m: 0.03,
        pitch_rad: 0.05,
        roll_rad: -0.02,
        comp_status: 0x0f,
        ..TruthSnapshot::default()
    };
    let status = Mutex::new(SimStatus::from(&snap));
    assert!(status.lock().unwrap().received);
    assert!((status.lock().unwrap().time_s - 2.5).abs() < 1e-6);

    let joints = decode_joints(&encode_joints(&[WireJoint {
        id: "lift_joint".into(),
        position: 0.25,
        velocity: 0.1,
        is_prismatic: true,
    }]));
    let score = ScoreRecord {
        field_id: ozton_sim_core::games::ProjectGame::default()
            .for_route("default")
            .id
            .into(),
        mode: MatchMode::HeadToHead,
        red_score: 35,
        ..Default::default()
    };
    let decoded_score = decode_score(&encode_score(&score)).unwrap();

    let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
    let clock = SimulationClock::new(None).unwrap().with_field(
        ozton_sim_core::games::ProjectGame::default()
            .for_route("default")
            .id,
    );
    let mut cap = Capture::open(&path, Arc::clone(&view), &clock);
    let mut telemetry = super::capture::Telemetry::new();
    let mut buf = Vec::new();
    let mut receive_firmware = |buf: &[u8]| {
        let midpoint = buf.len() / 2;
        telemetry.receive(MSG_OZLOG, &buf[..midpoint], &status, &mut cap);
        telemetry.receive(MSG_OZLOG, &buf[midpoint..], &status, &mut cap);
    };
    wire::encode(
        &mut buf,
        "STREAM_CONTEXT",
        Some(Duration::from_micros(snap.time_us)),
        [("clock", Value::Text(wire::TRACKING_CLOCK))],
    )
    .unwrap();
    receive_firmware(&buf);
    for time_us in [snap.time_us, snap.time_us + 10_000] {
        wire::RobotPose::new(
            wire::PoseMethod::Estimated,
            [snap.x_m, snap.y_m, snap.heading_rad],
        )
        .encode(
            &mut buf,
            Duration::from_micros(time_us),
            [("registered", Value::Bool(true))],
        )
        .unwrap();
        receive_firmware(&buf);
        wire::encode(
            &mut buf,
            "TRACKING_UPDATE",
            Some(Duration::from_micros(time_us + 3_000)),
            [("snapshot_ms", Value::Unsigned(time_us / 1_000))],
        )
        .unwrap();
        receive_firmware(&buf);
    }
    let mut cap = cap.unwrap();
    let mut snapshots = crate::sim_events::SnapshotEncoder::default();
    snapshots.encode(&mut buf, &snap).unwrap();
    cap.file.append(&buf).unwrap();
    snap.time_us += 10_000;
    snapshots.encode(&mut buf, &snap).unwrap();
    cap.file.append(&buf).unwrap();
    snap.time_us += 10_000;
    snap.comp_status = 0x0e;
    snapshots.encode(&mut buf, &snap).unwrap();
    cap.file.append(&buf).unwrap();
    crate::sim_events::encode_joints_frame(&mut buf, snap.time_us, &joints).unwrap();
    cap.file.append(&buf).unwrap();
    crate::sim_events::encode_score_frame(&mut buf, snap.time_us, &decoded_score).unwrap();
    cap.file.append(&buf).unwrap();
    cap.file.finish().unwrap();

    let view = view.lock().unwrap();
    assert_eq!(view.rows, 15);
    let tr = crate::sim_events::sim_truth_at(&view.session, 0.0).unwrap();
    assert!((tr.pose.x - 1.2).abs() < 1e-4);
    assert_eq!(
        crate::sim_events::sim_score_at(&view.session, 0.02)
            .unwrap()
            .red_score,
        35
    );

    // Reloading the exact file via Replay's `log::read` must yield identical state
    let replayed = crate::log::read(&path).unwrap();
    assert_eq!(replayed.len(), 1);
    let replay = &replayed[0];
    for id in [0, 1] {
        assert_eq!(
            replay.stream_sources.get(&id),
            Some(&Some(wire::Source::Simulation))
        );
    }
    assert_eq!(replay.tracking_offset_ms, Some(0.0));
    assert!(replay.latest("ROBOT_POSE [source=robot]", 0.0).is_some());
    let input = |session, source| Recording {
        path: "sim_capture.log",
        session_index: 0,
        session,
        source,
    };
    let compare_with = |simulation| {
        compare(
            input(replay, "robot"),
            input(simulation, "simulation"),
            Alignment::SharedClock,
            0.01,
        )
    };
    let report = compare_with(replay).unwrap();
    assert_eq!(report["alignment"]["basis"], "recorded_shared_clock");
    assert_eq!(report["coverage"]["exact"], 2);
    assert_eq!(report["residuals"]["translation_m"]["rms"], 0.0);

    let mut other_run = Vec::new();
    ozton_sim_opt::recording::SimulationClock::new(None)
        .unwrap()
        .write_header(&mut other_run)
        .unwrap();
    ozton_sim_opt::recording::encode_truth_frame(&mut buf, &snap).unwrap();
    other_run.extend_from_slice(&buf);
    let other_sessions = crate::log::parse(other_run.as_slice()).unwrap();
    assert!(compare_with(&other_sessions[0])
        .unwrap_err()
        .contains("declared shared clock"));

    assert_eq!(
        crate::sim_events::recorded_layout(replay),
        Some(crate::scene::FieldLayout::Match)
    );
    let tr2 = crate::sim_events::sim_truth_at(replay, 0.0).unwrap();
    assert!((tr2.pose.x - 1.2).abs() < 1e-4);
    let stream = replay.competition_stream();
    assert_eq!(replay.streams[stream].len(), 2);
    assert_eq!(replay.latest(stream, 0.0).unwrap().text("mode"), "disabled");
    assert_eq!(
        replay.latest(stream, 0.02).unwrap().text("mode"),
        "autonomous"
    );
}
