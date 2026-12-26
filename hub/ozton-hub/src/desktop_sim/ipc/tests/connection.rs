use std::path::Path;

use super::*;

fn start(dir: &Path) -> IpcBridge {
    let game = ozton_sim_core::games::ProjectGame::default();
    IpcBridge::bind(
        dir.join("sim.sock"),
        dir.join("run.log"),
        None,
        game,
        game.for_route("default").id,
        robot_output(),
    )
    .unwrap()
}

#[test]
fn slow_robot_receives_the_starting_mode_and_controls_in_order() {
    let dir = tempfile::tempdir().unwrap();
    let bridge = start(dir.path());
    bridge.send(SimCommand::SetCompetition(3));
    let input = ControllerInput {
        connected: true,
        left_y: 80,
        ..ControllerInput::idle(0)
    };
    bridge.send(SimCommand::Controller(input));

    // Model a robot process still loading its field and shared libraries.
    thread::sleep(Duration::from_millis(100));
    let mut peer = UnixStream::connect(dir.path().join("sim.sock")).unwrap();
    peer.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    bridge.send(SimCommand::SetCompetition(0));
    bridge.send(SimCommand::Quit);
    let mut expected = encode_frame(CMD_SET_COMP, &[3]);
    expected.extend(encode_frame(CMD_CONTROLLER, &input.encode()));
    expected.extend(encode_frame(CMD_SET_COMP, &[0]));
    expected.extend(encode_frame(CMD_QUIT, &[]));
    let mut actual = vec![0; expected.len()];
    peer.read_exact(&mut actual).unwrap();
    assert_eq!(actual, expected);
    drop(peer);
    bridge.worker.join().unwrap().unwrap();
}

#[test]
fn interrupted_recording_reports_loss_and_preserves_complete_samples() {
    let dir = tempfile::tempdir().unwrap();
    let bridge = start(dir.path());
    let mut peer = UnixStream::connect(dir.path().join("sim.sock")).unwrap();
    let snap = TruthSnapshot {
        time_us: 10_000,
        ..Default::default()
    };
    let frame = encode_frame(MSG_TRUTH, &snap.encode());
    peer.write_all(&frame).unwrap();
    peer.write_all(&frame[..frame.len() - 1]).unwrap();
    drop(peer);

    let error = bridge.worker.join().unwrap().unwrap_err();
    assert!(error.contains("incomplete"), "{error}");
    let recorded = crate::log::read(&bridge.capture_path).unwrap();
    assert!(crate::sim_events::sim_truth_at(&recorded[0], 0.).is_some());
}

#[test]
fn invalid_display_reports_the_capture_error_without_interrupting_live_status() {
    use ozton_sim_core::protocol::MSG_DISPLAY;
    use ozton_sim_opt::recording::{MAX_DISPLAY_CHUNKS, RECORDING_CHUNK_BYTES};

    let dir = tempfile::tempdir().unwrap();
    let bridge = start(dir.path());
    let mut peer = UnixStream::connect(dir.path().join("sim.sock")).unwrap();
    let invalid = vec![0; MAX_DISPLAY_CHUNKS * RECORDING_CHUNK_BYTES + 1];
    peer.write_all(&encode_frame(MSG_DISPLAY, &invalid))
        .unwrap();
    let snap = TruthSnapshot {
        time_us: 250_000,
        ..Default::default()
    };
    peer.write_all(&encode_frame(MSG_TRUTH, &snap.encode()))
        .unwrap();
    drop(peer);
    let error = bridge.worker.join().unwrap().unwrap_err();
    assert!(error.contains("invalid display size"), "{error}");
    assert_eq!(bridge.status.lock().unwrap().time_s, 0.25);
}

#[test]
fn failed_robot_exit_surfaces_even_when_its_last_frame_was_complete() {
    use std::{env, process};

    use crate::desktop_sim::Sim;

    const SOCKET: &str = "OZTON_TEST_FAILING_ROBOT_SOCKET";
    if let Some(path) = env::var_os(SOCKET) {
        let mut peer = UnixStream::connect(path).unwrap();
        peer.write_all(&encode_frame(MSG_TRUTH, &TruthSnapshot::default().encode()))
            .unwrap();
        ozton_sim_core::local_socket::finish_telemetry(peer).unwrap();
        process::exit(23);
    }

    let dir = tempfile::tempdir().unwrap();
    let mut sim = Sim::default();
    sim.bridge = Some(start(dir.path()));
    sim.child = Some(
        process::Command::new(env::current_exe().unwrap())
            .arg("failed_robot_exit_surfaces")
            .env(SOCKET, dir.path().join("sim.sock"))
            .spawn()
            .unwrap(),
    );
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        sim.poll_child();
        if let Some(result) = sim.take_finished_capture() {
            let message = result.unwrap_err();
            assert!(message.contains("stopped unexpectedly"), "{message}");
            assert!(!sim.locked());
            break;
        }
        assert!(Instant::now() < deadline, "robot exit was not reported");
        thread::sleep(Duration::from_millis(5));
    }
}
