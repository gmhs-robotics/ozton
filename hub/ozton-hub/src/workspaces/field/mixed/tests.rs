use std::sync::Arc;

use super::*;
use crate::{app::tasks::Loaded, workspaces::field::Telemetry};

#[test]
fn reopening_mixed_history_keeps_focus_and_restores_entity_and_clock() {
    use ozton_analysis::recording::InputInfo;
    let history = |name, offset| {
        let mut input = InputInfo::new(name, "robot", Some(anchor(0, offset)));
        input
            .references
            .insert("operator_field".into(), "override_match".into());
        crate::log::Session {
            input: Some(input),
            ..Default::default()
        }
    };
    let run = Arc::new(Loaded::from_partial(
        "mixed.log".into(),
        vec![history("usb", 0), history("phone", 50_000)],
    ));
    let mut field = Workspace::default();
    let id = field.add(Source::Replay {
        run: run.clone(),
        index: 0,
        loader: None,
    });
    field.reopen_inputs(id, run.clone());
    field.update_views(0.);
    assert!(field
        .tabs
        .iter()
        .all(|tab| tab.replay.field_layout() == crate::scene::FieldLayout::Match));
    assert_eq!(field.active, Some(id));
    assert_eq!(field.tabs.len(), 2);
    let [first, second] = [0, 1].map(|i| field.sessions.inputs[&field.tabs[i].input]);
    assert_eq!(first.session, second.session);
    assert_eq!(first.entity, second.entity);
    assert_eq!(first.clock.unwrap().first.session_us, 0);
    assert_eq!(second.clock.unwrap().first.session_us, 50_000);

    field.begin_live();
    field.set_draft_layout(crate::scene::FieldLayout::Empty);
    field.choosing_sources = true;
    let view = field.add(Source::Replay {
        run: run.clone(),
        index: 0,
        loader: None,
    });
    field.reopen_inputs(view, run);
    assert_eq!(
        field.tab_mut(view).unwrap().replay.field_layout(),
        crate::scene::FieldLayout::Empty
    );
}

#[test]
fn attach_is_explicit_and_does_not_stretch_or_extrapolate_history() {
    let mut sessions = Sessions::default();
    sessions.insert(1, None);
    sessions.insert(2, Some(sessions.inputs[&1].session));
    let other = sessions.inputs[&2];
    assert_eq!(sessions.inputs[&1].session, other.session);
    assert_eq!(sessions.inputs[&1].entity, other.entity);
    assert!(other.clock.is_some());
    let map = anchor(500_000, 2_000_000);
    let history = crate::log::Session {
        duration: 1.,
        ..Default::default()
    };
    assert_eq!(alignment::in_range(map, 1_499_999, &history), None);
    assert_eq!(alignment::in_range(map, 2_000_000, &history), Some(0.5));
    assert_eq!(alignment::in_range(map, 2_500_001, &history), None);
    sessions.remove(1);
    assert!(sessions.inputs[&2].clock.is_some());
}

#[test]
fn split_moves_the_only_adapter_without_sharing_the_cursor() {
    let mut field = Workspace::default();
    let first = field.add(Source::Usb(Default::default()));
    let history = Arc::new(crate::log::Session {
        duration: 5.,
        ..Default::default()
    });
    field.tab_mut(first).unwrap().data = Some(Data::Telemetry(Telemetry::camera(history.clone())));
    let second = field.new_view_of(first).unwrap();
    field.tab_mut(second).unwrap().replay.seek(2.);
    field.update_views(0.);
    assert_eq!(field.sessions.inputs.len(), 1);
    assert!(Arc::ptr_eq(
        &field.tab_mut(second).unwrap().history().unwrap(),
        &history
    ));
    assert!(field.tab_mut(first).unwrap().replay.follow_live);
    field.close(first);
    let tab = field.tab_mut(second).unwrap();
    assert_eq!(tab.replay.t, 2.);
    assert!(matches!(tab.source, Source::Usb(_)));
    field.keep_running(second);
    assert!(field.visible().is_empty());
    field.focus(second);
    assert_eq!(field.visible(), [second]);
    field.close(second);
    assert!(field.sessions.inputs.is_empty());
}

#[test]
fn one_operator_field_and_no_mixed_worlds() {
    use crate::scene::FieldLayout;
    let mut field = Workspace::default();
    let first = field.attach(Source::Usb(Default::default())).unwrap();
    let session = field.session_id(first).unwrap();
    field.set_session_layout(session, FieldLayout::Skills);
    let second = field.add_phone("observer".into()).unwrap();
    assert_eq!(
        field.tab_mut(second).unwrap().replay.field_layout(),
        FieldLayout::Skills
    );
    field.set_session_layout(session, FieldLayout::Match);
    for id in [first, second] {
        assert_eq!(
            field.tab_mut(id).unwrap().replay.field_layout(),
            FieldLayout::Match
        );
    }
    assert!(field
        .attach(Source::Simulation(Default::default()))
        .is_err());
    field.begin_live();
    let simulation = field
        .attach(Source::Simulation(Default::default()))
        .unwrap();
    assert!(field.add_phone("observer".into()).is_err());
    assert_ne!(field.session_id(simulation), Some(session));
    assert_eq!(
        field.tab_mut(simulation).unwrap().replay.field_layout(),
        FieldLayout::Match
    );
}

#[test]
fn gizmo_choices_follow_existing_and_new_sessions() {
    let mut field = Workspace::default();
    let first = field.attach(Source::Usb(Default::default())).unwrap();
    let first_session = field.session_id(first);
    field.begin_live();
    let second = field
        .attach(Source::Simulation(Default::default()))
        .unwrap();
    assert_ne!(field.session_id(second), first_session);

    let shared = &field.tab_mut(first).unwrap().replay.gizmo_settings;
    let mut settings = shared.get();
    settings.visible = false;
    settings.choices.outline = false;
    shared.set(settings);
    assert!(!field.tab_mut(second).unwrap().replay.show_gizmos());

    field.tab_mut(second).unwrap().replay.reset();
    field.begin_live();
    let third = field.attach(Source::Usb(Default::default())).unwrap();
    let shared = &field.tab_mut(third).unwrap().replay.gizmo_settings;
    assert!(!shared.get().visible);
    settings.visible = true;
    shared.set(settings);
    for view in [first, second, third] {
        assert_eq!(
            field.tab_mut(view).unwrap().replay.gizmos(),
            settings.choices
        );
    }
}

fn publish_pose(field: &Workspace, publisher: &str, sequence: u64) {
    send_pose(field, publisher, sequence, &field.listener().unwrap().token);
}

fn send_pose(field: &Workspace, publisher: &str, sequence: u64, token: &str) {
    use std::{
        io::{Read, Write},
        net::TcpStream,
        time::Duration,
    };

    use ozton_log::Value;

    let listener = field.listener.as_ref().unwrap();
    let map = &crate::field_map::field_map().identity;
    let mut bytes = ozton_log::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    ozton_log::Source::ExternalObservation
        .encode(&mut frame, 0)
        .unwrap();
    bytes.extend_from_slice(&frame);
    ozton_log::encode_in(
        &mut frame,
        0,
        "CAMERA_POSE",
        Some(Duration::from_micros(sequence * 10_000)),
        [
            ("sequence", Value::Unsigned(sequence)),
            ("x_m", Value::Number(1.)),
            ("y_m", Value::Number(2.)),
            ("heading_rad", Value::Number(3.)),
            ("field_map_id", Value::Text(&map.id)),
            ("field_map_revision", Value::Unsigned(map.revision.into())),
        ],
    )
    .unwrap();
    bytes.extend_from_slice(&frame);
    let mut stream = TcpStream::connect(listener.address).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    write!(stream, "POST /v1/cameras/{publisher}/poses HTTP/1.1\r\nHost: localhost\r\nAuthorization: Bearer {}\r\nContent-Type: application/vnd.ozton.ozlog\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", token, bytes.len()).unwrap();
    stream.write_all(&bytes).unwrap();
    let mut response = String::new();
    stream.read_to_string(&mut response).unwrap();
    assert!(response.starts_with("HTTP/1.1 204"), "{response}");
}

#[test]
fn phone_removal_and_listener_pause_checkpoint_only_affected_sessions() {
    let root = tempfile::tempdir().unwrap();
    let mut field = Workspace {
        companion_project: Some(root.path().to_owned()),
        listen_address: "127.0.0.1:0".into(),
        ..Default::default()
    };
    field.start_companion_listener().unwrap();
    let first = field.listener().unwrap().pair_test_phone("first");
    let second = field.listener().unwrap().pair_test_phone("second");
    let poll = |field: &mut Workspace| {
        let notices = field.poll(Some(root.path()), 0., &Default::default());
        assert!(notices.iter().all(Result::is_ok), "{notices:?}");
    };
    let wait = |field: &mut Workspace, session| {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while field.busy_session(session) {
            assert!(std::time::Instant::now() < deadline, "saving timed out");
            poll(field);
            std::thread::yield_now();
        }
    };
    let first_view = field.add_phone("first".into()).unwrap();
    let second_view = field.add_phone("second".into()).unwrap();
    let mixed = field.session_id(first_view).unwrap();
    assert_eq!(field.session_id(second_view), Some(mixed));
    field.begin_live();
    let separate_view = field.add_phone("second".into()).unwrap();
    let separate = field.session_id(separate_view).unwrap();
    assert_ne!(mixed, separate);
    assert_eq!(field.open_phone("second".into()), separate_view);
    assert_eq!(field.add_phone("second".into()).unwrap(), separate_view);

    send_pose(&field, "first", 1, &first);
    send_pose(&field, "second", 1, &second);
    poll(&mut field);
    assert!(field.recording_status(first_view).unwrap().1);
    assert!(field.recording_status(separate_view).unwrap().1);
    let path = field.capture_path(first_view).unwrap().to_owned();
    send_pose(&field, "first", 2, &first);
    send_pose(&field, "second", 2, &second);
    field.remove_phone("first").unwrap();
    poll(&mut field);
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while !field.recording_status(second_view).unwrap().1 {
        assert!(
            std::time::Instant::now() < deadline,
            "remaining phone did not resume"
        );
        poll(&mut field);
        std::thread::yield_now();
    }
    assert!(field.recording_status(separate_view).unwrap().1);
    assert_eq!(field.paired_phones().len(), 1);
    assert_eq!(field.publishers().len(), 1);
    send_pose(&field, "second", 3, &second);
    field.pause_companion_listener().unwrap();
    wait(&mut field, mixed);
    let recorded = crate::log::read(&path).unwrap();
    assert_eq!(recorded.len(), 3);
    assert!(recorded.iter().take(2).all(|source| source
        .rows
        .iter()
        .any(|row| row.kind == "CAMERA_POSE" && row.timestamp_us == Some(20_000))));
    assert!(recorded[2]
        .rows
        .iter()
        .any(|row| row.kind == "CAMERA_POSE" && row.timestamp_us == Some(30_000)));
    wait(&mut field, separate);
    assert_eq!(field.paired_phones().get("second"), Some(&false));
    assert!(field.publishers().is_empty());
    assert_eq!(field.session_views().count(), 2);
    assert_eq!(field.tabs.len(), 3);
    let recorded = crate::log::read(field.capture_path(separate_view).unwrap()).unwrap();
    assert_eq!(recorded.len(), 1);
    assert!(recorded[0]
        .rows
        .iter()
        .any(|row| row.kind == "CAMERA_POSE" && row.timestamp_us == Some(30_000)));

    field.start_companion_listener().unwrap();
    publish_pose(&field, "first", 4);
    publish_pose(&field, "second", 4);
    poll(&mut field);
    assert!(field.recording_status(first_view).unwrap().1);
    assert_eq!(field.capture_path(first_view).unwrap(), path);
    publish_pose(&field, "first", 5);
    publish_pose(&field, "second", 5);
    field.pause_capture(mixed);
    wait(&mut field, mixed);
    let recorded = crate::log::read(&path).unwrap();
    assert_eq!(recorded.len(), 5);
    assert!(recorded.iter().skip(3).all(|source| source
        .rows
        .iter()
        .any(|row| row.kind == "CAMERA_POSE" && row.timestamp_us == Some(50_000))));
}

#[test]
fn preview_and_record_session_follow_live_phones_through_the_last_batch() {
    let root = tempfile::tempdir().unwrap();
    let mut field = Workspace {
        companion_project: Some(root.path().to_owned()),
        listen_address: "127.0.0.1:0".into(),
        ..Default::default()
    };
    field.start_companion_listener().unwrap();
    let phones = ["first", "second"];
    for name in phones {
        publish_pose(&field, name, 1);
        field.add_phone(name.to_owned()).unwrap();
    }
    let poll = |field: &mut Workspace| {
        let notices = field.poll(Some(root.path()), 0., &Default::default());
        assert!(notices.iter().all(Result::is_ok), "{notices:?}");
    };
    poll(&mut field);
    let first_phone = field.tabs[0].id;
    assert_eq!(field.add_phone("first".into()).unwrap(), first_phone);
    assert_eq!(field.open_phone("first".into()), first_phone);
    assert_eq!(field.tabs.len(), 2);
    let session = field.sessions.inputs[&field.tabs[0].input].session;
    assert!(field.recording_status(field.tabs[0].id).unwrap().1);
    assert!(field
        .tabs
        .iter()
        .all(|tab| tab.needs_live_frames() && !tab.source.streaming()));
    assert!(field.recording_sessions());
    assert!(field
        .tabs
        .iter()
        .all(|tab| matches!(&tab.data, Some(Data::Camera(camera))
        if camera.pose.is_some() && camera.recording_enabled() && tab.history().is_some())));
    assert!(root.path().join(".ozton/runs").exists());

    let first = field.tabs[0].id;
    assert!(field.layout_locked(session));
    assert!(field.last_live_view(first));
    assert!(field.recording_sessions());
    for name in phones {
        publish_pose(&field, name, 2);
    }
    poll(&mut field);
    assert!(field
        .tabs
        .iter()
        .all(|tab| matches!(&tab.data, Some(Data::Camera(camera)) if camera.recording_enabled())));
    for name in phones {
        publish_pose(&field, name, 3);
    }
    let wait_for_save = |field: &mut Workspace| {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while field.recording_sessions() {
            assert!(std::time::Instant::now() < deadline, "saving timed out");
            std::thread::yield_now();
            poll(field);
        }
    };
    let path = field.capture_path(first).unwrap().to_owned();
    assert_eq!(field.capture_state(&path), Some(CaptureStatus::Recording));
    field.toggle_recording(first, Some(root.path())).unwrap();
    assert_eq!(field.capture_state(&path), Some(CaptureStatus::Saving));
    assert!(field.capture_busy(&path));
    wait_for_save(&mut field);
    assert_eq!(field.capture_state(&path), Some(CaptureStatus::Paused));
    assert!(!field.capture_busy(&path));
    assert!(field.pending_recordings.is_empty());
    assert_eq!(field.capture_path(first), Some(path.as_path()));
    let saved = ozton_analysis::log::read(&path).unwrap();
    assert_eq!(saved.len(), 2);
    for source in saved {
        let poses = source
            .rows
            .iter()
            .filter(|row| row.kind == "CAMERA_POSE")
            .map(|row| row.timestamp_us)
            .collect::<Vec<_>>();
        assert_eq!(poses, [Some(20_000), Some(30_000)]);
    }
    poll(&mut field);
    assert!(field
        .publishers
        .values()
        .all(|camera| !camera.recording_enabled()));

    for name in phones {
        publish_pose(&field, name, 4);
    }
    field.start_capture(session, root.path()).unwrap();
    assert_eq!(field.capture_path(first).unwrap(), path);
    for name in phones {
        publish_pose(&field, name, 5);
    }
    field.pause_capture(session);
    field.close(first);
    wait_for_save(&mut field);
    assert_eq!(field.tabs.len(), 1);
    let saved = ozton_analysis::log::read(&path).unwrap();
    assert_eq!(
        root.path().join(".ozton/runs").read_dir().unwrap().count(),
        1
    );
    assert_eq!(saved.len(), 4);
    let synchronized = ozton_analysis::synchronized::SynchronizedSession::open(&path).unwrap();
    let name = &saved[0].input.as_ref().unwrap().id;
    assert!(synchronized.pose(name, "camera").is_err());
    assert!(synchronized.pose_epoch(name, Some(1), "camera").is_ok());
    let timeline = crate::log::Session::timeline(&saved).unwrap();
    assert_eq!(timeline.stream_sources.len(), 4);
    let end = saved[..2]
        .iter()
        .map(|input| {
            input
                .input
                .as_ref()
                .unwrap()
                .clock
                .unwrap()
                .first
                .session_us
                + 10000
        })
        .max()
        .unwrap();
    assert!(saved[2..].iter().all(|input| input
        .input
        .as_ref()
        .unwrap()
        .clock
        .unwrap()
        .first
        .session_us
        >= end));
    let reopened = Loaded::from_complete(path.clone(), saved.clone()).unwrap();
    assert_eq!(reopened.sessions.len(), 2);
    assert_eq!(reopened.overview.unwrap().rows.len(), timeline.rows.len());
    assert!(timeline
        .rows
        .windows(2)
        .all(|pair| pair[0].time <= pair[1].time));
    assert!(saved.iter().all(|source| source
        .rows
        .iter()
        .all(|row| row.timestamp_us != Some(40_000))));
    assert!(saved.iter().skip(2).all(|source| source
        .rows
        .iter()
        .any(|row| row.timestamp_us == Some(50_000))));
}

#[test]
fn simulation_can_record_from_the_first_packet_and_resume_after_reset() {
    use ozton_log::{Source as Origin, Value};
    let root = tempfile::tempdir().unwrap();
    let mut field = Workspace::default();
    let id = field
        .attach(Source::Simulation(Default::default()))
        .unwrap();
    let session = field.session_id(id).unwrap();
    let mut metadata = Vec::new();
    Origin::Simulation.encode(&mut metadata, 0).unwrap();
    let mut frame = Vec::new();
    for epoch in 0..2 {
        field.start_capture(session, root.path()).unwrap();
        let feed = field.tab_mut(id).unwrap().feed().unwrap();
        feed.set_metadata(metadata.clone());
        for t in [0, 5000000] {
            ozton_log::encode(
                &mut frame,
                "SAMPLE",
                Some(std::time::Duration::from_micros(t)),
                [("epoch", Value::Unsigned(epoch))],
            )
            .unwrap();
            assert!(feed.publish(&frame));
        }
        if let Source::Simulation(sim) = &mut field.tab_mut(id).unwrap().source {
            sim.reset_run();
        }
        let mut notices = Vec::new();
        let start = std::time::Instant::now();
        while field.recording_sessions() {
            field.poll_captures(&mut notices);
            assert!(start.elapsed() < std::time::Duration::from_secs(5));
            std::thread::yield_now();
        }
        assert!(notices.iter().all(Result::is_ok));
        assert!(!feed.recording());
    }
    let inputs = crate::log::read(field.capture_path(id).unwrap()).unwrap();
    let timeline = crate::log::Session::timeline(&inputs).unwrap();
    assert_eq!(timeline.stream_sources.len(), 2);
    assert!(timeline.duration >= 10.);
}

#[test]
fn simulation_shortcut_asks_for_field_before_opening_the_private_source() {
    use crate::scene::FieldLayout;
    let mut field = Workspace::default();
    let live = field.add_phone("observer".into()).unwrap();
    field.configure(Source::Simulation(Default::default()));
    assert!(field.choosing_field());
    assert_eq!(field.draft_layout(), FieldLayout::Match);
    field.set_draft_layout(FieldLayout::Skills);
    field.choosing_sources = true;
    assert!(!field.choosing_field());
    field.commit_draft().unwrap();
    let simulation = field.active.unwrap();
    assert_ne!(field.session_id(simulation), field.session_id(live));
    assert_eq!(
        field.tab_mut(simulation).unwrap().replay.field_layout(),
        FieldLayout::Skills
    );
}

#[test]
fn setup_locks_field_and_late_phone_joins_without_interrupting_recording() {
    use crate::scene::FieldLayout;
    let root = tempfile::tempdir().unwrap();
    let mut field = Workspace {
        companion_project: Some(root.path().to_owned()),
        listen_address: "127.0.0.1:0".into(),
        ..Default::default()
    };
    field.start_companion_listener().unwrap();
    field.begin_live();
    field.choosing_sources = true;
    let view = field.add_phone("first".into()).unwrap();
    let session = field.session_id(view).unwrap();
    let poll = |field: &mut Workspace| {
        let notices = field.poll(Some(root.path()), 0., &Default::default());
        assert!(notices.iter().all(Result::is_ok), "{notices:?}");
    };
    poll(&mut field);
    assert!(field.capture_path(view).is_none());
    publish_pose(&field, "first", 1);
    poll(&mut field);
    let path = field.capture_path(view).unwrap().to_owned();
    field.set_session_layout(session, FieldLayout::Empty);
    let second = field.add_phone("second".into()).unwrap();
    publish_pose(&field, "first", 2);
    publish_pose(&field, "second", 1);
    poll(&mut field);
    let tab = field.tab_mut(second).unwrap();
    assert_eq!(tab.replay.field_layout(), FieldLayout::Match);
    publish_pose(&field, "first", 3);
    publish_pose(&field, "second", 2);
    field.toggle_recording(view, Some(root.path())).unwrap();
    field.close_session(session);
    let saved = crate::log::read(&path).unwrap();
    assert_eq!(saved.len(), 2);
    let offset = |index: usize| {
        saved[index]
            .input
            .as_ref()
            .unwrap()
            .clock
            .unwrap()
            .first
            .session_us
    };
    assert!(offset(1) > offset(0));
    assert_eq!(
        saved
            .iter()
            .map(|s| s.rows.iter().filter(|r| r.kind == "CAMERA_POSE").count())
            .collect::<Vec<_>>(),
        [2, 1]
    );
}

fn camera_session() -> (tempfile::TempDir, Workspace, u64) {
    let root = tempfile::tempdir().unwrap();
    let mut field = Workspace {
        companion_project: Some(root.path().to_owned()),
        listen_address: "127.0.0.1:0".into(),
        ..Default::default()
    };
    field.start_companion_listener().unwrap();
    publish_pose(&field, "tripod", 1);
    let view = field.add_phone("tripod".into()).unwrap();
    (root, field, view)
}

#[test]
fn closing_the_only_camera_publishes_the_final_batch_and_save_notice() {
    let (root, mut field, view) = camera_session();
    let notices = field.poll(Some(root.path()), 0., &Default::default());
    assert!(notices.iter().all(Result::is_ok));
    let path = field.capture_path(view).unwrap().to_owned();
    assert!(path
        .file_name()
        .unwrap()
        .to_str()
        .unwrap()
        .starts_with("field-camera-"));
    for sequence in 2..=16 {
        publish_pose(&field, "tripod", sequence);
    }
    field.close(view);
    assert!(field.capture_state(&path).is_none());
    let notices = field.poll(Some(root.path()), 0., &Default::default());
    assert!(notices
        .iter()
        .any(|notice| matches!(notice, Ok("Recording saved to project recordings"))));
    let saved = crate::log::read(&path).unwrap();
    let times = saved[0]
        .rows
        .iter()
        .filter(|row| row.kind == "CAMERA_POSE")
        .filter_map(|row| row.timestamp_us)
        .collect::<Vec<_>>();
    assert_eq!(
        times,
        (2..=16)
            .map(|sequence| sequence * 10_000)
            .collect::<Vec<_>>()
    );
}

#[test]
fn failed_start_is_visible_and_can_be_retried_without_repeated_auto_attempts() {
    let (root, mut field, view) = camera_session();
    let blocked = root.path().join(".ozton/runs");
    std::fs::create_dir_all(root.path().join(".ozton")).unwrap();
    std::fs::write(&blocked, b"").unwrap();
    let first = field.poll(Some(root.path()), 0., &Default::default());
    assert!(first.iter().any(Result::is_err));
    std::fs::remove_file(blocked).unwrap();
    assert!(field.capture_failure(view).is_some());
    let next = field.poll(Some(root.path()), 0., &Default::default());
    assert!(next.is_empty());
    assert!(field.capture_path(view).is_none());
    field.toggle_recording(view, Some(root.path())).unwrap();
    assert!(field.capture_failure(view).is_none());
    assert_eq!(
        field.recording_status(view).unwrap().0,
        CaptureStatus::Recording
    );
}

#[test]
fn a_failed_checkpoint_reports_the_cause_instead_of_a_saved_run() {
    let (root, mut field, view) = camera_session();
    let notices = field.poll(Some(root.path()), 0., &Default::default());
    assert!(notices.iter().all(Result::is_ok));
    let path = field.capture_path(view).unwrap().to_owned();
    let feed = field.tab_mut(view).unwrap().feed().unwrap();
    assert!(feed.publish(&[0xff]));
    field.toggle_recording(view, Some(root.path())).unwrap();
    let mut notices = Vec::new();
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    loop {
        field.poll_captures(&mut notices);
        if !field.recording_sessions() {
            break;
        }
        assert!(std::time::Instant::now() < deadline);
        std::thread::yield_now();
    }
    assert!(matches!(notices.as_slice(), [Err(_)]));
    assert_eq!(field.capture_state(&path), Some(CaptureStatus::Failed));
    assert!(field
        .capture_failure(view)
        .unwrap()
        .contains("Incomplete native recording batch"));
    assert!(!feed.recording());
}
