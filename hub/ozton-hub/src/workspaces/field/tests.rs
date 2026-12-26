use std::{path::PathBuf, sync::Arc};

use super::{Data, Source, Workspace};
use crate::{app::tasks::Loaded, log};

fn recording(name: &str, durations: &[f64]) -> Source {
    let sessions = durations
        .iter()
        .map(|&duration| {
            Arc::new(log::Session {
                duration,
                ..Default::default()
            })
        })
        .collect();
    Source::Replay {
        run: Arc::new(Loaded {
            path: PathBuf::from(name),
            sessions,
            pose_sources: vec![Vec::new(); durations.len()],
            stream_timing: (0..durations.len()).map(|_| Vec::new()).collect(),
            reports: durations
                .iter()
                .map(|_| Arc::new(serde_json::Value::Null))
                .collect(),
        }),
        index: 0,
        loader: None,
    }
}

#[test]
fn replay_sessions_keep_independent_cursors_and_selection() {
    let mut field = Workspace::default();
    let first = field.add(recording("first.log", &[8.0, 9.0]));
    let second = field.add(recording("second.log", &[4.0]));
    field.tab_mut(first).unwrap().replay.t = 7.0;
    field.tab_mut(second).unwrap().replay.t = 2.0;
    field.tab_mut(second).unwrap().pinned = false;
    field.focus(first);
    field.tab_mut(first).unwrap().select_recording_session(1);
    field.poll(None, 0.0);
    let first_tab = field.tab_mut(first).unwrap();
    assert_eq!(first_tab.replay.t, 0.0);
    let Some(Data::Telemetry(data)) = &first_tab.data else {
        panic!("missing replay snapshot");
    };
    assert_eq!(data.session.as_ref().unwrap().duration, 9.0);
    assert_eq!(field.tab_mut(second).unwrap().replay.t, 2.0);
    assert!(!field.tab_mut(second).unwrap().pinned);
    assert_eq!(field.recording().unwrap().1, 1);
    field.close(first);
    assert_eq!(field.active, Some(second));
    assert_eq!(
        field.recording().unwrap().0.path,
        PathBuf::from("second.log")
    );
}

#[test]
fn design_v21_concurrent_multi_instance_sessions_and_split_views() {
    use super::SplitMode;
    use crate::workspaces::field::camera::CameraView;

    let mut field = Workspace::default();
    // Two instances of every source kind concurrently (8 independent sessions).
    let usb_a = field.add(Source::Usb(Default::default()));
    let usb_b = field.add(Source::Usb(Default::default()));
    let cam_a = field.add(Source::Camera(CameraView::new("overhead".into())));
    let cam_b = field.add(Source::Camera(CameraView::new("side".into())));
    let rep_a = field.add(recording("west-04.log", &[15.0]));
    let rep_b = field.add(recording("west-04.log", &[15.0]));
    let sim_a = field.add(Source::Simulation(Default::default()));
    let sim_b = field.add(Source::Simulation(Default::default()));

    assert_eq!(field.tabs.len(), 8);
    assert_ne!(usb_a, usb_b);
    assert_ne!(cam_a, cam_b);
    assert_ne!(rep_a, rep_b);
    assert_ne!(sim_a, sim_b);

    // Independent clocks on two replays of the same file.
    field.tab_mut(rep_a).unwrap().replay.t = 6.45;
    field.tab_mut(rep_b).unwrap().replay.t = 1.25;
    assert_eq!(field.tab_mut(rep_a).unwrap().replay.t, 6.45);
    assert_eq!(field.tab_mut(rep_b).unwrap().replay.t, 1.25);

    // New view of session splits right and preserves original session.
    let dup = field.new_view_of(rep_a).unwrap();
    assert_eq!(field.split_mode, SplitMode::SplitRight);
    assert_eq!(field.active, Some(dup));
    assert_eq!(field.secondary, Some(rep_a));

    // Split below, detach into native OS window, and reset layout.
    field.set_split(SplitMode::SplitBelow);
    assert_eq!(field.split_mode, SplitMode::SplitBelow);
    field.tab_mut(dup).unwrap().detached = true;
    assert!(field.tab_mut(dup).unwrap().detached);
    field.tab_mut(dup).unwrap().detached = false;
    field.reset_layout();
    assert_eq!(field.split_mode, SplitMode::Single);
    assert!(field.secondary.is_none());
}

#[test]
fn design_v21_responsive_breakpoints_match_spec() {
    use crate::theme::responsive_layout;

    // 1280 and 1010 show workspace tabs and inspector.
    for w in [1920.0, 1440.0, 1280.0, 1010.0] {
        let r = responsive_layout(w);
        assert!(r.workspace_tabs, "w={w}");
        assert!(r.show_inspector, "w={w}");
        assert!(!r.inspector_overlay, "w={w}");
    }
    // Below 1010 collapses workspace tabs while keeping inspector.
    for w in [1009.0, 800.0, 769.0] {
        let r = responsive_layout(w);
        assert!(!r.workspace_tabs, "w={w}");
        assert!(r.show_inspector, "w={w}");
        assert!(!r.inspector_overlay, "w={w}");
    }
    // Below 769 moves inspector into dismissible overlay too.
    for w in [768.0, 480.0] {
        let r = responsive_layout(w);
        assert!(!r.workspace_tabs, "w={w}");
        assert!(!r.show_inspector, "w={w}");
        assert!(r.inspector_overlay, "w={w}");
    }
}

#[test]
fn split_focus_keeps_both_sessions_visible_and_replaces_closed_panes() {
    use super::SplitMode;
    let mut field = Workspace::default();
    let first = field.add(recording("one.log", &[1.0]));
    let second = field.add(recording("two.log", &[2.0]));
    field.set_split(SplitMode::SplitRight);
    field.focus(first);
    assert_eq!(field.active, Some(first));
    assert_eq!(field.secondary, Some(second));
    field.close(first);
    assert_eq!(field.active, Some(second));
    assert_eq!(field.split_mode, SplitMode::Single);
    assert_eq!(field.secondary, None);
}

#[test]
fn split_views_exclude_detached_sessions_and_keep_independent_transport() {
    let mut workspace = Workspace::default();
    let first = workspace.add(recording("one.log", &[20.0]));
    let second = workspace.new_view_of(first).unwrap();
    workspace.set_split(super::SplitMode::SplitRight);
    assert_eq!(workspace.visible(), vec![first, second]);
    workspace.tab_mut(first).unwrap().detached = true;
    assert_eq!(workspace.visible(), vec![second]);
    workspace.tab_mut(first).unwrap().replay.seek(10.);
    workspace.tab_mut(first).unwrap().replay.transport(20.);
    workspace.poll(None, 0.25);
    assert_eq!(workspace.tab_mut(first).unwrap().replay.t, 10.25);
    assert_eq!(workspace.tab_mut(second).unwrap().replay.t, 0.);
    workspace.tab_mut(first).unwrap().detached = false;
    assert_eq!(workspace.visible(), vec![first, second]);
}

#[test]
fn closing_a_capture_waits_for_save_before_queuing_replay() {
    use std::sync::mpsc;

    use super::camera::Capture;

    let mut field = Workspace::default();
    let empty = field.add_phone();
    field.close(empty);
    assert!(field.tabs.is_empty());
    assert!(field.pending_recordings.is_empty());

    let camera = field.add_phone();
    let (saved, saving) = mpsc::channel();
    let Source::Camera(view) = &mut field.tab_mut(camera).unwrap().source else {
        panic!("expected a phone tab");
    };
    view.capture = Capture::Saving(saving);

    field.close(camera);
    field.poll(None, 0.);
    assert!(field.tab_mut(camera).is_some());
    assert!(field.pending_recordings.is_empty());

    let path = std::path::PathBuf::from("camera.log");
    saved.send(Ok(Some(path.clone()))).unwrap();
    field.poll(None, 0.);
    assert!(field.tabs.is_empty());
    assert_eq!(field.pending_recordings.pop_front(), Some(path));
    field.poll(None, 0.);
    assert!(field.pending_recordings.is_empty());
}

#[test]
fn split_and_tiled_views_have_one_controller_destination() {
    let mut app = crate::App {
        page: crate::shell::Page::Field,
        ..Default::default()
    };
    let first = app.field.add(Source::Simulation(Default::default()));
    let second = app.field.add(Source::Simulation(Default::default()));
    app.field.set_split(super::SplitMode::SplitRight);
    assert_eq!(app.controller_target(), Some(second));
    app.field.focus(first);
    assert_eq!(app.field.visible(), [first, second]);
    assert_eq!(app.controller_target(), Some(first));
    app.field.toggle_tiling();
    let replay = app.field.add(recording("review.log", &[4.0]));
    assert_eq!(app.field.visible(), [first, second, replay]);
    assert_eq!(app.controller_target(), None);
    app.field.focus(second);
    assert_eq!(app.controller_target(), Some(second));
    app.page = crate::shell::Page::Robot;
    assert_eq!(app.controller_target(), None);
    app.page = crate::shell::Page::Field;
    app.field.tab_mut(second).unwrap().detached = true;
    assert_eq!(app.controller_target(), Some(second));
    assert!(!app.field.visible().contains(&second));
}

#[test]
fn comparison_shows_the_inspector_and_yields_to_an_explicit_section() {
    let mut field = Workspace {
        inspector_open: Some(false),
        ..Default::default()
    };
    field.open_comparison();
    assert_eq!(field.inspector_open, Some(true));
    assert!(field.comparing_poses());
    field.select_inspector(3);
    assert_eq!(field.inspector_tab, 3);
    assert!(!field.comparing_poses());
}

#[test]
fn studio_lighting_is_opt_in_and_survives_session_changes() {
    let mut app = crate::App::default();
    app.apply_viewport_prefs();
    assert!(!app.preview.effects.high_quality);
    assert!(!app.field.effects.high_quality);
    app.prefs.render_high_quality = Some(true);
    app.prefs.render_shadows = Some(false);
    app.apply_viewport_prefs();
    let id = app.field.add(recording("run.log", &[1., 2.]));
    let tab = app.field.tab_mut(id).unwrap();
    tab.select_recording_session(1);
    assert!(tab.replay.effects.high_quality && tab.replay.effects.reflections);
    assert!(!tab.replay.effects.shadows);
    app.prefs.restore_device_defaults();
    app.apply_viewport_prefs();
    assert!(!app.field.tab_mut(id).unwrap().replay.effects.high_quality);
}

#[test]
fn streaming_replay_drains_latest_preserves_playhead_and_triggers_autoplay() {
    use std::sync::{atomic::AtomicBool, mpsc};

    use crate::app::tasks::{
        stream::{StreamUpdate, StreamingRun},
        Loaded,
    };

    let make_loaded = |duration: f64, rows: usize| {
        let mut session = log::Session {
            duration,
            ..Default::default()
        };
        let mut frame = Vec::new();
        ozton_log::encode(
            &mut frame,
            "POSE",
            Some(std::time::Duration::from_millis((duration * 1000.0) as u64)),
            std::iter::empty::<(&str, ozton_log::Value<'_>)>(),
        )
        .unwrap();
        let mut dec = ozton_log::Decoder::default();
        dec.push(&frame);
        let packet = dec.next().unwrap();
        for ordinal in 1..=rows {
            session.rows.push(log::Row::from_packet(&packet, ordinal));
        }
        Arc::new(Loaded::from_partial(
            PathBuf::from("stream.log"),
            vec![session],
        ))
    };

    let cancel = Arc::new(AtomicBool::new(false));
    let (tx, rx) = mpsc::channel();
    let loader = StreamingRun::from_parts(Arc::clone(&cancel), rx, 1000, true);
    let mut field = Workspace::default();
    let id = field.add(Source::Replay {
        run: Arc::new(Loaded::placeholder(PathBuf::from("stream.log"))),
        index: 0,
        loader: Some(loader),
    });

    assert_eq!(field.tab_mut(id).unwrap().load_progress(), Some((0, 1000)));
    assert!(field.recording_loading());

    // Queue two partial snapshots before poll: only the latest should be applied, and autoplay starts.
    tx.send(StreamUpdate::Snapshot {
        run: make_loaded(2.0, 2),
        bytes_read: 200,
        total_bytes: 1000,
        complete: false,
    })
    .unwrap();
    tx.send(StreamUpdate::Snapshot {
        run: make_loaded(5.0, 5),
        bytes_read: 500,
        total_bytes: 1000,
        complete: false,
    })
    .unwrap();
    field.poll(None, 0.0);

    let tab = field.tab_mut(id).unwrap();
    assert_eq!(tab.load_progress(), Some((500, 1000)));
    assert!(
        tab.replay.is_playing(),
        "autoplay should start on first non-empty snapshot"
    );
    let Some(Data::Telemetry(data)) = &tab.data else {
        panic!("expected telemetry");
    };
    assert_eq!(data.session.as_ref().unwrap().duration, 5.0);

    // User scrubs to t=3.25 and pauses; final snapshot must preserve t and paused state.
    tab.replay.seek(3.25);
    tab.replay.follow = true;
    tx.send(StreamUpdate::Snapshot {
        run: make_loaded(12.0, 12),
        bytes_read: 1000,
        total_bytes: 1000,
        complete: true,
    })
    .unwrap();
    let notices = field.poll(None, 0.0);
    assert!(notices.iter().any(|r| matches!(r, Ok("Recording loaded"))));

    assert!(!field.recording_loading());
    let tab = field.tab_mut(id).unwrap();
    assert!(!tab.is_loading());
    assert_eq!(tab.replay.t, 3.25);
    assert!(!tab.replay.is_playing());
    assert!(tab.replay.follow);
    let Some(Data::Telemetry(data)) = &tab.data else {
        panic!("expected telemetry");
    };
    assert_eq!(data.session.as_ref().unwrap().duration, 12.0);
}

#[test]
fn closing_streaming_replay_cancels_loader_and_errors_clean_up_tab() {
    use std::sync::{
        atomic::{AtomicBool, Ordering},
        mpsc,
    };

    use crate::app::tasks::{
        stream::{StreamUpdate, StreamingRun},
        Loaded,
    };

    // Closing a loading tab sets the cancellation flag immediately.
    let cancel = Arc::new(AtomicBool::new(false));
    let (_tx, rx) = mpsc::channel();
    let mut field = Workspace::default();
    let id = field.add(Source::Replay {
        run: Arc::new(Loaded::placeholder(PathBuf::from("big.log"))),
        index: 0,
        loader: Some(StreamingRun::from_parts(
            Arc::clone(&cancel),
            rx,
            10_000,
            false,
        )),
    });
    assert!(!cancel.load(Ordering::Relaxed));
    field.close(id);
    assert!(cancel.load(Ordering::Relaxed));
    assert!(field.tabs.is_empty());

    // Stream failure removes the tab and emits an error notice.
    let cancel2 = Arc::new(AtomicBool::new(false));
    let (tx2, rx2) = mpsc::channel();
    let id2 = field.add(Source::Replay {
        run: Arc::new(Loaded::placeholder(PathBuf::from("broken.log"))),
        index: 0,
        loader: Some(StreamingRun::from_parts(cancel2, rx2, 100, false)),
    });
    tx2.send(StreamUpdate::Failed("broken.log: invalid header".into()))
        .unwrap();
    let notices = field.poll(None, 0.0);
    assert!(field.tab_mut(id2).is_none());
    assert!(notices
        .iter()
        .any(|r| matches!(r, Err(msg) if msg.contains("invalid header"))));
}

#[test]
fn load_run_opens_replay_immediately_and_guards_exports_until_complete() {
    use std::sync::{atomic::AtomicBool, mpsc};

    use crate::app::tasks::{stream::StreamingRun, Loaded};

    let mut app = crate::App::default();
    let (_tx, rx) = mpsc::channel();
    let id = app.field.add(Source::Replay {
        run: Arc::new(Loaded::placeholder(PathBuf::from("loading.log"))),
        index: 0,
        loader: Some(StreamingRun::from_parts(
            Arc::new(AtomicBool::new(false)),
            rx,
            1024,
            false,
        )),
    });
    assert!(!app.recordings.busy());
    app.open_export(id);
    assert!(app.export.is_none());
    app.export_report();
}
