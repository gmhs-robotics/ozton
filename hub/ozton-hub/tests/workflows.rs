use super::*;
#[test]
fn recording_inspection_and_replay_agree_on_sample_boundaries() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("match.log");
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut capture = Recording::open(&path, view.clone(), "usb", &[]).unwrap();
    let sim_path = dir.path().join("simulation.log");
    let mut simulated =
        crate::replay::capture::SimulationRecording::open(&sim_path, Default::default(), &[])
            .unwrap();
    for tick in [0, 100, 100, 500] {
        let mut frame = Vec::new();
        ozton_log::encode(
            &mut frame,
            "JOINT_POSITION",
            Some(Duration::from_millis(tick)),
            [
                ("name", ozton_log::Value::Text("lift")),
                ("position_m", ozton_log::Value::Number(tick as f64 / 1000.)),
            ],
        )
        .unwrap();
        capture.append(&frame).unwrap();
        simulated.append(&frame).unwrap();
    }
    capture.finish().unwrap();
    simulated.finish().unwrap();
    let sim_sessions = crate::log::read(&sim_path).unwrap();
    let sessions = crate::log::read(&path).unwrap();
    assert_eq!(sessions.len(), 1);
    let session = &sessions[0];
    assert_eq!(session.rows.len(), 4);
    assert_eq!(sim_sessions[0].rows.len(), session.rows.len());
    assert_eq!(sim_sessions[0].duration, session.duration);
    assert_eq!(view.lock().unwrap().session.rows.len(), session.rows.len());
    let mut replay = Replay::default();
    replay.play(session.duration);
    replay.step_sample(true, session);
    assert!(!replay.is_playing());
    assert_eq!(replay.t, 0.1);
    replay.step_sample(true, session);
    assert_eq!(replay.t, session.duration);
    replay.seek_by(-10., session.duration);
    assert_eq!(replay.t, 0.);
    assert!(!replay.follow_live);
}

#[test]
fn behavior_edits_participate_in_undo_and_project_persistence() {
    let dir = tempfile::tempdir().unwrap();
    let mut editor = crate::sim::behaviors::Editor::default();
    editor.load_once(dir.path());
    editor.new_tab(false);
    editor.checkpoint();
    let (label, op) = crate::sim::behaviors::palette(editor.game, false)
        .into_iter()
        .find(|(name, _)| *name == "Phase")
        .unwrap();
    editor.add(label, op);
    editor.checkpoint();
    assert_eq!(editor.nodes().len(), 1);
    editor.undo();
    assert!(editor.nodes().is_empty());
    editor.redo();
    assert!(editor.dirty());
    editor.save().unwrap();
    assert!(!editor.dirty());
    let mut reopened = crate::sim::behaviors::Editor::default();
    reopened.load_once(dir.path());
    reopened.select(editor.name.clone());
    assert_eq!(reopened.nodes(), editor.nodes());
}

#[test]
fn robot_editor_preserves_concurrent_description_changes() {
    use crate::workspaces::robot::description::DescriptionEditor;
    let dir = tempfile::tempdir().unwrap();
    let mut editor = DescriptionEditor::default();
    editor.create(dir.path(), "Bench".into());
    let robot = editor.save_draft().unwrap();
    let path = ozton_sim_core::project_description_path(dir.path());
    let other = format!("{}\n# concurrent edit\n", robot.to_yaml().unwrap());
    fs::write(&path, &other).unwrap();
    assert!(editor.save_draft().is_err());
    assert_eq!(fs::read_to_string(&path).unwrap(), other);
    editor.reload();
    assert_eq!(editor.draft(), Some(&robot));
}

#[test]
fn field_tabs_keep_the_remaining_camera_after_closing_a_split() {
    use crate::workspaces::field::{SplitMode, Workspace};
    let mut field = Workspace::default();
    let a = field.open_phone("camera-a".into());
    let b = field.open_phone("camera-b".into());
    field.set_split(SplitMode::SplitRight);
    assert_eq!(field.tabs.len(), 2);
    assert_ne!(field.active, field.secondary);
    field.close(b);
    assert_eq!(field.active, Some(a));
    assert!(field.secondary.is_none());
    assert!(field.new_view_of(a).is_none());
}

#[gpui::test]
fn settings_shortcut_dispatch_respects_the_saved_chord(cx: &mut gpui::TestAppContext) {
    use gpui::{AppContext as _, KeyDownEvent, Keystroke};

    use crate::shell::Hub;

    // Exercise the window and focus handling without starting the hardware polling loop.
    cx.add_empty_window().update(|window, cx| {
        let hub = cx.new(|cx| {
            let focus = cx.focus_handle();
            focus.focus(window, cx);
            let model = App {
                prefs: serde_json::from_str(r#"{"keybindings":{"open_settings":"Ctrl+Shift+K"}}"#)
                    .unwrap(),
                ..App::default()
            };
            let space = Keystroke {
                modifiers: Default::default(),
                key: " ".into(),
                key_char: Some(" ".into()),
            };
            assert!(model
                .prefs
                .keybindings
                .matches(ShortcutAction::PlayPause, &space));
            assert_eq!(
                KeyCombo::from_keystroke(&space).unwrap().display_string(),
                "Space"
            );
            Hub::new(model, focus, window, cx)
        });
        for (chord, held, expected) in [
            ("ctrl-,", false, false),
            ("ctrl-shift-k", false, true),
            ("ctrl-shift-k", true, true),
            ("escape", false, false),
        ] {
            let event = KeyDownEvent {
                keystroke: Keystroke::parse(chord).unwrap(),
                is_held: held,
                prefer_character_input: false,
            };
            hub.update(cx, |hub, cx| {
                hub.key(&event, window, cx);
                assert_eq!(hub.settings.open, expected, "{chord}, held={held}");
            });
        }
    });
}
