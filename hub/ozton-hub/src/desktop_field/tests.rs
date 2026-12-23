use std::{path::PathBuf, sync::Arc};

use super::{Data, Source, Workspace};
use crate::{desktop_tasks::Loaded, log};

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
    use crate::desktop_field::camera::CameraView;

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
fn field_controls_fit_long_names_at_desktop_breakpoints() {
    use eframe::egui as eg;

    use crate::{theme, App, Page, Project};
    let mut app = App {
        project: Some(Project::new("long project name ".repeat(15))),
        page: Page::Field,
        ..Default::default()
    };
    let id = app.field.add(recording(&"recording".repeat(20), &[30.0]));
    app.field.poll(None, 0.0);
    for width in [480.0, 640.0, 768.0, 769.0, 1009.0, 1010.0, 1280.0] {
        let ctx = eg::Context::default();
        theme::install_fonts(&ctx);
        theme::apply(&ctx, width <= 769.0, theme::Accent::Cyan);
        let screen = eg::Rect::from_min_size(eg::Pos2::ZERO, eg::vec2(width, 540.0));
        let output = ctx.run(
            eg::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            },
            |ctx| app.ui(ctx),
        );
        let rect = app.field.tab_mut(id).unwrap().viewport.unwrap();
        assert!(
            rect.width() >= 480.0 && rect.top() <= 92.0,
            "width {width}, field {rect:?}"
        );
        let labels: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                eg::Shape::Text(t) if t.pos.y < 92.0 || t.pos.y > rect.bottom() => {
                    Some((t.galley.text(), t.visual_bounding_rect()))
                }
                _ => None,
            })
            .collect();
        for expected in ["+ Source", "Layout", "Inspector", "More", "Graphs"] {
            assert!(
                labels
                    .iter()
                    .any(|(label, bounds)| *label == expected && screen.contains_rect(*bounds)),
                "width {width}, missing {expected} in {labels:?}"
            );
        }
        for expected in ["⏷", "Top", "Front", "Right"] {
            assert!(
                output.shapes.iter().any(|shape| {
                    matches!(&shape.shape, eg::Shape::Text(text)
                    if text.galley.text() == expected
                        && rect.contains_rect(text.visual_bounding_rect()))
                }),
                "width {width}, missing viewport control {expected}"
            );
        }
    }
}
