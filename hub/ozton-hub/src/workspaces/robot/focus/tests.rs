use super::*;
use crate::{render3d::Camera, replay::Replay, workspaces::robot::project_point};

#[test]
fn zoom_pan_orbit_and_restore_use_the_same_view() {
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(960., 600.));
    let mut replay = Replay::default();
    replay.pan_by(emath::vec2(40., 50.), rect);
    replay.zoom(emath::vec2(-40., 32.), rect, 1., false);
    let matrix = |r: &Replay| r.build_camera(rect, r.pan, 1., false).matrix();
    let before = matrix(&replay);
    let nav = replay.navigation();
    let frame = Frame {
        center: Vec3::ZERO,
        normal: Vec3::X,
        radius: 0.4,
    };
    replay.align(frame.normal);
    replay.step_view_transition(1.);
    let point = Vec3::new(0., 0.1, 0.2);
    let cursor = project_point(matrix(&replay), rect, point).unwrap().0;
    replay.zoom(cursor - rect.center(), rect, 1., false);
    assert!(
        project_point(matrix(&replay), rect, point)
            .unwrap()
            .0
            .distance(cursor)
            < 0.001
    );
    replay.pan_by(emath::vec2(25., 10.), rect);
    replay.rotate(emath::vec2(0.25, 0.1));
    let moved = project_point(matrix(&replay), rect, point).unwrap().0;
    assert!(
        frame
            .unproject(matrix(&replay), rect, moved)
            .unwrap()
            .distance(point)
            < 1e-5
    );
    replay.snap(Vec3::Z);
    assert!(frame.unproject(matrix(&replay), rect, moved).is_none());
    replay.restore_navigation(nav);
    replay.step_view_transition(1.);
    assert!(matrix(&replay).abs_diff_eq(before, 1e-5));
}

#[test]
fn focused_band_does_not_select_an_unrelated_loop_with_the_same_name() {
    let focus = Focus {
        band: Some(("Lift".into(), false)),
        paths: [vec!["mount".into()]].into(),
        ..Default::default()
    };
    assert!(focus.shows_band("Lift", false));
    assert!(!focus.shows_band("Lift", true));
    assert!(!focus.shows_band("Drive", false));
    assert!(focus.relevant(&["mount".into()]));
    assert!(!focus.relevant(&["other".into()]));
}
