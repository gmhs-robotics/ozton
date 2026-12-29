use std::time::{Duration, Instant};

use ozton_robot_model::RobotCadBundle;

use super::SimConfigPanel;

fn panel() -> SimConfigPanel {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let bundle = RobotCadBundle::load_from_dir(&path, None).unwrap();
    let spec = bundle.compile().unwrap();
    let mut panel = SimConfigPanel::default();
    panel.pose.selection = Some(spec.joints[0].id.clone());
    panel.pose.physics = true;
    panel.bundle = Some(bundle);
    panel.spec = Some(spec);
    panel
}

fn wait_for_pause(panel: &mut SimConfigPanel) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while panel.moving_joint() {
        assert!(Instant::now() < deadline, "preview did not pause");
        panel.poll_motion();
        std::thread::yield_now();
    }
    assert!(panel.pose.message.is_none(), "{:?}", panel.pose.message);
}

#[test]
fn preview_only_writes_the_draft_on_keep() {
    let mut panel = panel();
    let id = panel.selected_joint().unwrap().to_owned();
    let original = panel
        .bundle()
        .unwrap()
        .overrides
        .components
        .start_joints_rad
        .clone();
    panel.edit_selected_joint(0.1);
    wait_for_pause(&mut panel);
    panel.discard_motion();
    assert_eq!(
        panel
            .bundle()
            .unwrap()
            .overrides
            .components
            .start_joints_rad,
        original
    );
    assert!(!panel.has_changes());

    panel.edit_selected_joint(-0.3);
    panel.poll_motion();
    panel.pose.motion.as_mut().unwrap().paused = true;
    wait_for_pause(&mut panel);
    panel.edit_selected_joint(0.2);
    wait_for_pause(&mut panel);
    panel.keep_motion(true);
    assert!(panel.has_changes());
    assert!(panel.take_tie_request());
    assert!(!panel.take_tie_request());
    assert!(!panel.previewing_joint());
    assert!(
        (panel
            .bundle()
            .unwrap()
            .overrides
            .components
            .start_joints_rad[&id]
            - 0.2)
            .abs()
            < 0.001
    );
}

#[test]
fn stale_preview_cannot_replace_a_newer_draft() {
    let mut panel = panel();
    panel.edit_selected_joint(0.1);
    panel.revision += 1;
    panel.poll_motion();
    assert!(!panel.previewing_joint());
    assert!(panel.pose.message.is_some());
    assert!(!panel.has_changes());
}
