use ozton_math::qty;

use super::*;

fn sample_feedback(pose: Pose) -> Feedback {
    Feedback {
        pose,
        time: Duration::from_millis(100),
        tilt: None,
        forward_travel: qty!(0 m),
        forward_velocity: qty!(0 m/s),
        lateral_velocity: qty!(0 m/s),
        angular_velocity: qty!(0 rad/s),
        ranges: [None; ozton_math::localization::observation::MAX_RANGES],
        reset_accepted: false,
    }
}

#[test]
fn drive_to_pose_backs_up_on_small_overshoot_instead_of_spinning() {
    let mut controller = DifferentialFeedback::default();
    let options = DriveOptions::differential(qty!(0.33 m), qty!(1.0 m/s));
    let target = Pose::new(DVec2::new(0.0, 1.0), qty!(0 deg));
    // Robot overshot 5 cm past target while facing nearly North (2 deg error).
    let feedback = sample_feedback(Pose::new(DVec2::new(0.0, 1.05), qty!(2 deg)));
    let (desired, _, ready) = controller.step_with_desired(
        DifferentialTarget::DriveToPose {
            target,
            reverse: false,
            maximum_speed: qty!(0.65 m/s),
        },
        feedback,
        Duration::from_millis(10),
        options,
    );
    assert!(!ready);
    let linear = (desired[0] + desired[1]) * 0.5;
    let angular = (desired[1] - desired[0]) / options.track_width.value;
    assert!(
        linear < -0.05,
        "expected smooth reverse, got linear={linear}"
    );
    assert!(
        angular.abs() < 0.5,
        "expected gentle heading trim, got angular={angular}"
    );
}

#[test]
fn drive_to_pose_holds_position_latch_across_small_jitter() {
    let mut controller = DifferentialFeedback::default();
    let options = DriveOptions::differential(qty!(0.33 m), qty!(1.0 m/s));
    let target = Pose::new(DVec2::new(0.0, 1.0), qty!(0 deg));
    // First enter within position_tolerance (0.025 m) with heading error remaining.
    let inside = sample_feedback(Pose::new(DVec2::new(0.0, 0.98), qty!(15 deg)));
    let _ = controller.step(
        DifferentialTarget::DriveToPose {
            target,
            reverse: false,
            maximum_speed: qty!(0.65 m/s),
        },
        inside,
        Duration::from_millis(10),
        options,
    );
    assert!(controller.pose_position_settled);
    // Jitter slightly outside 0.025 m (0.030 m <= 1.5 * 0.025 m = 0.0375 m).
    let jitter = sample_feedback(Pose::new(DVec2::new(0.0, 0.97), qty!(12 deg)));
    let (desired, _, _) = controller.step_with_desired(
        DifferentialTarget::DriveToPose {
            target,
            reverse: false,
            maximum_speed: qty!(0.65 m/s),
        },
        jitter,
        Duration::from_millis(10),
        options,
    );
    assert!(controller.pose_position_settled);
    let linear = (desired[0] + desired[1]) * 0.5;
    assert!(
        linear.abs() < 1e-6,
        "expected in-place heading settle, got linear={linear}"
    );
}

#[test]
fn drive_to_pose_does_not_spin_on_small_near_target_lateral_offset() {
    let mut controller = DifferentialFeedback::default();
    let mut options = DriveOptions::differential(qty!(0.33 m), qty!(0.65 m/s));
    options.position_tolerance = qty!(0.5 in);
    let target = Pose::new(DVec2::new(1.196, 0.201), qty!(0.8 deg));
    // 15 mm short and 5 mm left of target (within 0.9 * position_tolerance), nearly aligned.
    let feedback = sample_feedback(Pose::new(DVec2::new(1.191, 0.186), qty!(5.1 deg)));
    let (desired, _, ready) = controller.step_with_desired(
        DifferentialTarget::DriveToPose {
            target,
            reverse: false,
            maximum_speed: qty!(0.65 m/s),
        },
        feedback,
        Duration::from_millis(10),
        options,
    );
    assert!(!ready);
    let linear = (desired[0] + desired[1]) * 0.5;
    let angular = (desired[1] - desired[0]) / options.track_width.value;
    assert!(
        linear > 0.01,
        "expected smooth forward creep, got linear={linear}"
    );
    assert!(
        angular.abs() < 0.5,
        "expected gentle heading trim instead of boomerang spin, got angular={angular}"
    );
}
