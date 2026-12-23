use super::*;

#[test]
fn inspection_counts_declared_motors_and_flags_unverified_drive_paths() {
    let mut bot = robot();
    for port in 1..=9 {
        bot.motors.push(crate::MotorSpec {
            id: format!("m{port}"),
            name: format!("Motor {port}"),
            port,
            gearset: crate::MotorGearset::Green,
            reversed: false,
            firmware_reversed: false,
            joint_id: None,
        });
    }
    let mut judge = referee::Judge::default();
    inspection::inspect(&mut judge, &bot, &RobotScorePose::default());
    let decision = |rule: &str| {
        judge
            .findings
            .iter()
            .find(|r| r.rule == rule)
            .unwrap()
            .decision
    };
    assert_eq!(decision("R10"), Decision::Fail);
    assert_eq!(decision("R11"), Decision::Review);
}

#[test]
fn raised_rollers_require_review_instead_of_failing_drive_inspection() {
    let mut bot = robot();
    for port in 1..=6 {
        let joint_id = crate::add_wheel_assembly(
            &mut bot.bodies,
            &mut bot.joints,
            &format!("wheel{port}"),
            "wheel",
            "chassis",
            [0., 0., 0.04],
            [1., 0., 0.],
            0.04,
            0.02,
            0.1,
            crate::ColliderSurface::AnisotropicWheel {
                kind: crate::WheelSurfaceKind::Traction,
                spin_axis_local: [1., 0., 0.],
                radius_m: 0.04,
            },
        );
        bot.motors.push(crate::MotorSpec {
            id: format!("m{port}"),
            name: format!("Motor {port}"),
            port,
            gearset: crate::MotorGearset::Green,
            reversed: false,
            firmware_reversed: false,
            joint_id: Some(joint_id),
        });
    }
    let inspect = |robot: &SimRobotSpec| {
        let mut judge = referee::Judge::default();
        inspection::inspect(&mut judge, robot, &RobotScorePose::default());
        judge
            .findings
            .into_iter()
            .find(|f| f.rule == "R11")
            .unwrap()
    };
    assert_eq!(inspect(&bot).decision, Decision::Fail);
    bot.bodies.last_mut().unwrap().colliders[0].local_pos_m[2] = 0.1;
    let finding = inspect(&bot);
    assert_eq!(finding.decision, Decision::Review);
    assert!(finding.message.contains("55 W / 55 W"));
    bot.motors.pop();
    assert_eq!(inspect(&bot).decision, Decision::Pass);
}
