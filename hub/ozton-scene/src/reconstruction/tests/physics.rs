use super::*;

#[test]
fn commands_and_pose_alone_are_not_joint_evidence() {
    let robot = drivetrain();
    let m = &robot.motors[0];
    let voltage = |t| {
        record(
            t,
            "MOTOR",
            &[
                ("port", Value::Unsigned(m.port.into())),
                ("measured_v", Value::Number(8.)),
            ],
        )
    };
    // A stationary chassis does not rule out a spinning wheel.
    let pose = |t| {
        record(
            t,
            "MOTION_STEP",
            &[
                ("x_m", Value::Number(0.)),
                ("y_m", Value::Number(0.)),
                ("heading_rad", Value::Number(0.)),
            ],
        )
    };
    let log = session([
        voltage(0),
        pose(0),
        voltage(100),
        pose(100),
        voltage(200),
        pose(200),
        voltage(300),
        pose(300),
        voltage(400),
        pose(400),
    ]);
    let cache = Reconstruction::new(&robot).unwrap();
    for policy in [
        crate::resolution::Policy::Reconstructed,
        crate::resolution::Policy::Predicted,
    ] {
        let query = Query {
            session: Some(&log),
            seconds: 0.4,
            model: Some(&cache),
            policy,
            ..Default::default()
        };
        assert!(query.motion().is_err());
    }
}

#[test]
fn motor_feedback_reconstructs_a_running_world_without_truth_packets() {
    use ozton_robot_model::MotorControlMode;
    let robot = drivetrain();
    let mut world = ozton_simulator::PhysicsWorld::clamped(robot.clone()).unwrap();
    let mut rows = Vec::new();
    for i in 0..=10 {
        let mut block = vec![];
        for m in &robot.motors {
            let motor = &mut world.motors[usize::from(m.port - 1)];
            shaft::Sample {
                port: m.port,
                rotation_sensor: false,
                reversed: motor.reverse,
                position: (motor.position_rev * std::f64::consts::TAU) as f32,
                velocity: (motor.velocity_rpm * std::f64::consts::TAU / 60.) as f32,
                voltage: motor.applied_voltage_v as f32,
            }
            .append(&mut block);
            motor.mode = MotorControlMode::Voltage;
            motor.target_voltage_mv = 6000;
        }
        rows.push(record(
            i * 20,
            shaft::KIND,
            &[(shaft::FIELD, Value::Bytes(&block))],
        ));
        if i < 10 {
            world.step(0.02, false);
            world.finish_step();
        }
    }
    let log = session(rows);
    let model = Reconstruction::new(&robot).unwrap();
    let result = Query {
        session: Some(&log),
        seconds: 0.2,
        model: Some(&model),
        ..Default::default()
    }
    .motion()
    .unwrap()
    .value;
    let truth = world.body_poses();
    assert!(world.joints.iter().any(|j| j.position.abs() > 0.1));
    for motor in &robot.motors {
        let joint = robot
            .joints
            .iter()
            .find(|j| Some(&j.id) == motor.joint_id.as_ref())
            .unwrap();
        let actual = glam::Quat::from_array(result.bodies[&joint.child_body].rotation_xyzw);
        let expected = glam::Quat::from_array(truth[joint.child_body.as_str()].rotation_xyzw);
        assert!(
            actual.angle_between(expected) < 0.002,
            "{}: {} rad",
            motor.name,
            actual.angle_between(expected)
        );
    }
}
