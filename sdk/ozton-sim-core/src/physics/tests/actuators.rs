use crate::{MotorBrakeMode, MotorControlMode, PhysicsWorld, SensorKind, SimRobotSpec, TransmissionTarget};

fn mechanism_robot() -> SimRobotSpec {
    let robot = ozton_robot::Robot::parse(
        "name: Workbench
geometry: {left: 7 in, right: 7 in, front: 7 in, rear: 7 in, tracking_origin: [0 in, 0 in, 0 in]}
devices:
  arm: {kind: motor, gearset: exp, port: 1}
  arm_encoder: {kind: rotation, port: 2}
  elevator: {kind: motor, gearset: green, port: 3}
  spindle: {kind: motor, gearset: green, port: 4}",
    ).unwrap();
    SimRobotSpec::from_robot_yaml(&robot)
}

#[test]
fn geared_arm_has_stops_stall_current_and_independent_encoder() {
    let mut spec = mechanism_robot();
    let arm = spec.joints.iter().find(|j| j.id == "arm_joint").unwrap();
    assert_eq!(arm.parent_body, "elevator_carriage");
    let mut limit = spec.sensors[0].clone();
    limit.id = "upper".into();
    limit.port = 0;
    limit.adi_port = Some(2);
    limit.kind = SensorKind::AdiLimit {
        joint_id: Some(arm.id.clone()),
        trigger_position: 1.56,
    };
    spec.sensors.push(limit);
    let mut world = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 1).unwrap();
    world.step(0.2, true);
    assert!(world.sensors.rotations[&2].position_cdeg.abs() < 30);
    assert_eq!(world.adi[1].value, 0);
    world.motors[0].mode = MotorControlMode::Velocity;
    world.motors[0].target_velocity_rpm = 200;
    world.step(1.0, false);
    let m = &world.motors[0];
    assert!(m.velocity_rpm.abs() < 1., "{m:?}");
    assert!(m.current_limit_flag(), "{m:?}");
    assert_eq!(world.adi[1].value, 1);
    world.motors[0].set_position_rev(0.);
    world.step(0.05, false);
    assert!(world.motors[0].position_rev.abs() < 0.001);
    assert!((world.sensors.rotations[&2].position_cdeg - 36000).abs() < 30);
    world.motors[0].target_velocity_rpm = -100;
    world.step(0.25, false);
    assert_eq!(world.adi[1].value, 0);
    assert!(world.sensors.rotations[&2].velocity_cdeg_s < 0);
}

#[test]
fn auxiliary_shaft_tracks_speed_and_profile_without_intake_or_runaway() {
    let spec = mechanism_robot();
    assert!(spec.intakes.is_empty());
    assert!(spec.transmissions.iter().any(|t| matches!(t.target, TransmissionTarget::Auxiliary)));
    let mut world = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 1).unwrap();
    world.motors[3].mode = MotorControlMode::Velocity;
    world.motors[3].target_velocity_rpm = 60;
    world.step(0.6, false);
    for _ in 0..25 {
        world.step(0.001, false);
        let motor = &world.motors[3];
        assert!((motor.velocity_rpm - 60.).abs() < 1., "{motor:?}");
        assert!(motor.current_a > 0. && motor.applied_voltage_v > 0.);
    }
    let m = &mut world.motors[3];
    m.mode = MotorControlMode::Profile;
    m.target_position_rev = -0.25;
    m.target_velocity_rpm = 90;
    world.step(1.6, false);
    let m = &mut world.motors[3];
    assert!((m.position_rev + 0.25).abs() < 0.005, "{m:?}");
    m.mode = MotorControlMode::Velocity;
    m.brake_mode = MotorBrakeMode::Hold;
    m.target_velocity_rpm = 0;
    m.hold_position_rev = m.position_rev;
    world.step(0.1, false);
    assert!((world.motors[3].position_rev + 0.25).abs() < 0.005);
}

#[test]
fn lift_velocity_loop_is_stable_under_gravity() {
    let mut world = PhysicsWorld::new(mechanism_robot(), "empty", (0., 0., 0.), 1).unwrap();
    world.motors[2].mode = MotorControlMode::Velocity;
    world.motors[2].target_velocity_rpm = 45;
    world.step(0.7, false);
    for _ in 0..30 {
        world.step(0.001, false);
        let m = &world.motors[2];
        assert!((m.velocity_rpm - 45.).abs() < 2., "{m:?}");
    }
}
