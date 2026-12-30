use std::{path::Path, time::Duration};

use ozton_log::{Value, shaft};
use ozton_robot_model::RobotCadBundle;

use super::*;

mod rotation;
mod slides;

fn drivetrain() -> SimRobotSpec {
    RobotCadBundle::load_from_dir(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
        None,
    )
    .unwrap()
    .compile()
    .unwrap()
}

fn session(rows: impl IntoIterator<Item = Vec<u8>>) -> Session {
    let mut decoder = ozton_log::Decoder::default();
    for row in rows {
        decoder.push(&row)
    }
    Session::from_rows(
        decoder
            .enumerate()
            .map(|(i, p)| Row::from_packet(&p, i + 1))
            .collect(),
        0,
    )
}

fn record(ms: u64, kind: &str, fields: &[(&str, Value<'_>)]) -> Vec<u8> {
    let mut row = Vec::new();
    ozton_log::encode(
        &mut row,
        kind,
        Some(Duration::from_millis(ms)),
        fields.iter().copied(),
    )
    .unwrap();
    row
}

fn encoder(ms: u64, port: u8, angle: f32) -> Vec<u8> {
    let mut block = vec![];
    shaft::Sample {
        port,
        position: angle,
        velocity: 0.,
        voltage: 0.,
        rotation_sensor: false,
        reversed: false,
    }
    .append(&mut block);
    record(ms, shaft::KIND, &[(shaft::FIELD, Value::Bytes(&block))])
}

#[test]
fn measured_turns_survive_seeking_and_win_over_pose() {
    let robot = drivetrain();
    let m = &robot.motors[0];
    let id = m.joint_id.as_ref().unwrap();
    let j = robot.joints.iter().find(|j| &j.id == id).unwrap();
    let log = session([
        record(
            0,
            "MOTION_STEP",
            &[
                ("x_m", Value::Number(0.)),
                ("y_m", Value::Number(0.)),
                ("heading_rad", Value::Number(0.)),
            ],
        ),
        encoder(0, m.port, 0.),
        record(
            100,
            "MOTION_STEP",
            &[
                ("x_m", Value::Number(0.)),
                ("y_m", Value::Number(0.)),
                ("heading_rad", Value::Number(0.)),
            ],
        ),
        encoder(100, m.port, 8.),
        encoder(200, m.port, 9.),
    ]);
    let cache = Reconstruction::new(&robot).unwrap();
    let sample = |t| cache.sample(&log, t, false, false).unwrap().unwrap();
    let a = sample(0.1);
    assert_eq!(a.sources[id], Origin::Measured);
    let orientation = |s: &Frame| s.bodies[&j.child_body].rotation_xyzw;
    assert_ne!(orientation(&a), orientation(&sample(0.)));
    assert_eq!(orientation(&a), orientation(&sample(0.1)));
    let b = sample(0.05);
    let q = glam::Quat::from_array(orientation(&b));
    let rest = glam::Quat::from_array(orientation(&sample(0.)));
    assert!((q.dot(rest).abs() - 2.0_f32.cos().abs()).abs() < 1e-5);
}

#[test]
fn wheel_rotation_uses_displacement_but_skips_registration_jumps() {
    let robot = drivetrain();
    let cache = Reconstruction::new(&robot).unwrap();
    let pose = |t, y| {
        record(
            t,
            "MOTION_STEP",
            &[
                ("x_m", Value::Number(0.)),
                ("y_m", Value::Number(y)),
                ("heading_rad", Value::Number(0.)),
            ],
        )
    };
    let log = session([
        pose(0, 0.),
        pose(100, 0.04),
        record(110, "LOCALIZATION_REGISTER", &[]),
        pose(120, 2.),
    ]);
    let sample = |t| cache.sample(&log, t, false, true).unwrap().unwrap();
    let start = sample(0.);
    let moved = sample(0.1);
    let reset = sample(0.12);
    assert!(moved.sources.values().any(|s| *s == Origin::Predicted));
    assert!(
        moved
            .bodies
            .iter()
            .any(|(id, p)| p.rotation_xyzw != start.bodies[id].rotation_xyzw)
    );
    for (id, p) in moved.bodies {
        assert_eq!(p.rotation_xyzw, reset.bodies[&id].rotation_xyzw);
    }
}

#[test]
fn command_only_reuses_motor_physics_and_seeks_deterministically() {
    let robot = drivetrain();
    let m = &robot.motors[0];
    let id = m.joint_id.as_ref().unwrap();
    let joint = robot.joints.iter().find(|j| &j.id == id).unwrap();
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
    ]);
    let cache = Reconstruction::new(&robot).unwrap();
    let at = |t| {
        let frame = cache.sample(&log, t, false, true).unwrap().unwrap();
        assert_eq!(frame.sources[id], Origin::Predicted);
        frame.bodies[&joint.child_body].rotation_xyzw
    };
    let end = at(0.2);
    assert_ne!(end, at(0.));
    assert_eq!(end, at(0.2));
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
    let result = Reconstruction::new(&robot)
        .unwrap()
        .sample(&log, 0.2, false, true)
        .unwrap()
        .unwrap();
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
