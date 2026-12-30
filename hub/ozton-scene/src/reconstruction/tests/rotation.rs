use ozton_robot_model::{SensorKind, SensorSpec};

use super::*;

#[test]
fn rotation_mount_is_independent_of_sdk_direction() {
    let mut robot = drivetrain();
    robot.sensors = vec![SensorSpec {
        id: "shaft".into(),
        name: "shaft".into(),
        port: 21,
        body_id: "chassis".into(),
        mount_m: [0.; 3],
        mount_rpy_rad: [0.; 3],
        reversed: true,
        kind: SensorKind::Rotation {
            joint_id: robot.joints[0].id.clone(),
            revs_per_rad: 1. / std::f64::consts::TAU,
        },
    }];
    let packed = |reversed| {
        let mut block = vec![];
        shaft::Sample {
            port: 21,
            position: if reversed { -1. } else { 1. },
            velocity: 0.,
            voltage: f32::NAN,
            rotation_sensor: true,
            reversed,
        }
        .append(&mut block);
        record(0, shaft::KIND, &[(shaft::FIELD, Value::Bytes(&block))])
    };
    let raw = record(
        0,
        "ROTATION",
        &[
            ("port", Value::Unsigned(21)),
            ("raw_position_deg", Value::Number(1_f64.to_degrees())),
        ],
    );
    for row in [packed(false), packed(true), raw] {
        let log = session([row]);
        let mut inputs = Inputs::new(&robot, &log);
        inputs.append(&robot, &log.rows[0], false);
        let sensor = inputs.ports.iter().find(|p| p.sensor).unwrap();
        assert!((sensor.encoder.at(0.).unwrap().position + 1.).abs() < 1e-6);
    }
}
