use std::{path::Path, time::Duration};

use ozton_analysis::log::Row;
use ozton_log::{Value, shaft};
use ozton_robot_model::RobotCadBundle;

use super::*;
use crate::resolution::{Motion, Query};

mod physics;
mod policy;
mod rotation {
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
            let mut inputs = Inputs::new(&robot);
            inputs.append(&log.rows[0]);
            let sensor = inputs.ports.iter().find(|p| p.sensor).unwrap();
            assert!((sensor.encoder.at(0.).unwrap().position + 1.).abs() < 1e-6);
        }
    }
}
mod slides {
    use ozton_robot_model::{CadConnector, components::mechanical::cable::LinearSlide};

    use super::*;

    #[test]
    fn observed_carriage_moves_the_physical_slide() {
        let mut robot = drivetrain();
        let mut carriage = robot.bodies.iter().find(|b| !b.is_chassis).unwrap().clone();
        let base = robot.bodies.iter().find(|b| b.is_chassis).unwrap();
        carriage.id = "carriage".into();
        carriage.initial_pos_local_m = base.initial_pos_local_m;
        carriage.initial_pos_local_m[2] += 1.;
        carriage.initial_quat_xyzw = base.initial_quat_xyzw;
        let support = base.id.clone();
        let origin = glam::DQuat::from_array(base.initial_quat_xyzw).inverse() * glam::DVec3::Z;
        robot.bodies.push(carriage);
        let cad = robot.cad.as_mut().unwrap();
        for (id, body, position) in [
            ("low", support.as_str(), origin * 0.9),
            ("high", &support, origin * 1.1),
            ("pin", "carriage", glam::DVec3::ZERO),
        ] {
            cad.connectors.push(CadConnector {
                id: id.into(),
                name: id.into(),
                owner: body.into(),
                body_id: body.into(),
                position_body_m: position.to_array(),
            });
        }
        robot.components.slides.insert(
            "rail".into(),
            LinearSlide {
                lower: "low".into(),
                upper: "high".into(),
                carriage: "pin".into(),
            },
        );
        let model = Reconstruction::new(&robot).unwrap();
        let mut world = ozton_simulator::PhysicsWorld::clamped(robot).unwrap();
        for i in 1..=20 {
            world
                .step_observed(0.001, &[], &[("rail".to_owned(), i as f64 * 0.0001)])
                .unwrap();
        }
        let mut coords = ozton_robot_model::components::ComponentProfiles::default();
        world.read_coordinates(&mut coords).unwrap();
        assert!((coords.start_slides_m["rail"] - 0.002).abs() < 0.0001);

        let mut raw = Vec::new();
        ozton_log::JointPosition {
            source: ozton_log::JointSource::Robot,
            name: "rail",
            unit: ozton_log::JointUnit::Metres,
            position: 0.002,
            velocity: None,
        }
        .encode(&mut raw, Duration::ZERO)
        .unwrap();
        let log = session([raw]);
        let sample = Query {
            session: Some(&log),
            model: Some(&model),
            ..Default::default()
        }
        .motion()
        .unwrap();
        assert_eq!(sample.value.axes["rail"], Origin::Measured);
        assert_eq!(sample.evidence.records[0].line, 1);
        let recorded = glam::Vec3::from_array(sample.value.bodies["carriage"].position_m);
        let physical = glam::Vec3::from_array(world.body_poses()["carriage"].position_m);
        assert!(recorded.distance(physical) < 0.0001);
    }
}

fn drivetrain() -> SimRobotSpec {
    RobotCadBundle::load_file(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton"),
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
    let sample = |seconds| {
        Query {
            session: Some(&log),
            seconds,
            model: Some(&cache),
            ..Default::default()
        }
        .motion()
        .unwrap()
        .value
    };
    let a = sample(0.1);
    assert_eq!(a.axes[id], Origin::Measured);
    let orientation = |s: &Motion| s.bodies[&j.child_body].rotation_xyzw;
    assert_ne!(orientation(&a), orientation(&sample(0.)));
    assert_eq!(orientation(&a), orientation(&sample(0.1)));
    let b = sample(0.05);
    let q = glam::Quat::from_array(orientation(&b));
    let rest = glam::Quat::from_array(orientation(&sample(0.)));
    assert!((q.dot(rest).abs() - 2.0_f32.cos().abs()).abs() < 1e-5);
}

#[test]
fn live_wheel_rotation_uses_displacement_but_skips_lock_jumps() {
    let robot = drivetrain();
    let cache = Reconstruction::new(&robot).unwrap();
    let mut live = LivePose::default();
    let mut sample = |y, lock| {
        cache
            .observe_pose(
                &mut live,
                crate::poses::Pose { x: 0., y, h: 0. },
                Some((lock, 1)),
            )
            .unwrap()
    };
    let start = sample(0., "first");
    let moved = sample(0.04, "first");
    let reset = sample(2., "second");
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
