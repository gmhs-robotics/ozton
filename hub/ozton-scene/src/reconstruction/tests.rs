use std::{path::Path, time::Duration};

use ozton_analysis::log::Row;
use ozton_log::{Value, shaft};
use ozton_robot_model::RobotCadBundle;

use super::*;
use crate::resolution::{Motion, Query};

mod physics;
mod policy;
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
