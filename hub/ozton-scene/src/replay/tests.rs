use std::time::Duration;

use ozton_analysis::log::Row;
use ozton_log::{PoseMethod, RobotPose, Value};

use super::*;

fn recording(rows: &[Vec<u8>]) -> Session {
    let mut decoder = ozton_log::Decoder::default();
    for row in rows {
        decoder.push(row);
    }
    Session::from_rows(
        decoder
            .enumerate()
            .map(|(i, p)| Row::from_packet(&p, i + 1))
            .collect(),
        0,
    )
}

fn pose(ms: u64, method: PoseMethod, x: f64, context: &[(&str, Value<'_>)]) -> Vec<u8> {
    let mut bytes = vec![];
    RobotPose::new(method, [x, 0., 0.])
        .encode(
            &mut bytes,
            Duration::from_millis(ms),
            context.iter().copied(),
        )
        .unwrap();
    bytes
}

#[test]
fn relative_motion_uses_the_chassis_at_the_body_timestamp() {
    let mut bodies = vec![];
    ozton_log::observation::encode_in(0, &mut bodies, simulation::BODY_POSES, 0, b"{}").unwrap();
    let s = recording(&[
        pose(0, PoseMethod::Truth, 1., &[]),
        bodies,
        pose(100, PoseMethod::Truth, 2., &[]),
    ]);
    let cursor = Frame::at(&s, 0.05);
    assert_eq!(cursor.truth().unwrap().pose.x, 1.5);
    assert_eq!(cursor.robot_relative().unwrap().0.x, 1.);
    assert!(cursor.pieces().is_none());
}
