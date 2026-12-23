use super::*;
#[test]
fn native_wheel_tick_gives_visible_zoom_and_inverts() {
    let scale = wheel_zoom(0.45);
    assert!(scale > 1.15 && scale < 1.25);
    assert!((scale * wheel_zoom(-0.45) - 1.0).abs() < 1e-6);
}

#[test]
fn range_mount_for_index_resolves_by_distance_packet_port_and_estimate_interpolates() {
    use std::time::Duration;

    use ozton_analysis::project::Mount;
    use ozton_log::{self as wire, Value};

    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    let mut push = |us: u64, kind: &str, fields: Vec<(&str, Value<'_>)>| {
        wire::encode(&mut frame, kind, Some(Duration::from_micros(us)), fields).unwrap();
        recording.extend_from_slice(&frame);
    };
    push(
        1_000,
        "LOCALIZATION_REGISTER",
        vec![
            ("start_x_m", Value::measurement(0.0)),
            ("start_y_m", Value::measurement(0.0)),
            ("start_heading_rad", Value::measurement(0.0)),
        ],
    );
    push(
        1_500,
        "DISTANCE_PACKET",
        vec![
            ("index", Value::Unsigned(0)),
            ("port", Value::Unsigned(21)),
            ("read_ok", Value::Bool(true)),
            ("object", Value::Bool(true)),
            ("occluded", Value::Bool(false)),
        ],
    );
    for (time, x, heading) in [(2_000, 0.0, 3.041_592_65), (52_000, 1.0, -3.041_592_65)] {
        wire::RobotPose::new(wire::PoseMethod::Estimated, [x, 0.0, heading])
            .encode(&mut frame, Duration::from_micros(time), [])
            .unwrap();
        recording.extend_from_slice(&frame);
    }
    let sessions = crate::log::parse(recording.as_slice()).unwrap();
    let session = &sessions[0];
    let mut cfg = Config::default();
    // Alphabetical key order in robot.yaml puts front_range at "0" and right_range (port 21) at "3".
    cfg.sensors.insert(
        "0".into(),
        Mount {
            port: Some(10),
            right_m: 0.14,
            forward_m: 0.08,
            bearing_deg: 0.0,
            height_m: 0.09,
        },
    );
    cfg.sensors.insert(
        "3".into(),
        Mount {
            port: Some(21),
            right_m: 0.13,
            forward_m: 0.036,
            bearing_deg: -90.0,
            height_m: 0.20,
        },
    );

    let r0 = &session.rows[0];
    let mount = range_mount_for_index(session, &cfg, "0", 0.026, r0).expect("port-matched mount");
    assert_eq!(mount.port, Some(21));

    let mid = estimate_at(session, 0.026).expect("interpolated pose");
    assert!((mid.x - 0.5).abs() < 1e-3, "mid.x = {}", mid.x);
    assert!(
        mid.h.abs() > 3.10,
        "heading should wrap across pi, got {}",
        mid.h
    );
}
