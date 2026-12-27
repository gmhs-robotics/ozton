use std::{f64::consts::PI, time::Duration};

use ozton_log::{self as wire, Value as Wire};

use super::*;
use crate::log::{self, Session};

fn recording(source: &str, origin_ms: u64, poses: &[(u64, f64, f64)]) -> Session {
    recording_with_clock(source, origin_ms, poses, None)
}

fn recording_with_clock(
    source: &str,
    origin_ms: u64,
    poses: &[(u64, f64, f64)],
    clock_id: Option<&str>,
) -> Session {
    let mut bytes = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::encode(
        &mut frame,
        "BUILD",
        Some(Duration::from_millis(origin_ms)),
        [("name", Wire::Text("recorded build"))],
    )
    .unwrap();
    bytes.extend_from_slice(&frame);
    if let Some(clock_id) = clock_id {
        wire::encode(
            &mut frame,
            "STREAM_CONTEXT",
            None,
            [
                ("clock", Wire::Text("unix_microseconds")),
                ("clock_id", Wire::Text(clock_id)),
            ],
        )
        .unwrap();
        bytes.extend_from_slice(&frame);
    }
    for &(elapsed_ms, x, heading) in poses {
        let method = match source {
            "camera" => wire::PoseMethod::Observed,
            "simulation" => wire::PoseMethod::Truth,
            _ => wire::PoseMethod::Estimated,
        };
        wire::RobotPose::new(method, [x, 0.0, heading])
            .encode(
                &mut frame,
                Duration::from_millis(origin_ms + elapsed_ms),
                [],
            )
            .unwrap();
        bytes.extend_from_slice(&frame);
    }
    log::parse(bytes.as_slice()).unwrap().remove(0)
}

fn input<'a>(session: &'a Session, source: &'a str) -> Recording<'a> {
    Recording {
        path: "recording.log",
        session_index: 0,
        session,
        source,
    }
}

#[test]
fn discovers_robot_tag_streams_from_camera_publisher() {
    let mut bytes = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::encode(
        &mut frame,
        "STREAM_CONTEXT",
        None,
        [("publisher", Wire::Text("phone"))],
    )
    .unwrap();
    bytes.extend_from_slice(&frame);
    let time = Duration::from_secs(27);
    for (tag, x) in [(203, 1.0), (211, 4.0)] {
        wire::RobotPose::new(wire::PoseMethod::Observed, [x, 0.0, 0.0])
            .encode(&mut frame, time, [("tag_id", Wire::Unsigned(tag))])
            .unwrap();
        bytes.extend_from_slice(&frame);
    }
    use wire::flat;
    wire::encode_record(&mut frame, 0, Some(time), |builder| {
        let id = builder.create_string("field");
        let field_map = flat::FieldMap::create(
            builder,
            &flat::FieldMapArgs {
                id: Some(id),
                revision: 1,
            },
        );
        let camera = flat::CameraPose::create(
            builder,
            &flat::CameraPoseArgs {
                sequence: 1,
                position: Some(&flat::PlanarPose::new(8.0, 0.0, 0.0)),
                field_map: Some(field_map),
                ..Default::default()
            },
        );
        Ok((flat::Payload::CameraPose, camera.as_union_value()))
    })
    .unwrap();
    bytes.extend_from_slice(&frame);
    let camera = log::parse(bytes.as_slice()).unwrap().remove(0);
    assert_eq!(sources(&camera), ["camera:phone:203", "camera:phone:211"]);
    let robot = recording("robot", 9_000, &[(0, 3.0, 0.0)]);
    let report = compare(
        input(&robot, "robot"),
        input(&camera, "camera:phone:211"),
        Alignment::ElapsedOrigins {
            left_s: 0.0,
            right_s: 0.0,
        },
        0.2,
    )
    .unwrap();
    assert_eq!(report["coverage"]["matched"], 1);
    assert_eq!(report["residuals"]["translation_m"]["rms"], 1.0);
}

#[test]
fn compares_session_elapsed_origins_and_wraps_heading_across_pi() {
    let left = recording(
        "robot",
        9_000,
        &[
            (50, 0.0, 0.0),
            (100, 1.0, PI - 0.1),
            (150, 2.0, PI),
            (350, 3.0, 0.0),
            (600, 4.0, 0.0),
        ],
    );
    let right = recording(
        "camera",
        23_000,
        &[(250, 0.0, PI - 0.1), (350, 2.0, -PI + 0.1), (650, 4.0, 0.0)],
    );
    let report = compare(
        input(&left, "robot"),
        input(&right, "camera"),
        Alignment::ElapsedOrigins {
            left_s: 0.1,
            right_s: 0.25,
        },
        0.1,
    )
    .unwrap();

    assert_eq!(report["coverage"]["exact"], 1);
    assert_eq!(report["coverage"]["interpolated"], 1);
    assert_eq!(report["coverage"]["right_gap_exceeded"], 1);
    assert_eq!(report["coverage"]["outside_right_time_range"], 2);
    assert_eq!(report["coverage"]["matched_fraction"], 0.4);
    assert_eq!(report["residuals"]["translation_m"]["rms"], 1.0);
    assert!(
        report["residuals"]["absolute_heading_rad"]["max"]
            .as_f64()
            .unwrap()
            < 1e-12
    );
    assert_eq!(report["right"]["first_packet_timestamp_us"], 23_250_000);
    assert_eq!(
        report["right"]["provenance"][0]["fields"]["name"],
        "recorded build"
    );
    assert_eq!(report["alignment"]["clock_synchronization_verified"], false);
}

#[test]
fn missing_shared_clock_requires_explicit_origins() {
    let left = recording("robot", 100, &[(0, 0.0, 0.0)]);
    let right = recording("simulation", 100, &[(0, 0.0, 0.0)]);
    let error = compare(
        input(&left, "robot"),
        input(&right, "simulation"),
        Alignment::SharedClock,
        0.1,
    )
    .unwrap_err();
    assert!(error.to_string().contains("elapsed origins"));
}

#[test]
fn reports_zero_coverage_without_fabricating_residuals() {
    let left = recording("robot", 100, &[(200, 0.0, 0.0)]);
    let right = recording("simulation", 100, &[(50, 0.0, 0.0)]);
    let report = compare(
        input(&left, "robot"),
        input(&right, "simulation"),
        Alignment::ElapsedOrigins {
            left_s: 0.0,
            right_s: 0.0,
        },
        0.1,
    )
    .unwrap();
    assert_eq!(report["coverage"]["matched"], 0);
    assert!(report["coverage"]["matched_fraction_in_right_time_range"].is_null());
    assert_eq!(report["residuals"]["translation_m"], json!({"count": 0}));
    assert_eq!(
        report["residuals"]["peaks"],
        json!({"translation_m": null, "absolute_heading_rad": null})
    );
}

#[test]
fn reports_distinct_peak_times_in_each_replay_after_drift_correction() {
    let left = recording(
        "robot",
        1_000,
        &[(100, 1.0, 0.0), (150, 4.0, 0.0), (200, 2.0, 1.0)],
    );
    let right = recording("camera", 30_000, &[(300, 1.0, 0.0), (500, 2.0, 0.0)]);
    let report = compare(
        input(&left, "robot"),
        input(&right, "camera"),
        Alignment::TwoEvents {
            left_s: [0.1, 0.2],
            right_s: [0.3, 0.5],
        },
        0.2,
    )
    .unwrap();
    assert_eq!(report["residuals"]["translation_m"]["max"], 2.5);
    assert_eq!(
        report["residuals"]["peaks"]["translation_m"],
        json!({
            "left_time_s": 0.15,
            "right_time_s": 0.4,
            "left_untrusted": false,
            "right_untrusted": false,
            "right_interpolated": true
        })
    );
    assert_eq!(report["residuals"]["absolute_heading_rad"]["max"], 1.0);
    assert_eq!(
        report["residuals"]["peaks"]["absolute_heading_rad"],
        json!({
            "left_time_s": 0.2,
            "right_time_s": 0.5,
            "left_untrusted": false,
            "right_untrusted": false,
            "right_interpolated": false
        })
    );
}

#[test]
fn matches_with_shared_clock_even_when_recording_origins_differ() {
    let left = recording_with_clock("robot", 100, &[(150, 2.0, 0.0)], Some("clock-a"));
    let right = recording_with_clock("camera", 200, &[(50, 1.0, 0.0)], Some("clock-a"));
    let report = compare(
        input(&left, "robot"),
        input(&right, "camera"),
        Alignment::SharedClock,
        0.1,
    )
    .unwrap();
    assert_eq!(report["coverage"]["exact"], 1);
    assert_eq!(report["alignment"]["common_packet_origin_us"], 250_000);
    assert_eq!(report["alignment"]["clock_id"], "clock-a");
    assert_eq!(report["residuals"]["translation_m"]["rms"], 1.0);

    let other = recording_with_clock("camera", 200, &[(50, 1.0, 0.0)], Some("clock-b"));
    assert!(compare(
        input(&left, "robot"),
        input(&other, "camera"),
        Alignment::SharedClock,
        0.1,
    )
    .is_err());
}

#[test]
fn right_interpolation_stops_at_camera_lock_changes() {
    let pose = Pose {
        x: 0.0,
        y: 0.0,
        heading: 0.0,
    };
    let samples = [
        Sample {
            time_us: 10,
            pose,
            segment: 0,
            trusted: true,
        },
        Sample {
            time_us: 12,
            pose,
            segment: 1,
            trusted: true,
        },
    ];
    assert!(matches!(bracket(&samples, 1, 11, 10), Match::Discontinuity));
    assert!(matches!(bracket(&samples, 1, 12, 10), Match::Exact(..)));
}

#[test]
fn aligns_two_events_and_fuses_the_wrapped_heading() {
    let left = recording("robot", 8000, &[(100, 0.0, PI - 0.1), (200, 2.0, PI - 0.1)]);
    let right = recording(
        "camera",
        500,
        &[(100, 2.0, -PI + 0.1), (201, 4.0, -PI + 0.1)],
    );
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("fusion.log");
    let alignment = Alignment::TwoEvents {
        left_s: [0.1, 0.2],
        right_s: [0.1, 0.201],
    };
    let options = FusionOptions {
        left_variance: [1.0, 1.0, 1.0],
        right_variance: [1.0, 1.0, 1.0],
        left_weight: 0.5,
        offset: 0,
        limit: 1,
    };
    let report = fuse_to_recording(
        input(&left, "robot"),
        input(&right, "camera"),
        alignment,
        0.001,
        options,
        &path,
    )
    .unwrap();
    assert_eq!(report["coverage"]["exact"], 2);
    assert_eq!(report["fused"]["count"], 2);
    assert_eq!(report["fused"]["next_offset"], 1);
    assert_eq!(report["fused"]["items"][0]["x_m"], 1.0);
    assert_eq!(report["fused"]["items"][0]["heading_rad"], PI);
    assert_eq!(
        report["fused"]["variance_m2_m2_rad2"],
        json!([1.0, 1.0, 1.0])
    );
    let saved = log::read(&path).unwrap().remove(0);
    let fused = Stream::read(input(&saved, "fusion")).unwrap();
    assert_eq!(fused.samples.len(), 2);
    assert_eq!(fused.samples[0].time_us, 8_100_000);
    assert_eq!(fused.samples[1].pose.x, 3.0);
    assert_eq!(saved.rows[2].num("second_event_s"), Some(0.201));
    assert_eq!(saved.rows[2].text("input_source"), "camera");
    let before = std::fs::read(&path).unwrap();
    assert!(fuse_to_recording(
        input(&left, "robot"),
        input(&right, "camera"),
        alignment,
        0.001,
        options,
        &path
    )
    .is_err());
    assert_eq!(std::fs::read(&path).unwrap(), before);
    let empty = temp.path().join("empty.log");
    assert!(fuse_to_recording(
        input(&left, "robot"),
        input(&right, "camera"),
        Alignment::ElapsedOrigins {
            left_s: 0.0,
            right_s: 10.0
        },
        0.001,
        options,
        &empty
    )
    .is_err());
    assert!(!empty.exists());
}

#[test]
fn independent_camera_speed_uses_event_alignment_and_rejects_gaps() {
    let robot = recording("robot", 1000, &[(0, 0., 0.), (1000, 0., 0.)]);
    let camera = recording(
        "camera",
        8000,
        &[
            (100, 0., -PI / 2.),
            (200, 0.2, -PI / 2.),
            (1100, 1., -PI / 2.),
        ],
    );
    let track = CameraTrack::aligned(
        input(&robot, "robot"),
        input(&camera, "camera"),
        Alignment::TwoEvents {
            left_s: [0., 1.],
            right_s: [0.1, 1.1],
        },
        0.12,
    )
    .unwrap();
    let [x, y] = track.velocity(0.02, 0.07).unwrap();
    assert!(x.abs() < 1e-8 && (y - 2.).abs() < 1e-8);
    assert_eq!(track.velocity(0.1, 1.0), None);
}
