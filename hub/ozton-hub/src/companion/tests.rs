use std::{
    io::{Read, Write},
    net::TcpStream,
    time::{Duration, Instant},
};

use serde_json::{json, Value};

use super::{Listener, SessionStatus};

const JPEG: &[u8] = include_bytes!("../../companion/v1/frame.jpg");
const POSE: &[u8] = include_bytes!("../../companion/v1/pose.json");

fn request(listener: &Listener, method: &str, path: &str, headers: &str, body: &[u8]) -> String {
    let mut client = TcpStream::connect(listener.address).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    write!(client, "{method} {path} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n{headers}Content-Length: {}\r\n\r\n", body.len()).unwrap();
    let _ = client.write_all(body);
    let mut reply = String::new();
    client.read_to_string(&mut reply).unwrap();
    reply
}

#[test]
fn paired_iphone_diagnostics_reach_the_hub_journal() {
    let listener = Listener::start("127.0.0.1:0".parse().unwrap()).unwrap();
    let path = "/v1/cameras/journal-test/diagnostics";
    let diagnostic = br#"{"events":[{"time_unix_ms":123456,"level":"INFO","component":"capture","message":"cadence fixture"}]}"#;
    let unauthorized = request(&listener, "POST", path, "", diagnostic);
    assert!(unauthorized.starts_with("HTTP/1.1 401"));

    let headers = format!(
        "Authorization: Bearer {}\r\nContent-Type: application/json\r\n",
        listener.token
    );
    let empty = request(&listener, "POST", path, &headers, br#"{"events":[]}"#);
    assert!(empty.starts_with("HTTP/1.1 400"));
    let accepted = request(&listener, "POST", path, &headers, diagnostic);
    assert!(accepted.starts_with("HTTP/1.1 204"), "{accepted}");

    let journal = std::fs::read_to_string(crate::desktop_journal::path().unwrap()).unwrap();
    assert!(journal
        .lines()
        .filter_map(|line| serde_json::from_str::<serde_json::Value>(line).ok())
        .any(|event| {
            event["source"] == "iPhone"
                && event["level"] == "INFO"
                && event["message"] == "journal-test capture captured_at_ms=123456 cadence fixture"
        }));
}

#[test]
fn companion_contract_accepts_independent_camera_feeds() {
    let listener = Listener::start("127.0.0.1:0".parse().unwrap()).unwrap();
    assert!(!listener.has_recent_status_poll());
    let unauthorized = request(&listener, "GET", "/v1/status", "", &[]);
    assert!(unauthorized.starts_with("HTTP/1.1 401"));
    assert!(!listener.has_recent_status_poll());
    let auth = format!("Authorization: Bearer {}\r\n", listener.token);
    let paired = request(&listener, "GET", "/v1/status", &auth, &[]);
    assert!(paired.starts_with("HTTP/1.1 200"));
    assert!(listener.has_recent_status_poll());
    assert!(listener.cameras().is_empty());
    listener.data.lock().unwrap().last_status_poll = Some(Instant::now() - super::STATUS_TTL);
    assert!(!listener.has_recent_status_poll());
    let frame = |sequence: u64| {
        format!("{auth}Content-Type: image/jpeg\r\nX-Ozton-Sequence: {sequence}\r\n")
    };
    let pose = format!("{auth}Content-Type: {}\r\n", super::pose_wire::MEDIA_TYPE);
    let mut observation: Value = serde_json::from_slice(POSE).unwrap();
    observation["capture_time_unix_us"] = 1.into();
    observation["field_map"] = json!(crate::field_map::field_map().identity);
    let batch = ozlog_batch(&[observation]);
    let front = "/v1/cameras/front/frame";
    let back = "/v1/cameras/back/frame";
    assert!(request(&listener, "POST", front, &frame(1), JPEG).starts_with("HTTP/1.1 204"));
    assert!(request(&listener, "POST", back, &frame(2), JPEG).starts_with("HTTP/1.1 204"));
    assert!(request(&listener, "POST", back, &frame(1), JPEG).starts_with("HTTP/1.1 409"));
    assert!(
        request(&listener, "POST", "/v1/cameras/front/poses", &pose, &batch)
            .starts_with("HTTP/1.1 204")
    );
    assert!(
        request(&listener, "POST", front, &frame(3), b"invalid JPEG").starts_with("HTTP/1.1 422")
    );
    assert!(request(
        &listener,
        "POST",
        front,
        &frame(3),
        &vec![0; super::http::MAX_JPEG + 1]
    )
    .starts_with("HTTP/1.1 413"));

    let status: serde_json::Value =
        serde_json::from_str(include_str!("../../companion/v1/status.json")).unwrap();
    listener.publish(
        vec![
            SessionStatus {
                id: 1,
                title: "USB · /dev/ttyACM1".into(),
                kind: "usb",
            },
            SessionStatus {
                id: 2,
                title: "Camera · practice-camera".into(),
                kind: "camera",
            },
        ],
        None,
    );
    let reply = request(&listener, "GET", "/v1/status", &auth, &[]);
    let payload: serde_json::Value =
        serde_json::from_str(reply.split_once("\r\n\r\n").unwrap().1).unwrap();
    assert_eq!(payload, status);
    assert!(listener.has_recent_status_poll());
    let cameras = listener.cameras();
    let first = &cameras["front"];
    let image = &first.frame.as_ref().unwrap().value;
    assert_eq!((image.width, image.height, image.sequence), (160, 120, 1));
    assert_eq!(image.rgba.len(), 160 * 120 * 4);
    assert_eq!(first.pose.as_ref().unwrap().value.x_m, 0.25);
    assert!(first.alignment.is_none());
    assert_eq!(cameras["back"].frame.as_ref().unwrap().value.sequence, 2);
    assert!(cameras["back"].pose.is_none());

    listener
        .data
        .lock()
        .unwrap()
        .cameras
        .get_mut("back")
        .unwrap()
        .snapshot
        .frame
        .as_mut()
        .unwrap()
        .received = Instant::now() - super::CAMERA_TTL;
    assert_eq!(listener.cameras().len(), 1);
    assert!(request(&listener, "POST", back, &frame(1), JPEG).starts_with("HTTP/1.1 204"));
    assert!(Listener::start("0.0.0.0:0".parse().unwrap()).is_err());
    let address = listener.address;
    drop(listener);
    assert!(TcpStream::connect(address).is_err());
}

#[test]
fn projection_pairs_only_with_its_own_uploaded_frame() {
    let listener = Listener::start("127.0.0.1:0".parse().unwrap()).unwrap();
    let auth = format!("Authorization: Bearer {}\r\n", listener.token);
    let publish_frame = |sequence| {
        request(
            &listener,
            "POST",
            "/v1/cameras/front/frame",
            &format!("{auth}Content-Type: image/jpeg\r\nX-Ozton-Sequence: {sequence}\r\n"),
            JPEG,
        )
    };
    let publish_pose = |payload: &serde_json::Value| {
        let mut payload = payload.clone();
        payload["capture_time_unix_us"] = payload["sequence"].clone();
        payload["field_map"] = json!(crate::field_map::field_map().identity);
        request(
            &listener,
            "POST",
            "/v1/cameras/front/poses",
            &format!("{auth}Content-Type: {}\r\n", super::pose_wire::MEDIA_TYPE),
            &ozlog_batch(&[payload]),
        )
    };
    let mut pose: serde_json::Value =
        serde_json::from_str(include_str!("../../companion/v1/projection.json")).unwrap();
    assert!(publish_frame(1).starts_with("HTTP/1.1 204"));
    assert!(publish_pose(&pose).starts_with("HTTP/1.1 204"));
    let paired = || listener.cameras()["front"].alignment.clone().unwrap();
    assert!(!paired().is_stale());
    assert_eq!(paired().value.frame.value.sequence, 1);

    assert!(publish_frame(2).starts_with("HTTP/1.1 204"));
    pose["sequence"] = 2.into();
    assert!(publish_pose(&pose).starts_with("HTTP/1.1 204"));
    assert_eq!(paired().value.pose.sequence, 1);
    pose["sequence"] = 3.into();
    pose["projection"]["frame_sequence"] = 2.into();
    let valid_up = pose["projection"]["up"].clone();
    pose["projection"]["up"] = pose["projection"]["forward"].clone();
    assert!(publish_pose(&pose).starts_with("HTTP/1.1 400"));
    assert_eq!(paired().value.frame.value.sequence, 1);
    pose["projection"]["up"] = valid_up;
    let revision = pose["projection"]["field_map"]["revision"].clone();
    pose["projection"]["field_map"]["revision"] = 99.into();
    assert!(publish_pose(&pose).starts_with("HTTP/1.1 400"));
    assert_eq!(paired().value.frame.value.sequence, 1);
    pose["projection"]["field_map"]["revision"] = revision;
    assert!(publish_pose(&pose).starts_with("HTTP/1.1 204"));
    assert_eq!(paired().value.frame.value.sequence, 2);
    assert_eq!(paired().value.pose.sequence, 3);
    let fresh = paired();
    let stale = super::Sample {
        received: Instant::now() - super::STALE_AFTER,
        value: super::AlignedFrame {
            frame: fresh.value.frame.clone(),
            pose: fresh.value.pose.clone(),
            projection: fresh.value.projection.clone(),
        },
    };
    assert!(stale.is_stale());
    assert!(publish_frame(3).starts_with("HTTP/1.1 204"));
    pose["sequence"] = 4.into();
    pose["projection"]["frame_sequence"] = 3.into();
    pose["projection"]
        .as_object_mut()
        .unwrap()
        .remove("field_map");
    assert!(publish_pose(&pose).starts_with("HTTP/1.1 204"));
    assert_eq!(paired().value.frame.value.sequence, 2);
}

#[test]
fn pose_only_camera_records_both_streams_without_a_frame() {
    let project = tempfile::tempdir().unwrap();
    let listener =
        Listener::start_recording("127.0.0.1:0".parse().unwrap(), project.path()).unwrap();
    let auth = format!("Authorization: Bearer {}\r\n", listener.token);
    let publish = |poses: &[Value]| {
        request(
            &listener,
            "POST",
            "/v1/cameras/phone/poses",
            &format!("{auth}Content-Type: {}\r\n", super::pose_wire::MEDIA_TYPE),
            &ozlog_batch(poses),
        )
    };
    let pose = |payload: &Value| publish(std::slice::from_ref(payload));
    let reference: Value =
        serde_json::from_str(include_str!("../../companion/v1/robot-reference.json")).unwrap();
    let mut payload = serde_json::json!({
        "sequence": 1,
        "x_m": 0.25,
        "y_m": 0.5,
        "heading_rad": -0.5,
        "capture_time_unix_us": reference["capture_unix_us"],
        "robot_reference": reference,
    });
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    payload["field_map"] = serde_json::to_value(&crate::field_map::field_map().identity).unwrap();
    payload["viewpoint"] = json!({
        "field_map": payload["field_map"],
        "height_m": 0.95,
        "forward": [0.0, 1.0, 0.0],
        "up": [0.0, 0.0, 1.0],
        "fx": 0.7, "fy": 1.2, "cx": 0.5, "cy": 0.5,
        "image_aspect_ratio": 0.0
    });
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    payload["viewpoint"]["image_aspect_ratio"] = json!(4.0 / 3.0);
    payload["viewpoint"]["frame_sequence"] = 1.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    payload["viewpoint"]
        .as_object_mut()
        .unwrap()
        .remove("frame_sequence");
    payload["robot_reference"]["tag_id"] = 1.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    payload["robot_reference"]["tag_id"] = 200.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 204"));
    let snapshot = listener.cameras()["phone"].clone();
    assert!(snapshot.frame.is_none());
    assert!(snapshot.alignment.is_none());
    assert!(snapshot.pose.as_ref().unwrap().value.viewpoint.is_some());
    assert_eq!(snapshot.current_reference().unwrap().x_m, 0.42);
    assert!(snapshot.frame.is_none());
    assert!(snapshot.alignment.is_none());
    let path = snapshot.recording_path().unwrap();
    let bytes_before = std::fs::metadata(path).unwrap().len();

    payload["sequence"] = 2.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 409"));
    let start = payload["capture_time_unix_us"].as_u64().unwrap();
    let batch: Vec<_> = (1..=super::poses::MAX_POSES as u64)
        .map(|index| {
            let mut payload = payload.clone();
            let stamp = start + index * 8_333;
            // Sequence 2 never made it into the recording.
            payload["sequence"] = (index + 2).into();
            payload["capture_time_unix_us"] = stamp.into();
            payload["robot_reference"]["capture_unix_us"] = stamp.into();
            payload
        })
        .collect();
    let mut invalid = batch[1].clone();
    invalid["robot_reference"]["capture_unix_us"] = start.into();
    assert!(publish(&[batch[0].clone(), invalid]).starts_with("HTTP/1.1 400"));
    assert!(publish(&[batch[0].clone(), batch[0].clone()]).starts_with("HTTP/1.1 409"));
    assert!(publish(&[]).starts_with("HTTP/1.1 400"));
    assert!(publish(&vec![batch[0].clone(); batch.len() + 1]).starts_with("HTTP/1.1 400"));
    assert_eq!(std::fs::metadata(path).unwrap().len(), bytes_before);
    assert_eq!(
        listener.cameras()["phone"]
            .pose
            .as_ref()
            .unwrap()
            .value
            .sequence,
        1
    );
    assert_eq!(
        listener.cameras()["phone"]
            .last_reference
            .as_ref()
            .unwrap()
            .capture_unix_us,
        start
    );

    assert!(publish(&batch).starts_with("HTTP/1.1 204"));
    let accepted = listener.cameras()["phone"].pose.clone().unwrap();
    let bytes_after = std::fs::metadata(path).unwrap().len();
    assert!(publish(&batch).starts_with("HTTP/1.1 204"));
    let mut changed = batch.clone();
    changed[0]["x_m"] = 0.75.into();
    assert!(publish(&changed).starts_with("HTTP/1.1 409"));
    assert_eq!(std::fs::metadata(path).unwrap().len(), bytes_after);
    assert_eq!(
        listener.cameras()["phone"].pose.as_ref().unwrap().received,
        accepted.received
    );
    assert_eq!(
        listener.cameras()["phone"]
            .pose
            .as_ref()
            .unwrap()
            .value
            .sequence,
        18
    );
    assert_eq!(
        listener.cameras()["phone"]
            .last_reference
            .as_ref()
            .unwrap()
            .capture_unix_us,
        start + 16 * 8_333
    );
    let original = ozlog_batch(&batch);
    let saved = std::fs::read(path).unwrap();
    assert!(saved.ends_with(&original[ozton_log::FILE_HEADER.len()..]));
    let recording = ozton_analysis::log::parse(std::fs::File::open(path).unwrap()).unwrap();
    let session = &recording[0];
    assert_eq!(session.rows[0].text("clock"), "unix_microseconds");
    assert_eq!(session.rows[0].text("publisher"), "phone");
    let timing: std::collections::BTreeMap<_, _> =
        ozton_analysis::recording_timing::streams(session).collect();
    assert_eq!(timing["CAMERA_POSE"].missing_sequences, Some(1));
    assert_eq!(timing["ROBOT_POSE [source=camera]"].missing_sequences, None);
    for stream in ["CAMERA_POSE", "ROBOT_POSE [source=camera]"] {
        let rows = &session.streams[stream];
        assert_eq!(rows.len(), 17);
        for (index, &row) in rows.iter().enumerate() {
            assert_eq!(
                session.rows[row].timestamp_us,
                Some(start + index as u64 * 8_333)
            );
        }
    }
}

pub(super) fn ozlog_batch(poses: &[Value]) -> Vec<u8> {
    use ozton_log::{self as wire, Value as Field};

    let mut output = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::Source::ExternalObservation
        .encode(&mut frame, 0)
        .unwrap();
    output.extend_from_slice(&frame);
    for pose in poses {
        let optics =
            ["projection", "viewpoint"].map(|key| (key, pose.get(key).map(Value::to_string)));
        let map = &pose["field_map"];
        let metadata = [
            pose["sequence"]
                .as_u64()
                .map(|value| ("sequence", Field::Unsigned(value))),
            map["id"]
                .as_str()
                .map(|value| ("field_map_id", Field::Text(value))),
            map["revision"]
                .as_u64()
                .map(|value| ("field_map_revision", Field::Unsigned(value))),
        ]
        .into_iter()
        .flatten();
        let position =
            |sample: &Value| ["x_m", "y_m", "heading_rad"].map(|key| sample[key].as_f64().unwrap());
        let [x, y, heading] = position(pose);
        let time = pose["capture_time_unix_us"]
            .as_u64()
            .map(Duration::from_micros);
        wire::encode(
            &mut frame,
            "CAMERA_POSE",
            time,
            [
                ("x_m", Field::measurement(x)),
                ("y_m", Field::measurement(y)),
                ("heading_rad", Field::measurement(heading)),
            ]
            .into_iter()
            .chain(metadata.clone())
            .chain(
                optics
                    .iter()
                    .filter_map(|(key, value)| Some((*key, Field::Text(value.as_deref()?)))),
            ),
        )
        .unwrap();
        output.extend_from_slice(&frame);
        if let Some(reference) = pose.get("robot_reference").filter(|value| !value.is_null()) {
            wire::RobotPose::new(wire::PoseMethod::Observed, position(reference))
                .encode(
                    &mut frame,
                    Duration::from_micros(reference["capture_unix_us"].as_u64().unwrap()),
                    [
                        (
                            "tag_id",
                            Field::Unsigned(reference["tag_id"].as_u64().unwrap()),
                        ),
                        (
                            "lock_id",
                            Field::Text(reference["lock_id"].as_str().unwrap()),
                        ),
                        (
                            "confidence",
                            Field::measurement(reference["confidence"].as_f64().unwrap()),
                        ),
                        (
                            "reprojection_rmse_px",
                            Field::measurement(reference["reprojection_rmse_px"].as_f64().unwrap()),
                        ),
                    ]
                    .into_iter()
                    .chain(metadata),
                )
                .unwrap();
            output.extend_from_slice(&frame);
        }
    }
    output
}

#[test]
fn decodes_swift_ozlog_fixture() {
    let hex = include_str!("../../companion/v1/pose-v5.hex");
    let digits: Vec<_> = hex.chars().filter(|c| !c.is_whitespace()).collect();
    let (pairs, remainder) = digits.as_chunks::<2>();
    assert!(remainder.is_empty());
    let bytes: Vec<_> = pairs
        .iter()
        .map(|pair| ((pair[0].to_digit(16).unwrap() << 4) | pair[1].to_digit(16).unwrap()) as u8)
        .collect();
    let poses = super::pose_wire::decode(&bytes).unwrap();
    assert_eq!(poses.len(), 1);
    let pose = &poses[0];
    assert_eq!(pose.capture_time_unix_us, Some(1_000_000));
    assert_eq!(pose.sequence, 1);
    assert_eq!([pose.x_m, pose.y_m, pose.heading_rad], [0.25, -0.5, 1.25]);
    assert_eq!(pose.field_map.as_ref().unwrap().id, "ozton-vex-gps");
}
