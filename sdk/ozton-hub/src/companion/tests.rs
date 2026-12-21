use std::{
    io::{Read, Write},
    net::TcpStream,
    time::{Duration, Instant},
};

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
fn companion_contract_accepts_independent_camera_feeds() {
    let listener = Listener::start("127.0.0.1:0".parse().unwrap()).unwrap();
    let unauthorized = request(&listener, "GET", "/v1/status", "", &[]);
    assert!(unauthorized.starts_with("HTTP/1.1 401"));
    let auth = format!("Authorization: Bearer {}\r\n", listener.token);
    let frame = |sequence: u64| {
        format!("{auth}Content-Type: image/jpeg\r\nX-Ozton-Sequence: {sequence}\r\n")
    };
    let pose = format!("{auth}Content-Type: application/json\r\n");
    let front = "/v1/cameras/front/frame";
    let back = "/v1/cameras/back/frame";
    assert!(request(&listener, "POST", front, &frame(1), JPEG).starts_with("HTTP/1.1 204"));
    assert!(request(&listener, "POST", back, &frame(2), JPEG).starts_with("HTTP/1.1 204"));
    assert!(request(&listener, "POST", back, &frame(1), JPEG).starts_with("HTTP/1.1 409"));
    assert!(
        request(&listener, "POST", "/v1/cameras/front/pose", &pose, POSE)
            .starts_with("HTTP/1.1 204")
    );
    assert!(
        request(&listener, "POST", front, &frame(3), b"invalid JPEG").starts_with("HTTP/1.1 422")
    );
    assert!(
        request(
            &listener,
            "POST",
            front,
            &frame(3),
            &vec![0; super::http::MAX_JPEG + 1]
        )
        .starts_with("HTTP/1.1 413")
    );

    let status: serde_json::Value =
        serde_json::from_str(include_str!("../../companion/v1/status.json")).unwrap();
    listener.publish(vec![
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
    ]);
    let reply = request(&listener, "GET", "/v1/status", &auth, &[]);
    let payload: serde_json::Value =
        serde_json::from_str(reply.split_once("\r\n\r\n").unwrap().1).unwrap();
    assert_eq!(payload, status);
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
        request(
            &listener,
            "POST",
            "/v1/cameras/front/pose",
            &format!("{auth}Content-Type: application/json\r\n"),
            &serde_json::to_vec(payload).unwrap(),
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
fn tripod_reference_requires_a_fresh_matching_frame_and_advancing_capture_clock() {
    use serde_json::Value;

    let listener = Listener::start("127.0.0.1:0".parse().unwrap()).unwrap();
    let auth = format!("Authorization: Bearer {}\r\n", listener.token);
    let post = |route, headers, body| {
        request(&listener, "POST", route, &format!("{auth}{headers}"), body)
    };
    let frame = |sequence| {
        post(
            "/v1/cameras/tripod/frame",
            format!("Content-Type: image/jpeg\r\nX-Ozton-Sequence: {sequence}\r\n"),
            JPEG,
        )
    };
    let pose = |payload: &Value| {
        request(
            &listener,
            "POST",
            "/v1/cameras/tripod/pose",
            &format!("{auth}Content-Type: application/json\r\n"),
            &serde_json::to_vec(payload).unwrap(),
        )
    };
    let mut payload: Value =
        serde_json::from_str(include_str!("../../companion/v1/projection.json")).unwrap();
    let reference: Value =
        serde_json::from_str(include_str!("../../companion/v1/robot-reference.json")).unwrap();
    payload["robot_reference"] = reference.clone();
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    assert!(frame(1).starts_with("HTTP/1.1 204"));
    payload["robot_reference"]["tag_id"] = 1.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    payload["robot_reference"] = reference.clone();
    assert!(pose(&payload).starts_with("HTTP/1.1 204"));
    let snapshot = || listener.cameras()["tripod"].clone();
    assert_eq!(snapshot().current_reference().unwrap().x_m, 0.42);
    let trace = snapshot().references;
    assert!(frame(2).starts_with("HTTP/1.1 204"));
    assert!(snapshot().current_reference().is_none());

    payload["sequence"] = 2.into();
    payload["projection"]["frame_sequence"] = 2.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 409"));
    payload["robot_reference"]["capture_unix_us"] =
        (reference["capture_unix_us"].as_u64().unwrap() + 200_000).into();
    payload["robot_reference"]["tag_id"] = 201.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 409"));
    payload["robot_reference"]["tag_id"] = 200.into();
    let map = payload["projection"]["field_map"].take();
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    payload["projection"]["field_map"] = map;
    assert!(pose(&payload).starts_with("HTTP/1.1 204"));
    assert_eq!(trace.lock().unwrap().samples.len(), 2);

    payload["sequence"] = 3.into();
    payload["robot_reference"]["capture_unix_us"] =
        (reference["capture_unix_us"].as_u64().unwrap() + 400_000).into();
    assert!(pose(&payload).starts_with("HTTP/1.1 409"));
    assert!(frame(3).starts_with("HTTP/1.1 204"));
    payload["projection"]["frame_sequence"] = 3.into();
    payload["robot_reference"] = Value::Null;
    assert!(pose(&payload).starts_with("HTTP/1.1 204"));
    assert!(snapshot().current_reference().is_none());
    assert_eq!(trace.lock().unwrap().samples.len(), 2);

    payload["sequence"] = 4.into();
    payload["robot_reference"] = reference;
    payload["robot_reference"]["lock_id"] = "ad051d0f-f01b-4ea1-bc2b-21be33559f60".into();
    listener.data.lock().unwrap().cameras.get_mut("tripod").unwrap()
        .frame.as_mut().unwrap().received = Instant::now() - super::STALE_AFTER;
    assert!(pose(&payload).starts_with("HTTP/1.1 400"));
    assert_eq!(trace.lock().unwrap().samples.len(), 2);
    assert!(frame(4).starts_with("HTTP/1.1 204"));
    payload["projection"]["frame_sequence"] = 4.into();
    assert!(pose(&payload).starts_with("HTTP/1.1 204"));
    assert_eq!(trace.lock().unwrap().samples.len(), 1);
}
