use super::*;

#[test]
fn private_monitor_routes_require_the_listener_bearer() {
    use std::{
        io::{Read, Write},
        net::TcpStream,
    };
    let root = tempfile::tempdir().unwrap();
    let phone = Listener::start_recording("127.0.0.1:0".parse().unwrap(), root.path()).unwrap();
    phone.publish(
        None,
        vec![SessionStatus {
            id: 9,
            title: "Demo".into(),
            kind: "replay",
            viewport: None,
            recording: None,
            playing: false,
            frame: Some(FieldSnapshot {
                entity: 0,
                policy: Default::default(),
                clockwise: false,
                layout: crate::scene::FieldLayout::Match,
                seconds: 1.25,
                duration: 10.0,
                pose: Some([0.25, -1., 0.5]),
                source: Some("Estimate"),
            }),
        }],
        vec![ozton_analysis::project::RobotTag {
            id: 200,
            size_m: 0.1,
            height_m: 0.2,
            right_m: 0.,
            forward_m: 0.,
            top_yaw_rad: 0.,
            side_mount: false,
        }],
    );
    let get = |path: &str, token: &str| {
        let mut stream = TcpStream::connect(phone.address).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        write!(stream, "GET /v1/{path} HTTP/1.1\r\nHost: localhost\r\nAuthorization: Bearer {token}\r\nConnection: close\r\n\r\n").unwrap();
        let mut response = String::new();
        stream.read_to_string(&mut response).unwrap();
        response
    };
    for url in [
        "robot/1",
        "status",
        "events",
        "control",
        "live/1",
        "feedback",
        "sessions/9",
        "batches/1/0",
        "jobs",
        "jobs/1",
    ] {
        assert!(get(url, "invalid").starts_with("HTTP/1.1 401"));
    }
    let read = |url| {
        let s = get(url, &phone.token);
        assert!(s.starts_with("HTTP/1.1 200"));
        serde_json::from_str::<serde_json::Value>(s.split_once("\r\n\r\n").unwrap().1).unwrap()
    };
    assert!(get("robot/1", &phone.token).starts_with("HTTP/1.1 405"));
    let status = read("status");
    assert_eq!(status["streaming"], true);
    assert_eq!(status["controls"], false);
    assert_eq!(status["jobs"], serde_json::json!([]));
    assert_eq!(read("jobs"), serde_json::json!([]));
    assert!(get("jobs/1", &phone.token).starts_with("HTTP/1.1 404"));
    assert_eq!(status["robot_tags"][0]["id"], 200);
    assert_eq!(status["sessions"][0]["id"], 9);
    assert!(status["sessions"][0].get("frame").is_none());
    assert_eq!(read("sessions/9")["pose"][2], 0.5);
    assert!(get("sessions/10", &phone.token).starts_with("HTTP/1.1 404"));
    assert!(get("batches/1/0", &phone.token).starts_with("HTTP/1.1 404"));
    assert!(Listener::start_live("0.0.0.0:0".parse().unwrap()).is_err());
}

#[test]
#[ignore = "requires a WebGPU adapter"]
fn published_robot_follows_the_loaded_assembly() {
    use std::{
        io::{Read, Write},
        net::TcpStream,
    };

    use ozton_simulator::RobotCadBundle;
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let bundle = RobotCadBundle::load_from_dir(&root, None).unwrap();
    let mut model = crate::models::RobotModel::load_sim(
        &bundle.compile().unwrap(),
        &bundle.meshes_path(),
        None,
    )
    .unwrap();
    let (_, high) = model.bounds();
    let mount = crate::models::robot::tags::at_point(glam::Vec3::Y * high.y, 0.08, &[]).unwrap();
    model.mount_tags(&[mount]);
    let model = Arc::new(model);
    let listener = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
    let request = |path: &str, body: &str| {
        let mut stream = TcpStream::connect(listener.address).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let method = if body.is_empty() { "GET" } else { "POST" };
        write!(stream, "{method} /v1/{path} HTTP/1.1\r\nHost: localhost\r\nAuthorization: Bearer {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}", listener.token,body.len()).unwrap();
        let mut response = Vec::new();
        stream.read_to_end(&mut response).unwrap();
        response
    };
    let view = RobotView {
        model,
        revision: 0,
        renderer: crate::render3d::Remote::headless().unwrap(),
        effects: crate::app::preferences::Preferences::default().effects(),
        field: None,
    };
    listener.publish(Some(view.clone()), vec![], vec![]);
    let status = || {
        let response = String::from_utf8(request("status", "")).unwrap();
        serde_json::from_str::<serde_json::Value>(response.split_once("\r\n\r\n").unwrap().1)
            .unwrap()
    };
    let revision = status()["robot_revision"].as_u64().unwrap();
    let route = format!("robot/{revision}");
    let body = r#"{"yaw":0.65,"pitch":0.65,"zoom":1}"#;
    let image = request(&route, body);
    let split = image.windows(4).position(|s| s == b"\r\n\r\n").unwrap() + 4;
    let headers = std::str::from_utf8(&image[..split]).unwrap();
    assert!(headers.starts_with("HTTP/1.1 200"), "{headers}");
    assert!(headers.contains("x-ozton-projection:"));
    let jpeg = image::load_from_memory(&image[split..]).unwrap();
    assert_eq!(jpeg.width(), robot::SIZE);
    let hit = request(
        &route,
        r#"{"yaw":0.65,"pitch":0.65,"zoom":1,"pick":[-0.45,-0.044]}"#,
    );
    let hit = String::from_utf8(hit).unwrap();
    let position: [f32; 3] = serde_json::from_str(hit.split_once("\r\n\r\n").unwrap().1).unwrap();
    let [right, forward, height] = position;
    assert!(right < 0. && height > 0.);
    let matrix: [f32; 16] = serde_json::from_str(
        headers
            .lines()
            .find_map(|line| line.strip_prefix("x-ozton-projection: "))
            .unwrap(),
    )
    .unwrap();
    let ndc = glam::Mat4::from_cols_array(&matrix)
        .project_point3(crate::scene::ground(right, forward, height));
    assert!(ndc.truncate().distance(glam::vec2(-0.45, -0.044)) < 0.001);
    let bad = request(&route, r#"{"yaw":0.65,"pitch":0.65,"zoom":0}"#);
    assert!(bad.starts_with(b"HTTP/1.1 400"));
    listener.publish(Some(view.clone()), vec![], vec![]);
    assert_eq!(status()["robot_revision"], revision);
    super::stream::tests::watch_session(&listener, revision, &view);
    let mut next = view;
    next.effects.reflections = !next.effects.reflections;
    listener.publish(Some(next), vec![], vec![]);
    assert!(request(&route, body).starts_with(b"HTTP/1.1 404"));
    listener.publish(None, vec![], vec![]);
    assert!(status().get("robot_revision").is_none());
}
