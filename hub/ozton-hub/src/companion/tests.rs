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
            frame: Some(FieldSnapshot {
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
    for url in ["robot/1", "status", "sessions/9", "batches/1/0"] {
        assert!(get(url, "invalid").starts_with("HTTP/1.1 401"));
    }
    let read = |url| {
        let s = get(url, &phone.token);
        assert!(s.starts_with("HTTP/1.1 200"));
        serde_json::from_str::<serde_json::Value>(s.split_once("\r\n\r\n").unwrap().1).unwrap()
    };
    assert!(get("robot/1", &phone.token).starts_with("HTTP/1.1 404"));
    let status = read("status");
    assert_eq!(status["robot_tags"][0]["id"], 200);
    assert_eq!(status["sessions"][0]["id"], 9);
    assert!(status["sessions"][0].get("frame").is_none());
    assert_eq!(read("sessions/9")["pose"][2], 0.5);
    assert!(get("sessions/10", &phone.token).starts_with("HTTP/1.1 404"));
    assert!(get("batches/1/0", &phone.token).starts_with("HTTP/1.1 404"));
    assert!(Listener::start_live("0.0.0.0:0".parse().unwrap()).is_err());
}

#[test]
fn published_robot_follows_the_loaded_assembly() {
    use std::{
        io::{Read, Write},
        net::TcpStream,
    };

    use ozton_sim_core::RobotCadBundle;
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let bundle = RobotCadBundle::load_from_dir(&root, None).unwrap();
    let model = Arc::new(
        crate::models::RobotModel::load_sim(
            &bundle.compile().unwrap(),
            &bundle.meshes_path(),
            None,
        )
        .unwrap(),
    );
    let listener = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
    let get = |path: &str| {
        let mut stream = TcpStream::connect(listener.address).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        write!(stream, "GET /v1/{path} HTTP/1.1\r\nHost: localhost\r\nAuthorization: Bearer {}\r\nConnection: close\r\n\r\n", listener.token).unwrap();
        let mut response = Vec::new();
        stream.read_to_end(&mut response).unwrap();
        response
    };
    listener.publish(Some(model.clone()), vec![], vec![]);
    let status = String::from_utf8(get("status")).unwrap();
    let json: serde_json::Value =
        serde_json::from_str(status.split_once("\r\n\r\n").unwrap().1).unwrap();
    let route = format!("robot/{}", json["robot_revision"].as_u64().unwrap());
    let mesh = get(&route);
    assert!(mesh.starts_with(b"HTTP/1.1 200"));
    assert!(mesh.ends_with(&model.mobile_mesh().unwrap()));
    listener.publish(None, vec![], vec![]);
    assert!(get(&route).starts_with(b"HTTP/1.1 404"));
}
