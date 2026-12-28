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
    for url in ["status", "sessions/9", "batches/1/0"] {
        assert!(get(url, "invalid").starts_with("HTTP/1.1 401"));
    }
    let read = |url| {
        let s = get(url, &phone.token);
        assert!(s.starts_with("HTTP/1.1 200"));
        serde_json::from_str::<serde_json::Value>(s.split_once("\r\n\r\n").unwrap().1).unwrap()
    };
    let status = read("status");
    assert_eq!(status["robot_tags"][0]["id"], 200);
    assert_eq!(status["sessions"][0]["id"], 9);
    assert!(status["sessions"][0].get("frame").is_none());
    assert_eq!(read("sessions/9")["pose"][2], 0.5);
    assert!(get("sessions/10", &phone.token).starts_with("HTTP/1.1 404"));
    assert!(get("batches/1/0", &phone.token).starts_with("HTTP/1.1 404"));
    assert!(Listener::start_live("0.0.0.0:0".parse().unwrap()).is_err());
}
