use std::{
    io::{Read, Write},
    net::TcpStream,
    thread,
    time::{Duration, Instant},
};

use ozton_workspace::instance::{Connection, HubServer};
use serde_json::{json, Value};

use super::Listener;

fn request(phone: &Listener, token: &str, body: Option<Value>) -> (u16, Value) {
    let mut stream = TcpStream::connect(phone.address).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    let (route, bytes) = match body {
        None => ("GET /v1/status", String::new()),
        Some(value) => ("POST /v1/mcp/decision", value.to_string()),
    };
    write!(stream, "{route} HTTP/1.1\r\nHost: localhost\r\nAuthorization: Bearer {token}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{bytes}",bytes.len()).unwrap();
    let mut response = String::new();
    stream.read_to_string(&mut response).unwrap();
    let (headers, data) = response.split_once("\r\n\r\n").unwrap();
    let status = headers.split_whitespace().nth(1).unwrap().parse().unwrap();
    (
        status,
        if data.is_empty() {
            Value::Null
        } else {
            serde_json::from_str(data).unwrap()
        },
    )
}

#[test]
fn requires_opt_in_and_listener_authentication() {
    let phone = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
    assert!(phone.set_approvals(true).is_err());
    assert!(request(&phone, &phone.token, None)
        .1
        .get("mcp_requests")
        .is_none());
    let decision = Some(json!({"id":"unknown","allow":true}));
    assert_eq!(request(&phone, "wrong", decision.clone()).0, 401);
    assert_eq!(request(&phone, &phone.token, decision).0, 403);
}

#[test]
fn desktop_and_phone_answer_the_same_request() {
    // The IPC service owns a process-wide socket. Run in a child with a
    // temporary runtime so no installed Hub or real clients are involved.
    if std::env::var_os("OZTON_TEST_APPROVAL_CHILD").is_none() {
        let dir = tempfile::tempdir().unwrap();
        let result = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "companion::approvals::tests::desktop_and_phone_answer_the_same_request",
            ])
            .env("OZTON_RUNTIME_DIR", dir.path())
            .env("OZTON_TEST_APPROVAL_CHILD", "1")
            .status()
            .unwrap();
        assert!(result.success());
        return;
    }
    let mut hub = HubServer::start(&[]).unwrap().unwrap();
    let phone = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
    // Exercise the HTTP handlers through an isolated loopback test transport.
    phone.data.lock().unwrap().approvals = Some(Default::default());
    let mut previous = String::new();
    for (desktop, allow) in [(false, true), (true, false), (false, false)] {
        let client = thread::spawn(move || Connection::connect("Same client", allow, false));
        let start = Instant::now();
        while !hub.agents.iter().any(|a| a.pending()) {
            assert!(start.elapsed() < Duration::from_secs(4));
            hub.poll(|_| {});
            thread::sleep(Duration::from_millis(5));
        }
        phone.publish_approvals(&hub.agents);
        let status = request(&phone, &phone.token, None).1;
        let pending = &status["mcp_requests"][0];
        assert_eq!(pending["client"], "Same client");
        assert_eq!(pending["read_only"], allow);
        let id = pending["id"].as_str().unwrap();
        assert_ne!(id, previous);
        let post = |id: &str, allow: bool| {
            request(&phone, &phone.token, Some(json!({"id":id,"allow":allow}))).0
        };
        assert_eq!(post(&previous, !allow), 409);
        assert_eq!(request(&phone, &phone.token, Some(json!({"id":id}))).0, 400);
        if desktop {
            assert!(hub
                .agents
                .iter()
                .find(|a| a.pending())
                .unwrap()
                .decide(allow));
        } else {
            assert_eq!(post(id, allow), 204);
        }
        assert_eq!(post(id, !allow), 409);
        assert_eq!(
            request(&phone, &phone.token, None).1["mcp_requests"],
            json!([])
        );
        assert_eq!(matches!(client.join().unwrap(), Ok(Some(_))), allow);
        previous = id.to_owned();
    }
}
