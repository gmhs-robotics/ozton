use std::{
    io::{Read, Write},
    net::TcpStream,
    time::Duration,
};

use serde_json::{json, Value};

use super::*;

fn post(host: &Host, auth: &str, session: &str, body: Value) -> (u16, String, String) {
    let address = host
        .url
        .trim_start_matches("http://")
        .trim_end_matches("/mcp");
    let mut socket = TcpStream::connect(address).unwrap();
    socket
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    let session = if session.is_empty() {
        String::new()
    } else {
        format!("Mcp-Session-Id: {session}\r\n")
    };
    let body = body.to_string();
    write!(socket,"POST /mcp HTTP/1.1\r\nHost: {address}\r\nAuthorization: {auth}\r\n{session}MCP-Protocol-Version: 2025-06-18\r\nContent-Type: application/json\r\nAccept: application/json, text/event-stream\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",body.len()).unwrap();
    let mut response = String::new();
    socket.read_to_string(&mut response).unwrap();
    let (headers, body) = response.split_once("\r\n\r\n").unwrap();
    let code = headers.split_whitespace().nth(1).unwrap().parse().unwrap();
    let session = headers
        .lines()
        .find_map(|line| {
            let (key, value) = line.split_once(':')?;
            key.eq_ignore_ascii_case("mcp-session-id")
                .then(|| value.trim().to_owned())
        })
        .unwrap_or_default();
    assert!(!response.contains(auth));
    (code, session, body.to_owned())
}

fn connect(host: &Host, auth: &str) -> String {
    let (code, session, _) = post(
        host,
        auth,
        "",
        json!({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","clientInfo":{"name":"Same name","version":"1"},"capabilities":{}}}),
    );
    assert_eq!(code, 200);
    assert!(!session.is_empty());
    assert_eq!(
        post(
            host,
            auth,
            &session,
            json!({"jsonrpc":"2.0","method":"notifications/initialized"})
        )
        .0,
        202
    );
    session
}

fn call(name: &str) -> Value {
    json!({"jsonrpc":"2.0","method":"tools/call","id":2,"params":{"name":name,"arguments":{}}})
}

#[test]
fn authorized_http_reconnects_are_scoped_and_revocable() {
    // Keep the singleton socket, journal and grants separate from any actual desktop.
    if std::env::var_os("OZTON_MCP_TEST_CHILD").is_none() {
        let dir = tempfile::tempdir().unwrap();
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "mcp::http::tests::authorized_http_reconnects_are_scoped_and_revocable",
            ])
            .env("OZTON_RUNTIME_DIR", dir.path())
            .env("XDG_CONFIG_HOME", dir.path())
            .env("OZTON_MCP_TEST_CHILD", "1")
            .status()
            .unwrap();
        assert!(status.success());
        return;
    }
    static EVENTS: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());
    diagnostics::attach(None, |_, message| {
        EVENTS.lock().unwrap().push(message.to_owned());
    });
    let mut hub = HubServer::start(&[]).unwrap().unwrap();
    let mut snapshot = ozton_workspace::instance::HubSnapshot::default();
    snapshot.summary.project_name = Some("Reconnection fixture".into());
    hub.update(snapshot);
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("grants.json");
    let start = |read_only| {
        let lock = tempfile::tempdir_in(dir.path()).unwrap();
        Host::start_in(
            Settings {
                port: 0,
                read_only,
                ..Settings::default()
            },
            &hub,
            file.clone(),
            lock.keep(),
        )
        .unwrap()
    };
    let host = start(false);
    let (id, key) = host.pair(false).unwrap();
    let (_, viewer) = host.pair(true).unwrap();
    assert!(!fs::read_to_string(&file).unwrap().contains(&key[7..]));
    assert_eq!(
        post(&host, "Bearer incorrect", "", call("workspace_state")).0,
        401
    );
    let first = connect(&host, &key);
    let second = connect(&host, &key);
    assert_ne!(first, second);
    for session in [&first, &second] {
        let (code, _, body) = post(&host, &key, session, call("workspace_state"));
        assert_eq!(code, 200);
        assert!(body.contains("Reconnection fixture"));
        assert!(body.contains("structuredContent"));
    }
    assert_ne!(
        post(&host, &viewer, &second, call("workspace_state")).0,
        200
    );
    let viewer_session = connect(&host, &viewer);
    assert!(
        post(&host, &viewer, &viewer_session, call("sim_job_cancel"))
            .2
            .contains("read-only")
    );
    drop(host);
    let restored = start(true);
    assert!(restored.pair(false).is_err());
    let session = connect(&restored, &key);
    assert!(post(&restored, &key, &session, call("sim_job_cancel"))
        .2
        .contains("read-only"));
    assert!(post(&restored, &key, &session, call("workspace_state"))
        .2
        .contains("Reconnection fixture"));
    restored.revoke(&id).unwrap();
    assert_eq!(
        post(&restored, &key, &session, call("workspace_state")).0,
        401
    );
    drop(restored);
    let restored = start(false);
    assert_eq!(post(&restored, &key, "", call("workspace_state")).0, 401);
    let viewer_session = connect(&restored, &viewer);
    assert!(
        post(&restored, &viewer, &viewer_session, call("workspace_state"))
            .2
            .contains("Reconnection fixture")
    );
    hub.poll(|_| {});
    assert!(!hub.agents.is_empty());
    assert!(hub.agents.iter().all(|agent| !agent.pending()));
    let events = EVENTS.lock().unwrap().join("\n");
    assert!(events.contains(&format!("client={id} workspace_state completed")));
    assert!(events.contains(&format!("Revoked MCP client {id}")));
    assert!(!events.contains(&key[7..]));
    assert!(!events.contains(&viewer[7..]));
    drop(hub);
    assert_eq!(
        post(&restored, &viewer, &viewer_session, call("workspace_state")).0,
        503
    );
}
