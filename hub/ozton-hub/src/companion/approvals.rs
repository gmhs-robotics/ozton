//! A paired phone and the desktop answer the same connection request.
use axum::{
    extract::{Request, State},
    http::StatusCode,
};
use ozton_workspace::instance::Agent;
use serde::Deserialize;
use serde_json::{json, Value};

use super::{http, identity::Pairing, Listener};

#[derive(Default)]
pub(super) struct Requests(Vec<(String, Agent)>);

impl Requests {
    fn sync(&mut self, agents: &[Agent]) {
        self.0.retain(|(_, agent)| agent.pending());
        for agent in agents.iter().filter(|agent| agent.pending()) {
            if self.0.iter().any(|(_, a)| a.id == agent.id) {
                continue;
            }
            // Process-local numeric IDs can be reused after a restart. A new
            // listener or a renewed opt-in must also invalidate old buttons.
            let mut nonce = [0; 16];
            if getrandom::fill(&mut nonce).is_ok() {
                self.0.push((hex::encode(nonce), agent.clone()));
            }
        }
    }

    pub(super) fn status(&self) -> Value {
        self.0
            .iter()
            .filter(|(_, agent)| agent.pending())
            .map(|(id, agent)| json!({"id":id,"client":agent.name,"read_only":agent.read_only}))
            .collect::<Vec<_>>()
            .into()
    }
}

impl Listener {
    pub(crate) fn approvals_enabled(&self) -> bool {
        self.data.lock().is_ok_and(|data| data.approvals.is_some())
    }

    pub(crate) fn set_approvals(&self, enabled: bool) -> Result<(), crate::HubError> {
        if self.certificate_fingerprint.is_none() {
            return Err("Connect a private HTTPS listener first".into());
        }
        Pairing::update(&self.token, |p| p.mcp_approvals = enabled)?;
        let mut data = self.data.lock().expect("companion data lock poisoned");
        data.approvals = enabled.then(Requests::default);
        data.agents.clear();
        Ok(())
    }

    pub(crate) fn publish_approvals(&self, agents: &[Agent]) {
        // Skip a busy frame instead of blocking the UI during a status poll.
        if let Ok(mut data) = self.data.try_lock() {
            if let Some(requests) = &mut data.approvals {
                requests.sync(agents);
                data.agents.clear();
                data.agents.extend_from_slice(agents);
            }
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Decision {
    id: String,
    allow: bool,
}

pub(super) async fn decide(
    State(state): State<http::Connection>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    let body = http::body(request, "application/json", 256).await?;
    let decision: Decision = serde_json::from_slice(&body).map_err(|_| StatusCode::BAD_REQUEST)?;
    let data = state
        .data
        .lock()
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
    let requests = data.approvals.as_ref().ok_or(StatusCode::FORBIDDEN)?;
    let (_, agent) = requests
        .0
        .iter()
        .find(|(id, _)| id == &decision.id)
        .ok_or(StatusCode::CONFLICT)?;
    agent
        .decide(decision.allow)
        .then_some(StatusCode::NO_CONTENT)
        .ok_or(StatusCode::CONFLICT)
}

#[cfg(test)]
mod tests {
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
            let client = thread::spawn(move || Connection::connect("Same client", allow));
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
}
