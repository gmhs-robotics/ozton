//! Black-box Streamable HTTP client for installed-package and integration checks.
use std::{
    io::{self, BufRead, BufReader},
    process::{Child, Command, Stdio},
};

use serde_json::Value;

pub struct TestHost {
    child: Child,
    pub url: String,
    token: String,
    _runtime: tempfile::TempDir,
}

impl TestHost {
    pub fn start(command: &mut Command) -> io::Result<Self> {
        let runtime = tempfile::tempdir()?;
        if !command
            .get_envs()
            .any(|(key, _)| key == "OZTON_RUNTIME_DIR")
        {
            command.env("OZTON_RUNTIME_DIR", runtime.path());
        }
        let mut bytes = [0; 16];
        getrandom::fill(&mut bytes).map_err(|e| io::Error::other(e.to_string()))?;
        let token = format!("{:032x}", u128::from_le_bytes(bytes));
        if !command.get_args().any(|arg| arg == "--mcp-port") {
            command.args(["--mcp-port", "0"]);
        }
        let child = command
            .env("OZTON_MCP_TOKEN", &token)
            .stdout(Stdio::piped())
            .spawn()?;
        let mut host = Self {
            child,
            url: String::new(),
            token,
            _runtime: runtime,
        };
        let output = host
            .child
            .stdout
            .take()
            .ok_or(io::Error::other("Missing startup output"))?;
        for line in BufReader::new(output).lines() {
            if let Some(url) = line?.strip_prefix("MCP listening at ") {
                host.url = url.to_owned();
                return Ok(host);
            }
        }
        Err(io::Error::other("MCP server failed to start"))
    }

    pub fn connect(&self) -> io::Result<Client> {
        let mut client = Client {
            url: self.url.clone(),
            authorization: format!("Bearer {}", self.token),
            session: None,
            next_id: 1,
        };
        let info = client.request(
            "initialize",
            serde_json::json!({"protocolVersion":"2025-06-18","capabilities":{},
            "clientInfo":{"name":"ozton-test","version":"1"}}),
        )?;
        if info["serverInfo"]["name"] != "ozton"
            || info["protocolVersion"] != "2025-06-18"
            || client.session.is_none()
        {
            return Err(io::Error::other("Invalid MCP handshake"));
        }
        client.post(serde_json::json!({"jsonrpc":"2.0","method":"notifications/initialized"}))?;
        Ok(client)
    }
}

impl Drop for TestHost {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

pub struct Client {
    url: String,
    authorization: String,
    session: Option<String>,
    next_id: u64,
}

impl Client {
    fn post(&mut self, message: Value) -> io::Result<Value> {
        let mut request = ureq::post(&self.url)
            .header("Content-Type", "application/json")
            .header("Accept", "application/json, text/event-stream")
            .header("Authorization", &self.authorization);
        if let Some(session) = &self.session {
            request = request
                .header("Mcp-Session-Id", session)
                .header("MCP-Protocol-Version", "2025-06-18");
        }
        let mut response = request
            .send(message.to_string())
            .map_err(io::Error::other)?;
        if let Some(id) = response.headers().get("mcp-session-id") {
            self.session = Some(id.to_str().map_err(io::Error::other)?.to_owned());
        }
        if response.status() == 202 {
            return Ok(Value::Null);
        }
        let body = response
            .body_mut()
            .read_to_string()
            .map_err(io::Error::other)?;
        let data = body
            .lines()
            .filter_map(|line| line.strip_prefix("data:"))
            .find(|s| !s.trim().is_empty())
            .unwrap_or(&body);
        Ok(serde_json::from_str(data)?)
    }

    pub fn request(&mut self, method: &str, params: Value) -> io::Result<Value> {
        let id = self.next_id;
        self.next_id += 1;
        let mut response = self
            .post(serde_json::json!({"jsonrpc":"2.0","id":id,"method":method,"params":params}))?;
        if response["id"] != id || response.get("result").is_none() {
            return Err(io::Error::other(response.to_string()));
        }
        Ok(response["result"].take())
    }
    pub fn call(&mut self, name: &str, arguments: Value) -> io::Result<Value> {
        let response = self.request(
            "tools/call",
            serde_json::json!({"name":name,"arguments":arguments}),
        )?;
        if response["isError"] != false {
            return Err(io::Error::other(format!("{name} failed: {response}")));
        }
        Ok(serde_json::from_str(
            response["content"][0]["text"]
                .as_str()
                .ok_or(io::Error::other("Missing MCP result"))?,
        )?)
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        if let Some(id) = self.session.take() {
            let _ = ureq::delete(&self.url)
                .header("Mcp-Session-Id", id)
                .header("MCP-Protocol-Version", "2025-06-18")
                .header("Authorization", &self.authorization)
                .call();
        }
    }
}
