use std::process::Command;

use serde_json::Value;
#[path = "../../../../tools/xtask/src/mcp.rs"]
pub mod http;

pub struct Mcp {
    client: http::Client,
    _host: http::TestHost,
}

impl Mcp {
    pub fn connect() -> Self {
        let mut command = Command::new(env!("CARGO_BIN_EXE_ozton"));
        command.args([
            "--mcp",
            "--mcp-standalone",
            "true",
            "--mcp-read-only",
            "false",
        ]);
        Self::launch(&mut command)
    }
    pub fn launch(command: &mut Command) -> Self {
        let host = http::TestHost::start(command).unwrap();
        Self {
            client: host.connect().unwrap(),
            _host: host,
        }
    }
    pub fn request(&mut self, method: &str, params: Value) -> Value {
        self.client.request(method, params).unwrap()
    }
    pub fn call(&mut self, name: &str, arguments: Value) -> Value {
        self.client.call(name, arguments).unwrap()
    }
    pub fn close(self) {
        drop(self);
    }
}
