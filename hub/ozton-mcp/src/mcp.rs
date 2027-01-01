//! Streamable HTTP sessions share the Ozton workspace backend.
use std::{
    fs::{self, File},
    io,
    net::TcpListener,
    path::PathBuf,
    sync::{Arc, OnceLock, RwLock},
    thread,
};

use axum::{
    extract::{Request as HttpRequest, State},
    http::StatusCode,
    response::Response,
    routing::any,
    Router,
};
use ozton_workspace::{
    commands::tools,
    instance::{runtime_dir, Desktop, DesktopSession, HubServer},
    Request, WorkspaceError,
};
use rmcp::{
    model::{
        CallToolRequestParams, CallToolResponse, CallToolResult, ContentBlock, Implementation,
        ListToolsResult, PaginatedRequestParams, ServerCapabilities, ServerConfig, Tool,
        ToolAnnotations,
    },
    service::RequestContext,
    transport::streamable_http_server::{
        session::local::LocalSessionManager, StreamableHttpServerConfig, StreamableHttpService,
    },
    ErrorData, RoleServer, ServerHandler,
};
use serde_json::json;
use sha2::{Digest, Sha256};
use subtle::ConstantTimeEq;
use tokio_util::sync::CancellationToken;
use tower::ServiceExt;

use crate::diagnostics;

#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
#[serde(default)]
pub struct Settings {
    pub host: std::net::IpAddr,
    pub port: u16,
    pub read_only: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            read_only: false,
            host: std::net::Ipv4Addr::LOCALHOST.into(),
            port: 8721,
        }
    }
}

struct Server {
    settings: Settings,
    id: String,
    desktop: Desktop,
    stop: CancellationToken,
    calls: Arc<tokio::sync::Mutex<Option<DesktopSession>>>,
}

impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(Implementation::new("ozton", env!("CARGO_PKG_VERSION")))
            .with_instructions("Start with recent_activity to diagnose what just happened in Hub without running code. Use output_history for older or filtered diagnostics and workspace_state for detailed Field context. Omit directory or log to use the approved Hub project or active recording. Use runs to locate saved logs, sim_job_results to filter existing trials, then events or telemetry_window with log or job_id and run_id. Times are session-relative seconds, session indices start at zero. Only when new tests are needed, use sim_routes, sim_job_submit with save_logs=all, and sim_job_status. Never actuate physical hardware.")
    }

    async fn list_tools(
        &self,
        _: Option<PaginatedRequestParams>,
        _: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, ErrorData> {
        Ok(ListToolsResult::with_all_items(definitions(self.settings)))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        _: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, ErrorData> {
        // A project mutation must finish even if the client cancels its request.
        let settings = self.settings;
        let id = self.id.clone();
        let desktop = self.desktop.clone();
        let stop = self.stop.clone();
        let mut guard = Arc::clone(&self.calls).lock_owned().await;
        let result = tokio::task::spawn_blocking(move || {
            if stop.is_cancelled() {
                return CallToolResult::error(vec![ContentBlock::text("MCP access revoked")]);
            }
            if guard.is_none() {
                match desktop.connect(format!("MCP {id}"), settings.read_only) {
                    Ok(session) => *guard = Some(session),
                    Err(error) => {
                        return CallToolResult::error(vec![ContentBlock::text(error.to_string())])
                    }
                }
            }
            let Some(session) = guard.as_mut() else {
                return CallToolResult::error(vec![ContentBlock::text("Hub disconnected")]);
            };
            invoke(request, settings, &id, session)
        })
        .await
        .map_err(|error| ErrorData::internal_error(error.to_string(), None))?;
        Ok(result.into())
    }
}

fn definitions(settings: Settings) -> Vec<Tool> {
    let diagnostics = Tool::new(
        "diagnostics_path",
        "Locate the diagnostics directory and this Hub's journal.",
        serde_json::Map::from_iter([
            ("type".into(), json!("object")),
            ("properties".into(), json!({})),
            ("additionalProperties".into(), json!(false)),
        ]),
    )
    .with_annotations(ToolAnnotations::new().read_only(true).destructive(false));
    tools()
        .filter(|(_, tool)| !settings.read_only || tool.read_only)
        .map(|(name, tool)| {
            Tool::new(name, tool.description, (tool.schema)()).with_annotations(
                ToolAnnotations::new()
                    .read_only(tool.read_only)
                    .destructive(false),
            )
        })
        .chain([diagnostics])
        .collect()
}

fn invoke(
    request: CallToolRequestParams,
    settings: Settings,
    client: &str,
    backend: &mut DesktopSession,
) -> CallToolResult {
    let name = ozton_workspace::commands::canonical_name(&request.name);
    let tool = tools().find_map(|(candidate, tool)| (candidate == name).then_some(tool));
    let label = if tool.is_some() || name == "diagnostics_path" {
        name
    } else {
        "unknown-tool"
    };
    match diagnostics::operation(
        &format!("client={client} {label}"),
        || -> Result<_, WorkspaceError> {
            if name == "diagnostics_path" {
                if request.arguments.as_ref().is_some_and(|a| !a.is_empty()) {
                    return Err("diagnostics_path takes no arguments".into());
                }
                return Ok(
                    json!({"schema_version":1,"command":"diagnostics-path","result":{
                        "directory":ozton_workspace::journal::directory(),"journal": diagnostics::path()
                    }}),
                );
            }
            let tool = tool.ok_or("Unknown tool")?;
            if settings.read_only && !tool.read_only {
                return Err("This MCP session is read-only".into());
            }
            let mut arguments = request.arguments.unwrap_or_default();
            for key in [
                "log",
                "directory",
                "manifest",
                "left_log",
                "right_log",
                "out_log",
                "output_log",
            ] {
                if let Some(serde_json::Value::String(path)) = arguments.get_mut(key) {
                    *path = std::path::absolute(&*path)?.to_string_lossy().into_owned();
                }
            }
            let sessions = match name {
                "calibrate_sessions" => arguments.get_mut("sessions"),
                "hub_field" => arguments
                    .get_mut("action")
                    .and_then(|action| action.get_mut("sessions")),
                _ => None,
            };
            if let Some(serde_json::Value::Array(paths)) = sessions {
                for value in paths {
                    if let serde_json::Value::String(path) = value {
                        *path = std::path::absolute(&*path)?.to_string_lossy().into_owned();
                    }
                }
            }
            let request = Request {
                name: name.to_owned(),
                arguments,
            };
            let result = backend.execute(request)?;
            if name == "sim_job_submit" {
                if let Some(id) = result["result"]["job_id"].as_str() {
                    diagnostics::event(
                        "INFO",
                        &format!("client={client} queued simulation job {id}"),
                    );
                }
            }
            Ok(result)
        },
    ) {
        Ok(result) => CallToolResult::structured(result),
        Err(error) => CallToolResult::error(vec![ContentBlock::text(error.to_string())]),
    }
}

pub struct Host {
    pub url: String,
    clients: Arc<Clients>,
}

impl Drop for Host {
    fn drop(&mut self) {
        self.clients.stop.cancel();
    }
}

#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Grant {
    digest: [u8; 32],
    read_only: bool,
}

impl Grant {
    fn id(&self) -> String {
        hex::encode(&self.digest[..6])
    }
}

struct Client {
    grant: Grant,
    stop: CancellationToken,
    service: OnceLock<Router>,
}

impl Client {
    fn new(grant: Grant, stop: &CancellationToken) -> Self {
        Self {
            grant,
            stop: stop.child_token(),
            service: OnceLock::new(),
        }
    }
}

struct Clients {
    file: PathBuf,
    entries: RwLock<Vec<Client>>,
    stop: CancellationToken,
    desktop: Desktop,
    settings: Settings,
}

impl Clients {
    fn load(
        file: PathBuf,
        stop: CancellationToken,
        desktop: Desktop,
        settings: Settings,
    ) -> io::Result<Self> {
        if !file.is_absolute() {
            return Err(io::Error::other(
                "MCP permissions require an absolute user settings path",
            ));
        }
        let grants: Vec<Grant> = match fs::read(&file) {
            Ok(data) => serde_json::from_slice(&data)?,
            Err(error) if error.kind() == io::ErrorKind::NotFound => Vec::new(),
            Err(error) => return Err(error),
        };
        let entries = grants
            .into_iter()
            .map(|grant| Client::new(grant, &stop))
            .collect();
        Ok(Self {
            file,
            entries: RwLock::new(entries),
            stop,
            desktop,
            settings,
        })
    }

    fn save(&self, grants: Vec<&Grant>) -> io::Result<()> {
        let dir = self
            .file
            .parent()
            .ok_or_else(|| io::Error::other("Missing MCP settings directory"))?;
        fs::create_dir_all(dir)?;
        let mut file = tempfile::NamedTempFile::new_in(dir)?;
        serde_json::to_writer(file.as_file_mut(), &grants)?;
        file.as_file().sync_all()?;
        file.persist(&self.file).map_err(|e| e.error)?;
        Ok(())
    }

    fn service(&self, header: &[u8]) -> Option<Router> {
        let key = header.strip_prefix(b"Bearer ")?;
        if key.len() != 64 || !key.iter().all(u8::is_ascii_hexdigit) || self.stop.is_cancelled() {
            return None;
        }
        let digest: [u8; 32] = Sha256::digest(key).into();
        let entries = self.entries.read().ok()?;
        let client = entries
            .iter()
            .find(|entry| bool::from(entry.grant.digest.ct_eq(&digest)))?;
        // Each key has a separate MCP session namespace. Knowing another session ID
        // cannot attach to its event stream or inherit its permission level.
        Some(
            client
                .service
                .get_or_init(|| {
                    let mut settings = self.settings;
                    settings.read_only |= client.grant.read_only;
                    let stop = client.stop.clone();
                    let desktop = self.desktop.clone();
                    let id = client.grant.id();
                    let config = StreamableHttpServerConfig::default()
                        .with_allowed_hosts(["localhost".to_owned(), settings.host.to_string()])
                        .enforce_origin_validation()
                        .with_cancellation_token(stop.clone());
                    let service = StreamableHttpService::new(
                        move || {
                            Ok(Server {
                                settings,
                                desktop: desktop.clone(),
                                id: id.clone(),
                                stop: stop.clone(),
                                calls: Arc::new(tokio::sync::Mutex::new(None)),
                            })
                        },
                        Arc::new(LocalSessionManager::default()),
                        config,
                    );
                    Router::new().route_service("/mcp", service)
                })
                .clone(),
        )
    }
}

async fn authorized(
    State(clients): State<Arc<Clients>>,
    mut request: HttpRequest,
) -> Result<Response, StatusCode> {
    if !clients.desktop.is_open() {
        return Err(StatusCode::SERVICE_UNAVAILABLE);
    }
    let header = request
        .headers_mut()
        .remove("authorization")
        .ok_or(StatusCode::UNAUTHORIZED)?;
    let service = clients
        .service(header.as_bytes())
        .ok_or(StatusCode::UNAUTHORIZED)?;
    match service.oneshot(request).await {
        Ok(response) => Ok(response),
        Err(never) => match never {},
    }
}

impl Host {
    pub fn start(settings: Settings, hub: &HubServer) -> io::Result<Self> {
        let dir = runtime_dir();
        fs::create_dir_all(&dir)?;
        let file = ozton_workspace::journal::settings_dir().join("mcp-clients.json");
        Self::start_in(settings, hub, file, dir)
    }

    fn start_in(
        settings: Settings,
        hub: &HubServer,
        file: PathBuf,
        dir: PathBuf,
    ) -> io::Result<Self> {
        let server = Listener::bind(settings, dir)?;
        let clients = Arc::new(Clients::load(
            file,
            server.stop.clone(),
            hub.desktop(),
            settings,
        )?);
        let host = Self {
            url: server.url()?,
            clients: clients.clone(),
        };
        thread::Builder::new()
            .name("ozton-mcp".into())
            .spawn(move || {
                if let Err(error) = server.run(clients) {
                    diagnostics::event("ERROR", &format!("MCP stopped: {error}"));
                }
            })?;
        Ok(host)
    }

    pub fn clients(&self) -> io::Result<Vec<(String, bool)>> {
        let entries = self
            .clients
            .entries
            .read()
            .map_err(|_| io::Error::other("MCP permissions unavailable"))?;
        Ok(entries
            .iter()
            .map(|client| {
                (
                    client.grant.id(),
                    client.grant.read_only || self.clients.settings.read_only,
                )
            })
            .collect())
    }

    /// Return the Authorization value once, exclusively to the clipboard action.
    pub fn pair(&self, read_only: bool) -> io::Result<(String, String)> {
        if !read_only && self.clients.settings.read_only {
            return Err(io::Error::other(
                "Read-only tools are active. Restart Hub after disabling read-only tools.",
            ));
        }
        let mut random = [0; 32];
        getrandom::fill(&mut random)
            .map_err(|_| io::Error::other("Unable to create a secure client key"))?;
        let key = hex::encode(random);
        let grant = Grant {
            digest: Sha256::digest(key.as_bytes()).into(),
            read_only,
        };
        let id = grant.id();
        let mut entries = self
            .clients
            .entries
            .write()
            .map_err(|_| io::Error::other("MCP permissions unavailable"))?;
        if entries.iter().any(|client| client.grant.id() == id) {
            return Err(io::Error::other("Duplicate MCP key ID. Try pairing again."));
        }
        self.clients.save(
            entries
                .iter()
                .map(|client| &client.grant)
                .chain([&grant])
                .collect(),
        )?;
        let scope = if grant.read_only {
            "read only"
        } else {
            "workspace and simulation"
        };
        entries.push(Client::new(grant, &self.clients.stop));
        diagnostics::event("INFO", &format!("Paired MCP client {id} ({scope})"));
        Ok((id, format!("Bearer {key}")))
    }

    pub fn revoke(&self, id: &str) -> io::Result<()> {
        let mut entries = self
            .clients
            .entries
            .write()
            .map_err(|_| io::Error::other("MCP permissions unavailable"))?;
        let index = entries
            .iter()
            .position(|client| client.grant.id() == id)
            .ok_or_else(|| io::Error::other("Unknown MCP key"))?;
        self.clients.save(
            entries
                .iter()
                .enumerate()
                .filter_map(|(i, client)| (i != index).then_some(&client.grant))
                .collect(),
        )?;
        entries.remove(index).stop.cancel();
        diagnostics::event("INFO", &format!("Revoked MCP client {id}"));
        Ok(())
    }
}

struct Listener {
    socket: TcpListener,
    stop: CancellationToken,
    _lock: File,
}

impl Listener {
    fn bind(settings: Settings, dir: PathBuf) -> io::Result<Self> {
        let lock = File::options()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(dir.join("mcp.lock"))?;
        match lock.try_lock() {
            Ok(()) => {}
            Err(fs::TryLockError::WouldBlock) => {
                return Err(io::Error::new(
                    io::ErrorKind::AddrInUse,
                    "An Ozton MCP server is already running",
                ))
            }
            Err(fs::TryLockError::Error(e)) => return Err(e),
        }
        if !settings.host.is_loopback() {
            return Err(io::Error::other("MCP requires a loopback address"));
        }
        let socket = TcpListener::bind((settings.host, settings.port))?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            stop: CancellationToken::new(),
            _lock: lock,
        })
    }
    fn url(&self) -> io::Result<String> {
        Ok(format!("http://{}/mcp", self.socket.local_addr()?))
    }

    fn run(self, clients: Arc<Clients>) -> io::Result<()> {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?;
        runtime.block_on(async move {
            let app = Router::new()
                .route("/mcp", any(authorized))
                .with_state(clients);
            let listener = tokio::net::TcpListener::from_std(self.socket)?;
            let _lock = self._lock;
            axum::serve(listener, app)
                .with_graceful_shutdown(self.stop.cancelled_owned())
                .await
        })
    }
}

#[cfg(test)]
mod tests {
    use std::{
        io::{Read, Write},
        net::TcpStream,
        time::Duration,
    };

    use serde_json::{json, Value};

    use super::*;

    #[test]
    fn tool_definitions_expose_shared_sim_tools_and_enforce_read_only() {
        let names = |settings| {
            definitions(settings)
                .into_iter()
                .map(|tool| tool.name.into_owned())
                .collect::<Vec<_>>()
        };

        let writable = names(Settings::default());
        for expected in [
            "sim_routes",
            "sim_job_submit",
            "sim_job_status",
            "sim_job_cancel",
            "sim_run",
            "sim_batch",
        ] {
            assert!(writable.iter().any(|name| name == expected));
        }

        let read_only = names(Settings {
            read_only: true,
            ..Settings::default()
        });
        for name in [
            "sim_job_status",
            "sim_job_results",
            "recent_activity",
            "output_history",
            "telemetry_window",
            "events",
        ] {
            assert!(
                read_only.iter().any(|candidate| candidate == name),
                "{name}"
            );
        }
        for write_only in [
            "calibrate_sessions",
            "sim_routes",
            "sim_job_submit",
            "sim_job_cancel",
            "sim_run",
            "sim_batch",
        ] {
            assert!(!read_only.iter().any(|name| name == write_only));
        }
    }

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
                    "mcp::tests::authorized_http_reconnects_are_scoped_and_revocable",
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
}
