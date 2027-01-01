use std::{
    fs::{self, File},
    io,
    net::TcpListener,
    path::PathBuf,
    sync::{Arc, OnceLock, RwLock},
    thread,
};

use axum::{
    extract::{Request, State},
    http::StatusCode,
    response::Response,
    routing::any,
    Router,
};
use ozton_workspace::instance::{runtime_dir, Desktop, HubServer};
use rmcp::transport::streamable_http_server::{
    session::local::LocalSessionManager, StreamableHttpServerConfig, StreamableHttpService,
};
use sha2::{Digest, Sha256};
use subtle::ConstantTimeEq;
use tokio_util::sync::CancellationToken;
use tower::ServiceExt;

use super::{Server, Settings};
use crate::diagnostics;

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
    mut request: Request,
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
mod tests;
