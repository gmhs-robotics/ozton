use std::{
    fs::{self, File},
    io::{self, Write},
    net::TcpListener,
    sync::Arc,
    thread,
};

use axum::{
    extract::Request,
    http::StatusCode,
    middleware::{self, Next},
    response::Response,
    Router,
};
use ozton_workspace::instance::runtime_dir;
use rmcp::transport::streamable_http_server::{
    session::local::LocalSessionManager, StreamableHttpServerConfig, StreamableHttpService,
};
use subtle::ConstantTimeEq;
use tokio_util::sync::CancellationToken;

use super::{Backend, Server, Settings};

pub struct Host {
    pub url: String,
    stop: CancellationToken,
}

impl Drop for Host {
    fn drop(&mut self) {
        self.stop.cancel();
    }
}

impl Host {
    pub fn start(settings: Settings) -> io::Result<Self> {
        let server = Listener::bind(settings)?;
        let host = Self {
            url: server.url()?,
            stop: server.stop.clone(),
        };
        thread::Builder::new()
            .name("ozton-mcp".into())
            .spawn(move || {
                if let Err(error) = server.run(None) {
                    eprintln!("MCP server stopped: {error}");
                }
            })?;
        Ok(host)
    }
}

pub fn serve(settings: Settings) -> io::Result<()> {
    let server = Listener::bind(settings)?;
    let token = headless_token()?;
    writeln!(io::stdout().lock(), "MCP listening at {}", server.url()?)?;
    server.run(Some(token))
}

// Headless hosts have no person at a window to review incoming sessions.
fn headless_token() -> io::Result<String> {
    if let Ok(token) = std::env::var("OZTON_MCP_TOKEN") {
        if token.len() < 32 || !token.bytes().all(|b| b.is_ascii_graphic()) {
            return Err(io::Error::other(
                "OZTON_MCP_TOKEN must contain at least 32 printable characters without spaces",
            ));
        }
        return Ok(token);
    }
    let path = runtime_dir().join("mcp.token");
    let mut bytes = [0; 16];
    getrandom::fill(&mut bytes).map_err(|error| io::Error::other(error.to_string()))?;
    let token = format!("{:032x}", u128::from_le_bytes(bytes));
    let mut options = File::options();
    options.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    if path.exists() {
        fs::remove_file(&path)?;
    }
    options.open(&path)?.write_all(token.as_bytes())?;
    eprintln!("Bearer token file: {}", path.display());
    Ok(token)
}

struct Listener {
    socket: TcpListener,
    settings: Settings,
    stop: CancellationToken,
    _lock: File,
}

impl Listener {
    fn bind(settings: Settings) -> io::Result<Self> {
        let dir = runtime_dir();
        fs::create_dir_all(&dir)?;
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
            settings,
            stop: CancellationToken::new(),
            _lock: lock,
        })
    }
    fn url(&self) -> io::Result<String> {
        Ok(format!("http://{}/mcp", self.socket.local_addr()?))
    }

    fn run(self, token: Option<String>) -> io::Result<()> {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?;
        runtime.block_on(async move {
            let settings = self.settings;
            let embedded = token.is_none();
            let config = StreamableHttpServerConfig::default()
                .with_allowed_hosts(["localhost".to_owned(), settings.host.to_string()])
                .enforce_origin_validation()
                .with_cancellation_token(self.stop.clone());
            let service = StreamableHttpService::new(
                move || {
                    Ok(Server {
                        settings,
                        calls: Arc::new(tokio::sync::Mutex::new(Backend::new(embedded))),
                    })
                },
                Arc::new(LocalSessionManager::default()),
                config,
            );
            let mut app = Router::new().route_service("/mcp", service);
            if let Some(token) = token {
                let expected = Arc::new(format!("Bearer {token}"));
                app = app.layer(middleware::from_fn(move |request: Request, next: Next| {
                    let expected = expected.clone();
                    async move {
                        let supplied = request
                            .headers()
                            .get("authorization")
                            .map(|value| value.as_bytes())
                            .unwrap_or_default();
                        if !bool::from(expected.as_bytes().ct_eq(supplied)) {
                            return Err::<Response, _>(StatusCode::UNAUTHORIZED);
                        }
                        Ok(next.run(request).await)
                    }
                }));
            }
            let listener = tokio::net::TcpListener::from_std(self.socket)?;
            let _lock = self._lock;
            axum::serve(listener, app)
                .with_graceful_shutdown(self.stop.cancelled_owned())
                .await
        })
    }
}
