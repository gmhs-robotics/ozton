//! Single desktop instance, its HTTP MCP sessions and local socket connections.
use std::{
    fs::{self, File},
    io::{self, BufRead, BufReader, Read, Write},
    path::PathBuf,
    sync::{mpsc, Arc, RwLock},
    thread,
    time::Duration,
};

use ozton_analysis::log::Session;
use ozton_simulator::local_socket::{UnixListener, UnixStream};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WorkspaceSummary {
    pub project_dir: Option<PathBuf>,
    pub project_name: Option<String>,
    pub active_page: String,
    #[serde(default)]
    pub field: Value,
    pub open_log: Option<PathBuf>,
    pub session_index: usize,
    pub session_count: usize,
    pub cursor_s: f64,
    pub duration_s: f64,
    pub live_active: bool,
    pub live_connected: bool,
    pub live_capture: Option<PathBuf>,
    pub live_pose: Option<[f32; 3]>,
    pub live_rows: u64,
    pub live_bytes: u64,
}

#[derive(Clone, Default)]
pub struct HubSnapshot {
    pub summary: WorkspaceSummary,
    pub active_session: Option<Arc<Session>>,
}

impl HubSnapshot {
    // Session contents are immutable while shared. A replacement can have
    // identical duration and row count while containing different readings.
    fn matches(&self, other: &Self) -> bool {
        self.summary == other.summary
            && match (&self.active_session, &other.active_session) {
                (Some(a), Some(b)) => Arc::ptr_eq(a, b),
                (None, None) => true,
                _ => false,
            }
    }
}

pub use ozton_analysis::paths::runtime_dir;

pub fn socket_path() -> PathBuf {
    runtime_dir().join("hub.sock")
}

fn lock_path() -> PathBuf {
    runtime_dir().join("hub.lock")
}

mod connection {
    use super::*;
    use crate::WorkspaceError;

    pub struct Connection {
        reader: BufReader<UnixStream>,
    }

    impl Connection {
        fn new(stream: UnixStream) -> io::Result<Self> {
            stream.set_write_timeout(Some(Duration::from_secs(5)))?;
            Ok(Self {
                reader: BufReader::new(stream),
            })
        }

        pub fn connect(client: &str, read_only: bool) -> Result<Option<Self>, WorkspaceError> {
            let stream = match UnixStream::connect(socket_path()) {
                Ok(stream) => stream,
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
                    ) =>
                {
                    return Ok(None)
                }
                Err(e) => return Err(e.into()),
            };
            let mut connection = Self::new(stream)?;
            connection.request(json!({"op":"connect","client":client,"read_only":read_only}))?;
            Ok(Some(connection))
        }

        fn request(&mut self, message: Value) -> Result<Value, WorkspaceError> {
            let stream = self.reader.get_mut();
            // Simulations may take much longer than the approval handshake.
            stream.set_read_timeout(
                (message["op"] != "execute").then_some(Duration::from_secs(65)),
            )?;
            send(stream, &message)?;
            let mut line = String::new();
            if self.reader.read_line(&mut line)? == 0 {
                return Err(
                    io::Error::new(io::ErrorKind::UnexpectedEof, "Hub disconnected").into(),
                );
            }
            let mut response: Value = serde_json::from_str(&line)?;
            if response["ok"] != true {
                return Err(response["error"]
                    .as_str()
                    .unwrap_or("Hub request failed")
                    .into());
            }
            Ok(response["result"].take())
        }

        pub fn execute(&mut self, request: crate::Request) -> Result<Value, WorkspaceError> {
            self.request(json!({"op":"execute","request":request}))
        }
    }

    pub(super) fn forward(paths: &[PathBuf]) -> io::Result<()> {
        let deadline = std::time::Instant::now() + Duration::from_secs(3);
        loop {
            match UnixStream::connect(socket_path()) {
                Ok(stream) => {
                    Connection::new(stream)?
                        .request(json!({"op":"open","paths":paths}))
                        .map_err(io::Error::other)?;
                    return Ok(());
                }
                Err(e) if std::time::Instant::now() >= deadline => return Err(e),
                Err(_) => thread::sleep(Duration::from_millis(30)),
            }
        }
    }
}
pub use connection::Connection;
mod access;
pub use access::{Agent, Desktop, DesktopSession};

pub struct HubServer {
    pub agents: Vec<Agent>,
    pub actions: Vec<PendingAction>,
    events: mpsc::Receiver<Event>,
    desktop: Desktop,
    _lifetime: Arc<()>,
    snapshot: Arc<RwLock<HubSnapshot>>,
    _lock: File,
    socket: PathBuf,
}

impl HubServer {
    /// A second launch hands off its files even while the first window is opening.
    pub fn start(paths: &[PathBuf]) -> io::Result<Option<Self>> {
        fs::create_dir_all(runtime_dir())?;
        let lock = fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(lock_path())?;
        match lock.try_lock() {
            Ok(()) => {}
            Err(fs::TryLockError::WouldBlock) => {
                connection::forward(paths)?;
                return Ok(None);
            }
            Err(fs::TryLockError::Error(e)) => return Err(e),
        }
        let socket = socket_path();
        let _ = fs::remove_file(&socket);
        let listener = UnixListener::bind(&socket)?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            fs::set_permissions(&socket, fs::Permissions::from_mode(0o600))?;
        }
        let snapshot = Arc::new(RwLock::new(HubSnapshot::default()));
        let (sender, events) = mpsc::channel();
        let lifetime = Arc::new(());
        let desktop = Desktop {
            snapshot: Arc::downgrade(&snapshot),
            lifetime: Arc::downgrade(&lifetime),
            sender: sender.clone(),
        };
        let local = desktop.clone();
        thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(stream) = stream else { break };
                let desktop = local.clone();
                thread::spawn(move || {
                    if let Err(error) = access::handle(stream, desktop) {
                        eprintln!("Local IPC connection closed ({})", error.kind());
                    }
                });
            }
        });
        Ok(Some(Self {
            snapshot,
            _lock: lock,
            socket,
            agents: Vec::new(),
            actions: Vec::new(),
            events,
            desktop,
            _lifetime: lifetime,
        }))
    }

    pub fn desktop(&self) -> Desktop {
        self.desktop.clone()
    }

    pub fn poll(&mut self, mut open: impl FnMut(Vec<PathBuf>)) {
        self.agents.retain(Agent::connected);
        for event in self.events.try_iter() {
            match event {
                Event::Open(paths) => open(paths),
                Event::Action(action) => self.actions.push(action),
                Event::Agent(agent) => self.agents.push(agent),
            }
        }
    }

    pub fn update(&self, next: HubSnapshot) {
        if let Ok(mut guard) = self.snapshot.write() {
            if !guard.matches(&next) {
                *guard = next;
            }
        }
    }
}

impl Drop for HubServer {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.socket);
    }
}

mod actions {
    use super::*;
    use crate::{Request, WorkspaceError};

    pub enum Action {
        Project(PathBuf),
        Recording(PathBuf),
        Seek(f64),
        Field(crate::field::Action),
    }

    pub struct PendingAction {
        pub action: Action,
        pub reply: mpsc::Sender<bool>,
    }

    pub(super) fn submit(
        request: Request,
        sender: &mpsc::Sender<Event>,
    ) -> Result<Value, WorkspaceError> {
        let tool = crate::commands::tools()
            .find_map(|(name, tool)| (request.name == name).then_some(tool))
            .ok_or("Unknown desktop action")?;
        let args = (tool.decode)(request.arguments)?;
        let action = match request.name.as_str() {
            "hub_open_project" => {
                let path = PathBuf::from(
                    args["directory"]
                        .as_str()
                        .ok_or("Expected project directory")?,
                );
                if !path.is_dir() {
                    return Err("Project directory does not exist".into());
                }
                Action::Project(path)
            }
            "hub_open_recording" => {
                let path = PathBuf::from(args["log"].as_str().ok_or("Expected recording path")?);
                if !path.is_file() {
                    return Err("Recording does not exist".into());
                }
                Action::Recording(path)
            }
            "hub_field" => Action::Field(serde_json::from_value(args["action"].clone())?),
            "hub_seek_replay" => Action::Seek(args["time_s"].as_f64().ok_or("Expected seconds")?),
            _ => return Err("Unknown Hub action".into()),
        };
        let (reply, answer) = mpsc::channel();
        sender
            .send(Event::Action(PendingAction { action, reply }))
            .map_err(|_| "Hub closed")?;
        if !answer.recv().map_err(|_| "Hub closed")? {
            return Err("Hub could not accept this action in the current workspace".into());
        }
        Ok(json!({"schema_version":1,"command":request.name,"result":{"accepted":true}}))
    }
}
pub use actions::{Action, PendingAction};

enum Event {
    Action(PendingAction),
    Open(Vec<PathBuf>),
    Agent(Agent),
}

fn send(stream: &mut UnixStream, message: &Value) -> io::Result<()> {
    serde_json::to_writer(&mut *stream, message)?;
    stream.write_all(b"\n")
}
