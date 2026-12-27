//! Single-instance local IPC bridge between a running Ozton Hub GUI and MCP agents.
//! Uses a local filesystem socket (never a network port) plus an exclusive lock file.
use std::{
    fs::{self, File},
    io::{self, BufRead, BufReader, Read, Write},
    path::PathBuf,
    sync::{mpsc, Arc, RwLock},
    thread,
    time::Duration,
};

use ozton_analysis::log::Session;
use ozton_sim_core::local_socket::{UnixListener, UnixStream};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WorkspaceSummary {
    pub project_dir: Option<PathBuf>,
    pub project_name: Option<String>,
    pub active_page: String,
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

mod connection;
pub use connection::Connection;
mod access;
pub use access::Agent;

pub struct HubServer {
    pub agents: Vec<Agent>,
    pub actions: Vec<PendingAction>,
    events: mpsc::Receiver<Event>,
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
        let shared = Arc::clone(&snapshot);
        let (sender, events) = mpsc::channel();
        thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(stream) = stream else { break };
                let shared = Arc::clone(&shared);
                let sender = sender.clone();
                thread::spawn(move || {
                    let _ = access::handle(stream, &shared, sender);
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
        }))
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

mod actions;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snapshot_invalidation_covers_metadata_and_session_identity() {
        let original = HubSnapshot {
            active_session: Some(Arc::new(Session::default())),
            ..HubSnapshot::default()
        };
        let mut updated = original.clone();
        assert!(original.matches(&updated));
        updated.summary.project_name = Some("Renamed".into());
        assert!(!original.matches(&updated));
        updated.summary = original.summary.clone();
        updated.active_session = Some(Arc::new(Session::default()));
        assert!(!original.matches(&updated));
    }
}
