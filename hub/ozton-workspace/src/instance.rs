//! Single-instance local IPC bridge between a running Ozton Hub GUI and MCP/CLI agents.
//! Uses a local filesystem socket (never a network port) plus an exclusive lock file.
use std::{
    fs::{self, File},
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    sync::{Arc, RwLock},
    thread,
    time::Duration,
};

use fs2::FileExt;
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

pub fn runtime_dir() -> PathBuf {
    if let Some(path) = std::env::var_os("OZTON_RUNTIME_DIR").filter(|path| !path.is_empty()) {
        return path.into();
    }
    #[cfg(windows)]
    let runtime = std::env::var_os("LOCALAPPDATA").map(PathBuf::from);
    #[cfg(unix)]
    let runtime = std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from))
        .or_else(|| std::env::var_os("HOME").map(|p| PathBuf::from(p).join(".config")));
    runtime.unwrap_or_else(std::env::temp_dir).join("ozton-hub")
}

pub fn socket_path() -> PathBuf {
    runtime_dir().join("hub.sock")
}

fn lock_path() -> PathBuf {
    runtime_dir().join("hub.lock")
}

pub struct HubServer {
    snapshot: Arc<RwLock<HubSnapshot>>,
    _lock: File,
    socket: PathBuf,
}

impl HubServer {
    /// Claim single-instance ownership and start the local IPC listener.
    /// Returns `None` if another Hub instance already owns the lock.
    pub fn start() -> Option<Self> {
        let dir = runtime_dir();
        fs::create_dir_all(&dir).ok()?;
        let lock = fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(lock_path())
            .ok()?;
        if lock.try_lock_exclusive().is_err() {
            return None;
        }
        let socket = socket_path();
        let _ = fs::remove_file(&socket);
        let listener = UnixListener::bind(&socket).ok()?;
        let snapshot = Arc::new(RwLock::new(HubSnapshot::default()));
        let shared = Arc::clone(&snapshot);
        thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(stream) = stream else { break };
                let shared = Arc::clone(&shared);
                thread::spawn(move || handle_client(stream, &shared));
            }
        });
        Some(Self {
            snapshot,
            _lock: lock,
            socket,
        })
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

fn handle_client(mut stream: UnixStream, shared: &Arc<RwLock<HubSnapshot>>) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));
    let Ok(reader_stream) = stream.try_clone() else {
        return;
    };
    let mut reader = BufReader::new(reader_stream);
    let mut line = String::new();
    if reader
        .read_line(&mut line)
        .ok()
        .filter(|&n| n > 0)
        .is_none()
    {
        return;
    }
    let response = match serde_json::from_str::<Value>(&line) {
        Ok(request) => handle_request(&request, shared),
        Err(error) => json!({"ok": false, "error": format!("Invalid IPC request: {error}")}),
    };
    let _ = serde_json::to_writer(&mut stream, &response);
    let _ = writeln!(stream);
    let _ = stream.flush();
}

fn handle_request(request: &Value, shared: &Arc<RwLock<HubSnapshot>>) -> Value {
    let Ok(guard) = shared.read() else {
        return json!({"ok": false, "error": "Hub state lock poisoned"});
    };
    match request["op"].as_str() {
        Some("state") => {
            let mut state = serde_json::to_value(&guard.summary).unwrap_or(Value::Null);
            if let Some(obj) = state.as_object_mut() {
                obj.insert("running".into(), json!(true));
                obj.insert(
                    "in_memory_session".into(),
                    json!(guard.active_session.is_some()),
                );
            }
            json!({"ok": true, "result": state})
        }
        Some("session_command") => {
            let Some(args) = request["args"].as_array().and_then(|arr| {
                arr.iter()
                    .map(|v| v.as_str().map(str::to_owned))
                    .collect::<Option<Vec<String>>>()
            }) else {
                return json!({"ok": false, "error": "Missing command args"});
            };
            let Some(session) = guard.active_session.as_ref().map(Arc::clone) else {
                return json!({"ok": false, "error": "No recording or live telemetry session is currently open in Ozton Hub"});
            };
            let path = guard
                .summary
                .open_log
                .as_ref()
                .or(guard.summary.live_capture.as_ref())
                .map(|p| p.display().to_string())
                .unwrap_or_else(|| "<live>".into());
            let session_index = guard.summary.session_index;
            drop(guard);
            match crate::session::dispatch_on_session(&args, &session, &path, session_index) {
                Ok(value) => json!({"ok": true, "result": value}),
                Err(error) => json!({"ok": false, "error": error}),
            }
        }
        _ => json!({"ok": false, "error": "Unknown IPC operation"}),
    }
}

fn send_ipc(request: &Value) -> Option<Value> {
    let mut stream = UnixStream::connect(socket_path()).ok()?;
    let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(2)));
    serde_json::to_writer(&mut stream, request).ok()?;
    writeln!(stream).ok()?;
    stream.flush().ok()?;
    let mut line = String::new();
    BufReader::new(stream).read_line(&mut line).ok()?;
    serde_json::from_str(&line).ok()
}

/// Query the single running Ozton Hub instance for its current workspace state.
pub fn query_state() -> Option<Value> {
    let response = send_ipc(&json!({"op": "state"}))?;
    response["ok"].as_bool().filter(|&ok| ok)?;
    Some(response["result"].clone())
}

/// Execute a session-scoped analysis command directly against the running Hub's in-memory session.
/// Returns `None` if no Hub instance is running.
pub fn query_session_command(args: &[String]) -> Option<Result<Value, String>> {
    let response = send_ipc(&json!({"op": "session_command", "args": args}))?;
    if response["ok"].as_bool() == Some(true) {
        Some(Ok(response["result"].clone()))
    } else {
        Some(Err(response["error"]
            .as_str()
            .unwrap_or("Hub IPC error")
            .to_owned()))
    }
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
