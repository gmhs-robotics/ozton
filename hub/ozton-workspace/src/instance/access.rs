use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Mutex,
    },
    time::Instant,
};

use super::*;

const APPROVAL_WINDOW: Duration = Duration::from_secs(60);

#[derive(Clone)]
pub struct Agent {
    pub name: String,
    pub read_only: bool,
    pub id: usize,
    decision: Arc<Mutex<Option<mpsc::Sender<bool>>>>,
    deadline: Instant,
    working: Arc<AtomicBool>,
    connected: std::sync::Weak<()>,
}

impl Agent {
    pub fn pending(&self) -> bool {
        self.connected()
            && Instant::now() < self.deadline
            && self.decision.lock().is_ok_and(|reply| reply.is_some())
    }
    pub fn working(&self) -> bool {
        self.working.load(Ordering::Relaxed)
    }
    pub(super) fn connected(&self) -> bool {
        self.connected.upgrade().is_some()
    }
    /// All views of this request share a single reply. A late or duplicate
    /// decision must never apply to the next client, even with the same name.
    pub fn decide(&self, allow: bool) -> bool {
        let Ok(mut decision) = self.decision.lock() else {
            return false;
        };
        if !self.connected() || Instant::now() >= self.deadline {
            return false;
        }
        decision
            .take()
            .is_some_and(|reply| reply.send(allow).is_ok())
    }
}

static NEXT_ID: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(1);

/// A capability held only by the desktop's embedded listener. Dropping the
/// window invalidates sessions even if a transport thread is still shutting down.
#[derive(Clone)]
pub struct Desktop {
    pub(super) snapshot: std::sync::Weak<RwLock<HubSnapshot>>,
    pub(super) lifetime: std::sync::Weak<()>,
    pub(super) sender: mpsc::Sender<Event>,
}

pub struct DesktopSession {
    desktop: Desktop,
    read_only: bool,
    working: Arc<AtomicBool>,
    _connection: Arc<()>,
}

impl Desktop {
    pub fn is_open(&self) -> bool {
        self.lifetime.upgrade().is_some()
    }
    pub fn connect(
        &self,
        name: String,
        read_only: bool,
    ) -> Result<DesktopSession, crate::WorkspaceError> {
        let connection = Arc::new(());
        let working = Arc::new(AtomicBool::new(false));
        self.sender
            .send(Event::Agent(Agent {
                name,
                read_only,
                id: NEXT_ID.fetch_add(1, Ordering::Relaxed),
                decision: Arc::new(Mutex::new(None)),
                deadline: Instant::now(),
                working: working.clone(),
                connected: Arc::downgrade(&connection),
            }))
            .map_err(|_| "Ozton Hub closed")?;
        Ok(DesktopSession {
            desktop: self.clone(),
            read_only,
            working,
            _connection: connection,
        })
    }
}

impl DesktopSession {
    pub fn execute(&mut self, request: crate::Request) -> Result<Value, crate::WorkspaceError> {
        if !self.desktop.is_open() {
            return Err("Ozton Hub closed".into());
        }
        let shared = self.desktop.snapshot.upgrade().ok_or("Ozton Hub closed")?;
        dispatch(
            request,
            &shared,
            self.read_only,
            &self.desktop.sender,
            &self.working,
        )
    }
}

fn dispatch(
    request: crate::Request,
    shared: &RwLock<HubSnapshot>,
    read_only: bool,
    sender: &mpsc::Sender<Event>,
    working: &AtomicBool,
) -> Result<Value, crate::WorkspaceError> {
    let snapshot = shared.read().map_err(|_| "Hub unavailable")?.clone();
    working.store(true, Ordering::Relaxed);
    let result = if request.name.starts_with("hub_") && !read_only {
        actions::submit(request, sender)
    } else {
        crate::execute(request, &snapshot, read_only)
    };
    working.store(false, Ordering::Relaxed);
    result
}

// A raw IPC stream never inherits the remembered HTTP grants. Its client name
// is only a display hint and must be approved for that specific stream.
pub(super) fn handle(mut stream: UnixStream, desktop: Desktop) -> io::Result<()> {
    let sender = &desktop.sender;
    stream.set_read_timeout(Some(Duration::from_secs(5)))?;
    stream.set_write_timeout(Some(Duration::from_secs(5)))?;
    let mut reader = BufReader::new(stream.try_clone()?);
    let mut line = String::new();
    let mut first = (&mut reader).take(65536);
    first.read_line(&mut line)?;
    let hello: Value = serde_json::from_str(&line)?;
    if hello["op"] == "open" {
        let paths: Vec<PathBuf> = serde_json::from_value(hello["paths"].clone())?;
        if paths.iter().all(|p| p.is_absolute() && p.is_file())
            && sender.send(Event::Open(paths)).is_ok()
        {
            return send(&mut stream, &json!({"ok":true}));
        }
        return send(
            &mut stream,
            &json!({"error":"Expected existing recording files"}),
        );
    }
    if hello["op"] != "connect" {
        return send(&mut stream, &json!({"error":"Approval required"}));
    }
    let name = hello["client"]
        .as_str()
        .unwrap_or("Unknown client")
        .chars()
        .filter(|c| c.is_ascii_graphic() || *c == ' ')
        .take(70)
        .collect();
    let (reply, answer) = mpsc::channel();
    let lifetime = Arc::new(());
    let working = Arc::new(AtomicBool::new(false));
    let read_only = hello["read_only"].as_bool().unwrap_or(true);
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let deadline = Instant::now() + APPROVAL_WINDOW;
    let agent = Agent {
        name,
        id,
        read_only,
        decision: Arc::new(Mutex::new(Some(reply))),
        deadline,
        working: working.clone(),
        connected: Arc::downgrade(&lifetime),
    };
    if sender.send(Event::Agent(agent)).is_err() {
        return Ok(());
    }
    if answer.recv_timeout(deadline.saturating_duration_since(Instant::now())) != Ok(true) {
        return send(
            &mut stream,
            &json!({"error":"Hub access denied or approval expired"}),
        );
    }
    send(&mut stream, &json!({"ok":true}))?;
    let mut session = DesktopSession {
        desktop,
        read_only,
        working,
        _connection: lifetime,
    };
    stream.set_read_timeout(None)?;
    loop {
        line.clear();
        if (&mut reader).take(16 * 1024 * 1024).read_line(&mut line)? == 0 {
            break;
        }
        let mut message: Value = serde_json::from_str(&line)?;
        if message["op"] != "execute" {
            break;
        }
        let request: crate::Request = serde_json::from_value(message["request"].take())?;
        let result = session.execute(request);
        let response = match result {
            Ok(result) => json!({"ok":true, "result":result}),
            Err(error) => json!({"error":error.to_string()}),
        };
        send(&mut stream, &response)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_decision_wins_and_expired_requests_fail_closed() {
        let (sender, receiver) = mpsc::channel();
        let lifetime = Arc::new(());
        let mut desktop = Agent {
            id: 1,
            name: "Example".into(),
            read_only: true,
            decision: Arc::new(Mutex::new(Some(sender))),
            deadline: Instant::now(),
            working: Arc::new(AtomicBool::new(false)),
            connected: Arc::downgrade(&lifetime),
        };
        assert!(!desktop.pending());
        assert!(!desktop.decide(true));
        assert!(receiver.try_recv().is_err());
        desktop.deadline = Instant::now() + APPROVAL_WINDOW;
        let phone = desktop.clone();
        let answer = thread::spawn(move || phone.decide(true));
        let denied = desktop.decide(false);
        let allowed = answer.join().unwrap();
        assert_ne!(denied, allowed);
        assert_eq!(receiver.recv().unwrap(), allowed);
        assert!(!desktop.pending());
        assert!(!desktop.decide(true));
    }
}
