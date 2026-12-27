use std::sync::atomic::{AtomicBool, Ordering};

use super::*;

pub struct Agent {
    pub name: String,
    pub read_only: bool,
    pub id: usize,
    decision: Option<mpsc::Sender<bool>>,
    working: Arc<AtomicBool>,
    connected: std::sync::Weak<()>,
}

impl Agent {
    pub fn pending(&self) -> bool {
        self.decision.is_some()
    }
    pub fn working(&self) -> bool {
        self.working.load(Ordering::Relaxed)
    }
    pub(super) fn connected(&self) -> bool {
        self.connected.upgrade().is_some()
    }
    pub fn decide(&mut self, allow: bool) {
        if let Some(reply) = self.decision.take() {
            let _ = reply.send(allow);
        }
    }
}

// An approval lives on this stream only. Client names are display hints,
// never credentials. A new connection always needs a new decision.
pub(super) fn handle(
    mut stream: UnixStream,
    shared: &Arc<RwLock<HubSnapshot>>,
    sender: mpsc::Sender<Event>,
) -> io::Result<()> {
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
    let standalone = hello["standalone"].as_bool().unwrap_or(false);
    let read_only = hello["read_only"].as_bool().unwrap_or(true);
    static NEXT_ID: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(1);
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let agent = Agent {
        name,
        id,
        read_only,
        decision: Some(reply),
        working: working.clone(),
        connected: Arc::downgrade(&lifetime),
    };
    if sender.send(Event::Agent(agent)).is_err() {
        return Ok(());
    }
    if answer.recv_timeout(Duration::from_secs(60)) != Ok(true) {
        return send(
            &mut stream,
            &json!({"error":"Hub access denied or approval expired"}),
        );
    }
    send(&mut stream, &json!({"ok":true}))?;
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
        let snapshot = shared
            .read()
            .map_err(|_| io::Error::other("Hub unavailable"))?
            .clone();
        working.store(true, Ordering::Relaxed);
        let result = if request.name.starts_with("hub_") && !read_only && !standalone {
            actions::submit(request, &sender)
        } else {
            crate::execute(request, (!standalone).then_some(&snapshot), read_only)
        };
        let response = match result {
            Ok(result) => json!({"ok":true, "result":result}),
            Err(error) => json!({"error":error.to_string()}),
        };
        working.store(false, Ordering::Relaxed);
        send(&mut stream, &response)?;
    }
    Ok(())
}
