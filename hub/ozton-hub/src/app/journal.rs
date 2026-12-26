//! Persistent Hub diagnostics and a bounded live console.
pub(crate) mod line;

use std::{
    collections::VecDeque,
    io,
    path::Path,
    sync::{Mutex, OnceLock},
};

use ozton_analysis::journal::{Event, Journal};

static JOURNAL: OnceLock<Journal> = OnceLock::new();
static INITIALIZING: Mutex<()> = Mutex::new(());
const CAPACITY: usize = 4000;
static LINES: Mutex<Console> = Mutex::new(Console::new());

struct Console {
    sequence: usize,
    lines: VecDeque<String>,
    errors: VecDeque<usize>,
}

impl Console {
    const fn new() -> Self {
        Self {
            sequence: 0,
            lines: VecDeque::new(),
            errors: VecDeque::new(),
        }
    }

    fn push(&mut self, text: String) {
        self.sequence += 1;
        if line::classify_line(&text) == line::LineKind::Error {
            self.errors.push_back(self.sequence);
        }
        self.lines.push_back(text);
        if self.lines.len() > CAPACITY {
            self.lines.pop_front();
            if self.errors.front() == Some(&(self.sequence - CAPACITY)) {
                self.errors.pop_front();
            }
        }
    }

    fn errors_since(&self, seen: usize) -> usize {
        self.errors.len() - self.errors.partition_point(|seq| *seq <= seen)
    }
}

pub(crate) fn errors_since(seen: usize) -> usize {
    LINES
        .lock()
        .map(|c| c.errors_since(seen))
        .unwrap_or_default()
}

pub(crate) fn sequence() -> usize {
    LINES.lock().map(|c| c.sequence).unwrap_or_default()
}

fn journal() -> io::Result<&'static Journal> {
    if let Some(journal) = JOURNAL.get() {
        return Ok(journal);
    }
    let _initializing = INITIALIZING
        .lock()
        .map_err(|_| io::Error::other("Hub diagnostic log initialization lock poisoned"))?;
    if JOURNAL.get().is_none() {
        let _ = JOURNAL.set(Journal::open("hub")?);
    }
    JOURNAL
        .get()
        .ok_or_else(|| io::Error::other("Hub diagnostic log unavailable"))
}

pub(crate) fn path() -> Option<&'static Path> {
    journal().ok().map(Journal::path)
}

pub(crate) fn event(level: &str, source: &str, message: impl AsRef<str>) {
    let event = Event {
        level,
        source,
        message: message.as_ref(),
    };
    if let Err(error) = journal().and_then(|journal| journal.record(event)) {
        eprintln!("Hub log write failed: {error}");
    }
    show([event]);
}

pub(crate) fn receive(events: &[Event<'_>]) -> io::Result<()> {
    journal()?.commit(events.iter().copied())?;
    show(events.iter().copied());
    Ok(())
}

fn show<'a>(events: impl IntoIterator<Item = Event<'a>>) {
    if let Ok(mut lines) = LINES.lock() {
        for Event {
            level,
            source,
            message,
        } in events
        {
            for line in message.lines() {
                lines.push(format!("[{source}] {level} {line}"));
            }
        }
    }
}

pub(crate) fn snapshot() -> (usize, Vec<String>) {
    LINES
        .lock()
        .map(|lines| (lines.sequence, lines.lines.iter().cloned().collect()))
        .unwrap_or_default()
}

pub(crate) fn initialize() {
    event(
        "INFO",
        "hub",
        format!(
            "started version={} os={} arch={} pid={}",
            env!("CARGO_PKG_VERSION"),
            std::env::consts::OS,
            std::env::consts::ARCH,
            std::process::id()
        ),
    );
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        if let Some(journal) = JOURNAL.get() {
            journal.try_record_crash(&info.to_string());
        }
        previous(info);
    }));
}

#[test]
fn unread_errors_exclude_seen_and_evicted_lines() {
    let mut console = Console::new();
    console.push("[build] INFO error: invalid type".into());
    console.push("[terminal] STDERR failed".into());
    assert_eq!(console.errors_since(0), 2);
    assert_eq!(console.errors_since(1), 1);
    assert_eq!(console.errors_since(2), 0);
    for _ in 0..CAPACITY - 1 {
        console.push("[build] INFO Compiling".into());
    }
    assert_eq!(console.errors_since(0), 1);
    console.push("[build] WARN warning: unused".into());
    assert_eq!(console.errors_since(0), 0);
}
