//! Persistent Hub diagnostics and a bounded live console.
use std::{
    collections::VecDeque,
    io,
    path::Path,
    sync::{Mutex, OnceLock},
};

use ozton_analysis::journal::{Event, Journal};

static JOURNAL: OnceLock<Journal> = OnceLock::new();
static INITIALIZING: Mutex<()> = Mutex::new(());
static LINES: Mutex<(usize, VecDeque<String>)> = Mutex::new((0, VecDeque::new()));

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
                lines.0 += 1;
                lines.1.push_back(format!("[{source}] {level} {line}"));
                if lines.1.len() > 4000 {
                    lines.1.pop_front();
                }
            }
        }
    }
}

pub(crate) fn snapshot() -> (usize, Vec<String>) {
    LINES
        .lock()
        .map(|lines| (lines.0, lines.1.iter().cloned().collect()))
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
