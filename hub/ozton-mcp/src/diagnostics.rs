//! Process-local journals for MCP invocations.
use std::{path::Path, sync::OnceLock, time::Instant};

use ozton_workspace::journal::{Event, Journal};

enum Diagnostics {
    Headless(Journal),
    Desktop {
        path: Option<&'static Path>,
        record: fn(&str, &str),
    },
}

static DIAGNOSTICS: OnceLock<Diagnostics> = OnceLock::new();

/// Route embedded tool events to the desktop's journal and live console.
pub fn attach(path: Option<&'static Path>, record: fn(&str, &str)) {
    let _ = DIAGNOSTICS.set(Diagnostics::Desktop { path, record });
}

pub fn initialize() {
    let journal = match Journal::open("mcp") {
        Ok(journal) => journal,
        Err(error) => {
            eprintln!("Ozton diagnostic log unavailable: {error}");
            return;
        }
    };
    if DIAGNOSTICS.set(Diagnostics::Headless(journal)).is_ok() {
        event("INFO", "started");
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            if let Some(Diagnostics::Headless(journal)) = DIAGNOSTICS.get() {
                // Panic payloads can contain arbitrary command arguments.
                journal.try_record_crash("Ozton command panicked");
            }
            previous(info);
        }));
    }
}

pub fn path() -> Option<&'static Path> {
    match DIAGNOSTICS.get()? {
        Diagnostics::Desktop { path, .. } => *path,
        Diagnostics::Headless(journal) => Some(journal.path()),
    }
}

fn event(level: &str, message: &str) {
    match DIAGNOSTICS.get() {
        Some(Diagnostics::Desktop { record, .. }) => record(level, message),
        Some(Diagnostics::Headless(journal)) => {
            if let Err(error) = journal.record(Event {
                level,
                source: "mcp",
                message,
            }) {
                eprintln!("Ozton log write failed: {error}");
            }
        }
        None => {}
    }
}

/// Record only an operation name from Ozton's command table, outcome, and duration.
pub fn operation<T, E>(name: &str, run: impl FnOnce() -> Result<T, E>) -> Result<T, E> {
    if DIAGNOSTICS.get().is_none() {
        return run();
    }
    let start = Instant::now();
    event("INFO", &format!("{name} started"));
    let result = run();
    let (level, outcome) = if result.is_ok() {
        ("INFO", "completed")
    } else {
        ("ERROR", "failed")
    };
    event(
        level,
        &format!(
            "{name} {outcome} elapsed_ms={}",
            start.elapsed().as_millis()
        ),
    );
    result
}
