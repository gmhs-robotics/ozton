//! Process-local journals for CLI, script, and MCP invocations.
use std::{path::Path, sync::OnceLock, time::Instant};

use ozton_analysis::journal::{Event, Journal};

struct Diagnostics {
    mode: &'static str,
    journal: Journal,
}

static DIAGNOSTICS: OnceLock<Diagnostics> = OnceLock::new();

/// Start the journal from the executable. Library callers keep their own journal.
pub fn initialize(mode: &'static str) {
    let journal = match Journal::open(mode) {
        Ok(journal) => journal,
        Err(error) => {
            eprintln!("Ozton diagnostic log unavailable: {error}");
            return;
        }
    };
    if DIAGNOSTICS.set(Diagnostics { mode, journal }).is_ok() {
        event("INFO", "started");
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            if let Some(state) = DIAGNOSTICS.get() {
                // Panic payloads can contain arbitrary command arguments.
                state.journal.try_record_crash("Ozton command panicked");
            }
            previous(info);
        }));
    }
}

pub fn path() -> Option<&'static Path> {
    DIAGNOSTICS.get().map(|state| state.journal.path())
}

pub fn event(level: &str, message: &str) {
    if let Some(state) = DIAGNOSTICS.get() {
        if let Err(error) = state.journal.record(Event {
            level,
            source: state.mode,
            message,
        }) {
            eprintln!("Ozton log write failed: {error}");
        }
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
