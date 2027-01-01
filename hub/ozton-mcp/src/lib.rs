//! Streamable HTTP frontend for the Ozton workspace backend.
pub mod mcp;

pub mod diagnostics {
    //! Process-local journals for MCP invocations.
    use std::{path::Path, sync::OnceLock, time::Instant};

    struct Diagnostics {
        path: Option<&'static Path>,
        record: fn(&str, &str),
    }

    static DIAGNOSTICS: OnceLock<Diagnostics> = OnceLock::new();

    pub fn attach(path: Option<&'static Path>, record: fn(&str, &str)) {
        DIAGNOSTICS.get_or_init(|| Diagnostics { path, record });
    }

    pub fn path() -> Option<&'static Path> {
        DIAGNOSTICS.get()?.path
    }

    pub(crate) fn event(level: &str, message: &str) {
        if let Some(diagnostics) = DIAGNOSTICS.get() {
            (diagnostics.record)(level, message);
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
}
