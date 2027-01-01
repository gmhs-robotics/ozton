//! Persistent Hub diagnostics and a bounded live console.
pub(crate) mod line {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(crate) enum LineKind {
        Info,
        Build,
        Success,
        Warning,
        Error,
    }

    pub(crate) fn classify_line(line: &str) -> LineKind {
        let (source, level, body) = parse_header(line);
        if level == "ERROR" || level == "STDERR" {
            return LineKind::Error;
        }
        let body_lower = body.trim_start().to_ascii_lowercase();
        if body_lower.starts_with("error:")
            || body_lower.starts_with("error[")
            || body_lower.starts_with("caused by:")
            || body_lower.starts_with("thread '")
            || (body_lower.starts_with("process exited:")
                && !body_lower.contains("exit status: 0")
                && !body_lower.contains("exit code: 0"))
        {
            return LineKind::Error;
        }
        if level == "WARN"
            || body_lower.starts_with("warning:")
            || body_lower.starts_with("warning[")
        {
            return LineKind::Warning;
        }
        if body_lower.starts_with("completed ")
            || body_lower.starts_with("staged ")
            || body_lower.starts_with("finished ")
            || body_lower.starts_with("process exited: exit status: 0")
            || body_lower.starts_with("process exited: exit code: 0")
        {
            return LineKind::Success;
        }
        if matches!(
            source,
            "build" | "upload" | "run" | "build+upload" | "terminal"
        ) {
            return LineKind::Build;
        }
        LineKind::Info
    }

    pub(crate) fn parse_header(line: &str) -> (&str, &str, &str) {
        let Some(rest) = line.strip_prefix('[') else {
            return ("", "", line);
        };
        let Some((source, after)) = rest.split_once("] ") else {
            return ("", "", line);
        };
        let Some((level, body)) = after.split_once(' ') else {
            return (source, after, "");
        };
        (source, level, body)
    }
}

use std::{collections::VecDeque, io, path::Path, sync::Mutex};

use once_cell::sync::OnceCell;
use ozton_analysis::journal::{Event, Journal};

static JOURNAL: OnceCell<Journal> = OnceCell::new();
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
    JOURNAL.get_or_try_init(|| Journal::open("hub"))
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
