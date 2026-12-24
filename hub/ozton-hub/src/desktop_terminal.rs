//! Global IDE output panel and non-interactive project command runner.
use std::{
    io::{BufRead, BufReader},
    path::PathBuf,
    process::{Command, Stdio},
    sync::mpsc,
};

use crate::{desktop_journal as journal, App};

const MAX_VISIBLE_LINES: usize = 1000;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum LogFilter {
    #[default]
    All,
    Errors,
    Warnings,
    Build,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LineKind {
    Info,
    Build,
    Success,
    Warning,
    Error,
}

pub(crate) struct TerminalSnapshot {
    pub lines: Vec<(LineKind, String)>,
    pub errors: usize,
    pub warnings: usize,
    pub unread_errors: usize,
    pub sequence: usize,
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
    if level == "WARN" || body_lower.starts_with("warning:") || body_lower.starts_with("warning[") {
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

fn parse_header(line: &str) -> (&str, &str, &str) {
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

pub(crate) struct Terminal {
    pub(crate) open: bool,
    pub(crate) floating: bool,
    pub(crate) maximized: bool,
    pub(crate) follow_tail: bool,
    pub(crate) level: LogFilter,
    pub(crate) command: String,
    pub(crate) filter: String,
    history: Vec<String>,
    history_index: Option<usize>,
    show_from: usize,
    last_seen_seq: usize,
    was_deploying: bool,
    job: Option<mpsc::Receiver<()>>,
}

impl Default for Terminal {
    fn default() -> Self {
        Self {
            open: false,
            floating: false,
            maximized: false,
            follow_tail: true,
            level: LogFilter::All,
            command: String::new(),
            filter: String::new(),
            history: Vec::new(),
            history_index: None,
            show_from: 0,
            last_seen_seq: 0,
            was_deploying: false,
            job: None,
        }
    }
}

impl Terminal {
    pub(crate) fn busy(&self) -> bool {
        self.job.is_some()
    }
    pub(crate) fn reveal(&mut self) {
        self.open = true;
        self.mark_seen();
    }
    pub(crate) fn toggle(&mut self) {
        self.open = !self.open;
        if self.open {
            self.mark_seen();
        }
    }
    pub(crate) fn clear(&mut self) {
        let (sequence, _) = journal::snapshot();
        self.show_from = sequence;
        self.last_seen_seq = sequence;
    }
    pub(crate) fn mark_seen(&mut self) {
        let (sequence, _) = journal::snapshot();
        self.last_seen_seq = sequence;
    }
    pub(crate) fn step_history(&mut self, older: bool) -> bool {
        if self.history.is_empty() {
            return false;
        }
        let next = match (self.history_index, older) {
            (None, true) => Some(self.history.len() - 1),
            (None, false) => return false,
            (Some(0), true) => Some(0),
            (Some(i), true) => Some(i - 1),
            (Some(i), false) if i + 1 < self.history.len() => Some(i + 1),
            (Some(_), false) => None,
        };
        self.history_index = next;
        self.command = next.map_or_else(String::new, |i| self.history[i].clone());
        true
    }
    pub(crate) fn snapshot(&self) -> TerminalSnapshot {
        let (sequence, all_lines) = journal::snapshot();
        let buffer_start = sequence.saturating_sub(all_lines.len());
        let start = buffer_start.max(self.show_from);
        let skip = start.saturating_sub(buffer_start);
        let needle = self.filter.trim().to_ascii_lowercase();

        let mut errors = 0usize;
        let mut warnings = 0usize;
        let mut unread_errors = 0usize;
        let mut lines = Vec::new();

        for (offset, line) in all_lines.iter().enumerate().skip(skip) {
            let line_seq = buffer_start + offset + 1;
            let kind = classify_line(line);
            match kind {
                LineKind::Error => {
                    errors += 1;
                    if !self.open && line_seq > self.last_seen_seq {
                        unread_errors += 1;
                    }
                }
                LineKind::Warning => warnings += 1,
                _ => {}
            }
            let level_match = match self.level {
                LogFilter::All => true,
                LogFilter::Errors => kind == LineKind::Error,
                LogFilter::Warnings => matches!(kind, LineKind::Warning | LineKind::Error),
                LogFilter::Build => {
                    let (source, _, _) = parse_header(line);
                    matches!(
                        source,
                        "build" | "upload" | "run" | "build+upload" | "terminal"
                    ) || matches!(
                        kind,
                        LineKind::Build | LineKind::Success | LineKind::Error | LineKind::Warning
                    )
                }
            };
            if level_match && (needle.is_empty() || line.to_ascii_lowercase().contains(&needle)) {
                lines.push((kind, line.clone()));
            }
        }
        if lines.len() > MAX_VISIBLE_LINES {
            lines.drain(..lines.len() - MAX_VISIBLE_LINES);
        }
        TerminalSnapshot {
            lines,
            errors,
            warnings,
            unread_errors,
            sequence,
        }
    }
    pub(crate) fn poll(&mut self) {
        if self
            .job
            .as_ref()
            .is_some_and(|rx| !matches!(rx.try_recv(), Err(mpsc::TryRecvError::Empty)))
        {
            self.job = None;
        }
    }
    pub(crate) fn run(&mut self, root: PathBuf) {
        if self.busy() || self.command.trim().is_empty() {
            return;
        }
        let command = std::mem::take(&mut self.command);
        self.history_index = None;
        if self.history.last() != Some(&command) {
            self.history.push(command.clone());
        }
        self.follow_tail = true;

        let (tx, rx) = mpsc::channel();
        self.job = Some(rx);
        std::thread::spawn(move || {
            journal::event(
                "INFO",
                "terminal",
                format!("{} $ {command}", root.display()),
            );
            let result = (|| -> std::io::Result<()> {
                let mut shell = if cfg!(windows) {
                    let mut c = Command::new("cmd");
                    c.args(["/C", &command]);
                    c
                } else {
                    let mut c =
                        Command::new(std::env::var_os("SHELL").unwrap_or_else(|| "/bin/sh".into()));
                    c.args(["-c", &command]);
                    c
                };
                let mut child = shell
                    .current_dir(root)
                    .stdin(Stdio::null())
                    .stdout(Stdio::piped())
                    .stderr(Stdio::piped())
                    .spawn()?;
                let stdout = child
                    .stdout
                    .take()
                    .ok_or_else(|| std::io::Error::other("missing stdout"))?;
                let stderr = child
                    .stderr
                    .take()
                    .ok_or_else(|| std::io::Error::other("missing stderr"))?;
                let read = |reader: Box<dyn std::io::Read + Send>, level| {
                    std::thread::spawn(move || {
                        for line in BufReader::new(reader).lines() {
                            match line {
                                Ok(line) => journal::event(level, "terminal", line),
                                Err(e) => {
                                    journal::event("ERROR", "terminal", e.to_string());
                                    break;
                                }
                            }
                        }
                    })
                };
                let a = read(Box::new(stdout), "INFO");
                let b = read(Box::new(stderr), "STDERR");
                let status = child.wait()?;
                let _ = a.join();
                let _ = b.join();
                journal::event(
                    if status.success() { "INFO" } else { "ERROR" },
                    "terminal",
                    format!("process exited: {status}"),
                );
                Ok(())
            })();
            if let Err(e) = result {
                journal::event("ERROR", "terminal", e.to_string());
            }
            let _ = tx.send(());
        });
    }
}

impl App {
    pub(crate) fn sync_terminal(&mut self) {
        let was_cmd_busy = self.terminal.busy();
        self.terminal.poll();
        if was_cmd_busy && !self.terminal.busy() {
            let (sequence, all_lines) = journal::snapshot();
            let last_term = all_lines
                .iter()
                .rev()
                .find(|line| line.starts_with("[terminal] "))
                .map(|s| s.as_str());
            let _ = sequence;
            match last_term.map(classify_line) {
                Some(LineKind::Error) => self.fail("Terminal command failed"),
                Some(_) => self.succeed("Terminal command finished"),
                None => {}
            }
        }
        let busy = self.deployment.busy() || self.sim_building();
        if busy && !self.terminal.was_deploying {
            self.terminal.reveal();
        }
        self.terminal.was_deploying = busy;
        if self.terminal.open {
            self.terminal.mark_seen();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_cargo_and_journal_lines() {
        assert_eq!(
            classify_line("[build] INFO error[E0425]: cannot find value"),
            LineKind::Error
        );
        assert_eq!(
            classify_line("[build] INFO warning: unused variable"),
            LineKind::Warning
        );
        assert_eq!(
            classify_line("[terminal] STDERR something went wrong"),
            LineKind::Error
        );
        assert_eq!(
            classify_line("[build] INFO Staged 1234 bytes, SHA-256 abc"),
            LineKind::Success
        );
        assert_eq!(
            classify_line("[build] INFO Compiling ozton-hub v0.1.0"),
            LineKind::Build
        );
        assert_eq!(
            classify_line("[terminal] INFO process exited: exit status: 0"),
            LineKind::Success
        );
        assert_eq!(
            classify_line("[terminal] INFO process exited: exit status: 101"),
            LineKind::Error
        );
    }

    #[test]
    fn history_steps_older_and_newer() {
        let mut term = Terminal::default();
        term.history = vec!["cargo check".into(), "cargo test".into()];
        assert!(term.step_history(true));
        assert_eq!(term.command, "cargo test");
        assert!(term.step_history(true));
        assert_eq!(term.command, "cargo check");
        assert!(term.step_history(false));
        assert_eq!(term.command, "cargo test");
        assert!(term.step_history(false));
        assert_eq!(term.command, "");
    }
}
