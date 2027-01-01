//! Global IDE output panel and non-interactive project command runner.
use std::{
    io::{BufRead, BufReader},
    path::PathBuf,
    process::{Command, Stdio},
    sync::mpsc,
};

use crate::{
    app::journal::{
        self as journal,
        line::{classify_line, parse_header, LineKind},
    },
    App,
};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum LogFilter {
    #[default]
    All,
    Errors,
    Warnings,
    Build,
}

mod output {
    use super::*;

    /// Zero-based journal positions let the scroller keep its anchor when old lines expire.
    pub(crate) struct TerminalSnapshot {
        pub lines: Vec<(usize, LineKind, String)>,
        pub errors: usize,
        pub warnings: usize,
        sequence: usize,
        filter: String,
        level: LogFilter,
        show_from: usize,
    }

    impl TerminalSnapshot {
        pub fn matches_filter(&self, terminal: &Terminal) -> bool {
            self.filter == terminal.filter
                && self.level == terminal.level
                && self.show_from == terminal.show_from
        }

        pub fn current(&self, terminal: &Terminal) -> bool {
            self.matches_filter(terminal) && self.sequence == journal::sequence()
        }

        pub fn text(&self) -> String {
            self.lines
                .iter()
                .map(|(_, _, line)| line.as_str())
                .collect::<Vec<_>>()
                .join("\n")
        }
    }

    impl Terminal {
        pub(crate) fn snapshot(&self) -> TerminalSnapshot {
            let (sequence, lines) = journal::snapshot();
            self.filter_lines(sequence, lines)
        }

        fn filter_lines(&self, sequence: usize, all_lines: Vec<String>) -> TerminalSnapshot {
            let buffer_start = sequence.saturating_sub(all_lines.len());
            let start = buffer_start.max(self.show_from);
            let skip = start.saturating_sub(buffer_start);
            let needle = self.filter.trim().to_ascii_lowercase();

            let mut errors = 0usize;
            let mut warnings = 0usize;
            let mut lines = Vec::new();

            for (index, line) in all_lines.into_iter().enumerate().skip(skip) {
                let kind = classify_line(&line);
                match kind {
                    LineKind::Error => errors += 1,
                    LineKind::Warning => warnings += 1,
                    _ => {}
                }
                let level_match = match self.level {
                    LogFilter::All => true,
                    LogFilter::Errors => kind == LineKind::Error,
                    LogFilter::Warnings => matches!(kind, LineKind::Warning | LineKind::Error),
                    LogFilter::Build => {
                        let (source, _, _) = parse_header(&line);
                        matches!(
                            source,
                            "build" | "upload" | "run" | "build+upload" | "terminal"
                        ) || matches!(
                            kind,
                            LineKind::Build
                                | LineKind::Success
                                | LineKind::Error
                                | LineKind::Warning
                        )
                    }
                };
                if level_match && (needle.is_empty() || line.to_ascii_lowercase().contains(&needle))
                {
                    lines.push((buffer_start + index, kind, line));
                }
            }
            TerminalSnapshot {
                lines,
                errors,
                warnings,
                sequence,
                level: self.level,
                filter: self.filter.clone(),
                show_from: self.show_from,
            }
        }
    }
}
pub(crate) mod panel;
pub(crate) use output::TerminalSnapshot;

pub(crate) struct Terminal {
    pub(crate) open: bool,
    pub(crate) shell_active: bool,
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
            shell_active: true,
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
    pub(crate) fn reveal_build(&mut self) {
        if !self.open {
            self.reveal();
        }
    }
    pub(crate) fn reveal(&mut self) {
        self.shell_active = false;
        self.open = true;
        self.mark_seen();
    }
    pub(crate) fn toggle(&mut self) {
        self.open = !self.open;
        if self.open {
            self.shell_active = true;
        }
    }
    pub(crate) fn clear(&mut self) {
        let sequence = journal::sequence();
        self.show_from = sequence;
        self.last_seen_seq = sequence;
    }
    pub(crate) fn unread_errors(&self) -> usize {
        if self.open && !self.shell_active {
            0
        } else {
            journal::errors_since(self.last_seen_seq)
        }
    }
    pub(crate) fn mark_seen(&mut self) {
        self.last_seen_seq = journal::sequence();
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
        let busy = self.deployment.busy();
        if busy && !self.terminal.was_deploying {
            self.terminal.reveal_build();
        }
        self.terminal.was_deploying = busy;
        if self.terminal.open && !self.terminal.shell_active {
            self.terminal.mark_seen();
        }
    }
}
