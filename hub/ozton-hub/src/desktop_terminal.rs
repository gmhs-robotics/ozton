//! Global IDE output panel and non-interactive project command runner.
use std::{
    io::{BufRead, BufReader},
    path::PathBuf,
    process::{Command, Stdio},
    sync::mpsc,
};

use crate::{desktop_journal as journal, App, Form};

#[derive(Default)]
pub(crate) struct Terminal {
    pub(crate) open: bool,
    pub(crate) floating: bool,
    command: String,
    filter: String,
    history: Vec<String>,

    show_from: usize,
    was_deploying: bool,
    job: Option<mpsc::Receiver<()>>,
}
impl Terminal {
    pub(crate) fn busy(&self) -> bool {
        self.job.is_some()
    }
    pub(crate) fn reveal(&mut self) {
        self.open = true;
    }
    pub(crate) fn toggle(&mut self) {
        self.open = !self.open;
    }
    fn poll(&mut self) {
        if self
            .job
            .as_ref()
            .is_some_and(|rx| !matches!(rx.try_recv(), Err(mpsc::TryRecvError::Empty)))
        {
            self.job = None;
        }
    }
    fn run(&mut self, root: PathBuf) {
        if self.busy() || self.command.trim().is_empty() {
            return;
        }
        let command = std::mem::take(&mut self.command);
        if self.history.last() != Some(&command) {
            self.history.push(command.clone());
        }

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
    fn content(
        &mut self,
        ui: &mut Form,
        root: Option<PathBuf>,
        blocked: bool,
        deployment: &crate::desktop_deploy::Deployment,
    ) {
        let (sequence, all_lines) = journal::snapshot();
        let start = sequence.saturating_sub(all_lines.len()).max(self.show_from);
        let filter = self.filter.to_lowercase();
        let lines: Vec<_> = all_lines
            .iter()
            .skip(start.saturating_sub(sequence.saturating_sub(all_lines.len())))
            .filter(|line| filter.is_empty() || line.to_lowercase().contains(&filter))
            .cloned()
            .collect();
        ui.row(|ui| {
            ui.strong("Terminal / Output");
            if ui.button("Copy output") {
                crate::clipboard::set_text(&lines.join("\n"));
            }
            if ui.button(if self.floating { "Dock" } else { "Pop out" }) {
                self.floating = !self.floating;
            }
            if ui.button("Clear view") {
                self.show_from = sequence;
            }
            if ui.button("Hide") {
                self.open = false;
            }
            ui.text(&mut self.filter, "Filter output");
        });
        if deployment.busy() {
            ui.row(|ui| {
                ui.label(deployment.stage_label());
                crate::desktop_feedback::progress(ui, 180.0, deployment.fraction());
            });
        }

        if ui.enabled_action(
            root.is_some() && !blocked && !self.busy() && !self.command.trim().is_empty(),
            "Run",
        ) {
            if let Some(root) = root {
                self.run(root);
            }
        }
        ui.text(&mut self.command, "Project command");
        ui.menu("History", |ui| {
            for cmd in self.history.iter().rev() {
                if ui.button(cmd) {
                    self.command = cmd.clone();
                }
            }
        });
        for line in lines.iter().rev().take(500) {
            ui.monospace(line);
        }
    }
}
impl App {
    pub(crate) fn terminal_ui(&mut self, ui: &mut Form) {
        self.terminal.poll();
        let root = self.root().map(std::path::Path::to_path_buf);
        let blocked = self.deployment.busy() || self.field.usb_active();
        if self.deployment.busy() && !self.terminal.was_deploying {
            self.terminal.reveal();
        }
        self.terminal.was_deploying = self.deployment.busy();
        if !self.terminal.open {
            return;
        }
        self.terminal.content(ui, root, blocked, &self.deployment);
    }
}
