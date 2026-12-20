//! Global IDE output panel and non-interactive project command runner.
use std::{
    io::{BufRead, BufReader},
    path::PathBuf,
    process::{Command, Stdio},
    sync::mpsc,
};

use egui_macroquad::egui as eg;

use crate::{desktop_journal as journal, App};

#[derive(Default)]
pub(crate) struct Terminal {
    open: bool,
    floating: bool,
    command: String,
    filter: String,
    history: Vec<String>,
    history_cursor: Option<usize>,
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
        self.history_cursor = None;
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
        ui: &mut eg::Ui,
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
        ui.horizontal(|ui| {
            ui.strong("Terminal / Output");
            if ui.small_button("Copy output").clicked() {
                ui.ctx().copy_text(lines.join("\n"));
            }
            if ui
                .small_button(if self.floating { "Dock" } else { "Pop out" })
                .clicked()
            {
                self.floating = !self.floating;
            }
            if ui.small_button("Clear view").clicked() {
                self.show_from = sequence;
            }
            if ui.small_button("Hide").clicked() {
                self.open = false;
            }
            ui.add(
                eg::TextEdit::singleline(&mut self.filter)
                    .hint_text("Filter output")
                    .desired_width(120.0),
            );
        });
        if deployment.busy() {
            ui.horizontal(|ui| {
                ui.label(deployment.stage_label());
                crate::desktop_feedback::progress(ui, 180.0, deployment.fraction());
            });
        }
        let cmd_row_height = ui.spacing().interact_size.y + ui.spacing().item_spacing.y + 4.0;
        let height = (ui.available_height() - cmd_row_height).max(42.0);
        eg::ScrollArea::both()
            .id_salt("hub_terminal_output")
            .auto_shrink([false, false])
            .stick_to_bottom(true)
            .min_scrolled_height(height)
            .max_height(height)
            .show_rows(
                ui,
                ui.text_style_height(&eg::TextStyle::Monospace),
                lines.len(),
                |ui, rows| {
                    for line in &lines[rows] {
                        let p = crate::theme::Palette::from_ui(ui);
                        let color = if line.contains("] ERROR ") || line.contains("error:") {
                            p.red
                        } else if line.contains("warning:") || line.contains("] WARN ") {
                            p.yellow
                        } else {
                            p.text
                        };
                        ui.add(
                            eg::Label::new(eg::RichText::new(line).monospace().color(color))
                                .extend(),
                        );
                    }
                },
            );
        ui.horizontal(|ui| {
            let enabled = root.is_some() && !self.busy() && !blocked;
            let response = ui.add_enabled(
                enabled,
                eg::TextEdit::singleline(&mut self.command)
                    .hint_text("Run a non-interactive project shell command")
                    .desired_width((ui.available_width() - 65.0).max(60.0)),
            );
            if response.has_focus() && enabled {
                if ui.input(|i| i.key_pressed(eg::Key::ArrowUp)) && !self.history.is_empty() {
                    let next = self
                        .history_cursor
                        .map_or(self.history.len() - 1, |i| i.saturating_sub(1));
                    self.history_cursor = Some(next);
                    self.command.clone_from(&self.history[next]);
                }
                if ui.input(|i| i.key_pressed(eg::Key::ArrowDown)) {
                    if let Some(i) = self.history_cursor {
                        self.history_cursor = (i + 1 < self.history.len()).then_some(i + 1);
                        self.command = self
                            .history_cursor
                            .map_or_else(String::new, |i| self.history[i].clone());
                    }
                }
            }
            let enter = response.lost_focus() && ui.input(|i| i.key_pressed(eg::Key::Enter));
            if ui.add_enabled(enabled, eg::Button::new("Run")).clicked() || (enabled && enter) {
                if let Some(root) = root {
                    self.run(root);
                }
            }
        });
    }
}
impl App {
    pub(crate) fn terminal_ui(&mut self, ctx: &eg::Context) {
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
        if self.terminal.floating {
            eg::Window::new("Terminal")
                .default_size([800.0, 300.0])
                .resizable(true)
                .show(ctx, |ui| {
                    self.terminal.content(ui, root, blocked, &self.deployment);
                });
        } else {
            eg::TopBottomPanel::bottom("hub_terminal")
                .resizable(true)
                .default_height(220.0)
                .min_height(100.0)
                .max_height((ctx.screen_rect().height() * 0.60).max(100.0))
                .show(ctx, |ui| {
                    self.terminal.content(ui, root, blocked, &self.deployment);
                });
        }
    }
    pub(crate) fn terminal_toggle(&mut self, ui: &mut eg::Ui) {
        if ui
            .selectable_label(self.terminal.open, "Terminal")
            .clicked()
        {
            self.terminal.open = !self.terminal.open;
        }
    }
}
