//! Desktop feedback for completed actions and background operations.
use std::{collections::VecDeque, sync::OnceLock, time::Instant};

use crate::Form;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoticeKind {
    Info,
    Success,
    Error,
}

struct Notice {
    id: u64,
    text: String,
    kind: NoticeKind,
    since: Instant,
}

#[derive(Default)]
pub struct Feedback {
    toasts: VecDeque<Notice>,
    next_id: u64,
    last_error: Option<String>,
    details: bool,
}

impl Feedback {
    pub fn showing_details(&self) -> bool {
        self.details
    }
    pub fn dismiss_details(&mut self) {
        self.details = false;
    }
    pub fn has_error(&self) -> bool {
        self.last_error.is_some()
    }
    pub fn last_error(&self) -> Option<&str> {
        self.last_error.as_deref()
    }
    pub fn clear_error(&mut self) {
        self.last_error = None;
    }
    pub fn info(&mut self, text: String) {
        self.push(text, NoticeKind::Info);
    }
    pub fn success(&mut self, text: String) {
        self.push(text, NoticeKind::Success);
    }

    pub fn error(&mut self, text: String) {
        self.last_error = Some(text.clone());
        self.push(text, NoticeKind::Error);
    }

    pub fn dismiss(&mut self, id: u64) {
        self.toasts.retain(|n| n.id != id);
    }

    fn push(&mut self, text: String, kind: NoticeKind) {
        crate::desktop_journal::event(
            if kind == NoticeKind::Error {
                "ERROR"
            } else {
                "INFO"
            },
            "ui",
            &text,
        );

        self.show(text, kind);
    }

    pub fn task_error(&mut self, source: &str, text: String, output_visible: bool) {
        if text == "Operation cancelled" {
            self.info(text);
            return;
        }
        crate::desktop_journal::event("ERROR", source, &text);
        self.last_error = Some(text.clone());
        if !output_visible {
            self.show(text, NoticeKind::Error);
        }
    }

    fn show(&mut self, text: String, kind: NoticeKind) {
        let id = self.next_id;
        self.next_id += 1;
        self.toasts.push_front(Notice {
            id,
            text,
            kind,
            since: Instant::now(),
        });
        self.toasts.truncate(3);
    }

    pub fn status(&mut self, ui: &mut Form) {
        if let Some(path) = crate::desktop_journal::path() {
            let path = path.display().to_string();
            if ui.button("Copy diagnostics path") {
                if crate::clipboard::set_text(&path) {
                    self.success("Diagnostics path copied".into());
                } else {
                    self.error("Clipboard unavailable".into());
                }
            }
        }
        if self.last_error.is_some() && ui.button("Last error") {
            self.details = true;
        }
    }

    pub fn active_toasts(&self) -> Vec<(u64, &str, NoticeKind)> {
        self.toasts
            .iter()
            .filter(|n| {
                n.since.elapsed().as_secs() < if n.kind == NoticeKind::Error { 10 } else { 4 }
            })
            .map(|n| (n.id, n.text.as_str(), n.kind))
            .collect()
    }

    pub fn latest(&self) -> Option<(&str, bool)> {
        self.toasts
            .front()
            .filter(|n| {
                n.since.elapsed().as_secs() < if n.kind == NoticeKind::Error { 10 } else { 4 }
            })
            .map(|n| (n.text.as_str(), n.kind == NoticeKind::Error))
    }

    pub fn details(&mut self, ui: &mut Form) {
        if let Some(text) = self.last_error.clone() {
            ui.heading("Last error");
            ui.monospace(&text);
            if ui.button("Copy") {
                if crate::clipboard::set_text(&text) {
                    self.success("Error copied".into());
                } else {
                    self.error("Clipboard unavailable".into());
                }
            }
        }
        ui.dialog_actions(|ui| {
            if ui.button("Close") {
                self.dismiss_details();
            }
        });
    }
}

/// Normalized left offset (0.0..=0.68) for a 32%-wide sweeping indeterminate bar.
pub(crate) fn indeterminate_offset() -> f32 {
    static START: OnceLock<Instant> = OnceLock::new();
    let t = START.get_or_init(Instant::now).elapsed().as_secs_f32();
    let phase = (t * 0.85) % 2.0;
    let u = if phase <= 1.0 { phase } else { 2.0 - phase };
    let eased = u * u * (3.0 - 2.0 * u);
    eased * 0.68
}

pub fn progress(ui: &mut Form, _width: f32, fraction: Option<f32>) {
    if let Some(v) = fraction {
        ui.progress(v);
    } else {
        ui.progress_indeterminate();
    }
}
