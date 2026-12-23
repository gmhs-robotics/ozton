//! Desktop feedback for completed actions and background operations.
use std::{collections::VecDeque, time::Instant};

use crate::Form;

struct Notice {
    text: String,
    error: bool,
    since: Instant,
}

#[derive(Default)]
pub struct Feedback {
    toasts: VecDeque<Notice>,

    last_error: Option<String>,
    details: bool,
}

impl Feedback {
    pub fn showing_details(&self) -> bool {
        self.details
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
    pub fn success(&mut self, text: String) {
        self.push(text, false);
    }

    pub fn error(&mut self, text: String) {
        self.last_error = Some(text.clone());
        self.push(text, true);
    }

    fn push(&mut self, text: String, error: bool) {
        crate::desktop_journal::event(if error { "ERROR" } else { "INFO" }, "ui", &text);

        self.toasts.push_front(Notice {
            text,
            error,
            since: Instant::now(),
        });
        self.toasts.truncate(3);
    }

    pub fn status(&mut self, ui: &mut Form) {
        if let Some(path) = crate::desktop_journal::path() {
            let path = path.display().to_string();
            if ui.button("Copy diagnostics path") {
                crate::clipboard::set_text(&path);
            }
        }
        if self.last_error.is_some() && ui.button("Last error") {
            self.details = true;
        }
    }

    pub fn latest(&self) -> Option<(&str, bool)> {
        self.toasts
            .front()
            .filter(|n| n.since.elapsed().as_secs() < if n.error { 10 } else { 4 })
            .map(|n| (n.text.as_str(), n.error))
    }
    pub fn details(&mut self, ui: &mut Form) {
        if let Some(text) = &self.last_error {
            ui.heading("Last error");
            ui.monospace(text);
            if ui.button("Copy") {
                crate::clipboard::set_text(text);
            }
        }
        if ui.button("Close") {
            self.details = false;
        }
    }
}
pub fn progress(ui: &mut Form, _width: f32, fraction: Option<f32>) {
    if let Some(v) = fraction {
        ui.progress(v)
    } else {
        ui.weak("Working…")
    }
}
