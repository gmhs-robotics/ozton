//! Interactive PTY terminals. Owned by the Terminal worker; the shell uses only this API.
use std::path::Path;

use egui_macroquad::egui as eg;

#[derive(Default)]
pub(crate) struct Terminals {}

impl Terminals {
    /// Opens a new interactive shell tab in `cwd` and focuses it.
    pub(crate) fn new_shell(&mut self, _cwd: Option<&Path>) {}
    /// Opens a tab running `command` through the user's shell (tasks such as `cargo test`).
    pub(crate) fn run(&mut self, _title: &str, _command: &str, _cwd: Option<&Path>) {}
    /// Whether any foreground process is still running in a tab.
    pub(crate) fn any_running(&self) -> bool { false }
    /// Whether a terminal currently owns keyboard focus (shell shortcuts must yield).
    pub(crate) fn has_focus(&self) -> bool { false }
    /// Renders the tab strip and the active terminal into the bottom panel.
    pub(crate) fn ui(&mut self, ui: &mut eg::Ui, _cwd: Option<&Path>) {
        ui.weak("Integrated terminal is unavailable.");
    }
}
