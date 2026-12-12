//! Project-wide search, file index and cargo diagnostics. Owned by the Search worker.
use std::path::{Path, PathBuf};

use egui_macroquad::egui as eg;

use super::types::{Action, Diagnostic};

/// Gitignore-aware list of project files, rebuilt in the background.
#[derive(Default)]
pub(crate) struct FileIndex {
    files: Vec<PathBuf>,
}

impl FileIndex {
    pub(crate) fn set_root(&mut self, _root: Option<&Path>) {}
    pub(crate) fn refresh(&mut self) {}
    pub(crate) fn poll(&mut self) {}
    /// Absolute paths of indexed files.
    pub(crate) fn files(&self) -> &[PathBuf] { &self.files }
}

/// Fuzzy subsequence score of `query` against `candidate` (higher is better); `None` = no match.
pub(crate) fn fuzzy_score(query: &str, candidate: &str) -> Option<i64> {
    let candidate = candidate.to_lowercase();
    let mut rest = candidate.as_str();
    for c in query.to_lowercase().chars().filter(|c| !c.is_whitespace()) {
        let at = rest.find(c)?;
        rest = &rest[at + c.len_utf8()..];
    }
    Some(-(candidate.len() as i64))
}

/// Find / replace in files side-bar panel.
#[derive(Default)]
pub(crate) struct Search {}

impl Search {
    /// Focuses the query box, optionally seeded with the editor selection.
    pub(crate) fn focus(&mut self, _seed: Option<String>) {}
    pub(crate) fn poll(&mut self) {}
    /// Searches files on disk. Replace-in-files must skip `dirty` (unsaved open documents),
    /// report them as skipped, and push `Action::Reload` after writing so clean buffers refresh.
    pub(crate) fn ui(&mut self, ui: &mut eg::Ui, _root: Option<&Path>, _dirty: &[PathBuf], _actions: &mut Vec<Action>) {
        ui.weak("Search is unavailable.");
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CheckKind { Check, Clippy }

/// Background `cargo check|clippy --message-format=json` runner.
#[derive(Default)]
pub(crate) struct CargoCheck {
    diagnostics: Vec<Diagnostic>,
}

impl CargoCheck {
    pub(crate) fn start(&mut self, _root: &Path, _kind: CheckKind) {}
    pub(crate) fn cancel(&mut self) {}
    pub(crate) fn running(&self) -> bool { false }
    pub(crate) fn poll(&mut self) {}
    pub(crate) fn diagnostics(&self) -> &[Diagnostic] { &self.diagnostics }
    /// One-line summary for the status bar (e.g. "cargo check: 2 errors, 5 warnings").
    pub(crate) fn summary(&self) -> Option<String> { None }
}
