//! Source control through the `git` CLI. Owned by the Git worker; the shell uses only this API.
use std::path::Path;

use egui_macroquad::egui as eg;

use super::types::Action;

/// Per-line change relative to HEAD, for editor gutter markers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LineChange {
    Added,
    Modified,
    /// Lines were removed immediately above this line.
    DeletedAbove,
}

/// Coarse status for explorer decorations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FileStatus {
    Modified,
    Added,
    Deleted,
    Renamed,
    Untracked,
    Conflicted,
    Ignored,
}

/// A read-only diff document shown in an editor tab.
#[derive(Default)]
pub(crate) struct DiffView {
    pub title: String,
}

#[derive(Default)]
pub(crate) struct SourceControl {}

impl SourceControl {
    /// Sets the repository search start (project root); `None` clears state.
    pub(crate) fn set_root(&mut self, _root: Option<&Path>) {}
    /// Rescans status in the background (cheap to call; debounced internally).
    pub(crate) fn refresh(&mut self) {}
    /// Drains background results; called once per frame.
    pub(crate) fn poll(&mut self, _actions: &mut Vec<Action>) {}
    /// Current branch or detached HEAD label, if inside a repository.
    pub(crate) fn branch(&self) -> Option<&str> { None }
    /// Number of changed files, for the activity bar badge.
    pub(crate) fn change_count(&self) -> usize { 0 }
    pub(crate) fn status_of(&self, _path: &Path) -> Option<FileStatus> { None }
    /// Line changes of `text` (the live buffer) against HEAD for `path`; cached by content.
    pub(crate) fn line_changes(&mut self, _path: &Path, _text: &str) -> Vec<(u32, LineChange)> { Vec::new() }
    /// Side-bar panel: changes, staging, commit, branches, history, sync.
    pub(crate) fn ui(&mut self, ui: &mut eg::Ui, _actions: &mut Vec<Action>) {
        ui.weak("Source control is unavailable.");
    }
    /// Builds a diff document for a working-tree path (index vs worktree, or HEAD vs index when `staged`).
    pub(crate) fn diff(&mut self, path: &Path, staged: bool) -> DiffView {
        DiffView { title: format!("{} ({})", path.display(), if staged { "staged" } else { "working tree" }) }
    }
    /// Renders a diff tab body.
    pub(crate) fn diff_ui(&mut self, ui: &mut eg::Ui, view: &mut DiffView, _actions: &mut Vec<Action>) {
        ui.label(&view.title);
    }
}
