use std::path::{Path, PathBuf};

use crate::shell::Hub;

#[derive(Clone)]
pub(crate) enum LibraryCommand {
    ConfirmCleanUp(bool),
    CleanUp,
    ConfirmDelete(Option<PathBuf>),
    Delete(PathBuf),
    Refresh,
}

impl LibraryCommand {
    pub(crate) fn enabled(&self, hub: &Hub) -> bool {
        if hub.model.project.is_none() {
            return false;
        }
        if hub.model.recordings.busy() {
            return matches!(
                self,
                Self::ConfirmCleanUp(false) | Self::ConfirmDelete(None)
            );
        }
        match self {
            Self::ConfirmCleanUp(true) | Self::CleanUp => hub
                .model
                .runs
                .iter()
                .any(|entry| hub.model.field.capture_state(&entry.path).is_none()),
            Self::ConfirmDelete(Some(path)) | Self::Delete(path) => {
                hub.model.runs.iter().any(|entry| entry.path == *path)
                    && hub.model.field.capture_state(path).is_none()
            }
            _ => true,
        }
    }
}

impl Hub {
    pub(crate) fn dispatch_recording_library(&mut self, action: LibraryCommand) {
        match action {
            LibraryCommand::ConfirmCleanUp(confirm) => {
                self.runs_confirm_cleanup.clear();
                if confirm {
                    // A recording that finishes while the prompt is open was never confirmed.
                    self.runs_confirm_cleanup.extend(
                        self.model
                            .runs
                            .iter()
                            .filter(|entry| self.model.field.capture_state(&entry.path).is_none())
                            .map(|entry| entry.path.clone()),
                    );
                }
            }
            LibraryCommand::ConfirmDelete(path) => self.runs_confirm_delete = path,
            LibraryCommand::Refresh => self.model.refresh_runs(),
            LibraryCommand::CleanUp => {
                let targets = std::mem::take(&mut self.runs_confirm_cleanup);
                if targets.is_empty() {
                    return;
                }
                self.runs_confirm_delete = None;
                let mut deleted = 0;
                let mut errors = Vec::new();
                for path in targets {
                    match self.delete_library_recording(&path) {
                        Ok(()) => deleted += 1,
                        Err(error) => errors.push(error.to_string()),
                    }
                }
                self.model.refresh_runs();
                if deleted > 0 {
                    self.model
                        .succeed(format!("Deleted {deleted} recording(s)"));
                }
                if !errors.is_empty() {
                    self.model.fail(errors.join("\n"));
                }
            }
            LibraryCommand::Delete(path) => {
                if self.runs_confirm_delete.take().as_ref() != Some(&path) {
                    return;
                }
                match self.delete_library_recording(&path) {
                    Ok(()) => {
                        self.model.refresh_runs();
                        let name = path.file_name().map_or_else(
                            || path.display().to_string(),
                            |name| name.to_string_lossy().into_owned(),
                        );
                        self.model.succeed(format!("Deleted {name}"));
                    }
                    Err(error) => self.model.fail(error),
                }
            }
        }
    }

    fn delete_library_recording(&mut self, path: &Path) -> Result<(), crate::HubError> {
        if !self.model.runs.iter().any(|entry| entry.path == path) {
            return Err("Recording is no longer in the current project library".into());
        }
        if self.model.field.capture_state(path).is_some() {
            return Err("Close the Field session before deleting its recording".into());
        }
        std::fs::remove_file(path)
            .map_err(|error| format!("Could not delete {}: {error}", path.display()))?;
        self.model.field.close_recordings_at(path);
        Ok(())
    }
}
