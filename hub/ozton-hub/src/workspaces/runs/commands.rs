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
                .any(|entry| !hub.model.field.capture_active(&entry.path)),
            Self::ConfirmDelete(Some(path)) | Self::Delete(path) => {
                hub.model.runs.iter().any(|entry| entry.path == *path)
                    && !hub.model.field.capture_active(path)
            }
            _ => true,
        }
    }
}

impl Hub {
    pub(crate) fn dispatch_recording_library(&mut self, action: LibraryCommand) {
        match action {
            LibraryCommand::ConfirmCleanUp(confirm) => self.settings.runs_confirm_cleanup = confirm,
            LibraryCommand::ConfirmDelete(path) => self.runs_confirm_delete = path,
            LibraryCommand::Refresh => self.model.refresh_runs(),
            LibraryCommand::CleanUp => {
                if !std::mem::take(&mut self.settings.runs_confirm_cleanup) {
                    return;
                }
                self.runs_confirm_delete = None;
                let targets: Vec<_> = self
                    .model
                    .runs
                    .iter()
                    .filter(|entry| !self.model.field.capture_active(&entry.path))
                    .map(|entry| entry.path.clone())
                    .collect();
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
        if self.model.field.capture_active(path) {
            return Err("Stop the capture before deleting its recording".into());
        }
        std::fs::remove_file(path)
            .map_err(|error| format!("Could not delete {}: {error}", path.display()))?;
        self.model.field.close_recordings_at(path);
        Ok(())
    }
}
