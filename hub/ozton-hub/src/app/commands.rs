//! Workspace actions and dialogs, shared by the menus and the command palette.
use crate::{App, Form};

#[derive(Clone, Copy)]
pub(crate) enum Action {
    New,
    Open,
    CloseProject,
    Save,
    OpenRecording,
    Import,
    Export,
    Build,
    Run,
}

impl Action {
    pub(crate) fn enabled(self, app: &App) -> bool {
        match self {
            Self::New => !app.busy() && !app.has_changes() && !app.recordings_active(),
            Self::Open => !app.busy(),
            Self::CloseProject => app.project.is_some() && !app.busy(),
            Self::Save => app.project.is_some() && app.has_changes() && !app.busy(),
            Self::OpenRecording => !app.recordings.busy(),
            Self::Import | Self::Run => app.project.is_some() && !app.recordings.busy(),
            Self::Export => app.project.is_some() && app.field.recording().is_some(),
            Self::Build => app.build_blocked().is_none(),
        }
    }

    pub(crate) fn run(self, app: &mut App) {
        match self {
            Self::New => app.new_project(),
            Self::Open => app.pick_project(),
            Self::CloseProject => app.close_project(),
            Self::Save => {
                app.save_changes();
            }
            Self::OpenRecording => app.open_recording(),
            Self::Import => app.import_dialog(),
            Self::Export => app.export_report(),
            Self::Build => app.start_build(),
            Self::Run => app.run_recording(),
        }
    }
}

impl App {
    pub(crate) fn open_quick_actions(&mut self) {
        self.palette_open = true;
    }

    pub(crate) fn pick_project(&mut self) {
        if let Some(path) = rfd::FileDialog::new().pick_folder() {
            self.open_project(path);
        }
    }

    pub(crate) fn new_project(&mut self) {
        if !Action::New.enabled(self) {
            self.fail("Save project changes and finish active tasks before creating a project");
            return;
        }
        self.creation = Some(Default::default());
    }

    pub(crate) fn creating_project(&self) -> bool {
        self.creation
            .as_ref()
            .is_some_and(|dialog| dialog.writing())
    }

    pub(crate) fn modal_open(&self) -> bool {
        self.creation.is_some()
            || self.transition.is_some()
            || self.palette_open
            || self.export.is_some()
            || self.feedback.showing_details()
    }

    pub(crate) fn dialogs(&mut self, ui: &mut Form) {
        if let Some(target) = self.transition.clone() {
            self.transition_dialog(target, ui);
        } else if let Some(dialog) = &mut self.creation {
            if dialog.dialog(ui) {
                self.creation = None;
            }
        } else if self.export.is_some() {
            self.export_dialog(ui);
        } else {
            self.feedback.details(ui);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn open_recording_is_available_without_a_project() {
        let app = App::default();
        assert!(Action::OpenRecording.enabled(&app));
        assert!(!Action::Import.enabled(&app));
    }
}
