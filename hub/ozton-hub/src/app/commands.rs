//! Workspace actions and dialogs, shared by the menus and the command palette.
use crate::{shell::Page, App, Form};

#[derive(Default)]
pub(crate) struct QuickActions {
    query: String,
}

#[derive(Clone, Copy)]
pub(crate) enum Action {
    New,
    Open,
    CloseProject,
    Save,
    OpenRecording,
    Import,
    ExportBlender,
    Export,
    Build,
    Run,
    Settings,
    Workspace(Page),
}

impl Action {
    pub(crate) const FILE: [Self; 8] = [
        Self::New,
        Self::Open,
        Self::Save,
        Self::CloseProject,
        Self::OpenRecording,
        Self::Import,
        Self::ExportBlender,
        Self::Export,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::New => "New robot project…",
            Self::Open => "Open project folder…",
            Self::CloseProject => "Close project",
            Self::Save => "Save changes",
            Self::OpenRecording => "Open recording…",
            Self::Import => "Import recordings…",
            Self::ExportBlender => "Export to Blender…",
            Self::Export => "Export run report…",
            Self::Build => "Build and stage firmware",
            Self::Run => "Run recording",
            Self::Settings => "Open Settings",
            Self::Workspace(page) => page.label(),
        }
    }

    pub(crate) fn enabled(self, app: &App) -> bool {
        match self {
            Self::New => !app.busy() && !app.has_changes() && !app.recordings_active(),
            Self::Open => !app.busy(),
            Self::CloseProject => app.project.is_some() && !app.busy(),
            Self::Save => app.project.is_some() && app.has_changes() && !app.busy(),
            Self::OpenRecording | Self::Import | Self::Run => {
                app.project.is_some() && !app.recordings.busy()
            }
            Self::ExportBlender => {
                !app.recordings.busy()
                    && app
                        .field
                        .tabs
                        .iter()
                        .any(|tab| Some(tab.id) == app.field.active && tab.has_route_history())
            }
            Self::Export => app.project.is_some() && app.field.recording().is_some(),
            Self::Build => app.build_blocked().is_none(),
            Self::Settings => true,
            Self::Workspace(_) => app.project.is_some(),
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
            Self::ExportBlender => {
                if let Some(id) = app.field.active {
                    app.open_export(id);
                }
            }
            Self::Export => app.export_report(),
            Self::Build => app.start_build(),
            Self::Run => app.run_recording(),
            Self::Settings => {
                app.open_settings_requested =
                    Some(crate::workspaces::settings::SettingsSection::General)
            }
            Self::Workspace(page) => app.page = page,
        }
    }
}

impl App {
    pub(crate) fn open_quick_actions(&mut self) {
        self.command = Some(QuickActions::default());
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
            || self.command.is_some()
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
        } else if let Some(mut quick) = self.command.take() {
            ui.heading("Quick actions");
            ui.search(&mut quick.query, "Find a command…");
            let filter = quick.query.to_lowercase();
            for action in Page::ALL
                .into_iter()
                .map(Action::Workspace)
                .chain(Action::FILE)
                .chain([Action::Build, Action::Run, Action::Settings])
            {
                if action.label().to_lowercase().contains(&filter)
                    && action.enabled(self)
                    && ui.button(action.label())
                {
                    action.run(self);
                    return;
                }
            }
            if !ui.button("Dismiss") {
                self.command = Some(quick);
            }
        } else {
            self.feedback.details(ui);
        }
    }
}
