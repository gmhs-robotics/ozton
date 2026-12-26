//! Workspace actions and dialogs, shared by the menus and the command palette.
use crate::{desktop_shell::Page, project, App, Form};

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
    Export,
    Build,
    Run,
    Settings,
    Workspace(Page),
}

impl Action {
    pub(crate) const FILE: [Self; 7] = [
        Self::New,
        Self::Open,
        Self::Save,
        Self::CloseProject,
        Self::OpenRecording,
        Self::Import,
        Self::Export,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::New => "New robot project…",
            Self::Open => "Open project folder…",
            Self::CloseProject => "Close project",
            Self::Save => "Save project settings",
            Self::OpenRecording => "Open recording…",
            Self::Import => "Import recordings…",
            Self::Export => "Export run report…",
            Self::Build => "Build and stage firmware",
            Self::Run => "Run recording",
            Self::Settings => "Open Settings",
            Self::Workspace(page) => page.label(),
        }
    }

    pub(crate) fn enabled(self, app: &App) -> bool {
        match self {
            Self::New => !app.busy() && !app.has_changes(),
            Self::Open => !app.busy(),
            Self::CloseProject => app.project.is_some() && !app.busy() && !app.field.usb_active(),
            Self::Save => app.project.is_some() && app.dirty,
            Self::OpenRecording | Self::Import | Self::Run => {
                app.project.is_some() && !app.recordings.busy()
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
                app.save();
            }
            Self::OpenRecording => app.open_recording(),
            Self::Import => app.import_dialog(),
            Self::Export => app.export_report(),
            Self::Build => app.start_build(),
            Self::Run => app.run_recording(),
            Self::Settings => app.open_settings_requested = true,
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
        self.new_name = "New robot".into();
        self.new_drivetrain = true;
        self.show_new = true;
    }

    pub(crate) fn modal_open(&self) -> bool {
        self.show_new
            || self.pending_project.is_some()
            || self.pending_quit
            || self.command.is_some()
            || self.feedback.showing_details()
    }

    pub(crate) fn dialogs(&mut self, ui: &mut Form) {
        if self.pending_quit {
            ui.heading("Discard changes and close?");
            ui.label("Your unsaved project changes will be lost.");
            ui.dialog_actions(|ui| {
                if ui.button("Keep working") {
                    self.pending_quit = false;
                }
                if ui.destructive("Discard and close") {
                    self.exit = true;
                }
            });
        } else if let Some(path) = self.pending_project.clone() {
            ui.heading("Unsaved project settings");
            ui.label("Save your changes before opening the other project?");
            ui.dialog_actions(|ui| {
                if ui.button("Cancel") {
                    self.pending_project = None;
                }
                if ui.destructive("Discard and open") || ui.primary("Save and open") && self.save()
                {
                    self.pending_project = None;
                    self.load_project(path);
                }
            });
        } else if self.show_new {
            ui.heading("Create robot project");
            ui.text(&mut self.new_name, "Robot name");
            ui.toggle(&mut self.new_drivetrain, "Include the 28002A drivetrain");
            if self.new_drivetrain {
                ui.weak("Choose an empty folder. Drive the six-motor robot in Practice or run its autonomous routine.");
            } else {
                ui.weak(
                    "Choose an empty folder for a blank robot or select an existing Rust project.",
                );
            }
            let choose_folder = ui.dialog_actions(|ui| {
                if ui.button("Cancel") {
                    self.show_new = false;
                }
                if self.new_name.trim().is_empty() {
                    ui.enabled_action(false, "Choose folder…")
                } else {
                    ui.primary("Choose folder…")
                }
            });
            if choose_folder {
                if let Some(root) = rfd::FileDialog::new().pick_folder() {
                    let init = if self.new_drivetrain {
                        project::init_drivetrain
                    } else {
                        project::init
                    };
                    match init(&root, self.new_name.trim().into()) {
                        Ok(_) => {
                            self.show_new = false;
                            self.open_project(root);
                            self.page = Page::Robot;
                        }
                        Err(error) => {
                            self.fail(error);
                        }
                    }
                }
            }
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
