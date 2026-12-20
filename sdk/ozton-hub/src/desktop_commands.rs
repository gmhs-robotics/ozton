//! Workspace actions and dialogs, shared by the menus and the command palette.
use egui_macroquad::egui as eg;

use crate::{desktop_shell::Page, project, theme, App};

#[derive(Default)]
pub(crate) struct QuickActions {
    query: String,
    focused: bool,
}

#[derive(Clone, Copy)]
enum Action {
    New,
    Open,
    CloseProject,
    Save,
    OpenRecording,
    Import,
    Export,
    Build,
    Run,
    Workspace(Page),
}

impl Action {
    const FILE: [Self; 7] = [
        Self::New,
        Self::Open,
        Self::Save,
        Self::CloseProject,
        Self::OpenRecording,
        Self::Import,
        Self::Export,
    ];

    fn label(self) -> &'static str {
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
            Self::Workspace(page) => page.label(),
        }
    }

    fn enabled(self, app: &App) -> bool {
        match self {
            Self::New => !app.busy() && !app.dirty && !app.description.has_changes(),
            Self::Open => !app.busy(),
            Self::CloseProject => app.project.is_some() && !app.busy() && !app.field.usb_active(),
            Self::Save => app.project.is_some() && app.dirty,
            Self::OpenRecording | Self::Import | Self::Run => {
                app.project.is_some() && !app.recordings.busy()
            }
            Self::Export => app.project.is_some() && app.field.recording().is_some(),
            Self::Build => app.build_blocked().is_none(),
            Self::Workspace(_) => app.project.is_some(),
        }
    }

    fn run(self, app: &mut App) {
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
        self.show_new = true;
    }

    pub(crate) fn file_menu(&mut self, ui: &mut eg::Ui) {
        ui.menu_button("File", |ui| {
            for action in Action::FILE {
                if ui
                    .add_enabled(
                        action.enabled(self),
                        eg::Button::new(action.label()).frame(false),
                    )
                    .clicked()
                {
                    ui.close_menu();
                    action.run(self);
                }
            }
        });
    }

    pub(crate) fn modal_open(&self) -> bool {
        self.show_new
            || self.pending_project.is_some()
            || self.pending_quit
            || self.command.is_some()
            || self.feedback.showing_details()
    }

    pub(crate) fn dialogs(&mut self, ctx: &eg::Context) {
        if self.pending_quit {
            let modal = eg::Modal::new(eg::Id::new("unsaved_quit")).show(ctx, |ui| {
                ui.set_width(405.0);
                ui.heading("Close with unsaved changes?");
                ui.label("Closing Ozton Hub will discard the current edits.");
                ui.horizontal(|ui| {
                    if ui.button("Keep working").clicked() {
                        self.pending_quit = false;
                    }
                    if ui.button("Discard and close").clicked() {
                        self.exit = true;
                    }
                });
            });
            if modal.should_close() {
                self.pending_quit = false;
            }
        } else if let Some(path) = self.pending_project.clone() {
            let modal = eg::Modal::new(eg::Id::new("unsaved_project")).show(ctx, |ui| {
                ui.set_width(425.0);
                ui.heading("Unsaved project settings");
                ui.label("Save your changes before switching projects?");
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        self.pending_project = None;
                    }
                    if ui.button("Discard and open").clicked() {
                        self.pending_project = None;
                        self.load_project(path.clone());
                    }
                    if theme::primary(ui, "Save and open").clicked() && self.save() {
                        self.pending_project = None;
                        self.load_project(path);
                    }
                });
            });
            if modal.should_close() {
                self.pending_project = None;
            }
        } else if self.show_new {
            let modal = eg::Modal::new(eg::Id::new("new_robot")).show(ctx, |ui| {
                ui.set_width(410.0);
                ui.heading("Create robot project");
                ui.label("Add Ozton project settings to an existing Rust application folder.");
                ui.label("Robot name");
                ui.add(eg::TextEdit::singleline(&mut self.new_name).desired_width(f32::INFINITY));
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        self.show_new = false;
                    }
                    ui.add_enabled_ui(!self.new_name.trim().is_empty(), |ui| {
                        theme::primary(ui, "Choose folder…")
                    })
                    .inner
                    .clicked()
                })
                .inner
            });
            if modal.should_close() {
                self.show_new = false;
            }
            if modal.inner {
                if let Some(root) = rfd::FileDialog::new().pick_folder() {
                    match project::init(&root, self.new_name.trim().into()) {
                        Ok(_) => {
                            self.show_new = false;
                            self.open_project(root);
                            self.page = Page::Robot;
                        }
                        Err(error) => {
                            self.show_new = false;
                            self.fail(error);
                        }
                    }
                }
            }
        } else if self.command.is_some() {
            self.command_palette(ctx);
        }
    }

    fn command_palette(&mut self, ctx: &eg::Context) {
        let mut quick = self.command.take().unwrap_or_default();
        let frame = eg::Frame::popup(&ctx.style()).inner_margin(eg::Margin::same(16));
        let modal = eg::Modal::new(eg::Id::new("quick_actions"))
            .frame(frame)
            .show(ctx, |ui| {
                ui.set_width(440.0_f32.min(ctx.screen_rect().width() - 48.0).max(160.0));
                ui.heading("Quick actions");
                let search = ui.add(
                    eg::TextEdit::singleline(&mut quick.query)
                        .id(eg::Id::new("quick_actions_search"))
                        .hint_text("Search workspaces and commands")
                        .desired_width(f32::INFINITY),
                );
                if !quick.focused && search.enabled() {
                    search.request_focus();
                    quick.focused = true;
                }
                let filter = quick.query.trim().to_lowercase();
                let actions = Page::ALL
                    .into_iter()
                    .map(Action::Workspace)
                    .chain(Action::FILE)
                    .chain([Action::Build, Action::Run]);
                let mut matches = actions
                    .filter(|action| {
                        action.enabled(self) && action.label().to_lowercase().contains(&filter)
                    })
                    .peekable();
                let enter = ctx.input(|input| input.key_pressed(eg::Key::Enter));
                if enter && (search.has_focus() || search.lost_focus()) {
                    return matches.next();
                }
                if matches.peek().is_none() {
                    ui.weak("No matching actions");
                }
                eg::ScrollArea::vertical()
                    .max_height(280.0)
                    .show(ui, |ui| {
                        for action in matches {
                            let help = match action {
                                Action::Workspace(page) => page.help(),
                                _ => "",
                            };
                            if ui
                                .add_sized(
                                    [ui.available_width(), 30.0],
                                    eg::Button::new(action.label()).frame(false),
                                )
                                .on_hover_text(help)
                                .clicked()
                            {
                                return Some(action);
                            }
                        }
                        None
                    })
                    .inner
            });
        if let Some(action) = modal.inner {
            action.run(self);
        } else if !modal.should_close() {
            self.command = Some(quick);
        }
    }
}
