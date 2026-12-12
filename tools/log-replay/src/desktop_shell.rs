//! Top-level workspace tabs, global controls and status.
use eg::{Frame, Key, Modifiers, RichText};
use egui_macroquad::egui as eg;

use crate::{
    desktop_feedback,
    theme::{self, Palette},
    App,
};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Page {
    #[default]
    Home,
    Robot,
    Code,
    Planner,
    Deploy,
    Live,
    Runs,
    Replay,
    Analysis,
    Tuning,
    Settings,
}

impl Page {
    pub(crate) const ALL: [Self; 11] = [
        Self::Home,
        Self::Robot,
        Self::Code,
        Self::Planner,
        Self::Deploy,
        Self::Live,
        Self::Runs,
        Self::Replay,
        Self::Analysis,
        Self::Tuning,
        Self::Settings,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Home => "Overview",
            Self::Robot => "Robot Setup",
            Self::Code => "Code",
            Self::Planner => "Path Planner",
            Self::Deploy => "Build & Deploy",
            Self::Live => "Live",
            Self::Runs => "Recordings",
            Self::Replay => "Replay",
            Self::Analysis => "Diagnostics",
            Self::Tuning => "Tuning",
            Self::Settings => "Settings",
        }
    }

    pub(crate) fn help(self) -> &'static str {
        match self {
            Self::Home => "Open projects and preview the field",
            Self::Robot => "Configure geometry, hardware and sensors",
            Self::Code => "Edit, search, check and commit the project source",
            Self::Planner => "Author autonomous paths and export host-side Rust",
            Self::Deploy => "Review build output and transfer staged firmware",
            Self::Live => "Capture and inspect USB telemetry from a V5 Brain or paired controller",
            Self::Runs => "Browse and import recorded runs",
            Self::Replay => "Play recordings on the 3D field and inspect telemetry",
            Self::Analysis => "Review and compare recorded evidence",
            Self::Tuning => "Fit and evaluate calibration parameters",
            Self::Settings => "Change appearance and view agent connection details",
        }
    }
}

impl App {
    pub(crate) fn ui(&mut self, ctx: &eg::Context) {
        self.viewport = None;
        let modal = self.modal_open();
        if !modal {
            self.shortcuts(ctx);
        }
        self.header(ctx);
        self.workspace_tabs(ctx);
        self.status_bar(ctx);
        self.terminal_ui(ctx);
        match self.page {
            Page::Home => self.home(ctx),
            Page::Planner => {
                let scene = self
                    .project
                    .as_ref()
                    .map(|p| p.scene.clone())
                    .unwrap_or_default();
                let recording = self
                    .recordings
                    .loaded
                    .as_ref()
                    .and_then(|run| run.sessions.get(self.session))
                    .map(std::sync::Arc::as_ref);
                self.planner.sync_built(self.deployment.selected_paths());
                self.planner.ui(ctx, &scene, recording);
            }
            Page::Live => self.live_ui(ctx),
            Page::Code => self.code_ui(ctx),
            Page::Replay if self.recordings.loaded.is_some() => self.replay_ui(ctx),
            Page::Robot if self.project.is_some() && ctx.screen_rect().width() >= 760.0 => {
                eg::SidePanel::right("robot_editor")
                    .resizable(true)
                    .default_width(470.0)
                    .width_range(345.0..=625.0)
                    .show(ctx, |ui| {
                        eg::ScrollArea::vertical().show(ui, |ui| self.robot_ui(ui));
                    });
                eg::CentralPanel::default()
                    .frame(Frame::NONE.inner_margin(eg::Margin::same(16)))
                    .show(ctx, |ui| {
                        self.field_view(
                            ui,
                            "Robot preview",
                            "Orbit with right drag · Pan with middle drag · Scroll to zoom",
                            ui.available_height(),
                        )
                    });
            }
            _ => self.form_workspace(ctx),
        };
        self.dialogs(ctx);
        let obscured = self.show_new
            || self.pending_project.is_some()
            || self.pending_quit
            || self.command.is_some()
            || self.planner.confirming();
        self.feedback.show(ctx, obscured);
    }

    fn form_workspace(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default()
            .frame(Frame::central_panel(&ctx.style()).inner_margin(eg::Margin::same(22)))
            .show(ctx, |ui| {
                eg::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| match self.page {
                        Page::Robot => self.robot_ui(ui),
                        Page::Deploy => {
                            let blocked = self.build_blocked();
                            if self.deployment.ui(ui, blocked, self.live.active() || self.terminal.busy()) {
                                self.start_build();
                            }
                        }
                        Page::Runs => self.runs_ui(ui),
                        Page::Replay => self.empty_replay(ui),
                        Page::Analysis => self.analysis_ui(ui),
                        Page::Tuning => {
                            let session = self
                                .recordings
                                .loaded
                                .as_ref()
                                .and_then(|run| run.sessions.get(self.session))
                                .map(std::sync::Arc::as_ref);
                            let root = self.manifest.as_deref().and_then(|path| path.parent());
                            self.tuning.ui(ui, session, root);
                        }
                        Page::Settings => self.settings_ui(ui, ctx),
                        Page::Home | Page::Planner | Page::Live | Page::Code => unreachable!(),
                    });
            });
    }

    fn empty_replay(&mut self, ui: &mut eg::Ui) {
        theme::section(
            ui,
            "3D replay",
            "Open a recording to review robot position and telemetry on the field.",
        );
        if theme::primary(ui, "Open recording…").clicked() {
            self.open_recording();
        }
        if ui.button("Browse run library").clicked() {
            self.page = Page::Runs;
        }
    }

    fn shortcuts(&mut self, ctx: &eg::Context) {
        if macroquad::input::is_key_pressed(macroquad::input::KeyCode::F1)
            || ctx.input_mut(|i| {
                i.consume_key(Modifiers::COMMAND, Key::K)
                    || i.consume_key(Modifiers::COMMAND, Key::P)
            })
        {
            self.open_quick_actions();
        }
        if self.command.is_some() {
            return;
        }
        if ctx.input_mut(|i| {
            i.consume_key(Modifiers::COMMAND, Key::W) || i.consume_key(Modifiers::COMMAND, Key::Q)
        }) {
            self.request_close();
            return;
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::CTRL, Key::Backtick)) {
            self.terminal.toggle();
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND, Key::O))
            && !self.recordings.busy()
        {
            self.open_recording();
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::B))
            && self.build_blocked().is_none()
        {
            self.start_build();
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::U))
            && self.pipeline_blocked().is_none()
        {
            self.start_upload();
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::R))
            && self.pipeline_blocked().is_none()
        {
            self.start_run();
        }
        if macroquad::input::is_key_pressed(macroquad::input::KeyCode::F5) {
            self.run_recording();
        }
        if self.page != Page::Planner
            && self.dirty
            && ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND, Key::S))
        {
            self.save();
        }
    }

    fn header(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::top("hub_header")
            .frame(
                Frame::new()
                    .fill(p.deep)
                    .inner_margin(eg::Margin::symmetric(17, 8)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    let (rect, _) =
                        ui.allocate_exact_size(eg::vec2(28.0, 28.0), eg::Sense::hover());
                    ui.painter().rect_filled(rect, 4.0, p.accent);
                    let ink = if ui.visuals().dark_mode {
                        p.deep
                    } else {
                        eg::Color32::WHITE
                    };
                    ui.painter().text(
                        rect.center(),
                        eg::Align2::CENTER_CENTER,
                        "O",
                        theme::display_font(19.0),
                        ink,
                    );
                    ui.label(RichText::new("OZTON HUB").font(theme::display_font(17.0)));
                    if ui.available_width() > 440.0 {
                        ui.separator();
                        self.file_menu(ui);
                    }
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        let pipeline_blocked = self.pipeline_blocked();
                        let run_help = self.run_tooltip();
                        let run_btn = ui
                            .add_enabled_ui(pipeline_blocked.is_none(), |ui| {
                                theme::primary(ui, "▶  RUN")
                            })
                            .inner;
                        if run_btn
                            .on_hover_text(run_help)
                            .on_disabled_hover_text(pipeline_blocked.unwrap_or_default())
                            .clicked()
                        {
                            self.start_run();
                        }
                        let upload_help = self.upload_tooltip();
                        if ui
                            .add_enabled(
                                pipeline_blocked.is_none(),
                                eg::Button::new(RichText::new("UPLOAD").strong())
                                    .min_size(eg::vec2(72.0, 30.0)),
                            )
                            .on_hover_text(upload_help)
                            .on_disabled_hover_text(pipeline_blocked.unwrap_or_default())
                            .clicked()
                        {
                            self.start_upload();
                        }
                        let blocked = self.build_blocked();
                        if ui
                            .add_enabled(
                                blocked.is_none(),
                                eg::Button::new(RichText::new("BUILD").strong())
                                    .min_size(eg::vec2(64.0, 30.0)),
                            )
                            .on_hover_text("Build and stage firmware  (Ctrl+Shift+B)")
                            .on_disabled_hover_text(blocked.unwrap_or_default())
                            .clicked()
                        {
                            self.start_build();
                        }
                        if ui
                            .add_enabled(
                                !self.recordings.busy(),
                                eg::Button::new("REPLAY").min_size(eg::vec2(64.0, 30.0)),
                            )
                            .on_hover_text("Play a recorded run  (F5)")
                            .on_disabled_hover_text("A recording task is in progress")
                            .clicked()
                        {
                            self.run_recording();
                        }
                        if ui.available_width() > 185.0
                            && ui
                                .button("Quick actions  Ctrl+K")
                                .on_hover_text("Search workspaces and commands  (F1 / Ctrl+K)")
                                .clicked()
                        {
                            self.open_quick_actions();
                        }
                        if ui.available_width() > 160.0 {
                            let label = self
                                .project
                                .as_ref()
                                .map(|project| project.name.as_str())
                                .unwrap_or("No project selected");
                            ui.add(eg::Label::new(RichText::new(label).color(p.dim)).truncate())
                                .on_hover_text(
                                    self.manifest
                                        .as_ref()
                                        .map(|path| path.display().to_string())
                                        .unwrap_or_else(|| label.to_owned()),
                                );
                        }
                    });
                });
            });
    }

    fn workspace_tabs(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::top("workspaces")
            .frame(
                Frame::new()
                    .fill(p.panel)
                    .stroke(eg::Stroke::new(1.0_f32, p.border))
                    .inner_margin(eg::Margin::symmetric(13, 5)),
            )
            .show(ctx, |ui| {
                eg::ScrollArea::horizontal().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        ui.spacing_mut().button_padding = eg::vec2(10.0, 4.0);
                        let widgets = &mut ui.visuals_mut().widgets;
                        widgets.inactive.weak_bg_fill = eg::Color32::TRANSPARENT;
                        widgets.inactive.bg_stroke = eg::Stroke::NONE;
                        for (label, pages) in [
                            ("Robot", &[Page::Home, Page::Robot][..]),
                            ("Code", &[Page::Code][..]),
                            ("Plan", &[Page::Planner][..]),
                            ("Telemetry", &[Page::Live, Page::Runs, Page::Replay, Page::Analysis, Page::Tuning][..]),
                        ] {
                            let selected = pages.contains(&self.page);
                            if ui.selectable_label(selected, RichText::new(label).strong()).clicked() && !selected {
                                self.page = pages[0];
                            }
                        }
                        if ui.selectable_label(self.page == Page::Deploy, RichText::new("Deploy").strong()).clicked() {
                            self.page = Page::Deploy;
                        }
                        if ui.selectable_label(self.page == Page::Settings, RichText::new("Settings").strong()).clicked() {
                            self.page = Page::Settings;
                        }
                        let sub_pages: &[Page] = match self.page {
                            Page::Home | Page::Robot => &[Page::Home, Page::Robot],
                            Page::Live | Page::Runs | Page::Replay | Page::Analysis | Page::Tuning =>
                                &[Page::Live, Page::Runs, Page::Replay, Page::Analysis, Page::Tuning],
                            _ => &[],
                        };
                        if !sub_pages.is_empty() {
                            ui.separator();
                            for &page in sub_pages {
                                if ui.selectable_label(self.page == page, page.label()).on_hover_text(page.help()).clicked() {
                                    self.page = page;
                                }
                            }
                        }
                        if self.live.active() {
                            ui.separator();
                            if ui.colored_label(p.green, "● USB LIVE").interact(eg::Sense::click()).clicked() {
                                self.page = Page::Live;
                            }
                        }
                    })
                });
            });
    }

    fn status_bar(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::bottom("status")
            .frame(
                Frame::new()
                    .fill(p.panel)
                    .stroke(eg::Stroke::new(1.0_f32, p.border))
                    .inner_margin(eg::Margin::symmetric(15, 4)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if let Some(task) = self.deployment.progress() {
                        status_task(ui, task, self.deployment.fraction());
                    }
                    if let Some((task, progress)) = self.recordings.progress() {
                        status_task(ui, task, progress);
                    }
                    if !self.busy() {
                        if self.has_changes() {
                            ui.colored_label(p.yellow, "Unsaved changes");
                        } else {
                            ui.label(RichText::new("Local workspace").small().color(p.dim));
                        }
                    }
                    self.terminal_toggle(ui);
                    self.feedback.status(ui);
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        let recording = self
                            .recordings
                            .loaded
                            .as_ref()
                            .and_then(|run| run.path.file_name())
                            .map(|name| name.to_string_lossy());
                        ui.add(
                            eg::Label::new(
                                RichText::new(recording.as_deref().unwrap_or("VEX V5"))
                                    .small()
                                    .color(p.dim),
                            )
                            .truncate(),
                        );
                    });
                });
            });
    }
}

fn status_task(ui: &mut eg::Ui, label: &str, fraction: Option<f32>) {
    ui.label(eg::RichText::new(label).small());
    desktop_feedback::progress(ui, 92.0, fraction);
}
