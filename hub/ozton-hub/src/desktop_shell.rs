//! Top-level launcher vs Project IDE workspace tabs, global controls, and status.
use eg::{Frame, Key, Modifiers, RichText};
use eframe::egui as eg;

use crate::{
    desktop_feedback,
    theme::{self, Palette},
    App,
};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Page {
    #[default]
    Robot,
    Field,
    Runs,
    Analysis,
    Tuning,
    Deploy,
    Settings,
}

impl Page {
    pub(crate) const ALL: [Self; 7] = [
        Self::Robot,
        Self::Field,
        Self::Runs,
        Self::Analysis,
        Self::Tuning,
        Self::Deploy,
        Self::Settings,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Robot => "Robot",
            Self::Field => "Field",
            Self::Runs => "Recordings",
            Self::Analysis => "Diagnostics",
            Self::Tuning => "Tuning",
            Self::Deploy => "Deploy",
            Self::Settings => "Settings",
        }
    }

    pub(crate) fn help(self) -> &'static str {
        match self {
            Self::Robot => "Configure robot geometry, hardware devices, and sensor mounts",
            Self::Field => "View and tile live USB, camera, simulation and replay sessions",
            Self::Runs => "Browse, import, and delete recorded runs",
            Self::Analysis => "Review and compare recorded evidence",
            Self::Tuning => "Fit calibration, response, and coast-stopping parameters",
            Self::Deploy => "Build release firmware and upload over USB/controller",
            Self::Settings => "Change appearance and view agent MCP connection details",
        }
    }
}

impl App {
    pub(crate) fn ui(&mut self, ctx: &eg::Context) {
        self.poll_robot_sim_config();
        self.viewport = None;
        let modal = self.modal_open();
        if !modal {
            self.shortcuts(ctx);
        }

        if self.project.is_none() {
            self.launcher_header(ctx);
            if self.page == Page::Field {
                let layout = theme::responsive_layout(ctx.screen_rect().width());
                if layout.show_nav {
                    self.navigator_sidebar(ctx);
                }
                self.field_workspace_ui(ctx);
            } else {
                self.launcher(ctx);
            }
            self.dialogs(ctx);
            let obscured = self.show_new
                || self.pending_project.is_some()
                || self.pending_quit
                || self.command.is_some();
            self.feedback.show(ctx, obscured);
            return;
        }

        self.project_header(ctx);
        if self.page != Page::Field || self.busy() || self.has_changes() {
            self.status_bar(ctx);
        }
        self.terminal_ui(ctx);
        let layout = theme::responsive_layout(ctx.screen_rect().width());
        if layout.show_nav {
            self.navigator_sidebar(ctx);
        }
        match self.page {
            Page::Field => self.field_workspace_ui(ctx),
            Page::Robot if ctx.screen_rect().width() >= 760.0 => {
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
                        self.robot_view(
                            ui,
                            "Robot preview",
                            "Orbit with right drag · Pan with middle drag · Scroll to zoom",
                            ui.available_height(),
                        );
                    });
            }
            _ => self.form_workspace(ctx),
        };
        self.dialogs(ctx);
        let obscured = self.show_new
            || self.pending_project.is_some()
            || self.pending_quit
            || self.command.is_some();
        self.feedback.show(ctx, obscured);
    }

    fn launcher_header(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::top("launcher_header")
            .exact_height(48.0)
            .frame(
                Frame::new()
                    .fill(p.panel)
                    .stroke(eg::Stroke::new(1.0_f32, p.border))
                    .inner_margin(eg::Margin::symmetric(16, 8)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    let (mark_rect, _) = ui.allocate_exact_size(eg::vec2(24.0, 24.0), eg::Sense::hover());
                    theme::draw_mark(ui.painter(), mark_rect, p.text);
                    ui.add_space(6.0);
                    ui.label(RichText::new("Ozton Hub").size(16.0).strong().color(p.text));
                    if self.page == Page::Field {
                        ui.add_space(12.0);
                        if theme::v2_button(ui, "Projects", theme::ButtonVariant::Secondary)
                            .clicked()
                        {
                            self.page = Page::Robot;
                        }
                        ui.menu_button(
                            RichText::new("+ Source").size(14.0).strong().color(p.text),
                            |ui| {
                                if ui.button("USB robot").clicked() {
                                    self.field
                                        .add(crate::desktop_field::Source::Usb(Default::default()));
                                    ui.close_menu();
                                }
                                if ui
                                    .add_enabled(!self.recordings.busy(), eg::Button::new("Replay…"))
                                    .clicked()
                                {
                                    self.open_recording();
                                    ui.close_menu();
                                }
                                ui.separator();
                                ui.menu_button("Camera (Companion)", |ui| {
                                    self.field.companion_menu(ui);
                                });
                            },
                        );
                    }
                });
            });
    }

    fn form_workspace(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default()
            .frame(Frame::central_panel(&ctx.style()).inner_margin(eg::Margin::same(22)))
            .show(ctx, |ui| {
                eg::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| match self.page {
                        Page::Robot => {
                            self.robot_view(
                                ui,
                                "Robot preview",
                                "Orbit with right drag · Pan with middle drag · Scroll to zoom",
                                310.0,
                            );
                            self.robot_ui(ui);
                        }
                        Page::Deploy => {
                            let blocked = self.build_blocked();
                            if self.deployment.ui(
                                ui,
                                blocked,
                                self.field.usb_active() || self.terminal.busy(),
                            ) {
                                self.start_build();
                            }
                        }
                        Page::Runs => self.runs_ui(ui),
                        Page::Analysis => self.analysis_ui(ui),
                        Page::Tuning => {
                            let recording = self.field.recording();
                            let session = recording
                                .and_then(|(run, index)| run.sessions.get(index))
                                .map(std::sync::Arc::as_ref);
                            let loaded_log = recording.map(|(run, _)| run.path.as_path());
                            let root = self.manifest.as_deref().and_then(|path| path.parent());
                            if let Some(params) = self.tuning.ui(ui, session, root, loaded_log) {
                                if let Some(r) = root {
                                    self.sim_config.reload(r);
                                }
                                #[cfg(unix)]
                                for sim in self.field.sims() {
                                    sim.load_params(params);
                                }
                            }
                        }
                        Page::Settings => self.settings_ui(ui, ctx),
                        Page::Field => unreachable!(),
                    });
            });
    }

    fn shortcuts(&mut self, ctx: &eg::Context) {
        if self.command.is_some() {
            return;
        }
        if ctx.input_mut(|i| {
            i.consume_key(Modifiers::COMMAND, Key::W) || i.consume_key(Modifiers::COMMAND, Key::Q)
        }) {
            self.request_close();
            return;
        }
        if self.project.is_none() {
            return;
        }
        if ctx.input(|i| i.key_pressed(Key::F1))
            || ctx.input_mut(|i| {
                i.consume_key(Modifiers::COMMAND, Key::K)
                    || i.consume_key(Modifiers::COMMAND, Key::P)
            })
        {
            self.open_quick_actions();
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
        if ctx.input(|i| i.key_pressed(Key::F5)) {
            self.run_recording();
        }
        if self.dirty && ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND, Key::S)) {
            self.save();
        }
    }

    fn project_header(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        let layout = theme::responsive_layout(ctx.screen_rect().width());
        eg::TopBottomPanel::top("hub_header")
            .exact_height(48.0)
            .frame(
                Frame::new()
                    .fill(p.panel)
                    .stroke(eg::Stroke::new(1.0_f32, p.border))
                    .inner_margin(eg::Margin::symmetric(16, 8)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    let (mark_rect, _) =
                        ui.allocate_exact_size(eg::vec2(24.0, 24.0), eg::Sense::hover());
                    theme::draw_mark(ui.painter(), mark_rect, p.text);
                    ui.add_space(4.0);
                    if ui.available_width() >= 680.0 {
                        ui.label(RichText::new("Ozton Hub").size(16.0).strong().color(p.text));
                    }
                    if let Some(project) = &self.project {
                        let name = &project.name;
                        ui.label(RichText::new(format!("/  {name}")).size(14.0).color(p.muted))
                            .on_hover_text(name);
                    }
                    self.file_menu(ui);
                    if !layout.show_nav {
                        ui.menu_button("Navigate", |ui| {
                            for page in Page::ALL {
                                if ui.selectable_label(self.page == page, page.label()).clicked() {
                                    self.page = page;
                                    ui.close_menu();
                                }
                            }
                        });
                    }
                    ui.separator();

                    // Primary command cluster: Build, Upload, + Source
                    if self.deployment.busy() {
                        if theme::v2_button(ui, "Cancel", theme::ButtonVariant::Danger).clicked() {
                            self.deployment.cancel();
                        }
                    } else {
                        let build_blocked = self.build_blocked();
                        if ui
                            .add_enabled_ui(build_blocked.is_none(), |ui| {
                                theme::v2_button(ui, "Build", theme::ButtonVariant::Secondary)
                            })
                            .inner
                            .on_hover_text("Ctrl+Shift+B")
                            .on_disabled_hover_text(build_blocked.unwrap_or_default())
                            .clicked()
                        {
                            self.start_build();
                        }
                        let upload_blocked = self.pipeline_blocked();
                        if ui
                            .add_enabled_ui(upload_blocked.is_none(), |ui| {
                                theme::v2_button(ui, "Upload", theme::ButtonVariant::Secondary)
                            })
                            .inner
                            .on_hover_text(self.upload_tooltip())
                            .on_disabled_hover_text(upload_blocked.unwrap_or_default())
                            .clicked()
                        {
                            self.start_upload();
                        }
                    }
                    ui.menu_button("+ Source", |ui| {
                        if ui.button("USB robot").clicked() {
                            self.field.add(crate::desktop_field::Source::Usb(Default::default()));
                            self.page = Page::Field;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(!self.recordings.busy(), eg::Button::new("Replay…"))
                            .clicked()
                        {
                            self.page = Page::Field;
                            self.open_recording();
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(self.project.is_some(), eg::Button::new("Simulation"))
                            .clicked()
                        {
                            self.field
                                .add(crate::desktop_field::Source::Simulation(Default::default()));
                            self.page = Page::Field;
                            ui.close_menu();
                        }
                        ui.separator();
                        ui.menu_button("Camera (Companion)", |ui| {
                            self.field.companion_menu(ui);
                        });
                    });

                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        if ui
                            .add(
                                eg::Button::new(
                                    RichText::new("F1  Actions").size(14.0).color(p.text),
                                )
                                .frame(false),
                            )
                            .clicked()
                        {
                            self.open_quick_actions();
                        }
                        self.firmware_menu(ui);
                        if let Some(id) = self.field.tabs.iter().find_map(|tab| match &tab.source {
                            crate::desktop_field::Source::Usb(live) if live.active() => {
                                Some(tab.id)
                            }
                            _ => None,
                        }) {
                            if ui
                                .colored_label(p.green, "● USB")
                                .interact(eg::Sense::click())
                                .on_hover_text("Focus the active USB capture")
                                .clicked()
                            {
                                self.field.focus(id);
                                self.page = Page::Field;
                            }
                        }
                    });
                });
            });
    }

    fn navigator_sidebar(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::SidePanel::left("ozton_navigator")
            .resizable(true)
            .default_width(240.0)
            .width_range(200.0..=320.0)
            .frame(
                Frame::new()
                    .fill(p.bg)
                    .stroke(eg::Stroke::new(1.0_f32, p.border))
                    .inner_margin(eg::Margin::symmetric(8, 12)),
            )
            .show(ctx, |ui| {
                ui.label(RichText::new("PROJECT").size(12.0).strong().color(p.muted));
                ui.add_space(6.0);
                if self.project.is_some() {
                    for (page, label) in [
                        (Page::Robot, "Robot setup"),
                        (Page::Deploy, "Build & deploy"),
                        (Page::Runs, "Recordings"),
                        (Page::Analysis, "Diagnostics"),
                        (Page::Tuning, "Tuning"),
                        (Page::Field, "Viewer"),
                    ] {
                        if theme::nav_row(ui, label, self.page == page)
                            .on_hover_text(page.help())
                            .clicked()
                        {
                            self.page = page;
                        }
                    }
                } else {
                    if theme::nav_row(ui, "Projects", self.page != Page::Field).clicked() {
                        self.page = Page::Robot;
                    }
                    if theme::nav_row(ui, "Viewer", self.page == Page::Field).clicked() {
                        self.page = Page::Field;
                    }
                }
                ui.add_space(20.0);
                ui.label(
                    RichText::new("OPEN SESSIONS")
                        .size(12.0)
                        .strong()
                        .color(p.muted),
                );
                ui.add_space(6.0);
                let mut clicked_session = None;
                eg::ScrollArea::vertical()
                    .id_salt("nav_open_sessions")
                    .max_height((ui.available_height() - 48.0).max(60.0))
                    .show(ui, |ui| {
                        if self.field.tabs.is_empty() {
                            ui.label(RichText::new("No open sessions").size(13.0).color(p.dim));
                        }
                        for tab in &self.field.tabs {
                            let selected =
                                self.page == Page::Field && self.field.active == Some(tab.id);
                            let kind_label = match &tab.source {
                                crate::desktop_field::Source::Replay { .. } => "Replay",
                                crate::desktop_field::Source::Camera(_) => "Camera",
                                crate::desktop_field::Source::Usb(_) => "USB",
                                crate::desktop_field::Source::Simulation(_) => "Simulation",
                            };
                            let row_label = format!("{kind_label} · {}", tab.title());
                            if theme::nav_row(ui, &row_label, selected).clicked() {
                                clicked_session = Some(tab.id);
                            }
                        }
                    });
                if let Some(id) = clicked_session {
                    self.field.focus(id);
                    self.page = Page::Field;
                }
                if self.project.is_some() {
                    ui.with_layout(eg::Layout::bottom_up(eg::Align::LEFT), |ui| {
                        if theme::nav_row(ui, "Settings", self.page == Page::Settings).clicked() {
                            self.page = Page::Settings;
                        }
                    });
                }
            });
    }

    fn firmware_menu(&mut self, ui: &mut eg::Ui) {
        if self.deployment.busy() {
            if ui.button("Cancel firmware task").clicked() {
                self.deployment.cancel();
            }
            return;
        }
        ui.menu_button("Firmware", |ui| {
            let build_blocked = self.build_blocked();
            if ui
                .add_enabled(build_blocked.is_none(), eg::Button::new("Build and stage"))
                .on_hover_text("Ctrl+Shift+B")
                .on_disabled_hover_text(build_blocked.unwrap_or_default())
                .clicked()
            {
                self.start_build();
                ui.close_menu();
            }
            let blocked = self.pipeline_blocked();
            if ui
                .add_enabled(blocked.is_none(), eg::Button::new("Build and upload"))
                .on_hover_text(self.upload_tooltip())
                .on_disabled_hover_text(blocked.unwrap_or_default())
                .clicked()
            {
                self.start_upload();
                ui.close_menu();
            }
            if ui
                .add_enabled(blocked.is_none(), eg::Button::new("Build, upload, and run"))
                .on_hover_text(self.run_tooltip())
                .on_disabled_hover_text(blocked.unwrap_or_default())
                .clicked()
            {
                self.start_run();
                ui.close_menu();
            }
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
                    if !self.busy() && self.has_changes() {
                        ui.colored_label(p.yellow, "Unsaved changes");
                    }
                    self.terminal_toggle(ui);
                    self.feedback.status(ui);
                });
            });
    }
}

fn status_task(ui: &mut eg::Ui, label: &str, fraction: Option<f32>) {
    ui.label(eg::RichText::new(label).small());
    desktop_feedback::progress(ui, 110.0, fraction);
}
