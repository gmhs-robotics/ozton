//! Top-level launcher vs Project IDE workspace tabs, global controls, and status.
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
        self.viewport = None;
        let modal = self.modal_open();
        if !modal {
            self.shortcuts(ctx);
        }

        if self.project.is_none() {
            self.launcher_header(ctx);
            if self.page == Page::Field {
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
        self.status_bar(ctx);
        self.terminal_ui(ctx);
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
            .frame(
                Frame::new()
                    .fill(p.deep)
                    .inner_margin(eg::Margin::symmetric(17, 10)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.label(RichText::new("OZTON HUB").font(theme::display_font(17.0)));
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        let (label, page) = if self.page == Page::Field {
                            ("Projects", Page::Robot)
                        } else {
                            ("Field sessions", Page::Field)
                        };
                        if ui.button(label).clicked() {
                            self.page = page;
                        }
                    });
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
                        Page::Robot => self.robot_ui(ui),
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
        if macroquad::input::is_key_pressed(macroquad::input::KeyCode::F1)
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
        if macroquad::input::is_key_pressed(macroquad::input::KeyCode::F5) {
            self.run_recording();
        }
        if self.dirty && ctx.input_mut(|input| input.consume_key(Modifiers::COMMAND, Key::S)) {
            self.save();
        }
    }

    fn project_header(&mut self, ctx: &eg::Context) {
        let p = Palette::from_ui_context(ctx);
        eg::TopBottomPanel::top("hub_header")
            .frame(
                Frame::new()
                    .fill(p.deep)
                    .stroke(eg::Stroke::new(1.0_f32, p.border))
                    .inner_margin(eg::Margin::symmetric(10, 5)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    if ui.available_width() >= 680.0 {
                        ui.label(RichText::new("OZTON HUB").font(theme::display_font(15.0)));
                    }
                    self.file_menu(ui);
                    ui.separator();
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        self.firmware_menu(ui);
                        if ui.available_width() >= 730.0 {
                            if let Some(project) = &self.project {
                                let name = &project.name;
                                ui.add_sized(
                                    [120.0, 20.0],
                                    eg::Label::new(RichText::new(name).color(p.dim)).truncate(),
                                )
                                .on_hover_text(name);
                            }
                        }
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
                        ui.with_layout(eg::Layout::left_to_right(eg::Align::Center), |ui| {
                            eg::ScrollArea::horizontal().show(ui, |ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                ui.spacing_mut().button_padding = eg::vec2(9.0, 4.0);
                                for page in Page::ALL {
                                    if ui
                                        .selectable_label(self.page == page, page.label())
                                        .on_hover_text(page.help())
                                        .clicked()
                                    {
                                        self.page = page;
                                    }
                                }
                            });
                        });
                    });
                });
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
