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

        self.header(ctx);
        self.workspace_tabs(ctx);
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
                        self.field_view(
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
                    ui.label(RichText::new("OZTON HUB").font(theme::display_font(17.0)));
                    if ui.available_width() > 440.0 {
                        ui.separator();
                        self.file_menu(ui);
                    }
                    ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                        if self.deployment.busy() {
                            if ui.button("Cancel").clicked() {
                                self.deployment.cancel();
                            }
                        } else {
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
                        }
                        if ui
                            .add_enabled(
                                !self.busy() && !self.field.usb_active(),
                                eg::Button::new("Close Project").min_size(eg::vec2(96.0, 30.0)),
                            )
                            .on_hover_text("Return to project launcher")
                            .clicked()
                        {
                            self.close_project();
                        }
                        if ui.available_width() > 210.0 {
                            let label = self
                                .project
                                .as_ref()
                                .map(|project| project.name.as_str())
                                .unwrap_or("No project");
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
                        ui.spacing_mut().item_spacing.x = 4.0;
                        ui.spacing_mut().button_padding = eg::vec2(10.0, 4.0);
                        let widgets = &mut ui.visuals_mut().widgets;
                        widgets.inactive.weak_bg_fill = eg::Color32::TRANSPARENT;
                        widgets.inactive.bg_stroke = eg::Stroke::NONE;
                        for &page in &Page::ALL {
                            if ui
                                .selectable_label(
                                    self.page == page,
                                    RichText::new(page.label()).strong(),
                                )
                                .on_hover_text(page.help())
                                .clicked()
                            {
                                self.page = page;
                            }
                        }
                        if self.field.usb_active() {
                            ui.separator();
                            if ui
                                .colored_label(p.green, "● USB LIVE")
                                .interact(eg::Sense::click())
                                .clicked()
                            {
                                if let Some(id) = self.field.tabs.iter().find_map(|tab| match &tab
                                    .source
                                {
                                    crate::desktop_field::Source::Usb(live) if live.active() => {
                                        Some(tab.id)
                                    }
                                    _ => None,
                                }) {
                                    self.field.focus(id);
                                }
                                self.page = Page::Field;
                            }
                        }
                    });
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
                            .field
                            .recording()
                            .and_then(|(run, _)| run.path.file_name())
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
    desktop_feedback::progress(ui, 110.0, fraction);
}
