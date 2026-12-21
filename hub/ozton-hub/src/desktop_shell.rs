//! Shared application frame, workspace routing and keyboard commands.
mod commands;
mod header;
use eframe::egui as eg;
use eg::Frame;

use crate::{desktop_feedback, theme::Palette, App};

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
            Self::Deploy => "Firmware",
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

        self.header(ctx);
        if self.project.is_some() {
            if self.busy() || self.has_changes() {
                self.status_bar(ctx);
            }
            self.terminal_ui(ctx);
        }
        match self.page {
            Page::Field => self.field_workspace_ui(ctx),
            Page::Settings => self.form_workspace(ctx),
            _ if self.project.is_none() => self.launcher(ctx),
            Page::Robot if ctx.screen_rect().width() >= 800.0 => {
                eg::SidePanel::right("robot_editor")
                    .resizable(true)
                    .default_width(408.0)
                    .width_range(352.0..=(ctx.screen_rect().width() - 440.0).min(560.0))
                    .frame(
                        Frame::new()
                            .fill(Palette::from_ui_context(ctx).panel)
                            .inner_margin(12),
                    )
                    .show(ctx, |ui| {
                        eg::ScrollArea::vertical().show(ui, |ui| self.robot_ui(ui));
                    });
                eg::CentralPanel::default()
                    .frame(Frame::NONE.fill(Palette::from_ui_context(ctx).deep))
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

    fn form_workspace(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default()
            .frame(Frame::central_panel(&ctx.style()).inner_margin(eg::Margin::same(16)))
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
                            self.firmware_pipeline(ui);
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
                });
            });
    }
}

fn status_task(ui: &mut eg::Ui, label: &str, fraction: Option<f32>) {
    ui.label(eg::RichText::new(label).small());
    desktop_feedback::progress(ui, 110.0, fraction);
}
