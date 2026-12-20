//! Field tab strip, focused controls, and tiled viewports.
mod companion_menu;
mod panes;
mod tab_strip;

use std::path::PathBuf;

use egui_macroquad::egui as eg;

use super::Source;
use crate::{clipboard, desktop_shell::Page, App};

impl App {
    pub(crate) fn field_workspace_ui(&mut self, ctx: &eg::Context) {
        self.field
            .tabs
            .iter_mut()
            .for_each(|tab| tab.viewport = None);
        eg::TopBottomPanel::top("field_tabs").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.button("+ USB").clicked() {
                    self.field.add(Source::Usb(Default::default()));
                }
                if ui
                    .add_enabled(!self.recordings.busy(), eg::Button::new("+ Replay…"))
                    .clicked()
                {
                    self.open_recording();
                }
                if ui
                    .add_enabled(self.project.is_some(), eg::Button::new("+ Simulation"))
                    .clicked()
                {
                    self.field.add(Source::Simulation(Default::default()));
                }
                ui.menu_button("Companion", |ui| self.field.companion_menu(ui));
                ui.separator();
                ui.toggle_value(&mut self.field.tiled, "Tile");
                let mut show_inspector = !self.field.hide_inspector;
                ui.toggle_value(&mut show_inspector, "Inspector");
                self.field.hide_inspector = !show_inspector;
            });
            self.field.tab_strip(ui);
        });

        if let Some(id) = self.field.active {
            self.source_controls(ctx, id);
            let inspector = !self.field.hide_inspector;
            if let Some(tab) = self.field.tab_mut(id) {
                tab.panels(ctx, inspector);
            }
        }
        eg::CentralPanel::default()
            .frame(eg::Frame::NONE)
            .show(ctx, |ui| self.field.viewports(ui));
    }

    fn source_controls(&mut self, ctx: &eg::Context, id: u64) {
        let root = self.root().map(std::path::Path::to_path_buf);
        let blocked = self.deployment.busy() || self.terminal.busy();
        let busy = self.recordings.busy();
        let occupied = self.field.occupied_ports(id);
        let mut review = None;
        let mut copy = None;
        let Some(tab) = self.field.tab_mut(id) else {
            return;
        };
        eg::TopBottomPanel::top("source_controls").show(ctx, |ui| {
            ui.push_id(id, |ui| {
                let mut select = None;
                ui.horizontal_wrapped(|ui| match &mut tab.source {
                    Source::Usb(live) => {
                        live.ensure_scanned();
                        live.toolbar(ui, blocked, root.as_deref(), &occupied);
                        if live.active() && !live.stopping() && ui.button("Stop & review").clicked()
                        {
                            live.stop_and_review();
                        }
                        if let Some(path) = live.capture_path() {
                            let status = if live.stopping() {
                                "Finalizing log"
                            } else if live.connected() {
                                "Recording"
                            } else if live.active() {
                                "Opening capture"
                            } else if path.is_file() {
                                "Capture saved"
                            } else {
                                "Capture unavailable"
                            };
                            ui.label(status);
                            capture_actions(
                                ui,
                                path.to_path_buf(),
                                !live.active(),
                                busy,
                                &mut review,
                                &mut copy,
                            );
                        }
                        if let Some(view) = live.view() {
                            ui.label(format!(
                                "{} records · {:.1} KiB · {} corrupt",
                                view.rows,
                                view.bytes as f64 / 1024.0,
                                view.rejected
                            ));
                        }
                    }
                    Source::Simulation(sim) => review = sim.toolbar(ui, root.as_deref()),
                    Source::Replay { run, index } => {
                        if run.sessions.len() > 1 {
                            eg::ComboBox::from_id_salt("replay_session")
                                .selected_text(format!("Session {}", *index + 1))
                                .show_ui(ui, |ui| {
                                    for i in 0..run.sessions.len() {
                                        if ui
                                            .selectable_label(
                                                i == *index,
                                                format!("Session {}", i + 1),
                                            )
                                            .clicked()
                                        {
                                            select = Some(i);
                                        }
                                    }
                                });
                        }
                        if ui.small_button("Copy path").clicked() {
                            clipboard::set_text(&run.path.display().to_string());
                        }
                        if ui.small_button("Open folder").clicked() {
                            clipboard::open_folder(&run.path);
                        }
                        if ui.small_button("Save copy…").clicked() {
                            copy = Some(run.path.clone());
                        }
                    }
                    Source::Camera(_) => {}
                });
                if let Some(index) = select {
                    tab.select_recording_session(index);
                    tab.data = tab.telemetry().map(super::Data::Telemetry);
                }
                if !matches!(tab.source, Source::Camera(_)) {
                    ui.horizontal_wrapped(|ui| tab.replay.toolbar(ui));
                }
            });
        });
        if let Some(path) = review {
            self.load_run(path);
        }
        if let Some(path) = copy {
            self.save_recording_copy(path);
        }
    }

    pub(crate) fn update_sim_input(&mut self, ctx: &eg::Context) {
        let active = (self.page == Page::Field && !self.modal_open())
            .then_some(self.field.active)
            .flatten();
        for tab in &mut self.field.tabs {
            if let Source::Simulation(sim) = &mut tab.source {
                sim.poll_driver_input(ctx, Some(tab.id) == active);
            }
        }
    }
}

fn capture_actions(
    ui: &mut eg::Ui,
    path: PathBuf,
    finalized: bool,
    busy: bool,
    review: &mut Option<PathBuf>,
    copy: &mut Option<PathBuf>,
) {
    if ui
        .add_enabled(path.is_file() && !busy, eg::Button::new("Review capture"))
        .clicked()
    {
        *review = Some(path.clone());
    }
    if ui.small_button("Copy path").clicked() {
        clipboard::set_text(&path.display().to_string());
    }
    if ui.small_button("Open folder").clicked() {
        clipboard::open_folder(&path);
    }
    if ui
        .add_enabled(finalized && path.is_file(), eg::Button::new("Save copy…"))
        .clicked()
    {
        *copy = Some(path);
    }
}
