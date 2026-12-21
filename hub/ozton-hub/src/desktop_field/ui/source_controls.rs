use std::path::PathBuf;

use eframe::egui as eg;

use super::super::Source;
use crate::{App, clipboard};

impl App {
    pub(super) fn source_controls(&mut self, ui: &mut eg::Ui, id: u64) {
        let root = self.root().map(std::path::Path::to_path_buf);
        let blocked = self.deployment.busy() || self.terminal.busy();
        let busy = self.recordings.busy();
        let occupied = self.field.occupied_ports(id);
        let mut review = None;
        let mut copy = None;
        let camera_capture = self
            .field
            .tabs
            .iter()
            .find(|tab| tab.id == id)
            .and_then(|tab| match &tab.source {
                Source::Camera(view) => self
                    .field
                    .publishers
                    .get(&view.publisher)?
                    .recording_path()
                    .map(std::path::Path::to_path_buf),
                _ => None,
            });
        let Some(tab) = self.field.tab_mut(id) else {
            return;
        };
        ui.push_id(id, |ui| {
            let mut select = None;
            ui.horizontal_wrapped(|ui| match &mut tab.source {
                Source::Usb(live) => {
                    live.ensure_scanned();
                    live.toolbar(ui, blocked, root.as_deref(), &occupied);
                    if live.active() && !live.stopping() && ui.button("Stop & review").clicked() {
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
                                        .selectable_label(i == *index, format!("Session {}", i + 1))
                                        .clicked()
                                    {
                                        select = Some(i);
                                    }
                                }
                            });
                    }
                    ui.menu_button("Recording", |ui| {
                        if ui.button("Copy path").clicked() {
                            clipboard::set_text(&run.path.display().to_string());
                            ui.close_menu();
                        }
                        if ui.button("Open folder").clicked() {
                            clipboard::open_folder(&run.path);
                            ui.close_menu();
                        }
                        if ui.button("Save copy…").clicked() {
                            copy = Some(run.path.clone());
                            ui.close_menu();
                        }
                    });
                }
                Source::Camera(_) => {
                    if let Some(path) = camera_capture {
                        capture_actions(ui, path, false, busy, &mut review, &mut copy);
                    } else {
                        ui.label("Waiting for the first field pose");
                    }
                }
            });
            if let Some(index) = select {
                tab.select_recording_session(index);
                tab.data = tab.telemetry().map(super::super::Data::Telemetry);
            }
        });
        if let Some(path) = review {
            self.load_run(path);
        }
        if let Some(path) = copy {
            self.save_recording_copy(path);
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
