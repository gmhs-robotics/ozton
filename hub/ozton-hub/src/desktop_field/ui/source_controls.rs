use std::path::PathBuf;

use super::super::Source;
use crate::{clipboard, App, Form};

impl App {
    pub(super) fn source_controls(&mut self, ui: &mut Form, id: u64) {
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
        ui.scope(id, |ui| {
            let mut select = None;
            if let Source::Simulation(sim) = &mut tab.source {
                review = sim.toolbar(ui, root.as_deref(), &mut self.behaviors);
                if self.behaviors.open_requested {
                    self.behaviors.open_requested = false;
                    self.page = crate::Page::Behaviors;
                }
            } else {
                ui.row(|ui| match &mut tab.source {
                    Source::Usb(live) => {
                        live.ensure_scanned();
                        live.toolbar(ui, blocked, root.as_deref(), &occupied);
                        if live.active() && !live.stopping() && ui.button("Stop & review") {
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
                    }
                    Source::Replay { run, index } => {
                        if run.sessions.len() > 1 {
                            ui.menu(format!("Session {}", *index + 1), |ui| {
                                for i in 0..run.sessions.len() {
                                    if ui.action(true, i == *index, format!("Session {}", i + 1)) {
                                        select = Some(i);
                                    }
                                }
                            });
                        }
                        ui.menu("Recording", |ui| {
                            if ui.button("Copy path") {
                                clipboard::set_text(&run.path.display().to_string());
                            }
                            if ui.button("Open folder") {
                                clipboard::open_folder(&run.path);
                            }
                            if ui.button("Save copy…") {
                                copy = Some(run.path.clone());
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
                    Source::Simulation(_) => {}
                });
            }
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
    ui: &mut Form,
    path: PathBuf,
    finalized: bool,
    busy: bool,
    review: &mut Option<PathBuf>,
    copy: &mut Option<PathBuf>,
) {
    if ui.enabled_action(path.is_file() && !busy, "Review capture") {
        *review = Some(path.clone());
    }
    if ui.button("Copy path") {
        clipboard::set_text(&path.display().to_string());
    }
    if ui.button("Open folder") {
        clipboard::open_folder(&path);
    }
    if ui.enabled_action(finalized && path.is_file(), "Save copy…") {
        *copy = Some(path);
    }
}
