use super::super::{camera::Capture, Source};
use crate::{clipboard, App, Form};

impl App {
    pub(super) fn source_controls(&mut self, ui: &mut Form, id: u64) {
        let root = self.root().map(std::path::Path::to_path_buf);
        let blocked = self.deployment.busy() || self.terminal.busy();
        let sim_blocked = blocked || self.sim_building();
        let occupied = self.field.occupied_ports(id);
        let mut review = None;
        let mut copy = None;
        let mut export_blender = false;
        let mut notice = None;
        let mut sim_error = None;
        if matches!(
            self.field.tab_mut(id).map(|tab| &tab.source),
            Some(Source::Camera(_))
        ) {
            self.phone_controls(ui, id);
            return;
        }
        let Some(tab) = self.field.tab_mut(id) else {
            return;
        };
        let has_route_history = tab.has_route_history();
        ui.scope(id, |ui| {
            let mut select = None;
            if let Source::Simulation(sim) = &mut tab.source {
                review = sim.toolbar(ui, root.as_deref(), sim_blocked, &mut self.behaviors);
                sim_error = sim.take_pending_error();
                if self.behaviors.open_requested {
                    self.behaviors.open_requested = false;
                    self.page = crate::shell::Page::Behaviors;
                }
            } else {
                ui.row(|ui| match &mut tab.source {
                    Source::Usb(live) => {
                        live.ensure_scanned();
                        live.toolbar(ui, blocked, root.as_deref(), &occupied);
                        if live.stopping() {
                            ui.label("Saving recording…");
                        } else if live.connected() {
                            ui.label("Recording");
                        }
                    }
                    Source::Replay { run, index, .. } => {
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
                                if clipboard::set_text(&run.path.display().to_string()) {
                                    notice = Some(Ok("Recording path copied"));
                                } else {
                                    notice = Some(Err("Clipboard unavailable"));
                                }
                            }
                            if ui.button("Open folder") {
                                clipboard::open_folder(&run.path);
                            }
                            if ui.button("Save copy…") {
                                copy = Some(run.path.clone());
                            }
                            if has_route_history && ui.button("Export to Blender…") {
                                export_blender = true;
                            }
                        });
                    }
                    Source::Camera(_) | Source::Simulation(_) => {}
                });
            }
            if let Some(index) = select {
                tab.select_recording_session(index);
                tab.data = tab.telemetry().map(super::super::Data::Telemetry);
            }
        });
        if let Some(result) = notice {
            match result {
                Ok(msg) => self.succeed(msg),
                Err(err) => self.fail(err),
            }
        }
        if let Some(err) = sim_error {
            self.fail(err);
        }
        if let Some(path) = review {
            self.load_run(path);
        }
        if let Some(path) = copy {
            self.save_recording_copy(path);
        }
        if export_blender {
            self.open_export(id);
        }
    }

    fn phone_controls(&mut self, ui: &mut Form, id: u64) {
        let field = &mut self.field;
        let Some(Source::Camera(view)) = field
            .tabs
            .iter_mut()
            .find(|tab| tab.id == id)
            .map(|tab| &mut tab.source)
        else {
            return;
        };
        let mut stop = false;
        let mut error = None;
        ui.scope(id, |ui| match view.capture {
            Capture::Setup => {
                if let Some(listener) = &field.listener {
                    ui.menu(
                        if view.publisher.is_empty() {
                            "Select phone".to_owned()
                        } else {
                            view.publisher.clone()
                        },
                        |ui| {
                            for publisher in field.publishers.keys() {
                                if ui.action(true, &view.publisher == publisher, publisher) {
                                    view.publisher.clone_from(publisher);
                                }
                            }
                        },
                    );
                    if ui.enabled_action(
                        field.publishers.contains_key(&view.publisher),
                        "Start recording",
                    ) {
                        match listener.start_camera(&view.publisher) {
                            Ok(()) => view.capture = Capture::Recording,
                            Err(message) => error = Some(message),
                        }
                    }
                }
            }
            Capture::Recording => {
                if field
                    .publishers
                    .get(&view.publisher)
                    .is_some_and(|camera| camera.recording_path().is_some())
                {
                    ui.label("Recording");
                } else {
                    ui.label("Waiting for the first field pose");
                }
                stop = ui.button("Stop & review");
            }
            Capture::Saving(_) => ui.label("Saving recording…"),
        });
        if matches!(view.capture, Capture::Setup) {
            ui.menu("Phone connection", |ui| {
                field.companion_menu(ui, &mut self.feedback);
                if field.pairing_code.is_some() {
                    field.pairing_window(ui);
                }
            });
        }
        if stop {
            field.close(id);
        }
        if let Some(message) = error {
            self.fail(message);
        }
    }
}
