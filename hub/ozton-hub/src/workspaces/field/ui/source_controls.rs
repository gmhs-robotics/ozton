use super::super::{camera::Capture, Source};
use crate::{
    shell::commands::{Command, DeviceCommand},
    App, Form,
};

impl App {
    pub(super) fn source_controls(&mut self, ui: &mut Form, id: u64) {
        let root = self.root().map(std::path::Path::to_path_buf);
        let blocked = self.deployment.busy() || self.terminal.busy();
        let sim_blocked = blocked || self.sim_building();
        let occupied = self.field.occupied_ports(id);
        let mut sim_error = None;
        if matches!(
            self.field.tab_mut(id).map(|tab| &tab.source),
            Some(Source::Camera(_))
        ) {
            self.phone_controls(ui, id);
            return;
        }
        if matches!(self.field.tab_mut(id).map(|t|&t.source),Some(Source::Usb(live)) if !live.active())
        {
            for owner in &self.field.tabs {
                if let Source::Usb(live) = &owner.source {
                    if let Some(port) = live.active_port() {
                        if owner.can_duplicate() && !owner.detached && !owner.background {
                            ui.command_button(
                                true,
                                false,
                                format!("New view of {port}"),
                                Command::DuplicateTab(owner.id),
                            );
                        } else {
                            ui.weak(format!("{port} is in use"));
                        }
                    }
                }
            }
        }
        let Some(tab) = self.field.tab_mut(id) else {
            return;
        };
        if tab.inspecting_history() {
            ui.weak("Viewing history. Return to live to control this input.");
            ui.command_button(
                true,
                false,
                "Go live",
                Command::Replay(id, crate::shell::commands::ReplayCommand::GoLive),
            );
            return;
        }
        let has_route_history = tab.has_route_history();
        ui.scope(id, |ui| {
            if let Source::Simulation(sim) = &mut tab.source {
                sim.toolbar(ui, id, root.as_deref(), sim_blocked, &mut tab.replay);
                sim_error = sim.take_pending_error();
            } else {
                ui.row(|ui| match &mut tab.source {
                    Source::Usb(live) => {
                        live.ensure_scanned();
                        live.toolbar(ui, id, blocked, &occupied);
                        if live.stopping() {
                            ui.label("Saving recording…");
                        } else if live.connected() {
                            ui.label("Recording");
                        }
                    }
                    Source::Replay { run, index, .. } => {
                        if run.sessions.len() > 1 && run.sessions[0].input.is_none() {
                            ui.menu(format!("Session {}", *index + 1), |ui| {
                                for i in 0..run.sessions.len() {
                                    ui.command_button(
                                        true,
                                        i == *index,
                                        format!("Session {}", i + 1),
                                        Command::SelectRecordingSession(id, i),
                                    );
                                }
                            });
                        }
                        ui.menu("Recording", |ui| {
                            for (label, _, command) in
                                crate::shell::context_menus::recording_actions(&run.path)
                            {
                                ui.command_button(true, false, label, command);
                            }
                            if has_route_history {
                                ui.command_button(
                                    true,
                                    false,
                                    "Render MP4 in Blender…",
                                    Command::ExportBlender(Some(id)),
                                );
                            }
                        });
                    }
                    Source::Shared { .. } | Source::Camera(_) | Source::Simulation(_) => {}
                });
            }
        });
        if let Some(err) = sim_error {
            self.fail(err);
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
        ui.scope(id, |ui| match view.capture {
            Capture::Setup => {
                if field.listener.is_some() {
                    ui.menu(
                        if view.publisher.is_empty() {
                            "Select phone".to_owned()
                        } else {
                            view.publisher.clone()
                        },
                        |ui| {
                            for publisher in field.publishers.keys() {
                                ui.command_button(
                                    true,
                                    &view.publisher == publisher,
                                    publisher,
                                    Command::Device(DeviceCommand::SelectPhone {
                                        tab: id,
                                        publisher: publisher.clone(),
                                    }),
                                );
                            }
                        },
                    );
                    ui.command_button(
                        field.publishers.contains_key(&view.publisher),
                        false,
                        "Start recording",
                        Command::Device(DeviceCommand::StartPhoneRecording(id)),
                    );
                }
            }
            Capture::Recording => {
                ui.toggle(&mut view.raw_preview, "Raw camera preview");
                if field
                    .publishers
                    .get(&view.publisher)
                    .is_some_and(|camera| camera.recording_path().is_some())
                {
                    ui.label("Recording");
                } else {
                    ui.label("Waiting for the first field pose");
                }
                ui.command_button(true, false, "Stop & review", Command::StopAndReview(id));
            }
            Capture::Saving(_) => ui.label("Saving recording…"),
        });
        if matches!(view.capture, Capture::Setup) {
            ui.command_button(
                true,
                false,
                "Manage iPhones in Devices",
                Command::Device(DeviceCommand::ShowPhones),
            );
        }
    }
}
