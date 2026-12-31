use super::super::Source;
use crate::{shell::commands::Command, App, Form};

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
            if let Some(Source::Camera(view)) = self.field.tab_mut(id).map(|tab| &mut tab.source) {
                view.controls(ui);
            }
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
                            ui.label("Disconnecting…");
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
}
