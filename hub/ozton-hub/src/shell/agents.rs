use super::*;
use crate::{
    theme::ui_px,
    ui::{Button, ButtonSize},
};

impl Hub {
    pub(super) fn poll_agents(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        use ozton_workspace::instance::Action;
        let Some(ipc) = &mut self.model.ipc else {
            return;
        };
        ipc.poll(|paths| {
            self.model.field.pending_recordings.extend(paths);
            window.activate_window();
        });
        if let Some(listener) = self.model.field.listener() {
            listener.publish_approvals(&ipc.agents);
        }
        for request in std::mem::take(&mut ipc.actions) {
            let command = match request.action {
                Action::Field(action) => {
                    let accepted =
                        !self.model.modal_open() && self.field_action(action, window, cx);
                    if request.reply.send(accepted).is_err() {
                        crate::app::journal::event("WARN", "MCP", "Field client disconnected");
                    }
                    continue;
                }
                Action::Project(path) => Some(commands::Command::OpenRecentProject(path)),
                Action::Recording(path) => Some(commands::Command::LoadRecording(path)),
                Action::Seek(time) => {
                    let active = self.model.field.active;
                    self.model
                        .field
                        .tabs
                        .iter()
                        .find(|tab| {
                            Some(tab.id) == active && matches!(tab.source, Source::Replay { .. })
                        })
                        .and_then(|tab| match &tab.data {
                            Some(crate::workspaces::field::Data::Telemetry(data)) => {
                                data.session.as_ref()
                            }
                            _ => None,
                        })
                        .filter(|session| (0.0..=session.duration).contains(&time))
                        .map(|_| commands::Command::SeekField(active, time))
                }
            };
            let accepted = !self.model.modal_open()
                && command.is_some_and(|command| self.dispatch(command, window, cx));
            if request.reply.send(accepted).is_err() {
                crate::app::journal::event("WARN", "MCP", "Client disconnected");
            }
        }
    }

    fn field_action(
        &mut self,
        action: ozton_workspace::field::Action,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        use commands::{Command, DeviceCommand, SessionCommand};
        use ozton_workspace::field::{Action, SimMode};

        use crate::{
            sim::{Sim, SimulationCommand},
            workspaces::field::{capabilities, competition},
        };
        let root = self.model.root().map(std::path::Path::to_owned);
        let field = &mut self.model.field;
        let primary = |id| {
            field
                .session_views()
                .find(|(session, _)| *session == id)
                .map(|(_, tab)| tab.id)
        };
        let valid = |id| {
            field
                .tabs
                .iter()
                .any(|tab| tab.id == id && tab.source.provider().is_some())
        };
        let command = match action {
            Action::New => Command::StartLive,
            Action::Overview { session } if primary(session).is_some() => {
                Command::Overview(session)
            }
            Action::Inspect { source } if valid(source) => Command::FocusTab(source),
            Action::Close { session } if primary(session).is_some() => {
                Command::CloseSession(session)
            }
            Action::Remove { source } if valid(source) => Command::CloseTab(source),
            Action::Field {
                session,
                layout,
                estimate_physics,
            } => {
                let Some(id) = primary(session) else {
                    return false;
                };
                if estimate_physics
                    && (layout == crate::scene::FieldLayout::Empty
                        || field.supplies_field_objects(session))
                {
                    return false;
                }
                if field.layout_locked(session) {
                    return field.tabs.iter().any(|tab| {
                        tab.id == id
                            && tab.replay.field_layout() == layout
                            && tab.replay.estimate.borrow().enabled == estimate_physics
                    });
                }
                field.set_session_layout(session, layout);
                field.set_estimate(session, estimate_physics);
                return true;
            }
            Action::Record { session, enabled } => {
                let Some(id) = primary(session) else {
                    return false;
                };
                let Some((_, active, _)) = field.recording_status(id) else {
                    return false;
                };
                if active == enabled {
                    return true;
                }
                return match field.toggle_recording(id, root.as_deref()) {
                    Ok(()) => true,
                    Err(error) => {
                        self.model.fail(error);
                        false
                    }
                };
            }
            Action::AddSimulation {
                layout,
                mode,
                route,
                seed,
            } if root.is_some() => {
                let mut sim = Sim::default();
                sim.refresh_routes(root.as_deref());
                if let Some(seed) = seed {
                    sim.seed = seed;
                }
                if let Some(route) = route {
                    sim.select_route(&route);
                }
                sim.mode = match mode {
                    SimMode::Disabled => crate::sim::SimMode::Disabled,
                    SimMode::Autonomous => crate::sim::SimMode::Autonomous,
                    SimMode::Driver => crate::sim::SimMode::Driver,
                    SimMode::Match => crate::sim::SimMode::Match,
                };
                field.begin_live();
                let Ok(view) = field.attach(Source::Simulation(Box::new(sim))) else {
                    return false;
                };
                let Some(session) = field.session_id(view) else {
                    return false;
                };
                field.set_session_layout(session, layout);
                Command::Overview(session)
            }
            Action::Simulation { source, running } if valid(source) => {
                if !field
                    .tabs
                    .iter()
                    .any(|tab| tab.id == source && matches!(tab.source, Source::Simulation(_)))
                {
                    return false;
                }
                Command::Session(
                    source,
                    SessionCommand::Simulation(if running {
                        SimulationCommand::Start
                    } else {
                        SimulationCommand::Stop
                    }),
                )
            }
            Action::SimulationControl { session, mode } => {
                let Some(view) = primary(session) else {
                    return false;
                };
                let Some(target) = field.live_targets(view).into_iter().find(|id| {
                    field
                        .tabs
                        .iter()
                        .any(|tab| tab.id == *id && tab.source.remote_control())
                }) else {
                    return false;
                };
                use ozton_log::CompetitionMode;
                let control = match mode {
                    SimMode::Disabled => competition::Action::Set(CompetitionMode::Disabled),
                    SimMode::Autonomous => competition::Action::Set(CompetitionMode::Autonomous),
                    SimMode::Driver => competition::Action::Set(CompetitionMode::DriverControl),
                    SimMode::Match => competition::Action::Run(Default::default()),
                };
                Command::Session(target, SessionCommand::Field(control))
            }
            Action::AddPhone { session, publisher } => {
                if !field
                    .publishers()
                    .get(&publisher)
                    .is_some_and(|camera| camera.active())
                {
                    return false;
                }
                if let Some(session) = session {
                    if primary(session).is_none() {
                        return false;
                    }
                    field.show_overview(session);
                } else {
                    field.begin_live();
                }
                if field.admission(capabilities::PHONE).is_err() {
                    return false;
                }
                Command::Device(DeviceCommand::AttachPhone(publisher))
            }
            Action::DiscoverUsb => {
                field.begin_live();
                Command::AddUsb
            }
            Action::AddUsb { session, port } if !port.trim().is_empty() => {
                if self.model.terminal.busy() || self.model.deployment.busy() {
                    return false;
                }
                if let Some(session) = session {
                    if primary(session).is_none() {
                        return false;
                    }
                    field.show_overview(session);
                } else {
                    field.begin_live();
                }
                if field.admission(capabilities::USB).is_err() {
                    return false;
                }
                let mut live = crate::app::live::Live::discover(false);
                live.autoconnect(port);
                field.configure(Source::Usb(live));
                self.model.page = Page::Field;
                return true;
            }
            Action::PairPhone => Command::Device(DeviceCommand::ShowPhones),
            Action::Calibrate { sessions } => return self.model.fit_calibration(sessions),
            Action::StageCalibration if self.model.calibration.fit.report.is_some() => {
                self.model.stage_calibration();
                return self.model.dirty;
            }
            _ => return false,
        };
        self.dispatch(command, window, cx)
    }

    pub(super) fn agent_approval(&self, p: Palette, cx: &Context<Self>) -> Option<Div> {
        let agents = &self.model.ipc.as_ref()?.agents;
        let agent = agents.iter().find(|agent| agent.pending())?;
        let mut row = div()
            .flex()
            .flex_none()
            .items_center()
            .gap_2()
            .px_3()
            .py_1()
            .border_b_1()
            .border_color(p.border)
            .bg(p.panel)
            .text_color(p.text)
            .text_size(ui_px(12.));
        let id = agent.id;
        let access = if agent.read_only {
            "read the workspace"
        } else {
            "open and edit projects, control replay and run simulations"
        };
        row = row.child(div().flex_1().min_w_0().child(format!(
            "Allow local IPC client “{}” to {access} for this connection?",
            agent.name
        )));
        for (allow, label) in [(false, "Deny"), (true, "Allow")] {
            let style = if allow {
                Button::Primary
            } else {
                Button::Secondary
            };
            row = row.child(
                style
                    .component_sized((label, id), ButtonSize::Xs, true, p)
                    .flex_none()
                    .child(label)
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        if let Some(agent) = hub
                            .model
                            .ipc
                            .as_mut()
                            .and_then(|ipc| ipc.agents.iter_mut().find(|a| a.id == id))
                        {
                            agent.decide(allow);
                        }
                        cx.notify();
                    })),
            );
        }
        Some(row)
    }
}
