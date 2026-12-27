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
        for request in std::mem::take(&mut ipc.actions) {
            let command = match request.action {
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
            let _ = request.reply.send(accepted);
        }
    }

    pub(super) fn agent_status(&self, p: Palette, cx: &Context<Self>) -> Option<Div> {
        let agents = &self.model.ipc.as_ref()?.agents;
        let working = agents.iter().filter(|agent| agent.working()).count();
        let pending = agents.iter().find(|agent| agent.pending());
        if working == 0 && pending.is_none() {
            return None;
        }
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
        if working > 0 {
            let noun = if working == 1 { "agent" } else { "agents" };
            row = row.child(
                div()
                    .flex_none()
                    .text_color(p.accent)
                    .child(format!("{working} {noun} working")),
            );
        }
        if let Some(agent) = pending {
            let id = agent.id;
            let access = if agent.read_only {
                "read the workspace"
            } else {
                "open and edit projects, control replay and run simulations"
            };
            row = row.child(div().flex_1().min_w_0().child(format!(
                "Allow MCP client “{}” to {access} for this connection?",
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
        }
        Some(row)
    }
}
