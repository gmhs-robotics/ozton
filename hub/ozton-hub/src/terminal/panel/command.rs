use super::*;
use crate::shell::commands::Command;

#[derive(Clone, Copy)]
pub(crate) enum TerminalCommand {
    Run,
    History(bool),
    Filter(LogFilter),
    Shell,
    Output,
    Follow,
    Float,
    Maximize,
    Hide,
}

impl TerminalCommand {
    pub(crate) fn enabled(self, hub: &Hub) -> bool {
        match self {
            Self::Shell => hub.model.root().is_some(),
            Self::Run => {
                hub.model.root().is_some()
                    && !hub.model.deployment.busy()
                    && !hub.model.sim_building()
                    && !hub.model.field.usb_active()
                    && !hub.model.terminal.busy()
                    && !hub.model.terminal.command.trim().is_empty()
            }
            _ => true,
        }
    }
}

impl Hub {
    pub(crate) fn dispatch_terminal(
        &mut self,
        command: TerminalCommand,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        match command {
            TerminalCommand::Run => {
                if let Some(root) = self.model.root().map(ToOwned::to_owned) {
                    self.model.terminal.run(root);
                }
            }
            TerminalCommand::History(previous) => {
                if self.model.terminal.step_history(previous) {
                    self.ensure_terminal_inputs(window, cx);
                }
            }
            TerminalCommand::Filter(level) => {
                self.model.terminal.level = level;
                self.model.terminal.reveal();
            }
            TerminalCommand::Shell | TerminalCommand::Output => {
                if matches!(command, TerminalCommand::Shell) {
                    self.model.terminal.shell_active = true;
                    self.model.terminal.open = true;
                } else {
                    self.model.terminal.reveal();
                }
                self.terminal_view.was_open = false;
                self.focus.focus(window, cx);
            }
            TerminalCommand::Follow => {
                self.model.terminal.follow_tail ^= true;
                if let Some(output) = self
                    .terminal_view
                    .output
                    .as_ref()
                    .filter(|_| self.model.terminal.follow_tail)
                {
                    output.list.scroll_to_end();
                }
            }
            TerminalCommand::Float => self.model.terminal.floating ^= true,
            TerminalCommand::Maximize => self.model.terminal.maximized ^= true,
            TerminalCommand::Hide => self.model.terminal.open = false,
        }
    }
}

impl Hub {
    pub(super) fn ensure_terminal_inputs(&mut self, w: &mut Window, cx: &mut Context<Self>) {
        if self.terminal_view.filter_input.is_none() {
            let filter = self.model.terminal.filter.clone();
            let input = cx.new(|cx| {
                InputState::new(w, cx)
                    .default_value(filter)
                    .placeholder("Filter output…")
            });
            cx.observe(&input, |hub, input, cx| {
                hub.model.terminal.filter = input.read(cx).value().to_string();
                cx.notify();
            })
            .detach();
            self.terminal_view.filter_input = Some(input);
        }
        if self.terminal_view.cmd_input.is_none() {
            let input =
                cx.new(|cx| InputState::new(w, cx).placeholder("Run and log a project command…"));
            cx.observe(&input, |hub, input, cx| {
                let value = input.read(cx).value().to_string();
                hub.model.terminal.command = value.clone();
                hub.terminal_view.synced_cmd = value;
                cx.notify();
            })
            .detach();
            cx.subscribe_in(&input, w, |hub, _, event: &InputEvent, window, cx| {
                if matches!(event, InputEvent::PressEnter { .. }) {
                    hub.dispatch(Command::Terminal(TerminalCommand::Run), window, cx);
                }
            })
            .detach();
            self.terminal_view.cmd_input = Some(input);
        }
        if self.terminal_view.synced_cmd != self.model.terminal.command {
            let target = self.model.terminal.command.clone();
            if let Some(input) = self.terminal_view.cmd_input.clone() {
                input.update(cx, |state, cx| state.set_value(target.clone(), w, cx));
            }
            self.terminal_view.synced_cmd = target;
        }
    }

    pub(super) fn command_bar(&self, p: Palette, cx: &mut Context<Self>) -> Div {
        let cmd_input = self.terminal_view.cmd_input.clone().unwrap();
        let can_run = TerminalCommand::Run.enabled(self);

        let mono = crate::theme::mono_font();
        div()
            .flex()
            .flex_none()
            .items_center()
            .gap_2()
            .h(ui_px(38.))
            .px_3()
            .bg(p.panel)
            .border_t_1()
            .border_color(p.border)
            .child(
                div()
                    .font_family(mono)
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child("$"),
            )
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .text_size(ui_px(12.))
                    .font_family(mono)
                    .on_key_down(cx.listener(|hub, e: &KeyDownEvent, w, cx| {
                        match e.keystroke.key.as_str() {
                            "up" => {
                                hub.dispatch(
                                    Command::Terminal(TerminalCommand::History(true)),
                                    w,
                                    cx,
                                );
                            }
                            "down" => {
                                hub.dispatch(
                                    Command::Terminal(TerminalCommand::History(false)),
                                    w,
                                    cx,
                                );
                            }
                            _ => {}
                        }
                    }))
                    .child(Input::new(&cmd_input)),
            )
            .child(
                Button::Secondary
                    .component("term-run-cmd", can_run, p)
                    .when(can_run, |el| {
                        el.on_click(cx.listener(|hub, _, window, cx| {
                            hub.dispatch(Command::Terminal(TerminalCommand::Run), window, cx);
                        }))
                    })
                    .child("Run"),
            )
    }
}
