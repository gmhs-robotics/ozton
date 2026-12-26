use super::*;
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
            cx.subscribe(&input, |hub, _, event: &InputEvent, cx| {
                if matches!(event, InputEvent::PressEnter { .. }) {
                    hub.submit_terminal_command(cx);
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

    fn submit_terminal_command(&mut self, cx: &mut Context<Self>) {
        let blocked = self.model.deployment.busy()
            || self.model.sim_building()
            || self.model.field.usb_active();
        if blocked || self.model.terminal.busy() {
            return;
        }
        let Some(root) = self.model.root().map(std::path::Path::to_path_buf) else {
            return;
        };
        if self.model.terminal.command.trim().is_empty() {
            return;
        }
        self.model.terminal.run(root);
        cx.notify();
    }

    pub(super) fn command_bar(&self, p: Palette, cx: &mut Context<Self>) -> Div {
        let cmd_input = self.terminal_view.cmd_input.clone().unwrap();
        let can_run = self.model.root().is_some()
            && !self.model.deployment.busy()
            && !self.model.sim_building()
            && !self.model.field.usb_active()
            && !self.model.terminal.busy()
            && !self.model.terminal.command.trim().is_empty();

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
                                if hub.model.terminal.step_history(true) {
                                    hub.ensure_terminal_inputs(w, cx);
                                    cx.notify();
                                }
                            }
                            "down" => {
                                if hub.model.terminal.step_history(false) {
                                    hub.ensure_terminal_inputs(w, cx);
                                    cx.notify();
                                }
                            }
                            _ => {}
                        }
                    }))
                    .child(Input::new(&cmd_input)),
            )
            .child(
                Button::Secondary
                    .render("term-run-cmd", can_run, p)
                    .when(can_run, |el| {
                        el.on_click(cx.listener(|hub, _, _, cx| {
                            hub.submit_terminal_command(cx);
                        }))
                    })
                    .child("Run"),
            )
    }
}
