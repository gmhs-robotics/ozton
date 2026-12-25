//! Docked / maximized / floating pull-up terminal panel with chronological, colored logs.
use gpui_component::input::{Input, InputEvent, InputState};

use super::{resize::PanelTarget, *};
use crate::{desktop_journal::line::LineKind, desktop_terminal::LogFilter, theme::ui_px};

#[derive(Default)]
pub(super) struct TerminalView {
    scroll: ScrollHandle,
    filter_input: Option<Entity<InputState>>,
    cmd_input: Option<Entity<InputState>>,
    last_seq: usize,
    was_open: bool,
    synced_cmd: String,
}

impl TerminalView {
    pub(super) fn mark_closed(&mut self) {
        self.was_open = false;
    }
}

impl Hub {
    fn ensure_terminal_inputs(&mut self, w: &mut Window, cx: &mut Context<Self>) {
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
            let input = cx.new(|cx| InputState::new(w, cx).placeholder("Run shell command…"));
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
        self.terminal_view.synced_cmd = String::new();
        cx.notify();
    }

    pub(super) fn terminal_panel(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Stateful<Div> {
        self.ensure_terminal_inputs(w, cx);
        let snap = self.model.terminal.snapshot();
        let floating = self.model.terminal.floating;
        let maximized = self.model.terminal.maximized && !floating;
        let follow = self.model.terminal.follow_tail;
        let level = self.model.terminal.level;
        let vh = f32::from(w.viewport_size().height);
        let height = if maximized {
            (vh * 0.62).clamp(280.0, (vh - 110.0).max(280.0))
        } else {
            self.model
                .prefs
                .terminal_height()
                .min((vh - 140.0).max(120.0))
        };

        let should_scroll = follow
            && (!self.terminal_view.was_open || snap.sequence != self.terminal_view.last_seq);
        self.terminal_view.was_open = true;
        self.terminal_view.last_seq = snap.sequence;
        if should_scroll {
            self.terminal_view.scroll.scroll_to_bottom();
        }

        let pill =
            |id: &'static str, label: String, target: LogFilter, badge: Option<(usize, Rgba)>| {
                let active = level == target;
                div()
                    .id(id)
                    .flex()
                    .flex_none()
                    .items_center()
                    .gap_1()
                    .h(ui_px(24.))
                    .px_2()
                    .rounded_md()
                    .cursor_pointer()
                    .text_size(ui_px(11.5))
                    .font_weight(if active {
                        FontWeight::SEMIBOLD
                    } else {
                        FontWeight::MEDIUM
                    })
                    .bg(if active { p.raised } else { rgba(0x00000000) })
                    .text_color(if active { p.text } else { p.muted })
                    .hover(move |s| s.bg(p.raised).text_color(p.text))
                    .child(label)
                    .when_some(badge.filter(|(n, _)| *n > 0), |el, (n, color)| {
                        el.child(
                            div()
                                .px_1()
                                .rounded_sm()
                                .text_size(ui_px(10.5))
                                .text_color(color)
                                .child(n.to_string()),
                        )
                    })
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.terminal.level = target;
                        cx.notify();
                    }))
            };

        let icon_btn = |id: &'static str,
                        glyph: &'static str,
                        tip: &'static str,
                        active: bool,
                        action: fn(&mut Hub)| {
            let color = if active { p.accent } else { p.muted };
            div()
                .id(id)
                .flex()
                .flex_none()
                .items_center()
                .justify_center()
                .size(ui_px(26.))
                .rounded_md()
                .cursor_pointer()
                .when(active, |el| el.bg(p.raised))
                .hover(move |s| s.bg(p.raised))
                .tooltip(move |w, cx| gpui_component::tooltip::Tooltip::new(tip).build(w, cx))
                .child(icon(glyph, color))
                .on_click(cx.listener(move |hub, _, _, cx| {
                    action(hub);
                    cx.notify();
                }))
        };

        let filter_input = self.terminal_view.filter_input.clone().unwrap();
        let cmd_input = self.terminal_view.cmd_input.clone().unwrap();

        let header = div()
            .flex()
            .flex_none()
            .items_center()
            .gap_2()
            .h(ui_px(36.))
            .px_3()
            .bg(p.panel)
            .border_b_1()
            .border_color(p.border)
            .child(icon("terminal", p.accent))
            .child(
                div()
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .child("Terminal"),
            )
            .child(div().w_px().h(ui_px(16.)).bg(p.border))
            .child(pill("term-all", "All".into(), LogFilter::All, None))
            .child(pill(
                "term-err",
                "Errors".into(),
                LogFilter::Errors,
                Some((snap.errors, p.red)),
            ))
            .child(pill(
                "term-warn",
                "Warnings".into(),
                LogFilter::Warnings,
                Some((snap.warnings, p.yellow)),
            ))
            .child(pill("term-build", "Build".into(), LogFilter::Build, None))
            .child(div().flex_1())
            .child(
                div()
                    .w(ui_px(180.))
                    .text_size(ui_px(12.))
                    .child(Input::new(&filter_input)),
            )
            .child(icon_btn(
                "term-follow",
                "arrow_down",
                "Auto-scroll to latest output",
                follow,
                |hub| {
                    hub.model.terminal.follow_tail = !hub.model.terminal.follow_tail;
                    if hub.model.terminal.follow_tail {
                        hub.terminal_view.scroll.scroll_to_bottom();
                    }
                },
            ))
            .child(
                div()
                    .id("term-copy")
                    .flex()
                    .flex_none()
                    .items_center()
                    .justify_center()
                    .size(ui_px(26.))
                    .rounded_md()
                    .cursor_pointer()
                    .hover(move |s| s.bg(p.raised))
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Copy visible output").build(w, cx)
                    })
                    .child(icon("copy", p.muted))
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        let copy_text = hub
                            .model
                            .terminal
                            .snapshot()
                            .lines
                            .iter()
                            .map(|(_, line)| line.as_str())
                            .collect::<Vec<_>>()
                            .join("\n");

                        if crate::clipboard::set_text(&copy_text) {
                            hub.model.succeed("Terminal output copied");
                        } else {
                            hub.model.fail("Clipboard unavailable");
                        }
                        cx.notify();
                    })),
            )
            .child(icon_btn(
                "term-clear",
                "trash",
                "Clear view",
                false,
                |hub| hub.model.terminal.clear(),
            ))
            .child(icon_btn(
                "term-float",
                if floating { "dock" } else { "popout" },
                if floating {
                    "Dock terminal"
                } else {
                    "Pop out terminal"
                },
                floating,
                |hub| hub.model.terminal.floating = !hub.model.terminal.floating,
            ))
            .when(!floating, |el| {
                el.child(icon_btn(
                    "term-max",
                    if maximized { "minimize" } else { "maximize" },
                    if maximized {
                        "Restore terminal height"
                    } else {
                        "Expand terminal"
                    },
                    maximized,
                    |hub| hub.model.terminal.maximized = !hub.model.terminal.maximized,
                ))
            })
            .child(icon_btn(
                "term-hide",
                "close",
                "Hide terminal (Ctrl+`)",
                false,
                |hub| hub.model.terminal.open = false,
            ));

        let progress = self.model.active_build().map(|build| {
            let sim_tab = build.sim_tab;
            div()
                .flex()
                .flex_none()
                .items_center()
                .gap_3()
                .px_3()
                .py_1p5()
                .bg(p.raised)
                .border_b_1()
                .border_color(p.border)
                .text_size(ui_px(12.))
                .child(div().text_color(p.accent).child(build.stage))
                .child(div().flex_1().child(super::feedback_ui::progress_bar(
                    build.fraction,
                    p,
                    p.border,
                    5.,
                )))
                .child(
                    div()
                        .id("term-cancel-deploy")
                        .px_2()
                        .py_0p5()
                        .rounded_sm()
                        .cursor_pointer()
                        .text_color(p.red)
                        .hover(move |s| s.bg(p.panel))
                        .child("Cancel")
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.cancel_active_build(sim_tab);
                            cx.notify();
                        })),
                )
        });

        let mono = crate::theme::mono_font();
        let mut body = div()
            .id("terminal-log")
            .flex_1()
            .min_h_0()
            .overflow_y_scroll()
            .track_scroll(&self.terminal_view.scroll)
            .bg(p.deep)
            .font_family(mono)
            .text_size(ui_px(12.))
            .py_1p5();

        if snap.lines.is_empty() {
            body = body.child(div().px_3().py_2().text_color(p.dim).child(
                if self.model.terminal.filter.trim().is_empty() && level == LogFilter::All {
                    "No output yet. Build, upload, or run a command below."
                } else {
                    "No lines match the current filter."
                },
            ));
        } else {
            for (kind, line) in snap.lines {
                let (fg, row_bg, stripe) = match kind {
                    LineKind::Error => (p.red, rgba(0xE0414A18), Some(p.red)),
                    LineKind::Warning => (p.yellow, rgba(0xEBC32814), Some(p.yellow)),
                    LineKind::Success => (p.green, rgba(0x00000000), None),
                    LineKind::Build => (p.text, rgba(0x00000000), None),
                    LineKind::Info => (p.muted, rgba(0x00000000), None),
                };
                body = body.child(
                    div()
                        .flex()
                        .w_full()
                        .px_3()
                        .py(ui_px(1.))
                        .bg(row_bg)
                        .when_some(stripe, |el, color| el.border_l_2().border_color(color))
                        .text_color(fg)
                        .child(div().min_w_0().flex_1().child(line)),
                );
            }
        }

        let can_run = self.model.root().is_some()
            && !self.model.deployment.busy()
            && !self.model.sim_building()
            && !self.model.field.usb_active()
            && !self.model.terminal.busy()
            && !self.model.terminal.command.trim().is_empty();

        let footer = div()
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
                div()
                    .id("term-run-cmd")
                    .flex()
                    .flex_none()
                    .items_center()
                    .h(ui_px(26.))
                    .px_3()
                    .rounded_md()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.raised)
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(if can_run { p.text } else { p.dim })
                    .when(!can_run, |el| el.opacity(0.45))
                    .when(can_run, |el| {
                        el.cursor_pointer()
                            .hover(move |s| s.border_color(p.outline))
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.submit_terminal_command(cx);
                            }))
                    })
                    .child("Run"),
            );

        let mut panel = div()
            .id("terminal")
            .flex()
            .flex_col()
            .min_h_0()
            .bg(p.panel)
            .border_t_1()
            .border_color(p.border)
            .when_else(
                floating,
                |el| {
                    el.absolute()
                        .left_6()
                        .right_6()
                        .bottom(ui_px(58.))
                        .h(relative(0.58))
                        .occlude()
                        .rounded_lg()
                        .border_1()
                        .border_color(p.border)
                        .overflow_hidden()
                },
                |el| el.flex_none().h(px(height)),
            );

        if !floating {
            panel = panel.child(self.h_splitter("term-resize", PanelTarget::Terminal, p, cx));
        }
        panel
            .child(header)
            .children(progress)
            .child(body)
            .child(footer)
    }
}
