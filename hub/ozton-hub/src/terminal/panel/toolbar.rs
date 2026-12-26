use super::*;
use crate::shell::{commands::Command, context_menus::toggle_command, popup_menus::popup_button};

impl Hub {
    fn output_filters(&self, p: Palette, compact: bool, cx: &Context<Self>) -> AnyElement {
        let level = self.model.terminal.level;
        let snap = &self.terminal_view.output.as_ref().unwrap().snapshot;
        let choices = [
            ("term-all", "All", LogFilter::All, None),
            (
                "term-err",
                "Errors",
                LogFilter::Errors,
                Some((snap.errors, p.red)),
            ),
            (
                "term-warn",
                "Warnings",
                LogFilter::Warnings,
                Some((snap.warnings, p.yellow)),
            ),
            ("term-build", "Build", LogFilter::Build, None),
        ];
        if compact {
            let label = choices.iter().find(|c| c.2 == level).unwrap().1;
            return popup_button(
                gpui_component::button::Button::new("filter-level")
                    .child(label)
                    .child(icon("down", p.dim))
                    .tooltip("Filter output by level"),
                Anchor::TopLeft,
                move |_| {
                    choices
                        .into_iter()
                        .map(|(_, name, target, badge)| {
                            let label = if let Some((n, _)) = badge.filter(|(n, _)| *n > 0) {
                                format!("{name} ({n})")
                            } else {
                                name.to_owned()
                            };
                            toggle_command(
                                label,
                                level == target,
                                Command::Terminal(TerminalCommand::Filter(target)),
                            )
                        })
                        .collect()
                },
                p,
                cx,
            )
            .into_any_element();
        }
        let filter_option =
            |id: &'static str, label: String, target: LogFilter, badge: Option<(usize, Rgba)>| {
                let active = level == target;
                controls::segment(id, active, true, p)
                    .gap_1()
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
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(
                            Command::Terminal(TerminalCommand::Filter(target)),
                            window,
                            cx,
                        );
                    }))
            };

        controls::segments(p)
            .children(choices.into_iter().map(|(id, label, target, badge)| {
                filter_option(id, label.to_owned(), target, badge)
            }))
            .into_any_element()
    }

    pub(super) fn terminal_toolbar(
        &self,
        p: Palette,
        w: &Window,
        shell_active: bool,
        can_launch: bool,
        cx: &Context<Self>,
    ) -> Div {
        let floating = self.model.terminal.floating;
        let maximized = self.model.terminal.maximized && !floating;
        let follow = self.model.terminal.follow_tail;
        let icon_btn = |id: &'static str,
                        glyph: &'static str,
                        tip: &'static str,
                        active: bool,
                        command: Command| {
            let color = if active { p.accent } else { p.muted };
            Button::Quiet
                .render(id, true, p)
                .aria_label(tip)
                .w(ui_px(32.))
                .px_0()
                .when(active, |el| el.bg(p.raised))
                .tooltip(move |w, cx| gpui_component::tooltip::Tooltip::new(tip).build(w, cx))
                .child(icon(glyph, color))
                .on_click(cx.listener(move |hub, _, window, cx| {
                    hub.dispatch(command.clone(), window, cx);
                }))
        };

        let compact = f32::from(w.viewport_size().width) / self.model.prefs.ui_scale() < 920.;
        div()
            .flex()
            .flex_none()
            .items_center()
            .gap_2()
            .when(compact, |el| el.gap_1())
            .flex_wrap()
            .min_h(ui_px(40.))
            .py_1()
            .px_3()
            .bg(p.panel)
            .border_b_1()
            .border_color(p.border)
            .child(
                controls::segments(p)
                    .child(
                        controls::segment("shell-tab", shell_active, can_launch, p)
                            .child("Terminal")
                            .when(can_launch, |el| {
                                el.on_click(cx.listener(|hub, _, w, cx| {
                                    hub.dispatch(Command::Terminal(TerminalCommand::Shell), w, cx);
                                }))
                            }),
                    )
                    .child(
                        controls::segment("output-tab", !shell_active, true, p)
                            .child("Output")
                            .on_click(cx.listener(|hub, _, w, cx| {
                                hub.dispatch(Command::Terminal(TerminalCommand::Output), w, cx);
                            })),
                    ),
            )
            .when(shell_active, |el| el.child(div().flex_1()))
            .when(!shell_active, |el| {
                el.child(self.output_filters(p, compact, cx))
                    .child(div().flex_1().min_w_0())
                    .child(
                        div()
                            .w(ui_px(if compact { 104. } else { 180. }))
                            .text_size(ui_px(12.))
                            .child(Input::new(
                                self.terminal_view.filter_input.as_ref().unwrap(),
                            )),
                    )
                    .child(icon_btn(
                        "term-follow",
                        "arrow_down",
                        "Auto-scroll to latest output",
                        follow,
                        Command::Terminal(TerminalCommand::Follow),
                    ))
                    .child(
                        Button::Quiet
                            .render("term-copy", true, p)
                            .aria_label("Copy filtered output")
                            .w(ui_px(32.))
                            .px_0()
                            .tooltip(|w, cx| {
                                gpui_component::tooltip::Tooltip::new("Copy filtered output")
                                    .build(w, cx)
                            })
                            .child(icon("copy", p.muted))
                            .on_click(cx.listener(move |hub, _, window, cx| {
                                hub.dispatch(Command::CopyTerminal, window, cx);
                            })),
                    )
                    .child(icon_btn(
                        "term-clear",
                        "trash",
                        "Clear view",
                        false,
                        Command::ClearTerminal,
                    ))
            })
            .child(icon_btn(
                "term-float",
                if floating { "dock" } else { "popout" },
                if floating {
                    "Dock terminal"
                } else {
                    "Pop out terminal"
                },
                floating,
                Command::Terminal(TerminalCommand::Float),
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
                    Command::Terminal(TerminalCommand::Maximize),
                ))
            })
            .child(icon_btn(
                "term-hide",
                "close",
                "Hide terminal (Ctrl+`)",
                false,
                Command::Terminal(TerminalCommand::Hide),
            ))
    }
}
