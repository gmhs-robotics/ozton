//! Docked / maximized / floating pull-up terminal panel with chronological, colored logs.
use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputEvent, InputState};

use crate::{
    shell::{
        feedback_ui,
        resize::{self, PanelTarget},
        Hub,
    },
    terminal::LogFilter,
    theme::{ui_px, Palette},
    ui::{self as controls, icons::icon, Button},
};

mod command;
pub(crate) use command::TerminalCommand;
mod output;
mod shell;
mod toolbar;

#[derive(Default)]
pub(crate) struct TerminalView {
    output: Option<output::Output>,
    shell: Option<Entity<shell::Shell>>,
    filter_input: Option<Entity<InputState>>,
    cmd_input: Option<Entity<InputState>>,
    was_open: bool,
    synced_cmd: String,
}

impl TerminalView {
    pub(crate) fn sync_project(&mut self, root: Option<&std::path::Path>, cx: &App) {
        if self
            .shell
            .as_ref()
            .is_some_and(|s| Some(s.read(cx).root.as_path()) != root)
        {
            self.shell = None;
        }
    }
    pub(crate) fn mark_closed(&mut self, w: &mut Window, focus: &FocusHandle, cx: &mut App) {
        if self.was_open
            && self
                .shell
                .as_ref()
                .is_some_and(|s| s.read(cx).focus.is_focused(w))
        {
            focus.focus(w, cx);
        }
        self.was_open = false;
    }
}

impl Hub {
    pub(crate) fn terminal_panel(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Stateful<Div> {
        let root = self.model.root().map(std::path::Path::to_path_buf);
        let can_launch = root.is_some();
        let shell_active = can_launch && self.model.terminal.shell_active;
        let shell = root.filter(|_| shell_active).map(|root| {
            let view = self
                .terminal_view
                .shell
                .get_or_insert_with(|| cx.new(|cx| shell::Shell::new(root, p, cx)));
            if !self.terminal_view.was_open {
                view.read(cx).focus.clone().focus(w, cx);
            }
            if view.read(cx).palette != p {
                view.update(cx, |shell, cx| {
                    shell.palette = p;
                    cx.notify();
                });
            }
            view.clone()
        });
        self.ensure_terminal_inputs(w, cx);
        let output = self
            .terminal_view
            .output
            .get_or_insert_with(|| output::Output::new(&self.model.terminal));
        if !shell_active {
            output.sync(&self.model.terminal, !self.terminal_view.was_open);
        }
        self.terminal_view.was_open = true;
        let floating = self.model.terminal.floating;
        let level = self.model.terminal.level;
        let size = resize::TerminalSize::resolve(&self.model, f32::from(w.viewport_size().height));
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
                .child(div().flex_1().child(feedback_ui::progress_bar(
                    build.fraction,
                    p,
                    p.border,
                    5.,
                )))
                .child(
                    Button::Quiet
                        .component("term-cancel-deploy", true, p)
                        .text_color(p.danger)
                        .child("Cancel")
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.cancel_active_build(sim_tab);
                            cx.notify();
                        })),
                )
        });

        let body = (!shell_active).then(|| {
            output.render(
                p,
                self.model.terminal.filter.trim().is_empty() && level == LogFilter::All,
            )
        });

        let header = self.terminal_toolbar(p, w, shell_active, can_launch, cx);
        let show_command = !shell_active && progress.is_none();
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
                |el| {
                    el.flex_none()
                        .h(ui_px(size.height))
                        .when(size.overlay, |el| {
                            el.absolute()
                                .left_0()
                                .right_0()
                                .bottom(ui_px(48.))
                                .occlude()
                        })
                },
            );

        if !floating {
            panel = panel.child(self.h_splitter("term-resize", PanelTarget::Terminal, p, cx));
        }
        panel
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|hub, e: &MouseDownEvent, w, cx| {
                    cx.stop_propagation();
                    let items = hub.terminal_menu_items();
                    hub.open_context_menu(e.position, items, w, cx);
                }),
            )
            .child(header)
            .children(progress)
            .children(shell)
            .children(body)
            .when(show_command, |el| el.child(self.command_bar(p, cx)))
    }
}
