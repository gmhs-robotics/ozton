//! Docked / maximized / floating pull-up terminal panel with chronological, colored logs.
use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputEvent, InputState};

use crate::{
    shell::{
        resize::{self, PanelTarget},
        Hub,
    },
    terminal::LogFilter,
    theme::{ui_px, Palette},
    ui::{self as controls, icons::icon, Button},
};

mod command;
pub(crate) use command::TerminalCommand;
mod output {
    use std::rc::Rc;

    use super::*;
    use crate::{
        app::journal::line::{parse_header, LineKind},
        terminal::{Terminal, TerminalSnapshot},
    };

    pub(super) struct Output {
        pub snapshot: Rc<TerminalSnapshot>,
        pub list: ListState,
    }

    impl Output {
        pub fn new(terminal: &Terminal) -> Self {
            let snapshot = Rc::new(terminal.snapshot());
            let list = ListState::new(snapshot.lines.len(), ListAlignment::Top, px(0.));
            Self { snapshot, list }
        }

        pub fn sync(&mut self, terminal: &Terminal, opened: bool) {
            let changed = !self.snapshot.current(terminal);
            if changed {
                let next = terminal.snapshot();
                if self.snapshot.matches_filter(terminal) {
                    let removed = next
                        .lines
                        .first()
                        .map_or(self.snapshot.lines.len(), |first| {
                            self.snapshot.lines.partition_point(|line| line.0 < first.0)
                        });
                    if removed > 0 {
                        self.list.splice(0..removed, 0);
                    }
                    let kept = self.list.item_count();
                    if kept < next.lines.len() {
                        self.list.splice(kept..kept, next.lines.len() - kept);
                    }
                } else {
                    self.list.reset(next.lines.len());
                }
                self.snapshot = Rc::new(next);
            }
            if terminal.follow_tail && (opened || changed) {
                self.list.scroll_to_end();
            }
        }

        pub fn render(&self, p: Palette, unfiltered: bool) -> Div {
            let snap = self.snapshot.clone();
            let body = div()
                .flex_1()
                .min_h_0()
                .bg(p.deep)
                .font_family(crate::theme::mono_font())
                .text_size(ui_px(12.))
                .py_1p5();
            if snap.lines.is_empty() {
                return body.child(div().px_3().py_2().text_color(p.dim).child(if unfiltered {
                    "No output yet. Build, upload, or run a command below."
                } else {
                    "No lines match the current filter."
                }));
            }
            body.child(
                list(self.list.clone(), move |index, _, _| {
                    let (_, kind, line) = &snap.lines[index];
                    let (fg, row_bg, stripe) = match kind {
                        LineKind::Error => (p.red, rgba(0xE0414A18), Some(p.red)),
                        LineKind::Warning => (p.yellow, rgba(0xEBC32814), Some(p.yellow)),
                        LineKind::Success => (p.green, rgba(0x00000000), None),
                        LineKind::Build => (p.text, rgba(0x00000000), None),
                        LineKind::Info => (p.muted, rgba(0x00000000), None),
                    };
                    div()
                        .flex()
                        .w_full()
                        .px_3()
                        .py(ui_px(1.))
                        .bg(row_bg)
                        .when_some(stripe, |el, color| el.border_l_2().border_color(color))
                        .text_color(fg)
                        .child(div().min_w_0().flex_1().child(line.clone()))
                        .when(
                            *kind == LineKind::Error
                                && parse_header(line).2 == ozton_analysis::deploy::CARGO_MISSING,
                            |row| {
                                row.child(
                                    div()
                                        .id(("install-rust", index))
                                        .ml_2()
                                        .text_color(p.blue)
                                        .cursor_pointer()
                                        .hover(|style| style.underline())
                                        .child("Install Rust…")
                                        .on_click(|_, _, cx| cx.open_url("https://rustup.rs/")),
                                )
                            },
                        )
                        .into_any_element()
                })
                .size_full(),
            )
        }
    }
}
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
        let body = (!shell_active).then(|| {
            output.render(
                p,
                self.model.terminal.filter.trim().is_empty() && level == LogFilter::All,
            )
        });

        let header = self.terminal_toolbar(p, w, shell_active, can_launch, cx);
        let show_command =
            !shell_active && !self.model.deployment.busy() && !self.model.sim_building();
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
            .children(shell)
            .children(body)
            .when(show_command, |el| el.child(self.command_bar(p, cx)))
    }
}
