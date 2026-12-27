//! Floating toast notifications and shared determinate/indeterminate progress bars.
use super::{commands::Command, *};
use crate::{
    app::feedback::{indeterminate_offset, NoticeKind},
    theme::ui_px,
    ui::{Button, ButtonSize},
};

pub(crate) fn progress_bar(fraction: Option<f32>, p: Palette, track: Rgba, height_px: f32) -> Div {
    let inner = match fraction {
        Some(f) => div()
            .h_full()
            .rounded_full()
            .bg(p.accent)
            .w(relative(f.clamp(0.03, 1.0))),
        None => div().h_full().w_full().relative().child(
            div()
                .absolute()
                .top_0()
                .bottom_0()
                .left(relative(indeterminate_offset()))
                .w(relative(0.32))
                .rounded_full()
                .bg(p.accent),
        ),
    };
    div()
        .w_full()
        .h(ui_px(height_px))
        .rounded_full()
        .bg(track)
        .overflow_hidden()
        .child(inner)
}

impl Hub {
    pub(super) fn task_progress(&self, p: Palette, cx: &Context<Self>) -> Option<Div> {
        let task = self.model.active_task()?;
        if self.model.terminal.open && task.terminal_job && task.cancellable {
            return None;
        }
        let sim_tab = task.sim_tab;
        Some(
            div()
                .flex()
                .flex_none()
                .items_center()
                .gap_2()
                .px_3()
                .py_1()
                .border_b_1()
                .border_color(p.border)
                .bg(p.panel)
                .text_size(ui_px(12.))
                .child(
                    div()
                        .id("active-task-label")
                        .min_w_0()
                        .truncate()
                        .text_color(p.accent)
                        .when(task.terminal_job, |el| {
                            el.cursor_pointer()
                                .on_click(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(Command::RevealTerminal, window, cx);
                                }))
                        })
                        .child(task.label),
                )
                .child(div().w(ui_px(100.)).min_w_0().child(progress_bar(
                    task.fraction,
                    p,
                    p.raised,
                    4.,
                )))
                .when(task.cancellable, |el| {
                    el.child(
                        Button::Quiet
                            .component_sized("cancel-active-task", ButtonSize::Xs, true, p)
                            .compact()
                            .flex_none()
                            .child("Cancel")
                            .text_color(p.red)
                            .accessibility_label("Cancel active operation")
                            .on_click(cx.listener(move |hub, _, window, cx| {
                                hub.dispatch(Command::CancelBuild(sim_tab), window, cx);
                            })),
                    )
                }),
        )
    }

    pub(super) fn render_toasts(&self, p: Palette, cx: &Context<Self>) -> Option<Div> {
        let toasts = self.model.feedback.active_toasts();
        if toasts.is_empty() {
            return None;
        }
        let mut stack = div()
            .absolute()
            .right_4()
            .top(ui_px(56.))
            .flex()
            .flex_col()
            .items_end()
            .gap_2()
            .max_w(ui_px(420.));
        for (id, text, kind) in toasts {
            let (glyph, color) = match kind {
                NoticeKind::Error => ("alert", p.red),
                NoticeKind::Success => ("check", p.green),
                NoticeKind::Info => ("info", p.accent),
            };
            stack = stack.child(
                div()
                    .id(("toast", id))
                    .flex()
                    .items_start()
                    .gap_2p5()
                    .min_w(ui_px(220.))
                    .max_w(ui_px(420.))
                    .px_3()
                    .py_2p5()
                    .rounded_lg()
                    .bg(p.panel)
                    .border_1()
                    .border_color(color)
                    .shadow_md()
                    .occlude()
                    .child(div().pt(ui_px(1.)).child(icon(glyph, color)))
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .text_size(ui_px(12.5))
                            .text_color(p.text)
                            .child(text.to_owned()),
                    )
                    .child(
                        div()
                            .id(("toast-dismiss", id))
                            .flex()
                            .flex_none()
                            .items_center()
                            .justify_center()
                            .size(ui_px(20.))
                            .rounded_sm()
                            .cursor_pointer()
                            .hover(move |s| s.bg(p.raised))
                            .child(icons::icon_sized("close", p.dim, 13.))
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                cx.stop_propagation();
                                hub.model.feedback.dismiss(id);
                                cx.notify();
                            })),
                    ),
            );
        }
        Some(stack)
    }
}
