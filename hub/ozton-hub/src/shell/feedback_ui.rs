//! Floating toast notifications.
use super::*;
use crate::{app::feedback::NoticeKind, theme::ui_px};

impl Hub {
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
