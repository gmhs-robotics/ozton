use gpui_component::button::Button;
use navigator::{button, source_glyph};
use popup_menus::popup_button;

use super::*;
use crate::theme::ui_px;
impl Hub {
    pub(super) fn sessions(&self, p: Palette, cx: &Context<Self>) -> Div {
        let mut tabs = div()
            .id("sessions")
            .flex()
            .flex_1()
            .min_w_0()
            .overflow_x_scroll();
        for tab in &self.model.field.tabs {
            let id = tab.id;
            let active = Some(id) == self.model.field.active;
            tabs = tabs.child(
                div()
                    .id(("session", id))
                    .flex()
                    .flex_none()
                    .gap_2()
                    .pl_3()
                    .pr_1()
                    .items_center()
                    .cursor_pointer()
                    .h(ui_px(44.))
                    .border_b_2()
                    .border_color(if active { p.accent } else { p.bg })
                    .when(active, |el| el.bg(p.raised))
                    .child(icon(
                        source_glyph(&tab.source),
                        if active { p.accent } else { p.dim },
                    ))
                    .child(div().max_w(ui_px(176.)).truncate().child(tab.title()))
                    .child(button(("close", id), "close", "", p, cx, move |hub| {
                        hub.model.field.close(id)
                    }))
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        hub.focus.focus(w, cx);
                        hub.model.field.focus(id);
                        cx.notify();
                    }))
                    .on_mouse_down(
                        MouseButton::Right,
                        cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                            cx.stop_propagation();
                            let items = hub.tab_menu_items(id);
                            hub.open_context_menu(e.position, items, w, cx);
                        }),
                    ),
            );
        }
        div()
            .flex()
            .flex_none()
            .items_center()
            .h(ui_px(44.))
            .border_b_1()
            .border_color(p.border)
            .pr_2()
            .child(tabs)
            .child(self.source_button("add", true, p, cx))
            .child(popup_button(
                Button::new("layout")
                    .tooltip("Session layout")
                    .child(icon("split", p.muted)),
                Anchor::TopRight,
                Self::layout_menu_items,
                p,
                cx,
            ))
    }
}
