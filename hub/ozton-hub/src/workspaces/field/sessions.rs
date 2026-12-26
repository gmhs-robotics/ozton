use gpui::{prelude::*, *};
use gpui_component::button::Button;

use crate::{
    shell::{
        navigator::{self, button, source_glyph},
        popup_menus::popup_button,
        Hub,
    },
    theme::{ui_px, Palette},
    ui::{self as controls, icons::icon},
};

#[derive(Default)]
pub(crate) struct SessionStrip {
    scroll: ScrollHandle,
    active: Option<u64>,
    width: f32,
}

impl Hub {
    pub(crate) fn sessions(&mut self, width: f32, p: Palette, cx: &Context<Self>) -> Div {
        let strip = &mut self.session_strip;
        let active = self.model.field.active;
        if strip.active != active || strip.width != width {
            strip.width = width;
            strip.active = active;
            if let Some(index) = self
                .model
                .field
                .tabs
                .iter()
                .position(|t| Some(t.id) == active)
            {
                strip.scroll.scroll_to_item(index);
            }
        }
        let mut tabs = div()
            .id("sessions")
            .track_scroll(&strip.scroll)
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
                    .map(|el| controls::interactive(el, p))
                    .role(Role::Button)
                    .aria_selected(active)
                    .h(ui_px(44.))
                    .border_b_2()
                    .border_color(if active { p.accent } else { p.bg })
                    .when(active, |el| el.bg(p.raised))
                    .child(icon(
                        source_glyph(&tab.source),
                        if active { p.accent } else { p.dim },
                    ))
                    .child(navigator::source_label(
                        tab,
                        (width - 210.).clamp(64., 220.),
                    ))
                    .child(
                        button(("close", id), "close", "", p, cx, move |hub| {
                            hub.model.field.close(id)
                        })
                        .tooltip(|w, cx| {
                            gpui_component::tooltip::Tooltip::new("Close source").build(w, cx)
                        }),
                    )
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
            .child(self.source_button("add", width >= 540., p, cx))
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
