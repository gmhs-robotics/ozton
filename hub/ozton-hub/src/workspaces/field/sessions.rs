use gpui::{prelude::*, *};
use gpui_component::button::Button as GpuiButton;

use crate::{
    shell::{navigator::source_glyph, popup_menus::popup_button, Hub},
    theme::Palette,
    ui::{icons::icon, Button, ButtonSize, TabBar, TabItem},
    workspaces::{field::Source, runs as runs_ui},
};

const TAB_BAR_HEIGHT: f32 = 44.;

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
        let max_label_width = (width - 210.).clamp(64., 220.);
        let mut bar = TabBar::new("sessions", p)
            .height(TAB_BAR_HEIGHT)
            .bg(p.bg)
            .scroll_handle(&strip.scroll);
        for tab in &self.model.field.tabs {
            let id = tab.id;
            let active = Some(id) == self.model.field.active;
            let filename = tab.title();
            let title = match &tab.source {
                Source::Replay { run, .. } => runs_ui::recording_display_name(&run.path, None).0,
                _ => filename.clone(),
            };
            let close = Button::Quiet
                .builder(("close", id), p)
                .size(ButtonSize::IconSm)
                .left_icon("close")
                .aria_label("Close source")
                .tooltip("Close source")
                .into_div()
                .on_click(cx.listener(move |hub, _, w, cx| {
                    cx.stop_propagation();
                    hub.focus.focus(w, cx);
                    hub.menu = None;
                    hub.model.field.close(id);
                    cx.notify();
                }));
            let item = TabItem::new(("session", id), title, active, p)
                .height(TAB_BAR_HEIGHT)
                .icon(source_glyph(&tab.source))
                .max_label_width(max_label_width)
                .tooltip(filename)
                .close_button(close)
                .into_div()
                .when(active, |el| el.bg(p.raised))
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
                );
            bar = bar.tab(item);
        }
        bar.trailing(self.source_button("add", width >= 540., p, cx))
            .trailing(popup_button(
                GpuiButton::new("layout")
                    .tooltip("Session layout")
                    .child(icon("split", p.muted)),
                Anchor::TopRight,
                Self::layout_menu_items,
                p,
                cx,
            ))
            .into_div()
    }
}
