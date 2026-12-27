use gpui::{prelude::*, *};
use gpui_component::{
    button::Button as GpuiButton,
    tab::{Tab, TabBar},
    Sizable as _, Size,
};

use crate::{
    shell::{commands::Command, navigator::source_glyph, popup_menus::popup_button, Hub},
    theme::{ui_px, Palette},
    ui::{
        icons::{icon, icon_sized},
        tooltip, Button, ButtonSize,
    },
    workspaces::{field::Source, runs as runs_ui},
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
        const ICON_INSET: f32 = 14.;
        let max_label_width = (width - 210.).clamp(64., 220.);
        let mut bar = TabBar::new("sessions")
            .underline()
            .with_size(Size::Large)
            .bg(p.bg)
            .border_b_1()
            .border_color(p.border)
            .max_width(px(max_label_width + 58. + ICON_INSET))
            .track_scroll(&strip.scroll);
        for (index, tab) in self.model.field.tabs.iter().enumerate() {
            let id = tab.id;
            let active = Some(id) == self.model.field.active;
            let filename = tab.title();
            let title = match &tab.source {
                Source::Replay { run, .. } => runs_ui::recording_display_name(&run.path, None).0,
                _ => filename.clone(),
            };
            let close = Button::Quiet
                .component_sized(("close", id), ButtonSize::IconSm, true, p)
                .accessibility_label("Close source")
                .tooltip("Close source")
                .child(icon_sized("close", p.muted, 13.))
                .on_click(cx.listener(move |hub, _, w, cx| {
                    cx.stop_propagation();
                    hub.focus.focus(w, cx);
                    hub.menu = None;
                    hub.dispatch(Command::CloseTab(id), w, cx);
                }));
            let item = Tab::new()
                .pl(ui_px(ICON_INSET))
                .label(title)
                .prefix(icon_sized(
                    source_glyph(&tab.source),
                    if active { p.accent } else { p.muted },
                    15.,
                ))
                .suffix(close)
                .when(self.context_menu.is_none(), |item| {
                    item.tooltip(tooltip(filename))
                })
                .on_click(cx.listener(move |hub, _, w, cx| {
                    hub.focus.focus(w, cx);
                    hub.dispatch(Command::FocusTab(id), w, cx);
                }))
                .on_mouse_down(
                    MouseButton::Right,
                    cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        let items = hub.tab_menu_items(id);
                        hub.open_context_menu(e.position, items, w, cx);
                    }),
                );
            bar = bar
                .child(item)
                .when(active, |bar| bar.selected_index(index));
        }
        div().flex_none().child(
            bar.suffix(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .pr_2()
                    .when(width >= 640., |el| el.children(self.tab_prompts(p)))
                    .child(self.source_button("add", width >= 540., p, cx))
                    .child(popup_button(
                        GpuiButton::new("layout")
                            .tooltip("Session layout")
                            .child(icon("split", p.muted)),
                        Anchor::TopRight,
                        Self::layout_menu_items,
                        p,
                        cx,
                    )),
            ),
        )
    }
}
