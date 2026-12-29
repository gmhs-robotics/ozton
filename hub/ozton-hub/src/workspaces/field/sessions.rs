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
pub(crate) struct SessionStrip([Strip; 2]);

#[derive(Default)]
struct Strip {
    scroll: ScrollHandle,
    active: Option<u64>,
    width: f32,
}

impl Hub {
    pub(crate) fn sessions(
        &mut self,
        selected: Option<u64>,
        width: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let field = &self.model.field;
        let controller = self.model.controller_target();
        let side = selected.map_or(0, |id| field.side(id));
        let detached = field
            .tabs
            .iter()
            .any(|t| Some(t.id) == selected && t.detached);
        let tabs = field.tabs.iter().filter(|tab| {
            if detached {
                Some(tab.id) == selected
            } else {
                !tab.detached && field.side(tab.id) == side
            }
        });
        let strip = &mut self.session_strip.0[side];
        if !detached && (strip.active != selected || strip.width != width) {
            strip.width = width;
            strip.active = selected;
            if let Some(index) = tabs.clone().position(|t| Some(t.id) == selected) {
                strip.scroll.scroll_to_item(index);
            }
        }
        const ICON_INSET: f32 = 14.;
        let max_label_width = (width - 210.).clamp(64., 220.);
        let mut bar = TabBar::new(("sessions", side))
            .underline()
            .with_size(Size::Large)
            .bg(if detached || selected == field.active {
                p.bg
            } else {
                p.panel
            })
            .border_b_1()
            .border_color(p.border)
            .max_width(px(max_label_width + 58. + ICON_INSET))
            .when(!detached, |bar| bar.track_scroll(&strip.scroll));
        for (index, tab) in tabs.enumerate() {
            let id = tab.id;
            let active = Some(id) == selected;
            let focused = detached || Some(id) == field.active;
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
                    if !detached {
                        hub.focus.focus(w, cx);
                    }
                    hub.menu = None;
                    hub.dispatch(Command::CloseTab(id), w, cx);
                }));
            let item = Tab::new()
                .pl(ui_px(ICON_INSET))
                .label(title)
                .prefix(icon_sized(
                    if controller == Some(id) {
                        "controller"
                    } else {
                        source_glyph(&tab.source)
                    },
                    if focused { p.accent } else { p.muted },
                    15.,
                ))
                .suffix(close)
                .when(self.context_menu.is_none(), |item| {
                    item.tooltip(tooltip(filename))
                })
                .on_click(cx.listener(move |hub, _, w, cx| {
                    if !detached {
                        hub.focus.focus(w, cx);
                        hub.dispatch(Command::FocusTab(id), w, cx);
                    }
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
        if detached {
            return div().flex_none().child(
                bar.suffix(
                    Button::Quiet
                        .component("reattach", true, p)
                        .accessibility_label("Move to main window")
                        .tooltip("Move to main window")
                        .child(icon("popout", p.muted))
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            if let Some(id) = selected {
                                hub.dispatch(Command::DetachFieldTab(id, false), w, cx);
                            }
                        })),
                ),
            );
        }
        div().flex_none().min_w_0().overflow_hidden().child(
            bar.suffix(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .pr_2()
                    .capture_any_mouse_down(cx.listener(move |hub, _, _, cx| {
                        if let Some(id) = selected {
                            hub.model.field.focus(id);
                            cx.notify();
                        }
                    }))
                    .when(width >= 640., |el| el.children(self.tab_prompts(p)))
                    .child(self.source_button(
                        if side == 0 { "add" } else { "add-second" },
                        width >= 540.,
                        p,
                        cx,
                    ))
                    .child(popup_button(
                        GpuiButton::new(("layout", side))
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
