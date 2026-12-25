//! Commands and navigation shared by the expanded and compact workspaces.
use gpui_component::{button::Button, tooltip::Tooltip};

use super::{popup_menus::popup_button, *};
use crate::theme::ui_px;

pub(super) fn button(
    id: impl Into<ElementId>,
    glyph: &str,
    label: impl Into<String>,
    p: Palette,
    cx: &Context<Hub>,
    action: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    let label = label.into();
    div()
        .id(id)
        .flex()
        .flex_none()
        .items_center()
        .justify_center()
        .gap_2()
        .h(ui_px(32.))
        .min_w(ui_px(32.))
        .px_2()
        .rounded_md()
        .cursor_pointer()
        .hover(move |el| el.bg(p.raised))
        .text_color(p.muted)
        .child(icon(glyph, p.muted))
        .when(!label.is_empty(), |el| el.child(label))
        .on_click(cx.listener(move |hub, _, window, cx| {
            hub.focus.focus(window, cx);
            hub.menu = None;
            action(hub);
            cx.notify();
        }))
}
pub(super) fn source_label(tab: &crate::desktop_field::Tab, max_width: f32) -> Stateful<Div> {
    let filename = tab.title();
    let title = match &tab.source {
        Source::Replay { run, .. } => runs_ui::recording_display_name(&run.path, None).0,
        _ => filename.clone(),
    };
    div()
        .id(("source-label", tab.id))
        .min_w_0()
        .max_w(ui_px(max_width))
        .truncate()
        .child(title)
        .tooltip(move |w, cx| Tooltip::new(filename.clone()).build(w, cx))
}

pub(super) fn source_glyph(source: &Source) -> &'static str {
    match source {
        Source::Usb(_) => "usb",
        Source::Replay { .. } => "record",
        Source::Simulation(_) => "sim",
        Source::Camera(_) => "camera",
    }
}
fn caption(label: &'static str, p: Palette) -> Div {
    div()
        .h(ui_px(40.))
        .px_4()
        .flex()
        .items_center()
        .text_size(ui_px(11.))
        .font_weight(FontWeight::SEMIBOLD)
        .text_color(p.dim)
        .child(label)
}
impl Hub {
    pub(super) fn bar(&self, p: Palette, compact: bool, w: &Window, cx: &Context<Self>) -> Div {
        let name = self
            .model
            .project
            .as_ref()
            .map_or("Project", |project| project.name.as_str());
        let controls = self.window_controls_layout(w, cx);
        let left_controls =
            self.render_window_controls("window-controls-left", &controls.left, true, p, w, cx);
        let right_controls =
            self.render_window_controls("window-controls-right", &controls.right, false, p, w, cx);
        let left_inset = super::titlebar::native_controls_inset(w);
        let scale = self.model.prefs.ui_scale();
        let available = f32::from(w.viewport_size().width - left_inset) / scale
            - 40. * (controls.left.len() + controls.right.len()) as f32;
        let condensed = available < 860.;
        let minimal = available < 540.;
        let has_left = left_controls.is_some();
        let has_right = right_controls.is_some();
        let radii = gpui_component::window_corner_radii(w, cx);
        div()
            .flex()
            .h(ui_px(48.))
            .flex_none()
            .when(left_inset > px(0.), |el| el.pl(left_inset))
            .when(left_inset == px(0.) && !has_left, |el| el.pl_3())
            .when(!has_right, |el| el.pr_3())
            .gap_1()
            .items_center()
            .rounded_tl(radii.top_left)
            .rounded_tr(radii.top_right)
            .border_b_1()
            .border_color(p.border)
            .when_some(left_controls, |el, group| {
                el.child(group).child(div().w_1())
            })
            .when(compact, |el| {
                el.child(popup_button(
                    Button::new("menu")
                        .child(icon("menu", p.text))
                        .tooltip("Navigate"),
                    Anchor::TopLeft,
                    Self::navigation_menu_items,
                    p,
                    cx,
                ))
            })
            .when(!condensed, |el| {
                el.child(
                    self.titlebar_drag_region("titlebar-brand-drag", w, cx)
                        .flex()
                        .flex_none()
                        .items_center()
                        .h_full()
                        .gap_2()
                        .px_1()
                        .child(brand(p.is_light, 20.)),
                )
                .child(div().mx_2().h(ui_px(20.)).w_px().bg(p.border))
            })
            .child(popup_button(
                Button::new("project")
                    .tooltip(name.to_owned())
                    .child(icon("folder", p.muted))
                    .when(!minimal, |el| {
                        el.child(
                            div()
                                .max_w(ui_px(if available < 710. { 88. } else { 176. }))
                                .truncate()
                                .child(name.to_owned()),
                        )
                        .child(icon("down", p.dim))
                    }),
                Anchor::TopLeft,
                Self::project_menu_items,
                p,
                cx,
            ))
            .child(
                self.titlebar_drag_region("titlebar-drag", w, cx)
                    .flex_1()
                    .h_full()
                    .min_w(ui_px(16.)),
            )
            .child(
                button(
                    "quick",
                    "search",
                    if available < 1140. {
                        ""
                    } else {
                        "Quick Actions"
                    },
                    p,
                    cx,
                    |hub| hub.model.open_quick_actions(),
                )
                .tooltip(|w, cx| Tooltip::new("Quick Actions (F1)").build(w, cx))
                .when(available >= 1140., |el| {
                    el.child(
                        div()
                            .text_size(ui_px(11.))
                            .px_1()
                            .border_1()
                            .border_color(p.border)
                            .rounded_sm()
                            .child("F1"),
                    )
                }),
            )
            .when(!minimal, |el| {
                el.child(self.device_bar(p, available < 1320., cx))
                    .child(div().mx_1().h(ui_px(20.)).w_px().bg(p.border))
                    .child(
                        button("output", "terminal", "", p, cx, |hub| {
                            hub.model.terminal.toggle()
                        })
                        .tooltip(|w, cx| Tooltip::new("Toggle terminal").build(w, cx)),
                    )
            })
            .when(matches!(self.model.page, Page::Field | Page::Robot), |el| {
                el.child(
                    button("toggle", "side", "", p, cx, Self::toggle_inspector)
                        .tooltip(|w, cx| Tooltip::new("Toggle inspector").build(w, cx)),
                )
            })
            .when(!minimal, |el| {
                el.child(div().mx_1().h(ui_px(20.)).w_px().bg(p.border))
                    .child(self.deploy_bar(p, available < 1050., cx))
            })
            .when_some(right_controls, |el, group| {
                el.child(div().mx_1().h(ui_px(20.)).w_px().bg(p.border))
                    .child(group)
            })
    }
    pub(super) fn toggle_inspector(&mut self) {
        self.model.field.inspector_open = Some(!self.panels.inspector_visible);
    }
    pub(super) fn navigator(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let mut body = div()
            .id("navigator-scroll")
            .flex_1()
            .min_h_0()
            .overflow_y_scroll()
            .pt_1()
            .child(caption("WORKSPACE", p));
        for (page, glyph) in Page::ALL
            .into_iter()
            .zip(["robot", "field", "nodes", "record", "chip"])
        {
            let selected = page == self.model.page;
            body = body.child(
                div()
                    .id(page.label())
                    .flex()
                    .items_center()
                    .h(ui_px(36.))
                    .gap_3()
                    .pl(ui_px(17.))
                    .border_l(px(3.))
                    .border_color(if selected { p.accent } else { p.panel })
                    .when(selected, |el| {
                        el.bg(p.raised).font_weight(FontWeight::SEMIBOLD)
                    })
                    .cursor_pointer()
                    .hover(move |el| el.bg(p.raised))
                    .child(icon(glyph, if selected { p.accent } else { p.dim }))
                    .child(page.label())
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        hub.menu = None;
                        hub.focus.focus(w, cx);
                        hub.model.page = page;
                        cx.notify();
                    })),
            );
        }
        body = body.child(div().h_px().my_3().bg(p.border)).child(
            caption("SOURCES", p)
                .justify_between()
                .child(self.source_button("new", false, p, cx)),
        );
        for tab in &self.model.field.tabs {
            let id = tab.id;
            let active = self.model.page == Page::Field && Some(id) == self.model.field.active;
            body = body.child(
                div()
                    .id(("source", id))
                    .mx_2()
                    .px_3()
                    .h(ui_px(36.))
                    .flex()
                    .gap_2()
                    .items_center()
                    .rounded_md()
                    .cursor_pointer()
                    .when(active, |el| el.bg(p.raised))
                    .hover(move |el| el.bg(p.raised))
                    .child(icon(
                        source_glyph(&tab.source),
                        if active { p.accent } else { p.muted },
                    ))
                    .child(source_label(tab, self.panels.nav))
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        hub.menu = None;
                        hub.focus.focus(w, cx);
                        hub.model.page = Page::Field;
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

        let settings_open = self.settings.open;
        let has_error = self.model.feedback.has_error();
        let footer = div()
            .flex_none()
            .border_t_1()
            .border_color(p.border)
            .px_2()
            .py_1p5()
            .flex()
            .items_center()
            .gap_1()
            .child(
                div()
                    .id("sidebar-settings-btn")
                    .relative()
                    .size(ui_px(30.))
                    .rounded_md()
                    .flex()
                    .items_center()
                    .justify_center()
                    .cursor_pointer()
                    .when(settings_open, |el| el.bg(p.raised))
                    .hover(move |el| el.bg(p.raised))
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Settings (Ctrl+,)").build(w, cx)
                    })
                    .child(icon("gear", if settings_open { p.accent } else { p.muted }))
                    .when(has_error, |el| {
                        el.child(
                            div()
                                .absolute()
                                .top(ui_px(5.))
                                .right(ui_px(5.))
                                .size(ui_px(7.))
                                .rounded_full()
                                .bg(p.yellow)
                                .border_1()
                                .border_color(p.panel),
                        )
                    })
                    .on_click(cx.listener(|hub, _, w, cx| {
                        hub.toggle_settings(w, cx);
                        cx.notify();
                    })),
            )
            .child(
                div()
                    .id("sidebar-diagnostics-btn")
                    .size(ui_px(30.))
                    .rounded_md()
                    .flex()
                    .items_center()
                    .justify_center()
                    .cursor_pointer()
                    .hover(move |el| el.bg(p.raised))
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Hub Diagnostics").build(w, cx)
                    })
                    .child(icon("pulse", p.muted))
                    .on_click(cx.listener(|hub, _, w, cx| {
                        hub.open_settings(settings::SettingsSection::Diagnostics, w, cx);
                        cx.notify();
                    })),
            )
            .child(
                div()
                    .id("sidebar-shortcuts-btn")
                    .size(ui_px(30.))
                    .rounded_md()
                    .flex()
                    .items_center()
                    .justify_center()
                    .cursor_pointer()
                    .hover(move |el| el.bg(p.raised))
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Keybindings").build(w, cx)
                    })
                    .child(icon("keyboard", p.muted))
                    .on_click(cx.listener(|hub, _, w, cx| {
                        hub.open_settings(settings::SettingsSection::Keybindings, w, cx);
                        cx.notify();
                    })),
            );

        div()
            .id("navigator")
            .flex_none()
            .flex()
            .flex_col()
            .h_full()
            .bg(p.panel)
            .w(ui_px(self.panels.nav))
            .border_r_1()
            .border_color(p.border)
            .child(body)
            .child(footer)
    }
}
