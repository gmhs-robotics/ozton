//! Commands and navigation shared by the expanded and compact workspaces.
use super::*;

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
        .h(px(32.))
        .min_w(px(32.))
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
        .h(px(40.))
        .px_4()
        .flex()
        .items_center()
        .text_size(px(11.))
        .font_weight(FontWeight::SEMIBOLD)
        .text_color(p.dim)
        .child(label)
}
impl Hub {
    pub(super) fn bar(&self, p: Palette, compact: bool, cx: &Context<Self>) -> Div {
        let name = self
            .model
            .project
            .as_ref()
            .map_or("Project", |project| project.name.as_str());
        div()
            .flex()
            .h(px(48.))
            .flex_none()
            .px_3()
            .gap_1()
            .items_center()
            .border_b_1()
            .border_color(p.border)
            .when(compact, |el| {
                el.child(button("menu", "menu", "", p, cx, |hub| {
                    hub.menu = Some(Menu::Navigation)
                }))
            })
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .px_1()
                    .child(brand(self.model.prefs.light, 20.)),
            )
            .child(div().mx_2().h(px(20.)).w_px().bg(p.border))
            .child(
                button("project", "folder", name, p, cx, |hub| {
                    hub.menu = Some(Menu::Project)
                })
                .max_w(px(236.))
                .overflow_hidden()
                .child(icon("down", p.dim)),
            )
            .child(div().flex_1())
            .child(
                button(
                    "quick",
                    "search",
                    if compact { "" } else { "Quick Actions" },
                    p,
                    cx,
                    |hub| hub.model.open_quick_actions(),
                )
                .when(!compact, |el| {
                    el.child(
                        div()
                            .text_size(px(11.))
                            .px_1()
                            .border_1()
                            .border_color(p.border)
                            .rounded_sm()
                            .child("F1"),
                    )
                }),
            )
            .child(button("output", "terminal", "", p, cx, |hub| {
                hub.model.terminal.toggle()
            }))
            .when(matches!(self.model.page, Page::Field | Page::Robot), |el| {
                el.child(button("toggle", "side", "", p, cx, Self::toggle_inspector))
            })
    }
    pub(super) fn toggle_inspector(&mut self) {
        let field = &mut self.model.field;
        field.hide_sidebar = !field.hide_sidebar;
        field.show_inspector_drawer = !field.show_inspector_drawer;
    }
    pub(super) fn navigator(&self, p: Palette, cx: &Context<Self>) -> impl IntoElement {
        let mut nav = div()
            .id("navigator")
            .flex_none()
            .overflow_y_scroll()
            .bg(p.panel)
            .w(px(240.))
            .border_r_1()
            .border_color(p.border)
            .pt_1()
            .child(caption("WORKSPACE", p));
        for (page, glyph) in Page::ALL
            .into_iter()
            .zip(["robot", "field", "record", "pulse", "tune", "chip", "gear"])
        {
            let selected = page == self.model.page;
            nav = nav.child(
                div()
                    .id(page.label())
                    .flex()
                    .items_center()
                    .h(px(36.))
                    .gap_3()
                    .pl(px(17.))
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
        nav = nav.child(div().h_px().my_3().bg(p.border)).child(
            caption("SOURCES", p).justify_between().child(button(
                "new",
                "plus",
                "",
                p,
                cx,
                |hub| hub.menu = Some(Menu::Source),
            )),
        );
        for tab in &self.model.field.tabs {
            let id = tab.id;
            let active = self.model.page == Page::Field && Some(id) == self.model.field.active;
            nav = nav.child(
                div()
                    .id(("source", id))
                    .mx_2()
                    .px_3()
                    .h(px(36.))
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
                    .child(div().flex_1().truncate().child(tab.title()))
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.menu = None;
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
        nav
    }
}
