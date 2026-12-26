use super::*;

impl Hub {
    pub(super) fn behavior_tabs(&self, compact: bool, p: Palette, cx: &Context<Self>) -> Div {
        let e = &self.model.behaviors;
        let mut tabs = div()
            .id("behavior-tabs")
            .flex()
            .flex_1()
            .min_w_0()
            .overflow_x_scroll();
        for (i, name) in e.names().cloned().enumerate() {
            let right = name.clone();
            let active = e.name == name;
            tabs = tabs.child(
                div()
                    .id(("behavior-profile", i))
                    .flex()
                    .items_center()
                    .flex_none()
                    .px_3()
                    .h(ui_px(36.))
                    .gap_2()
                    .cursor_pointer()
                    .border_b_2()
                    .when_else(
                        active,
                        |el| el.bg(p.panel).border_color(p.accent),
                        |el| el.border_color(p.deep).text_color(p.muted),
                    )
                    .hover(move |s| s.bg(p.raised))
                    .child(icon("nodes", if active { p.accent } else { p.dim }))
                    .child(div().max_w(ui_px(184.)).truncate().child(name.clone()))
                    .on_mouse_down(
                        MouseButton::Left,
                        cx.listener(move |h, event: &MouseDownEvent, w, cx| {
                            h.focus.focus(w, cx);
                            let e = &mut h.model.behaviors;
                            if name != e.name {
                                e.select(name.clone())
                            }
                            e.view.cancel();
                            if event.click_count == 2 {
                                e.begin_rename()
                            }
                            cx.notify()
                        }),
                    )
                    .on_mouse_down(
                        MouseButton::Right,
                        cx.listener(move |h, event: &MouseDownEvent, w, cx| {
                            h.focus.focus(w, cx);
                            let e = &mut h.model.behaviors;
                            cx.stop_propagation();
                            let bounds = e.view.bounds;
                            if right != e.name {
                                e.select(right.clone());
                                e.view.bounds = bounds;
                            }
                            let x = e.view.local(event.position).x;
                            e.view.open_menu(Vec2::new(x, 0.));
                            e.view.menu.as_mut().unwrap().tab = true;
                            cx.notify()
                        }),
                    ),
            );
        }
        div()
            .flex()
            .items_center()
            .flex_none()
            .bg(p.deep)
            .child(tabs)
            .child(action_button(
                compact,
                "new-behavior",
                "plus",
                "New profile",
                p,
                cx,
                |h| h.model.behaviors.new_tab(false),
            ))
            .child(action_button(
                compact,
                "reload-behavior",
                "refresh",
                "Reload",
                p,
                cx,
                |h| {
                    h.model
                        .request(crate::desktop_transition::Transition::ReloadProfiles)
                },
            ))
    }
}
