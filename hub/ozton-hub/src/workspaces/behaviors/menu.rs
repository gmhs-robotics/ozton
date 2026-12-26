use behaviors::Editor;

use super::*;

type MenuAction = (&'static str, &'static str, Rgba, fn(&mut Editor));

fn category(op: &Op) -> &'static str {
    use Op::*;
    match op {
        GameItem { .. } | Sequence { .. } | Curve { .. } | Op::Action { .. } => "Game actions",
        Group { .. } | All | Any | Not | Branch | Edge => "Logic",
        Stable { .. } | Count { .. } | Cooldown { .. } | Elapsed { .. } => "Time & counters",
        Partner { .. } | Assert { .. } | Fail { .. } => "Controller & checks",
        _ => "Conditions",
    }
}

impl Hub {
    pub(super) fn add_menu(
        &self,
        menu: graph::Menu,
        p: Palette,
        cx: &Context<Self>,
    ) -> impl IntoElement {
        let e = &self.model.behaviors;
        let size = e.view.size();
        let mut options: Vec<MenuAction> = vec![];
        if menu.tab {
            options.push(("Rename", "Double-click", p.text, Editor::begin_rename));
            options.push(("Duplicate profile", "", p.text, |e| e.new_tab(true)));
            options.push(("Delete profile", "", p.danger, Editor::delete_tab));
        } else if menu.context {
            if !e.selected.is_empty() {
                options.push(("Edit settings", "", p.text, |e| {
                    e.hide_properties = false;
                    e.preview.start = false;
                }));
                options.push(("Duplicate", "Shift+D", p.text, Editor::duplicate));
                options.push((
                    if menu.socket.is_some() {
                        "Disconnect socket"
                    } else {
                        "Disconnect all"
                    },
                    "",
                    p.text,
                    Editor::unlink,
                ));
                options.push(("Delete node", "Del", p.danger, Editor::remove));
            } else {
                options.push(("Fit all", "F", p.text, Editor::fit));
                options.push(("Arrange nodes", "", p.text, Editor::arrange));
            }
        }
        let categories = [
            "Conditions",
            "Game actions",
            "Logic",
            "Time & counters",
            "Controller & checks",
        ];
        let palette = behaviors::palette(e.game, e.preview.west);
        let entries = menu.category.map_or(categories.len(), |c| {
            1 + palette.iter().filter(|(_, op)| category(op) == c).count()
        });
        let rows = options.len() + if menu.tab { 0 } else { entries + 1 };
        let h = (rows as f32 * 30. + 14.).min(size.y);
        let at = menu
            .at
            .min((size - Vec2::new(230., h) - Vec2::splat(4.)).max(Vec2::ZERO));
        let mut list = div()
            .id("node-menu")
            .absolute()
            .top(px(at.y))
            .left(px(at.x))
            .occlude()
            .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .rounded_lg()
            .shadow_lg()
            .w(px(230.))
            .max_h(px(h))
            .overflow_y_scroll()
            .p_1()
            .flex()
            .flex_col();
        let row = |title: &'static str| {
            div()
                .id(title)
                .flex()
                .flex_none()
                .items_center()
                .justify_between()
                .h(px(30.))
                .px_2()
                .cursor_pointer()
                .rounded_md()
                .hover(move |s| s.bg(p.raised))
        };
        for (title, hint, color, action) in options {
            list = list.child(
                row(title)
                    .text_color(color)
                    .child(title)
                    .child(div().text_color(p.dim).child(hint))
                    .on_click(cx.listener(move |h, _, w, cx| {
                        h.focus.focus(w, cx);
                        let e = &mut h.model.behaviors;
                        action(e);
                        e.view.cancel();
                        cx.notify()
                    })),
            );
        }
        if menu.tab {
            return list;
        }
        list = list.child(
            div()
                .px_2()
                .h(px(30.))
                .flex()
                .items_center()
                .flex_none()
                .text_color(p.dim)
                .child("Add node    Shift+A"),
        );
        if let Some(c) = menu.category {
            list = list.child(
                row("back")
                    .child(format!("‹   {c}"))
                    .text_color(p.accent)
                    .on_click(cx.listener(|h, _, _, cx| {
                        if let Some(m) = &mut h.model.behaviors.view.menu {
                            m.category = None;
                        }
                        cx.notify()
                    })),
            );
            for (title, op) in palette.into_iter().filter(|(_, op)| category(op) == c) {
                list = list.child(
                    row(title)
                        .child(title)
                        .child(div().size(px(9.)).rounded_full().bg(cards::tint(&op, p)))
                        .on_click(cx.listener(move |h, _, w, cx| {
                            h.focus.focus(w, cx);
                            h.model.behaviors.add(title, op.clone());
                            cx.notify()
                        })),
                );
            }
        } else {
            for c in categories {
                list = list.child(row(c).child(c).child("›").on_click(cx.listener(
                    move |h, _, _, cx| {
                        if let Some(m) = &mut h.model.behaviors.view.menu {
                            m.category = Some(c);
                            m.context = false
                        }
                        cx.notify()
                    },
                )));
            }
        }
        list
    }
}
