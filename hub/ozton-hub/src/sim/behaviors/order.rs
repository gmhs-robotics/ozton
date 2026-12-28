//! The saved route vector is also the runner's evaluation order.
use gpui::{prelude::*, *};
use gpui_component::list::ListItem;

use super::{Editor, Form};
use crate::theme::Palette;

#[derive(Clone)]
struct Drag {
    list: u64,
    name: String,
    p: Palette,
}
impl Render for Drag {
    fn render(&mut self, _: &mut Window, _: &mut Context<Self>) -> impl IntoElement {
        div()
            .px_3()
            .py_1()
            .rounded_md()
            .bg(self.p.raised)
            .text_color(self.p.text)
            .child(self.name.clone())
    }
}

impl Editor {
    fn reorder(&mut self, route: &str, from: &str, to: &str) {
        let Some(names) = self.draft.routes.get_mut(route) else {
            return;
        };
        let index = |name: &str| names.iter().position(|n| n == name);
        if let (Some(i), Some(j)) = (index(from), index(to)) {
            let value = names.remove(i);
            names.insert(j, value);
            self.checkpoint();
        }
    }

    pub(super) fn assignment(&mut self, ui: &mut Form, route: &str, editable: bool) {
        let list = ui.list_id((route, self.draft.assigned(route)));
        if let Some((from, to)) = ui.take_drop(list).filter(|_| editable) {
            self.reorder(route, &from, &to);
        }
        let names = self.draft.assigned(route).to_vec();
        let list = ui.list_id((route, &names));
        ui.strong(format!("{} · {} enabled", route, names.len()));
        if names.len() > 1 && editable {
            ui.weak("Drag to set update order.");
        }
        ui.enabled(editable, |ui| {
            for (i, name) in names.iter().enumerate() {
                let p = ui.p;
                let target = name.clone();
                let owner = ui.cx.weak_entity();
                let row = ListItem::new((SharedString::from(format!("profile-{list}")), i))
                    .w_full()
                    .gap_2()
                    .px_1()
                    .py_1()
                    .rounded_md()
                    .bg(p.raised)
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .w_full()
                            .child(div().flex().gap(px(2.)).children((0..2).map(|_| {
                                div().flex().flex_col().gap(px(2.)).children(
                                    (0..3).map(|_| div().size(px(3.)).rounded_full().bg(p.dim)),
                                )
                            })))
                            .child(div().text_color(p.accent).child(format!("{:02}", i + 1)))
                            .child(div().flex_1().truncate().child(name.clone())),
                    )
                    .when(editable, |row| {
                        row.cursor_grab()
                            .on_drag(
                                Drag {
                                    list,
                                    name: name.clone(),
                                    p,
                                },
                                |drag, _, _, cx| cx.new(|_| drag.clone()),
                            )
                            .drag_over::<Drag>(move |style, _, _, _| {
                                style.bg(p.border).border_color(p.accent).border_1()
                            })
                            .on_drop::<Drag>(move |drag, _, cx| {
                                if drag.list == list {
                                    let _ = owner.update(cx, |hub, cx| {
                                        hub.fields.list_drop =
                                            Some((list, drag.name.clone(), target.clone()));
                                        cx.notify();
                                    });
                                }
                            })
                    });
                ui.scope(name, |ui| {
                    ui.row(|ui| {
                        ui.push(div().flex_1().min_w_0().child(row));
                        if ui.button("×") {
                            self.assign(name, route);
                            self.checkpoint();
                        }
                    })
                });
            }
            let available = self
                .draft
                .profiles
                .keys()
                .filter(|name| !names.contains(name))
                .map(|name| (name.clone(), name.clone()))
                .collect::<Vec<_>>();
            if !available.is_empty() {
                let mut add = String::new();
                ui.select("Add profile", &mut add, available);
                if !add.is_empty() {
                    self.assign(&add, route);
                    self.checkpoint();
                }
            }
            if ui.button("New profile…") {
                self.route = route.into();
                self.new_tab(false);
                // Empty graphs are not valid programs. Assign once the operator has added nodes.
                self.open_requested = true;
                self.checkpoint();
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::Editor;
    #[test]
    fn drag_moves_instead_of_swapping_and_preserves_other_routes() {
        let mut editor = Editor::default();
        for name in ["a", "b", "c"] {
            editor.assign(name, "main");
        }
        editor.assign("b", "other");
        editor.reorder("main", "a", "c");
        assert_eq!(editor.draft.assigned("main"), ["b", "c", "a"]);
        editor.reorder("main", "a", "b");
        assert_eq!(editor.draft.assigned("main"), ["a", "b", "c"]);
        assert_eq!(editor.draft.assigned("other"), ["b"]);
    }
}
