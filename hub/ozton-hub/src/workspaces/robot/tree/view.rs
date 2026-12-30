mod row;
use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;

use super::{rows::Row, Branch, Hub, Item, ScrollStrategy, State};
use crate::{
    models::robot::tree::Hierarchy,
    theme::{ui_px, Palette},
    ui::{icons::icon_sized, interactive},
    Form,
};

impl State {
    pub(super) fn reveal(&mut self, item: &Item, model: Option<&Hierarchy>) {
        match item {
            Item::Part(id) | Item::Branch(Branch::Cad(id)) => {
                let Some(model) = model else { return };
                let mut next = model.nodes[*id].parent;
                while let Some(index) = next {
                    self.open.insert(Branch::Cad(index));
                    next = model.nodes[index].parent;
                }
            }
            Item::Feature(group, _) => {
                self.open.insert(*group);
            }
            _ => {
                self.open.insert(Branch::Components);
                self.open.insert(match item {
                    Item::String(_) => Branch::Strings,
                    Item::Band(..) => Branch::Bands,
                    Item::Slide(_) => Branch::Slides,
                    Item::Tag(_) => Branch::Tags,
                    _ => Branch::Materials,
                });
            }
        }
    }
}

impl Hub {
    pub(crate) fn robot_tree(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let selection = self.tree_selection();
        let app = &mut self.model;
        let Some(bundle) = app.sim_config.bundle() else {
            return div();
        };
        let tree = app.preview_geometry.robot().map(|r| r.hierarchy());
        let state = &mut app.robot_ui.tree;
        if let Some(m) = tree {
            if state.source.as_ref() != Some(&bundle.bundle_dir) {
                state.source = Some(bundle.bundle_dir.clone());
                state.open.clear();
                state.open.insert(Branch::Components);
                state.open.extend(m.roots.iter().copied().map(Branch::Cad));
                state.last_selection.clear();
            }
        }
        let changed = selection != state.last_selection;
        if changed {
            for item in &selection {
                state.reveal(item, tree);
            }
            state.last_selection.clone_from(&selection);
        }
        let collapsed = state.collapsed;
        let header = div()
            .flex()
            .flex_none()
            .h(ui_px(40.))
            .items_center()
            .gap_1()
            .px_1()
            .border_b_1()
            .border_color(p.border)
            .child(
                interactive(
                    div()
                        .id("toggle-tree")
                        .flex()
                        .gap_1()
                        .items_center()
                        .px_1()
                        .h(ui_px(30.)),
                    p,
                )
                .aria_label("Toggle feature tree")
                .child(icon_sized(
                    if collapsed { "right" } else { "down" },
                    p.muted,
                    14.,
                ))
                .child(
                    div()
                        .text_size(ui_px(12.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .child("Feature tree"),
                )
                .on_click(cx.listener(|hub, _, _, cx| {
                    let state = &mut hub.model.robot_ui.tree;
                    state.collapsed = !state.collapsed;
                    hub.model.robot_ui.hovered_string = None;
                    cx.notify();
                })),
            )
            .child(div().flex_1().min_w_0().when(!collapsed, |el| {
                let mut form = Form::new("tree-filter", p, &mut self.fields, w, cx);
                if form.text(&mut state.query, "Search") {
                    app.robot_ui.hovered_string = None;
                    state.scroll.scroll_to_item(0, ScrollStrategy::Top);
                }
                el.child(form.finish())
            }))
            .child(
                interactive(
                    div()
                        .id("add-component")
                        .size(ui_px(28.))
                        .flex()
                        .items_center()
                        .justify_center(),
                    p,
                )
                .aria_label("Add component")
                .child(icon_sized("plus", p.text, 17.))
                .tooltip(|w, cx| Tooltip::new("Add component").build(w, cx))
                .on_click(cx.listener(|hub, _, w, cx| {
                    hub.open_robot_add_menu(w, cx);
                    cx.notify();
                })),
            );
        let panel = div()
            .flex()
            .flex_col()
            .flex_none()
            .min_w_0()
            .bg(p.panel)
            .child(header);
        if collapsed {
            return panel;
        }
        let tags = app
            .project
            .as_ref()
            .map(|p| p.all_robot_tags())
            .unwrap_or_default();
        let rows = state.rows(tree, bundle, &tags);
        if changed {
            if let Some(i) = rows.iter().position(|row| selection.contains(&row.item)) {
                state.scroll.scroll_to_item(i, ScrollStrategy::Center);
            }
        }
        let searching = !state.query.trim().is_empty();
        let handle = state.scroll.clone();
        let height = self.tree_height(f32::from(w.viewport_size().height));
        let panel = panel
            .h(ui_px(height))
            .max_h(relative(0.65))
            .border_b_1()
            .border_color(p.border);
        if rows.is_empty() {
            return panel.child(div().p_3().text_size(ui_px(13.)).text_color(p.muted).child(
                if searching {
                    "No matching features"
                } else {
                    "Loading assembly…"
                },
            ));
        }
        panel.child(
            uniform_list(
                "robot-feature-tree",
                rows.len(),
                cx.processor(move |_, range: std::ops::Range<usize>, _, cx| {
                    range
                        .map(|index| {
                            let row = &rows[index];
                            row.render(index, selection.contains(&row.item), searching, p, cx)
                        })
                        .collect::<Vec<_>>()
                }),
            )
            .track_scroll(&handle)
            .flex_1()
            .min_h_0(),
        )
    }
}
