mod row {
    use super::*;

    impl Row {
        pub(super) fn render(
            &self,
            index: usize,
            selected: bool,
            searching: bool,
            p: Palette,
            cx: &Context<Hub>,
        ) -> Stateful<Div> {
            let item = self.item.clone();
            let label = self.name.clone();
            let title = if matches!(item, Item::String(_)) {
                format!("{} · Rest length {}", label, self.note)
            } else {
                label.clone()
            };
            let color = if selected {
                p.accent
            } else if self.depth == 0 {
                p.text
            } else {
                p.muted
            };
            let row = div()
                .id(("feature", index))
                .aria_label(label.clone())
                .flex()
                .items_center()
                .gap_1p5()
                .w_full()
                .h(ui_px(25.))
                .pr_3()
                .pl(ui_px(6. + self.depth as f32 * 14.))
                .text_size(ui_px(13.))
                .text_color(if selected { p.accent } else { p.text })
                .when(selected, |el| el.bg(p.raised))
                .when(self.depth == 0, |el| el.font_weight(FontWeight::MEDIUM))
                .child(div().size(ui_px(13.)).flex_none().when_some(
                    self.expanded.filter(|_| !searching),
                    |el, open| {
                        el.child(icon_sized(
                            if open { "down" } else { "right" },
                            p.muted,
                            13.,
                        ))
                    },
                ))
                .child(icon_sized(self.glyph, color, 14.))
                .child(div().min_w_0().flex_1().truncate().child(label))
                .child(
                    div()
                        .text_size(ui_px(11.))
                        .text_color(p.muted)
                        .font_family(crate::theme::mono_font())
                        .child(self.note.clone()),
                )
                .tooltip(move |w, cx| Tooltip::new(title.clone()).build(w, cx));
            if self.expanded.is_some() && searching {
                return row;
            }
            let row = interactive(row, p).hover(move |s| s.bg(p.raised));
            let row = if let Item::String(id) = &item {
                let id = id.clone();
                row.on_hover(cx.listener(move |hub, over: &bool, _, cx| {
                    let current = &mut hub.model.robot_ui.hovered_string;
                    if *over {
                        *current = Some(id.clone());
                    } else if current.as_ref() == Some(&id) {
                        *current = None;
                    }
                    cx.notify();
                }))
            } else {
                row
            };
            row.on_click(cx.listener(move |hub, e: &ClickEvent, w, cx| {
                hub.focus.focus(w, cx);
                hub.activate_tree_item(&item, e.modifiers().shift);
                cx.notify();
            }))
        }
    }
}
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
    pub(super) fn reveal(
        &mut self,
        item: &Item,
        model: Option<&Hierarchy>,
        bundle: &ozton_robot_model::RobotCadBundle,
    ) {
        let Some(model) = model else { return };
        let mut next = item.owner(model, bundle).or_else(|| {
            model
                .roots
                .first()
                .copied()
                .filter(|_| model.roots.len() == 1)
        });
        while let Some(index) = next {
            self.open.insert(Branch::Cad(index));
            next = model.nodes[index].parent;
        }
    }
}

impl Hub {
    pub(crate) fn robot_tree(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        let selection = self.tree_selection();
        let app = &mut self.model;
        let bundle = app.sim_config.bundle();
        let tree = app.preview_geometry.robot().map(|r| r.hierarchy());
        let state = &mut app.robot_ui.tree;
        if let (Some(bundle), Some(m)) = (bundle, tree) {
            if state.source.as_ref() != Some(&bundle.document_path) {
                state.source = Some(bundle.document_path.clone());
                state.open.clear();
                state.open.extend(m.roots.iter().copied().map(Branch::Cad));
                state.last_selection.clear();
            }
        }
        let changed = selection != state.last_selection;
        if changed {
            if let Some(bundle) = bundle {
                for item in &selection {
                    state.reveal(item, tree, bundle);
                }
            }
            state.last_selection.clone_from(&selection);
        }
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
                div()
                    .flex_none()
                    .px_1()
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .child("Feature tree"),
            )
            .when(bundle.is_some(), |header| {
                let mut form = Form::new("tree-filter", p, &mut self.fields, w, cx);
                if form.text(&mut state.query, "Search") {
                    app.robot_ui.hovered_string = None;
                    state.scroll.scroll_to_item(0, ScrollStrategy::Top);
                }
                header.child(div().flex_1().min_w_0().child(form.finish()))
            })
            .when(bundle.is_some(), |header| {
                header.child(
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
                )
            });
        let panel = div()
            .flex()
            .flex_col()
            .flex_none()
            .min_w_0()
            .bg(p.panel)
            .child(header);
        let tags = app
            .project
            .as_ref()
            .map(|p| p.all_robot_tags())
            .unwrap_or_default();
        let rows = bundle.map_or_else(Vec::new, |bundle| state.rows(tree, bundle, &tags));
        let has_bundle = bundle.is_some();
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
                if !has_bundle {
                    "No assembly loaded"
                } else if searching {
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
