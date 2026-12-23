//! Project-level teammate graph workspace.
mod board;
mod cards;
mod menu;
mod wires;
use glam::Vec2;
use navigator::button;
use ozton_sim_core::behavior::{Node, Op};

use super::*;
use crate::{
    desktop_sim::behaviors::{
        self,
        graph::{self, ports, Kind, Socket},
    },
    theme::ui_px,
};

impl Hub {
    pub(super) fn behavior_workspace(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let Some(root) = self.model.root().map(ToOwned::to_owned) else {
            return div();
        };
        let busy = self.model.busy();
        let sim = self
            .model
            .field
            .active
            .and_then(|id| self.model.field.tab_mut(id))
            .and_then(|tab| match &mut tab.source {
                Source::Simulation(s) => Some(s),
                _ => None,
            });
        let editor = &mut self.model.behaviors;
        editor.load_once(&root);
        let mut active = vec![];
        let mut form = Form::new("behavior-properties", p, &mut self.fields, w, cx);
        editor.sidebar(&mut form, sim.as_ref().map(|s| s.effective_field_id()));
        if let Some(sim) = sim {
            let path = sim.capture_path().map(ToOwned::to_owned);
            sim.behaviors.refresh(path.as_deref());
            if sim.running() {
                active = sim
                    .behaviors
                    .report
                    .active
                    .get(&editor.name)
                    .cloned()
                    .unwrap_or_default();
            }
        }
        let properties = form.finish();
        let dirty = editor.dirty();
        let hidden = editor.hide_properties;
        let enabled = !editor.name.is_empty();
        let name = if enabled {
            editor.name.clone()
        } else {
            "Behaviors".into()
        };
        let zoom = editor.view.zoom;
        let hint = if !editor.view.hint.is_empty() {
            editor.view.hint.clone()
        } else {
            "Drag sockets to connect   ·   Right-click input to disconnect   ·   Scroll to zoom"
                .into()
        };
        let bar = div()
            .flex()
            .items_center()
            .flex_none()
            .h(ui_px(46.))
            .px_2()
            .gap_1()
            .bg(p.panel)
            .border_b_1()
            .border_color(p.border)
            .child(icon("nodes", p.accent))
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .truncate()
                    .font_weight(FontWeight::SEMIBOLD)
                    .child(name),
            )
            .when(enabled, |el| {
                el.child(
                    button("add-node", "plus", "Add node", p, cx, |h| {
                        let v = &mut h.model.behaviors.view;
                        v.menu = !v.menu
                    })
                    .bg(p.raised),
                )
                .child(button("arrange", "nodes", "Arrange", p, cx, |h| {
                    h.model.behaviors.arrange()
                }))
                .child(button("fit", "corner", "Fit", p, cx, |h| {
                    h.model.behaviors.fit()
                }))
                .child(
                    div()
                        .text_size(ui_px(11.))
                        .text_color(p.dim)
                        .child(format!("{:.0}%", zoom * 100.)),
                )
            })
            .child(button("properties", "side", "", p, cx, |h| {
                let e = &mut h.model.behaviors;
                e.hide_properties = !e.hide_properties
            }));
        let sidebar = div()
            .flex()
            .flex_col()
            .min_h_0()
            .w(ui_px(308.))
            .flex_none()
            .border_l_1()
            .border_color(p.border)
            .bg(p.panel)
            .child(
                div()
                    .flex()
                    .items_center()
                    .h(ui_px(46.))
                    .flex_none()
                    .px_3()
                    .border_b_1()
                    .border_color(p.border)
                    .child(
                        div()
                            .flex_1()
                            .text_color(if dirty { p.accent } else { p.dim })
                            .child(if dirty {
                                "Unsaved changes"
                            } else {
                                "Properties"
                            }),
                    )
                    .child(
                        button("save-graphs", "check", "Save profiles", p, cx, |h| {
                            if !h.model.busy() && h.model.behaviors.dirty() {
                                h.model.behaviors.save()
                            }
                        })
                        .when(dirty && !busy, |el| {
                            el.bg(p.accent)
                                .text_color(p.on_action)
                                .hover(move |el| el.bg(p.accent))
                        })
                        .when(!dirty || busy, |el| el.opacity(0.55)),
                    ),
            )
            .child(
                div()
                    .id("behavior-sidebar")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .p_3()
                    .child(properties),
            );
        let board = self.graph_board(p, &active, cx);
        div()
            .flex()
            .flex_1()
            .min_w_0()
            .min_h_0()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .flex_1()
                    .min_w_0()
                    .child(bar)
                    .child(board)
                    .child(
                        div()
                            .h(ui_px(30.))
                            .flex_none()
                            .flex()
                            .items_center()
                            .px_3()
                            .bg(p.panel)
                            .border_t_1()
                            .border_color(p.border)
                            .text_size(ui_px(11.))
                            .text_color(p.muted)
                            .child(div().truncate().child(hint)),
                    ),
            )
            .when(!hidden, |el| el.child(sidebar))
    }
}
