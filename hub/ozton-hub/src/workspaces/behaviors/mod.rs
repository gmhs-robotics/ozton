//! Project-level teammate graph workspace.
mod board;
mod cards;
mod menu;
mod tabs;
mod wires;
use glam::Vec2;
use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;
use ozton_sim_core::behavior::{Node, Op};

use crate::{
    shell::{navigator, Hub},
    sim::behaviors::{
        self,
        graph::{self, ports, Kind, Socket},
    },
    theme::{ui_px, Palette},
    ui::{icons::icon, Button, Form},
    workspaces::field::Source,
};

fn action_button(
    compact: bool,
    id: &'static str,
    glyph: &str,
    label: &'static str,
    p: Palette,
    cx: &Context<Hub>,
    action: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    let text = if compact { "" } else { label };
    navigator::button(id, glyph, text, p, cx, action).when(compact, |el| {
        el.tooltip(move |w, cx| Tooltip::new(label).build(w, cx))
    })
}

impl Hub {
    pub(crate) fn behavior_workspace(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let Some(root) = self.model.root().map(ToOwned::to_owned) else {
            return div();
        };
        let busy = self.model.busy();
        let width =
            f32::from(w.viewport_size().width) / self.model.prefs.ui_scale() - self.panels.nav;
        let sidebar_width = (width - 420.).clamp(260., 308.);
        self.model.prepare_preview();
        self.model.behaviors.preview.top.poll(cx);
        self.model.behaviors.preview.side.poll(cx);
        let mut sim = self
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
        editor.checkpoint();
        let rename = editor.renaming.then(|| {
            let mut form = Form::new("rename-profile", p, &mut self.fields, w, cx);
            editor.rename_form(&mut form);
            form.finish()
        });
        let mut active = vec![];
        let mut form = Form::new("behavior-properties", p, &mut self.fields, w, cx);
        editor.set_field(
            sim.as_ref()
                .map_or_else(|| editor.layout().id, |s| s.effective_field_id()),
        );
        let mut create_sim = false;
        let stack_selected = editor.selected_item() && !editor.preview.start;
        if !editor.hide_properties || stack_selected {
            editor.render_preview(
                &self.model.preview_geometry,
                sim.as_deref().map(|s| s.as_ref()),
                &mut self.scenes,
                &mut form,
            );
        }
        if !editor.hide_properties {
            if editor.preview.start {
                if let Some(s) = sim.as_deref_mut() {
                    editor.preview.place(&mut form, s);
                } else {
                    form.strong("Robot start");
                    form.diagram(&editor.preview.top, 272., vec![], vec![]);
                    form.weak("Open a simulation to place its robot.");
                    create_sim = form.primary("New simulation");
                }
            } else {
                editor.sidebar(&mut form);
            }
        }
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
        if create_sim {
            let mut simulation = Box::<crate::sim::Sim>::default();
            simulation.refresh_routes(Some(&root));
            simulation.select_route(&editor.route);
            self.model.field.add(Source::Simulation(simulation));
        }
        let properties = form.finish();
        let item_form = stack_selected.then(|| {
            let scope = ("game-item", &editor.name, &editor.selected);
            let mut form = Form::new(scope, p, &mut self.fields, w, cx);
            editor.item_form(&mut form);
            form.finish()
        });
        let dirty = editor.dirty();
        let hidden = editor.hide_properties;
        let board_width = if hidden { width } else { width - sidebar_width };
        let compact = board_width < 680.;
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
            "Shift+A  Add   ·   Drag between matching dots   ·   Right-click for options   ·   Scroll to zoom"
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
                    action_button(compact, "add-node", "plus", "Add node", p, cx, |h| {
                        let v = &mut h.model.behaviors.view;
                        if v.menu.is_some() {
                            v.cancel()
                        } else {
                            v.open_menu(v.size() * 0.5)
                        }
                    })
                    .bg(p.raised),
                )
                .child(action_button(
                    compact,
                    "arrange",
                    "nodes",
                    "Arrange",
                    p,
                    cx,
                    |h| h.model.behaviors.arrange(),
                ))
                .child(action_button(compact, "fit", "corner", "Fit", p, cx, |h| {
                    h.model.behaviors.fit()
                }))
                .when(board_width >= 380., |el| {
                    el.child(
                        div()
                            .text_size(ui_px(11.))
                            .text_color(p.dim)
                            .child(format!("{:.0}%", zoom * 100.)),
                    )
                })
            })
            .child(
                Button::Primary
                    .render("save-graphs", dirty && !busy, p)
                    .child(icon(
                        "check",
                        if dirty && !busy { p.on_action } else { p.muted },
                    ))
                    .when_else(
                        compact,
                        |el| {
                            el.w(ui_px(32.))
                                .px_0()
                                .tooltip(|w, cx| Tooltip::new("Save profiles").build(w, cx))
                        },
                        |el| el.child("Save profiles"),
                    )
                    .when(dirty && !busy, |el| {
                        el.on_click(cx.listener(|h, _, w, cx| {
                            h.focus.focus(w, cx);
                            match h.model.behaviors.save() {
                                Ok(()) => h.model.succeed("Behavior profiles saved"),
                                Err(err) => h.model.fail(err),
                            }
                            cx.notify();
                        }))
                    }),
            )
            .child(action_button(
                compact,
                "start-position",
                "corner",
                if editor.preview.start {
                    "Edit node"
                } else {
                    "Robot start"
                },
                p,
                cx,
                |h| {
                    let e = &mut h.model.behaviors;
                    e.preview.start = !e.preview.start;
                    e.hide_properties = false;
                },
            ))
            .child(action_button(
                true,
                "properties",
                "side",
                "Toggle properties",
                p,
                cx,
                |h| {
                    let e = &mut h.model.behaviors;
                    e.hide_properties = !e.hide_properties
                },
            ));
        let sidebar = div()
            .flex()
            .flex_col()
            .min_h_0()
            .w(ui_px(sidebar_width))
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
        let tabs = self.behavior_tabs(compact, p, cx);
        let board = self.graph_board(p, &active, item_form, cx);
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
                    .child(tabs)
                    .when_some(rename, |el, row| {
                        el.child(div().bg(p.panel).p_2().child(row))
                    })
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
