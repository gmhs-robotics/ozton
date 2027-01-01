//! Project-level teammate graph workspace.
mod board;
mod cards;
mod commands;
pub(crate) use commands::BehaviorCommand;
mod menu;
mod tabs;
mod toolbar;
mod wires {
    use super::*;

    pub(super) fn background(
        editor: &behaviors::Editor,
        p: Palette,
        active: &[String],
        cx: &Context<Hub>,
    ) -> impl IntoElement {
        let view = &editor.view;
        let mut wires = vec![];
        let by_id = |id: &str| editor.nodes().iter().find(|n| n.id == id);
        let endpoint = |n: &Node, s| view.screen(graph::endpoint(n, s));
        for n in editor.nodes() {
            for (i, id) in n.inputs.iter().enumerate() {
                let Some(source) = by_id(id) else { continue };
                let Some((kind, _)) = ports::output(source) else {
                    continue;
                };
                let start = endpoint(source, Socket::Out);
                let end = endpoint(n, Socket::In(ports::socket_index(n, i)));
                let c = if active.contains(id) {
                    p.green
                } else {
                    cards::color(kind, p)
                };
                let emphasized =
                    editor.selected == *id || editor.selected == n.id || active.contains(id);
                wires.push((
                    start,
                    end,
                    c.opacity(if emphasized { 1. } else { 0.72 }),
                    emphasized,
                ));
            }
        }
        if let Some((id, port, cursor)) = view.wire() {
            if let Some(n) = by_id(id) {
                let point = endpoint(n, port);
                let (a, b) = if port == Socket::Out {
                    (point, cursor)
                } else {
                    (cursor, point)
                };
                wires.push((a, b, p.accent, true));
            }
        }
        let handle = cx.weak_entity();
        let zoom = view.zoom;
        let offset = view.offset;
        canvas(
            move |bounds, _, cx| {
                handle
                    .update(cx, |hub, cx| {
                        if hub.model.behaviors.set_canvas_bounds(bounds) {
                            cx.notify()
                        }
                    })
                    .ok();
            },
            move |bounds, _, window, _| {
                let local = |pt: Vec2| bounds.origin + point(px(pt.x), px(pt.y));
                let mut step = 26. * zoom;
                while step < 15. {
                    step *= 2.
                }
                let mut x = offset.x.rem_euclid(step);
                while x < f32::from(bounds.size.width) {
                    let mut y = offset.y.rem_euclid(step);
                    while y < f32::from(bounds.size.height) {
                        window.paint_quad(
                            fill(
                                Bounds::new(local(Vec2::new(x, y)), size(px(2.), px(2.))),
                                p.outline.opacity(0.35),
                            )
                            .corner_radii(px(1.)),
                        );
                        y += step;
                    }
                    x += step;
                }
                for (a, b, c, bright) in wires {
                    let mut path = PathBuilder::stroke(px(
                        (if bright { 3. } else { 2. }) * zoom.clamp(0.6, 1.4)
                    ));
                    path.move_to(local(a));
                    let tangent = Vec2::X * ((a.x - b.x).abs() * 0.52).max(42. * zoom);
                    path.cubic_bezier_to(local(b), local(a + tangent), local(b - tangent));
                    if let Ok(line) = path.build() {
                        window.paint_path(line, c)
                    }
                }
            },
        )
        .absolute()
        .size_full()
    }
}
use glam::Vec2;
use gpui::{prelude::*, *};
use gpui_component::scroll::ScrollableElement as _;
use ozton_simulator::behavior::{Node, Op};

use crate::{
    shell::Hub,
    sim::behaviors::{
        self,
        graph::{self, ports, Kind, Socket},
    },
    theme::{ui_px, Palette},
    ui::{icons::icon, Button, ButtonSize, Form},
    workspaces::field::Source,
};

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
        editor.render_preview(
            &self.model.preview_geometry,
            sim.as_deref().map(|s| s.as_ref()),
            &mut self.scenes,
            &mut form,
        );
        if !editor.hide_properties {
            if editor.preview.start {
                if let Some(s) = sim.as_deref_mut() {
                    editor.preview.place(&mut form, s);
                } else {
                    form.strong("Robot start");
                    form.enabled(false, |form| {
                        editor.preview.field_diagram(form);
                    });
                    form.weak("Open a simulation to place its robot.");
                    create_sim = form.primary("New simulation");
                }
            } else {
                editor.sidebar(&mut form);
            }
        }
        if let Some(sim) = sim {
            let path = sim.trace_base();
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
        let hidden = editor.hide_properties;
        let start_mode = editor.preview.start;
        let board_width = if hidden { width } else { width - sidebar_width };
        let compact = board_width < 680.;
        let sidebar_title = if start_mode {
            "Robot start"
        } else {
            "Profile settings"
        };
        let close_sidebar = Button::Quiet
            .icon_component(
                "close-behavior-properties",
                ButtonSize::IconSm,
                true,
                p,
                "close",
            )
            .accessibility_label("Hide properties")
            .tooltip("Hide properties")
            .on_click(cx.listener(|h, _, w, cx| {
                h.focus.focus(w, cx);
                h.model.behaviors.hide_properties = true;
                cx.notify();
            }));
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
                    .gap_2()
                    .h(ui_px(44.))
                    .flex_none()
                    .pl_3()
                    .pr_2()
                    .border_b_1()
                    .border_color(p.border)
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .truncate()
                            .text_size(ui_px(12.5))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child(sidebar_title),
                    )
                    .child(close_sidebar),
            )
            .child(
                div()
                    .overflow_y_scrollbar()
                    .id("behavior-sidebar")
                    .flex_1()
                    .min_h_0()
                    .p_3()
                    .child(properties),
            );
        let tabs = self.behavior_tabs(compact, p, cx);
        let board = self.graph_board(board_width, p, &active, w, cx);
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
                        el.child(
                            div()
                                .bg(p.panel)
                                .border_b_1()
                                .border_color(p.border)
                                .px_3()
                                .py_2()
                                .child(row),
                        )
                    })
                    .child(board),
            )
            .when(!hidden, |el| el.child(sidebar))
    }
}
