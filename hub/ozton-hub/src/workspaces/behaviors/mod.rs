//! Project-level teammate graph workspace.
mod board;
mod cards;
mod commands;
pub(crate) use commands::BehaviorCommand;
mod menu;
mod tabs;
mod toolbar;
mod wires;
use glam::Vec2;
use gpui::{prelude::*, *};
use ozton_sim_core::behavior::{Node, Op};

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
        let hidden = editor.hide_properties;
        let start_mode = editor.preview.start;
        let board_width = if hidden { width } else { width - sidebar_width };
        let compact = board_width < 680.;
        let sidebar_title = if start_mode {
            "Robot start"
        } else {
            "Properties"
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
                    .id("behavior-sidebar")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .p_3()
                    .child(properties),
            );
        let tabs = self.behavior_tabs(compact, p, cx);
        let board = self.graph_board(board_width, p, &active, item_form, cx);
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
