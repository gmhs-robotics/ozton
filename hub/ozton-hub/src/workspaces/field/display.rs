//! Flat, stay-open controls for the current pane and shared renderer.
use gpui::{prelude::*, *};
use gpui_component::{checkbox::Checkbox, scroll::ScrollableElement as _, Disableable};

use super::{brain_overlay, Source};
use crate::{
    replay::Replay,
    scene::{self, Gizmos},
    shell::{commands::Command, Hub},
    theme::{ui_px, Palette},
    workspaces::settings::PreferenceCommand as Pref,
};

pub(super) struct DisplayMenu {
    pub owner: WeakEntity<Hub>,
    pub id: u64,
    pub p: Palette,
}

impl DisplayMenu {
    fn row(
        &self,
        label: &'static str,
        checked: bool,
        change: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
    ) -> Checkbox {
        let owner = self.owner.clone();
        Checkbox::new((label, self.id))
            .label(label)
            .checked(checked)
            .w_full()
            .px_2()
            .py_1()
            .rounded_sm()
            .hover(|s| s.bg(self.p.raised))
            .on_change(move |_, w, cx| {
                _ = owner.update(cx, |hub, cx| {
                    change(hub, w, cx);
                    cx.notify();
                });
            })
    }

    fn section(&self, title: &'static str) -> Div {
        div().flex().flex_col().w(ui_px(200.)).child(
            div()
                .px_2()
                .py_1()
                .text_size(ui_px(11.))
                .text_color(self.p.muted)
                .font_weight(FontWeight::SEMIBOLD)
                .child(title),
        )
    }

    pub fn panel(&self, rendering: bool, w: &Window, cx: &App) -> AnyElement {
        let Some(owner) = self.owner.upgrade() else {
            return div().into_any_element();
        };
        let hub = owner.read(cx);
        let scale = hub.model.prefs.ui_scale();
        let tab = hub.model.field.tabs.iter().find(|tab| tab.id == self.id);
        let replay = tab.map_or(&hub.model.preview, |tab| &tab.replay);
        let mut panel = div()
            .id(("display-panel", self.id))
            .flex()
            .flex_col()
            .max_h((w.viewport_size().height - px(156. * scale)).max(px(120. * scale)))
            .bg(self.p.panel)
            .text_color(self.p.text)
            .text_size(ui_px(13.))
            .border_1()
            .border_color(self.p.border)
            .rounded_lg()
            .shadow_md()
            .p_1()
            .overflow_y_scrollbar();
        if rendering {
            let effects = replay.effects;
            let field = self.id != 0;
            let rows = [
                (
                    "High quality lighting",
                    effects.high_quality,
                    Pref::HighQuality,
                ),
                ("Surface detail", effects.detail, Pref::SurfaceDetail),
                ("Reflections", effects.reflections, Pref::Reflections),
                ("Shadows", effects.shadows, Pref::Shadows),
                ("Full CAD geometry", effects.full_cad, Pref::FullCad),
                (
                    "Render statistics",
                    replay.show_statistics,
                    Pref::RenderStats,
                ),
            ];
            return panel
                .child(
                    self.section("Rendering")
                        .children(rows.map(|(label, checked, pref)| {
                            self.row(label, checked, move |hub, _, _| {
                                hub.dispatch_view_preference(pref, field)
                            })
                        })),
                )
                .into_any_element();
        }
        let Some(tab) = tab else {
            return div().into_any_element();
        };
        let id = self.id;
        let sim = matches!(tab.source, Source::Simulation(_));
        let has_physics =
            sim || matches!(&tab.data, Some(super::Data::Telemetry(data)) if data.simulator);
        let camera = matches!(tab.source, Source::Camera(_));
        let toggle = |name, field: fn(&mut Gizmos) -> &mut bool| {
            let mut state = replay.gizmos;
            self.row(name, *field(&mut state), move |hub, _, _| {
                edit_gizmos(hub, id, |replay| *field(&mut replay.gizmos) ^= true);
            })
            .disabled(!replay.show_gizmos)
        };
        panel = panel
            .child(
                self.row("Show gizmos", replay.show_gizmos, move |hub, _, _| {
                    edit_gizmos(hub, id, |r| r.show_gizmos ^= true);
                }),
            )
            .child(div().h_px().bg(self.p.border).my_1());
        let mut left = self
            .section("Robot")
            .child(toggle("Robot outline", |g| &mut g.outline))
            .child(toggle("Center & origin", |g| &mut g.centers))
            .when(sim, |el| {
                el.child(toggle("Placement handle", |g| &mut g.placement))
            })
            .when(has_physics, |el| {
                el.child(toggle("Collision highlight", |g| &mut g.collisions))
                    .child(toggle("Estimated robot", |g| &mut g.estimate))
            })
            .child(
                self.section("Viewport")
                    .child(toggle("View cube", |g| &mut g.cube))
                    .when(!camera, |el| {
                        el.child(toggle("Robot view grid", |g| &mut g.grid))
                    })
                    .when(sim, |el| {
                        el.child(toggle("Field controls", |g| &mut g.controls))
                    })
                    .when(has_physics, |el| {
                        el.child(toggle("Referee markers", |g| &mut g.judgments))
                            .child(toggle("Referee labels", |g| &mut g.labels))
                    }),
            );
        if brain_overlay::tab_has_sim_brain(tab) {
            left = left.child(self.row(
                "Brain display",
                !hub.brain.is_hidden(id),
                move |hub, w, cx| {
                    hub.dispatch(Command::ToggleBrainOverlay(id), w, cx);
                },
            ));
        }
        let mut columns = div()
            .flex()
            .when(w.viewport_size().width < px(440. * scale), |el| {
                el.flex_col()
            })
            .child(left);
        if !camera {
            let right = self
                .section("Paths")
                .child(toggle("Traveled path", |g| &mut g.layers[0]))
                .child(toggle("Planned path", |g| &mut g.reference))
                .child(toggle("Start pose", |g| &mut g.start))
                .child(toggle("Full trail", |g| &mut g.full_trail))
                .child(toggle("Future trail", |g| &mut g.future))
                .child(
                    self.section("Localization")
                        .child(toggle("Measured ranges", |g| &mut g.ranges))
                        .child(toggle("Velocity", |g| &mut g.velocity))
                        .child(toggle("Uncertainty", |g| &mut g.uncertainty))
                        .child(toggle("MCL particles", |g| &mut g.particles).tooltip(
                            "Show weighted locations from an active MCL estimator. Firmware needs log-mcl-particles."
                        ))
                        .child(toggle("MCL correction", |g| &mut g.candidate))
                        .child(toggle(scene::NAMES[1], |g| &mut g.layers[1]))
                        .child(toggle(scene::NAMES[2], |g| &mut g.layers[2]))
                        .child(toggle(scene::NAMES[3], |g| &mut g.layers[3]))
                        .child(toggle(scene::NAMES[4], |g| &mut g.layers[4])),
                );
            columns = columns.child(right);
        }
        panel.child(columns).into_any_element()
    }
}

fn edit_gizmos(hub: &mut Hub, id: u64, edit: impl FnOnce(&mut Replay)) {
    let Some(replay) = hub.model.replay(id) else {
        return;
    };
    edit(replay);
    let active = replay.gizmos();
    if let Some(pane) = hub.views.get_mut(&id) {
        pane.dirty = true;
        if !active.placement {
            pane.placement_drag = None;
            pane.placement_hover = None;
        }
        if !active.controls {
            pane.sim_hover = None;
            pane.sim_selected = None;
            pane.sim_popover_open = false;
        }
        if !active.cube {
            pane.cube_hover = None;
        }
    }
}
