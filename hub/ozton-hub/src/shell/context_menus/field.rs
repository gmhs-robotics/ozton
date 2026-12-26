//! Target-aware context menus and View dropdown builders for 3D Field viewports.

use gpui::{Pixels, Point};
use ozton_sim_core::games::{
    override_game::{
        loaders::{DropPlan, Lift, Loader, Status},
        wire::{Details, ToggleState},
        Goal, GoalKind, LoaderId, ToggleId,
    },
    FieldControl,
};
use serde::Deserialize;

use super::{
    act, header,
    hit_test::{
        goal_header, hit_test_field, loader_header, loader_parts, quick_drop_plan, toggle_header,
        FieldHitTarget,
    },
    toggle, MenuItem,
};
use crate::{
    app::keybindings::ShortcutAction,
    clipboard,
    replay::DriverSide,
    scene,
    shell::Hub,
    ui::context_menu::MenuItem as UiMenuItem,
    workspaces::{
        field::{
            brain_overlay::{self, BrainDock},
            Data, Source, Tab,
        },
        settings::SettingsSection,
    },
};

fn current_robot_pose(tab: &Tab) -> Option<scene::Pose> {
    let Data::Telemetry(data) = tab.data.as_ref()? else {
        return None;
    };
    if let Some(session) = data.scene_session(tab.replay.follow_live) {
        if let Some(tr) = crate::sim_events::sim_truth_at(session, tab.replay.t) {
            return Some(scene::Pose {
                x: tr.pose.x,
                y: tr.pose.y,
                h: tr.pose.heading,
            });
        }
        if let Some(pos) = crate::scene::estimate_at(session, tab.replay.t) {
            return Some(pos);
        }
    }
    data.fallback_pose.map(|[x, y, h]| scene::Pose { x, y, h })
}

fn override_details(tab: &Tab) -> Option<Details> {
    let Data::Telemetry(data) = tab.data.as_ref()? else {
        return None;
    };
    let score = data.field_state(&tab.replay)?;
    Details::deserialize(&score.state).ok()
}

fn send_loader_plan(hub: &mut Hub, id: u64, station: LoaderId, plan: DropPlan) {
    let Some(tab) = hub.model.field.tab_mut(id) else {
        return;
    };
    if let Source::Simulation(sim) = &mut tab.source {
        if sim.running() && tab.replay.follow_live {
            let control = FieldControl {
                id: station.zone_id(),
                point_m: [0.0; 3],
                label: String::new(),
                readout: None,
                hint: String::new(),
                payload: serde_json::json!(plan).to_string(),
            };
            sim.activate_control(&control);
        }
    }
}

fn toggle_state_label(state: Option<ToggleState>) -> &'static str {
    match state {
        Some(ToggleState::Red) => "Red",
        Some(ToggleState::Blue) => "Blue",
        Some(ToggleState::Neutral) => "Neutral",
        None => "Unavailable",
    }
}

fn focus_camera_on(hub: &mut Hub, id: u64, target: glam::Vec3) {
    hub.camera(id, |r, bounds, field| {
        r.begin_navigation(bounds, field);
        r.follow = false;
        r.pan = target;
    });
}

pub(super) fn build_field_view_items(id: u64, top: bool, follow: Option<bool>) -> Vec<MenuItem> {
    let mut items = vec![
        act("Field Overview", None, None, move |hub, _, _| {
            hub.camera(id, |r, _, _| r.field_overview());
        }),
        toggle("Top-Down View", top, move |hub, _, _| {
            hub.camera(id, |r, _, _| {
                r.field_overview();
                r.top = true;
            });
        }),
    ];
    if let Some(follow) = follow {
        items.push(toggle("Follow Robot", follow, move |hub, _, _| {
            hub.camera(id, |r, _, _| r.toggle_robot_follow());
        }));
    }
    items.push(UiMenuItem::Separator);
    items.extend(DriverSide::ALL.map(|side| {
        act(side.label(), None, None, move |hub, _, _| {
            hub.camera(id, |r, _, _| r.driver_view(side));
        })
    }));
    items
}

pub(super) fn build_view_dropdown_items(
    id: u64,
    ortho: bool,
    top: bool,
    follow: Option<bool>,
    preview_field: bool,
) -> Vec<MenuItem> {
    let mut items = if id == 0 {
        vec![
            toggle("3D Orbit View", !top, |hub, _, _| {
                hub.camera(0, |r, _, _| r.top = false);
            }),
            toggle("Top-Down View", top, |hub, _, _| {
                hub.camera(0, |r, _, _| r.top = true);
            }),
            UiMenuItem::Separator,
            toggle("Show Field Perimeter", preview_field, |hub, _, _| {
                hub.model.preview_field ^= true;
                if let Some(view) = hub.views.get_mut(&0) {
                    view.dirty = true;
                }
            }),
        ]
    } else {
        build_field_view_items(id, top, follow)
    };
    items.push(UiMenuItem::Separator);
    items.push(toggle(
        "Orthographic Projection",
        ortho,
        move |hub, _, _| {
            hub.camera(id, |r, _, _| r.orthographic ^= true);
        },
    ));
    items.push(act(
        if id == 0 { "Fit View" } else { "Fit Field" },
        Some("corner"),
        Some(ShortcutAction::FitView),
        move |hub, _, _| {
            hub.camera(id, |r, _, _| r.fit_view());
        },
    ));
    items.push(act(
        "Reset Camera",
        Some("refresh"),
        Some(ShortcutAction::ResetCamera),
        move |hub, _, _| {
            hub.camera(id, |r, _, _| r.reset_camera());
        },
    ));
    items.push(UiMenuItem::Separator);
    items.push(act(
        "Rendering settings…",
        Some("gear"),
        None,
        |hub, w, cx| {
            hub.open_settings(SettingsSection::Viewport, w, cx);
        },
    ));
    items
}

pub(super) fn build_field_robot_menu(
    id: u64,
    pose: scene::Pose,
    follow: bool,
    sim_brain: Option<(BrainDock, bool)>,
) -> Vec<MenuItem> {
    let mut items = vec![
        header("ROBOT"),
        act(
            "Inspect Robot (DevTools)…",
            Some("info"),
            Some(ShortcutAction::InspectRobot),
            |hub, _, cx| {
                hub.open_tech_inspector(cx);
            },
        ),
        toggle("Follow Robot", follow, move |hub, _, _| {
            hub.camera(id, |r, _, _| r.toggle_robot_follow());
        }),
        act(
            "Focus Camera on Robot",
            Some("crosshair"),
            None,
            move |hub, _, _| {
                focus_camera_on(hub, id, scene::ground(pose.x, pose.y, 0.12));
            },
        ),
        act("Copy Robot Pose", Some("copy"), None, move |hub, _, _| {
            let text = format!(
                "x={:.1} in, y={:.1} in, heading={:.1} deg",
                pose.x * 39.3701,
                pose.y * 39.3701,
                pose.h.to_degrees()
            );
            clipboard::set_text(&text);
            hub.model.feedback.success("Copied robot pose".into());
        }),
    ];

    if let Some((dock, hidden)) = sim_brain {
        items.push(UiMenuItem::Separator);
        items.push(act(
            if dock == BrainDock::PopOut {
                "Dock V5 Brain to Corner"
            } else {
                "Pop Out V5 Brain…"
            },
            Some("popout"),
            None,
            move |hub, _, _| {
                hub.brain.set_hidden(id, false);
                if hub.brain.dock == BrainDock::PopOut {
                    hub.brain.dock_overlay();
                } else {
                    hub.brain.dock = BrainDock::PopOut;
                }
            },
        ));
        items.push(toggle(
            "Show V5 Brain Overlay",
            dock == BrainDock::Corner && !hidden,
            move |hub, _, _| {
                if hub.brain.is_hidden(id) {
                    hub.brain.set_hidden(id, false);
                    hub.brain.dock_overlay();
                } else {
                    hub.brain.set_hidden(id, true);
                }
            },
        ));
    }

    items
}

pub(super) fn build_field_loader_menu(
    id: u64,
    loader_id: LoaderId,
    status: Option<&Status>,
    sim_live: bool,
) -> Vec<MenuItem> {
    let (is_west, loader) = loader_parts(loader_id);
    let controls = status
        .and_then(|s| s.controls.as_ref())
        .filter(|c| sim_live && c.west == is_west);

    let mut items = vec![header(loader_header(loader_id))];
    if let Some(status) = status {
        let mm = status.height(!is_west, loader == Loader::North).max(0.0) * 1000.0;
        let detail = match controls {
            Some(c) => format!("Height {:.0} mm · {:?}", mm, c.lifts[loader as usize]),
            None => format!("Height {:.0} mm", mm),
        };
        items.push(header(detail));
    }

    let can_control = controls.is_some();
    let current_lift = controls.map(|c| c.lifts[loader as usize]);
    let pending = controls.map_or(0, |c| c.pending[loader as usize]);
    let quick_plan = controls.and_then(|c| quick_drop_plan(loader, c));

    if can_control {
        items.push(act(
            "Toggle Lift",
            Some("switch"),
            Some(ShortcutAction::ToggleLoaderLift),
            move |hub, _, cx| {
                hub.run_sim_field_action(id, |sim| sim.toggle_override_loader(loader), cx);
            },
        ));
    }

    items.push(
        act(
            "Raise Loader",
            Some("chevron_up"),
            None,
            move |hub, _, _| {
                send_loader_plan(
                    hub,
                    id,
                    loader_id,
                    DropPlan {
                        loader,
                        lift: Some(Lift::Up),
                        ..Default::default()
                    },
                );
            },
        )
        .enabled(can_control),
    );
    items.push(
        act(
            "Lower Loader",
            Some("arrow_down"),
            None,
            move |hub, _, _| {
                send_loader_plan(
                    hub,
                    id,
                    loader_id,
                    DropPlan {
                        loader,
                        lift: Some(Lift::Down),
                        ..Default::default()
                    },
                );
            },
        )
        .enabled(can_control),
    );
    items.push(
        toggle(
            "Auto Lift",
            current_lift == Some(Lift::Auto),
            move |hub, _, _| {
                send_loader_plan(
                    hub,
                    id,
                    loader_id,
                    DropPlan {
                        loader,
                        lift: Some(Lift::Auto),
                        ..Default::default()
                    },
                );
            },
        )
        .enabled(can_control)
        .with_shortcut(ShortcutAction::AutoLoaderLift),
    );
    items.push(UiMenuItem::Separator);

    if pending > 0 {
        items.push(act(
            format!("Cancel Pending ({pending})"),
            Some("close"),
            Some(ShortcutAction::CancelLoaderDrop),
            move |hub, _, cx| {
                hub.run_sim_field_action(id, |sim| sim.cancel_override_pending(loader), cx);
            },
        ));
    } else {
        if can_control {
            items.push(act(
                "Drop Current Plan",
                Some("play"),
                Some(ShortcutAction::DropLoaderPlan),
                move |hub, _, cx| {
                    hub.run_sim_field_action(id, |sim| sim.drop_override_plan(Some(loader)), cx);
                },
            ));
        }
        items.push(
            act("Quick Drop", Some("zap"), None, move |hub, _, _| {
                if let Some(plan) = quick_plan {
                    send_loader_plan(hub, id, loader_id, plan);
                }
            })
            .enabled(quick_plan.is_some()),
        );
    }

    let [cx, cy] = loader_id.center_m().map(|v| v as f32);
    items.push(UiMenuItem::Separator);
    items.push(act(
        "Focus Camera Here",
        Some("crosshair"),
        None,
        move |hub, _, _| {
            focus_camera_on(hub, id, scene::ground(cx, cy, 0.25));
        },
    ));
    items
}

pub(super) fn build_field_goal_menu(
    id: u64,
    goal: Goal,
    details: Option<&Details>,
) -> Vec<MenuItem> {
    let height_mm = goal.kind.height().value * 1000.0;
    let status = match (goal.id.quadrant(), details) {
        (Some(quadrant), Some(d)) => format!(
            "{height_mm:.0} mm · {} toggle",
            toggle_state_label(d.toggle_states.get(quadrant).copied())
        ),
        (None, Some(d)) => format!(
            "{height_mm:.0} mm · Robots R {} / B {}",
            d.red_midfield_robots, d.blue_midfield_robots
        ),
        _ => {
            let kind = match goal.kind {
                GoalKind::Red => "Red goal",
                GoalKind::Blue => "Blue goal",
                GoalKind::Neutral => "Neutral goal",
                GoalKind::Midfield => "Midfield goal",
            };
            format!("{height_mm:.0} mm · {kind}")
        }
    };
    let [gx, gy] = goal.center.to_array().map(|v| v as f32);
    let gz = (goal.kind.height().value as f32 * 0.5).max(0.12);
    vec![
        header(goal_header(goal)),
        header(status),
        UiMenuItem::Separator,
        act(
            "Focus Camera Here",
            Some("crosshair"),
            None,
            move |hub, _, _| {
                focus_camera_on(hub, id, scene::ground(gx, gy, gz));
            },
        ),
    ]
}

pub(super) fn build_field_toggle_menu(
    id: u64,
    toggle_id: ToggleId,
    details: Option<&Details>,
) -> Vec<MenuItem> {
    let state = details.and_then(|d| d.toggle_states.get(toggle_id.quadrant()).copied());
    let status = format!("State: {}", toggle_state_label(state));
    let [tx, ty] = toggle_id.position().to_array().map(|v| v as f32);
    let tz = toggle_id.axle()[2] as f32;
    vec![
        header(toggle_header(toggle_id)),
        header(status),
        UiMenuItem::Separator,
        act(
            "Focus Camera Here",
            Some("crosshair"),
            None,
            move |hub, _, _| {
                focus_camera_on(hub, id, scene::ground(tx, ty, tz));
            },
        ),
    ]
}

pub(super) fn build_field_empty_menu(
    id: u64,
    ortho: bool,
    top: bool,
    follow: Option<bool>,
    scoring: bool,
    has_route_history: bool,
) -> Vec<MenuItem> {
    let mut items = vec![
        header("FIELD VIEW"),
        act(
            "Fit Field",
            Some("corner"),
            Some(ShortcutAction::FitView),
            move |hub, _, _| {
                hub.camera(id, |r, _, _| r.fit_view());
            },
        ),
        act(
            "Reset Camera",
            Some("refresh"),
            Some(ShortcutAction::ResetCamera),
            move |hub, _, _| {
                hub.camera(id, |r, _, _| r.reset_camera());
            },
        ),
        act(
            if ortho {
                "Switch to Perspective"
            } else {
                "Switch to Orthographic"
            },
            Some(if ortho { "perspective" } else { "ortho" }),
            None,
            move |hub, _, _| {
                hub.camera(id, |r, _, _| r.orthographic ^= true);
            },
        ),
        UiMenuItem::Separator,
    ];
    items.extend(build_field_view_items(id, top, follow));
    items.push(UiMenuItem::Separator);
    items.push(toggle("Scoring Overlays", scoring, move |hub, _, _| {
        if let Some(r) = hub.model.replay(id) {
            r.scoring ^= true;
        }
        if let Some(view) = hub.views.get_mut(&id) {
            view.dirty = true;
        }
    }));
    if has_route_history {
        items.push(act(
            "Export to Blender…",
            Some("export"),
            None,
            move |hub, _, _| {
                hub.model.open_export(id);
            },
        ));
    }
    items.push(act(
        "Inspect Robot…",
        Some("info"),
        Some(ShortcutAction::InspectRobot),
        |hub, _, cx| {
            hub.open_tech_inspector(cx);
        },
    ));
    items.push(UiMenuItem::Separator);
    items.push(act(
        "Quick Actions…",
        Some("search"),
        Some(ShortcutAction::QuickActions),
        |hub, _, _| {
            hub.model.open_quick_actions();
        },
    ));
    items
}

impl Hub {
    /// Clean floating top-right **View** dropdown items for both Field (`id != 0`)
    /// and Robot preview (`id == 0`) viewports.
    pub(crate) fn viewport_view_dropdown_items(&self, id: u64) -> Vec<MenuItem> {
        if id == 0 {
            return build_view_dropdown_items(
                0,
                self.model.preview.orthographic,
                self.model.preview.top,
                None,
                self.model.preview_field,
            );
        }
        let tab = self.model.field.tabs.iter().find(|t| t.id == id);
        let ortho = tab.is_some_and(|t| t.replay.orthographic);
        let top = tab.is_some_and(|t| t.replay.top);
        let follow = tab
            .filter(|t| !matches!(&t.source, Source::Camera(_)))
            .map(|t| t.replay.follow);
        build_view_dropdown_items(id, ortho, top, follow, false)
    }

    pub(crate) fn viewport_menu_items(&self, id: u64) -> Vec<MenuItem> {
        self.viewport_menu_items_at(id, None)
    }

    pub(crate) fn open_field_viewport_menu(
        &mut self,
        id: u64,
        pos: Point<Pixels>,
        window: &mut gpui::Window,
        cx: &mut gpui::Context<Self>,
    ) {
        if let FieldHitTarget::Loader { id: loader } = self.hit_test_field_viewport(id, Some(pos)) {
            self.select_sim_field_target(id, scene::FieldPickTarget::Loader(loader), false, cx);
        }
        let items = self.viewport_menu_items_at(id, Some(pos));
        self.open_context_menu(pos, items, window, cx);
    }

    /// Context-dependent 3D viewport right-click menu hit-tested at `pos`.
    pub(crate) fn viewport_menu_items_at(
        &self,
        id: u64,
        pos: Option<Point<Pixels>>,
    ) -> Vec<MenuItem> {
        if id == 0 {
            return self.robot_viewport_menu_items_at(pos);
        }
        let target = self.hit_test_field_viewport(id, pos);
        let tab = self.model.field.tabs.iter().find(|t| t.id == id);
        match target {
            FieldHitTarget::Robot { x, y, h } => {
                let follow = tab.is_some_and(|t| t.replay.follow);
                let sim_brain = tab
                    .filter(|t| brain_overlay::tab_has_sim_brain(t))
                    .map(|_| (self.brain.dock, self.brain.is_hidden(id)));
                build_field_robot_menu(id, scene::Pose { x, y, h }, follow, sim_brain)
            }
            FieldHitTarget::Loader { id: loader_id } => {
                let details = tab.and_then(override_details);
                let sim_live = tab.is_some_and(|t| {
                    matches!(&t.source, Source::Simulation(sim) if sim.running())
                        && t.replay.follow_live
                });
                build_field_loader_menu(
                    id,
                    loader_id,
                    details.as_ref().and_then(|d| d.loaders.as_ref()),
                    sim_live,
                )
            }
            FieldHitTarget::Goal { goal } => {
                let details = tab.and_then(override_details);
                build_field_goal_menu(id, goal, details.as_ref())
            }
            FieldHitTarget::Toggle { id: toggle_id } => {
                let details = tab.and_then(override_details);
                build_field_toggle_menu(id, toggle_id, details.as_ref())
            }
            FieldHitTarget::EmptyField => {
                let ortho = tab.is_some_and(|t| t.replay.orthographic);
                let top = tab.is_some_and(|t| t.replay.top);
                let follow = tab
                    .filter(|t| !matches!(&t.source, Source::Camera(_)))
                    .map(|t| t.replay.follow);
                let scoring = tab.is_some_and(|t| t.replay.scoring);
                let has_route_history = tab.is_some_and(Tab::has_route_history);
                build_field_empty_menu(id, ortho, top, follow, scoring, has_route_history)
            }
        }
    }

    fn hit_test_field_viewport(&self, id: u64, pos: Option<Point<Pixels>>) -> FieldHitTarget {
        let Some(pos) = pos else {
            return FieldHitTarget::EmptyField;
        };
        let Some(tab) = self.model.field.tabs.iter().find(|t| t.id == id) else {
            return FieldHitTarget::EmptyField;
        };
        let ray = self.views.get(&id).and_then(|pane| pane.pick_ray(pos));
        let robot = current_robot_pose(tab).map(|pose| (pose, &tab.geometry.cfg));
        let layout = match &tab.data {
            Some(Data::Telemetry(data)) => tab.replay.field_layout(data.layout),
            _ => tab.replay.field_layout(None),
        };
        let override_field =
            tab.geometry.game.id() == "override" && layout != scene::FieldLayout::Empty;
        let details = override_field.then(|| override_details(tab)).flatten();
        let loader_status = details.as_ref().and_then(|d| d.loaders.as_ref());
        hit_test_field(ray, robot, override_field, loader_status)
    }
}
