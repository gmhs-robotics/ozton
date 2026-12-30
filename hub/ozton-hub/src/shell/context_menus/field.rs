//! Target-aware context menus and View dropdown builders for 3D Field viewports.

use gpui::{Pixels, Point};
use ozton_simulator::games::override_game::{
    loaders::{DropPlan, Lift, Loader, Status},
    wire::{Details, ToggleState},
    Goal, GoalKind, LoaderId, ToggleId,
};
use serde::Deserialize;

use super::{
    command, header,
    hit_test::{
        goal_header, hit_test_field, loader_header, loader_parts, quick_drop_plan, toggle_header,
        FieldHitTarget,
    },
    toggle_command, MenuItem,
};
use crate::{
    app::keybindings::ShortcutAction,
    replay::DriverSide,
    scene,
    shell::{
        commands::{CameraCommand, Command, SimFieldCommand},
        Hub,
    },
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

fn toggle_state_label(state: Option<ToggleState>) -> &'static str {
    match state {
        Some(ToggleState::Red) => "Red",
        Some(ToggleState::Blue) => "Blue",
        Some(ToggleState::Neutral) => "Neutral",
        None => "Unavailable",
    }
}

pub(super) fn build_field_view_items(id: u64, top: bool, follow: Option<bool>) -> Vec<MenuItem> {
    let mut items = vec![
        command(
            "Field Overview",
            None,
            None,
            Command::Camera(id, CameraCommand::Overview),
        ),
        toggle_command(
            "Top-Down View",
            top,
            Command::Camera(id, CameraCommand::TopDown),
        ),
    ];
    if let Some(follow) = follow {
        items.push(toggle_command(
            "Follow Robot",
            follow,
            Command::Camera(id, CameraCommand::Follow),
        ));
    }
    items.push(UiMenuItem::Separator);
    items.extend(DriverSide::ALL.map(|side| {
        command(
            side.label(),
            None,
            None,
            Command::Camera(id, CameraCommand::DriverSide(side)),
        )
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
            toggle_command(
                "3D Orbit View",
                !top,
                Command::Camera(0, CameraCommand::Top(false)),
            ),
            toggle_command(
                "Top-Down View",
                top,
                Command::Camera(0, CameraCommand::Top(true)),
            ),
            UiMenuItem::Separator,
            toggle_command(
                "Show Field Perimeter",
                preview_field,
                Command::ToggleRobotField,
            ),
        ]
    } else {
        build_field_view_items(id, top, follow)
    };
    items.push(UiMenuItem::Separator);
    items.push(toggle_command(
        "Orthographic Projection",
        ortho,
        Command::Camera(id, CameraCommand::ToggleOrthographic),
    ));
    items.push(command(
        if id == 0 { "Fit View" } else { "Fit Field" },
        Some("corner"),
        Some(ShortcutAction::FitView),
        Command::Camera(id, CameraCommand::Fit),
    ));
    items.push(command(
        "Reset Camera",
        Some("refresh"),
        Some(ShortcutAction::ResetCamera),
        Command::Camera(id, CameraCommand::Reset),
    ));
    items.push(UiMenuItem::Separator);
    items.push(command(
        "Graphics settings…",
        Some("gear"),
        None,
        Command::OpenSettings(SettingsSection::Graphics),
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
        command(
            "Inspect Robot (DevTools)…",
            Some("info"),
            Some(ShortcutAction::InspectRobot),
            Command::InspectRobot(Some(id)),
        ),
        toggle_command(
            "Follow Robot",
            follow,
            Command::Camera(id, CameraCommand::Follow),
        ),
        command(
            "Focus Camera on Robot",
            Some("crosshair"),
            None,
            Command::Camera(
                id,
                CameraCommand::Focus(scene::ground(pose.x, pose.y, 0.12)),
            ),
        ),
        command(
            "Copy Robot Pose",
            Some("copy"),
            None,
            Command::CopyRobotPose(pose),
        ),
    ];

    if let Some((dock, hidden)) = sim_brain {
        items.push(UiMenuItem::Separator);
        items.push(command(
            if dock == BrainDock::PopOut {
                "Dock V5 Brain to Corner"
            } else {
                "Pop Out V5 Brain…"
            },
            Some("popout"),
            None,
            Command::ToggleBrainPopOut(id),
        ));
        items.push(toggle_command(
            "Show V5 Brain Overlay",
            dock == BrainDock::Corner && !hidden,
            Command::ToggleBrainOverlay(id),
        ));
    }

    items
}

pub(super) fn build_field_loader_menu(
    id: u64,
    loader_id: LoaderId,
    status: Option<&Status>,
    draft: Option<DropPlan>,
) -> Vec<MenuItem> {
    let (is_west, loader) = loader_parts(loader_id);
    let controls = draft.and_then(|_| status?.controls_for(loader_id).ok());

    let mut items = vec![header(loader_header(loader_id))];
    if let Some(status) = status {
        let mm = status.height(!is_west, loader == Loader::North).max(0.0) * 1000.0;
        let detail = match controls {
            Some(c) => format!("Height {:.0} mm · {:?}", mm, c.lifts[loader as usize]),
            None => format!("Height {:.0} mm", mm),
        };
        items.push(header(detail));
    }

    let send = |plan| Command::SimField(id, SimFieldCommand::SendPlan(loader_id, plan));
    let lift = |target| controls.and_then(|c| c.lift(loader, target).ok());
    if controls.is_some() {
        let toggle = status.and_then(|s| s.toggle(loader).ok());
        items.push(
            command(
                "Toggle Lift",
                Some("switch"),
                Some(ShortcutAction::ToggleLoaderLift),
                send(toggle),
            )
            .enabled(toggle.is_some()),
        );
    }
    for (target, label, icon) in [
        (Lift::Up, "Raise Loader", "chevron_up"),
        (Lift::Down, "Lower Loader", "arrow_down"),
    ] {
        let plan = lift(target);
        items.push(command(label, Some(icon), None, send(plan)).enabled(plan.is_some()));
    }
    let auto = lift(Lift::Auto);
    items.push(
        toggle_command(
            "Auto Lift",
            controls.is_some_and(|c| c.lifts[loader as usize] == Lift::Auto),
            send(auto),
        )
        .enabled(auto.is_some())
        .with_shortcut(ShortcutAction::AutoLoaderLift),
    );
    items.push(UiMenuItem::Separator);

    if let Some(c) = controls {
        if let Ok(cancel) = c.cancel(loader) {
            items.push(command(
                format!("Cancel Pending ({})", c.pending[loader as usize]),
                Some("close"),
                Some(ShortcutAction::CancelLoaderDrop),
                send(Some(cancel)),
            ));
        } else {
            let current = draft.and_then(|plan| c.evaluate(DropPlan { loader, ..plan }).ok());
            items.push(
                command(
                    "Drop Current Plan",
                    Some("play"),
                    Some(ShortcutAction::DropLoaderPlan),
                    send(current),
                )
                .enabled(current.is_some()),
            );
            let quick = quick_drop_plan(loader, c);
            items.push(
                command("Quick Drop", Some("zap"), None, send(quick)).enabled(quick.is_some()),
            );
        }
    }

    let [cx, cy] = loader_id.center_m().map(|v| v as f32);
    items.push(UiMenuItem::Separator);
    items.push(command(
        "Focus Camera Here",
        Some("crosshair"),
        None,
        Command::Camera(id, CameraCommand::Focus(scene::ground(cx, cy, 0.25))),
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
        command(
            "Focus Camera Here",
            Some("crosshair"),
            None,
            Command::Camera(id, CameraCommand::Focus(scene::ground(gx, gy, gz))),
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
        command(
            "Focus Camera Here",
            Some("crosshair"),
            None,
            Command::Camera(id, CameraCommand::Focus(scene::ground(tx, ty, tz))),
        ),
    ]
}

pub(super) fn build_field_empty_menu(
    id: u64,
    ortho: bool,
    top: bool,
    follow: Option<bool>,
    scoring: bool,
) -> Vec<MenuItem> {
    let mut items = vec![
        header("FIELD VIEW"),
        command(
            "Fit Field",
            Some("corner"),
            Some(ShortcutAction::FitView),
            Command::Camera(id, CameraCommand::Fit),
        ),
        command(
            "Reset Camera",
            Some("refresh"),
            Some(ShortcutAction::ResetCamera),
            Command::Camera(id, CameraCommand::Reset),
        ),
        command(
            if ortho {
                "Switch to Perspective"
            } else {
                "Switch to Orthographic"
            },
            Some(if ortho { "perspective" } else { "ortho" }),
            None,
            Command::Camera(id, CameraCommand::ToggleOrthographic),
        ),
        UiMenuItem::Separator,
    ];
    items.extend(build_field_view_items(id, top, follow));
    items.push(UiMenuItem::Separator);
    items.push(toggle_command(
        "Scoring Overlays",
        scoring,
        Command::Camera(id, CameraCommand::ToggleScoring),
    ));
    items.push(command(
        "Inspect Robot…",
        Some("info"),
        Some(ShortcutAction::InspectRobot),
        Command::InspectRobot(Some(id)),
    ));
    items.push(UiMenuItem::Separator);
    items.push(command(
        "Quick Actions…",
        Some("search"),
        Some(ShortcutAction::QuickActions),
        Command::QuickActions,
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
        let items = match target {
            FieldHitTarget::Robot { x, y, h } => {
                let follow = tab.is_some_and(|t| t.replay.follow);
                let sim_brain = tab
                    .filter(|t| brain_overlay::tab_has_sim_brain(t))
                    .map(|_| (self.brain.dock, self.brain.is_hidden(id)));
                build_field_robot_menu(id, scene::Pose { x, y, h }, follow, sim_brain)
            }
            FieldHitTarget::Loader { id: loader_id } => {
                let details = tab.and_then(override_details);
                let draft = tab.and_then(|t| match &t.source {
                    Source::Simulation(sim) if sim.running() && t.replay.follow_live => {
                        Some(sim.current_override_plan())
                    }
                    _ => None,
                });
                build_field_loader_menu(
                    id,
                    loader_id,
                    details.as_ref().and_then(|d| d.loaders.as_ref()),
                    draft,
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
                build_field_empty_menu(id, ortho, top, follow, scoring)
            }
        };
        self.with_recording_link(id, items)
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
        hit_test_field(ray, robot, override_field, details.as_ref())
    }
}
