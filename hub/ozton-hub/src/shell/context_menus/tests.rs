use glam::vec3;
use ozton_sim_core::games::override_game::{
    loaders::{Controls, Lift, Pin, Status},
    wire::{Details, ToggleState},
    LoaderId, OverrideField, ToggleId,
};

use super::{
    build_global_menu, build_tab_menu, build_terminal_menu, build_transport_menu,
    field::{
        build_field_empty_menu, build_field_goal_menu, build_field_loader_menu,
        build_field_robot_menu, build_field_toggle_menu, build_view_dropdown_items,
    },
    hit_test::{hit_test_field, FieldHitTarget, RobotHitTarget},
    robot::build_robot_viewport_menu,
    MenuItem,
};
use crate::{
    app::keybindings::ShortcutAction,
    scene,
    ui::context_menu::MenuItem as UiMenuItem,
    workspaces::{field::brain_overlay::BrainDock, robot::PickedCadPart},
};

fn test_cfg() -> scene::Config {
    scene::Config {
        robot_width_m: 0.36,
        robot_length_m: 0.38,
        robot_height_m: 0.30,
        clockwise_heading: false,
        ..Default::default()
    }
}

fn headers(items: &[MenuItem]) -> Vec<String> {
    items
        .iter()
        .filter_map(|item| match item {
            UiMenuItem::Header(title) => Some(title.to_string()),
            _ => None,
        })
        .collect()
}

fn actions(items: &[MenuItem]) -> Vec<(String, Option<ShortcutAction>, bool)> {
    items
        .iter()
        .filter_map(|item| match item {
            UiMenuItem::Action {
                label,
                shortcut,
                enabled,
                ..
            } => Some((label.clone(), *shortcut, *enabled)),
            _ => None,
        })
        .collect()
}

fn shortcut_of(items: &[MenuItem], label: &str) -> Option<ShortcutAction> {
    actions(items)
        .into_iter()
        .find(|(l, _, _)| l == label)
        .and_then(|(_, sc, _)| sc)
}

fn has_action(items: &[MenuItem], label: &str) -> bool {
    actions(items).iter().any(|(l, _, _)| l == label)
}

#[test]
fn hit_test_field_distinguishes_robot_loader_goal_toggle_and_empty_floor() {
    let cfg = test_cfg();
    let pose = scene::Pose {
        x: 0.55,
        y: -0.45,
        h: 0.4,
    };

    // Ray directly onto robot hits Robot.
    let robot_world = scene::ground(pose.x, pose.y, 0.0);
    assert_eq!(
        hit_test_field(
            Some((
                vec3(robot_world.x, 3.0, robot_world.z),
                vec3(0.0, -5.0, 0.0)
            )),
            Some((pose, &cfg)),
            true,
            None,
        ),
        FieldHitTarget::Robot {
            x: pose.x,
            y: pose.y,
            h: pose.h,
        }
    );

    // Ray directly onto Red North Loader hits LoaderId::WestNorth.
    let [lx, ly] = LoaderId::WestNorth.center_m().map(|v| v as f32);
    let loader_world = scene::ground(lx, ly, 0.0);
    assert_eq!(
        hit_test_field(
            Some((
                vec3(loader_world.x, 3.0, loader_world.z),
                vec3(0.0, -5.0, 0.0),
            )),
            Some((pose, &cfg)),
            true,
            None,
        ),
        FieldHitTarget::Loader {
            id: LoaderId::WestNorth
        }
    );

    // Ray directly onto Midfield Goal hits midfield goal.
    let midfield = *OverrideField::MATCH_PORTABLE
        .goals()
        .iter()
        .find(|g| g.id.as_str() == "midfield")
        .unwrap();
    let [gx, gy] = midfield.center.to_array().map(|v| v as f32);
    let goal_world = scene::ground(gx, gy, 0.0);
    assert_eq!(
        hit_test_field(
            Some((vec3(goal_world.x, 3.0, goal_world.z), vec3(0.0, -5.0, 0.0))),
            Some((pose, &cfg)),
            true,
            None,
        ),
        FieldHitTarget::Goal { goal: midfield }
    );

    // Ray directly onto Blue North Toggle hits ToggleId::North.
    let [tx, ty] = ToggleId::North.position().to_array().map(|v| v as f32);
    let toggle_world = scene::ground(tx, ty, 0.0);
    assert_eq!(
        hit_test_field(
            Some((
                vec3(toggle_world.x, 3.0, toggle_world.z),
                vec3(0.0, -5.0, 0.0),
            )),
            Some((pose, &cfg)),
            true,
            None,
        ),
        FieldHitTarget::Toggle {
            id: ToggleId::North
        }
    );

    // Ray onto empty tile hits EmptyField.
    let empty_world = scene::ground(-0.4, 0.3, 0.0);
    assert_eq!(
        hit_test_field(
            Some((
                vec3(empty_world.x, 3.0, empty_world.z),
                vec3(0.0, -5.0, 0.0)
            )),
            Some((pose, &cfg)),
            true,
            None,
        ),
        FieldHitTarget::EmptyField
    );

    // Without Override field geometry, loader/goal/toggle locations resolve to EmptyField.
    assert_eq!(
        hit_test_field(
            Some((
                vec3(loader_world.x, 3.0, loader_world.z),
                vec3(0.0, -5.0, 0.0),
            )),
            Some((pose, &cfg)),
            false,
            None,
        ),
        FieldHitTarget::EmptyField
    );
}

#[test]
fn hit_test_field_prefers_nearest_object_along_angled_ray() {
    let cfg = test_cfg();
    let midfield = *OverrideField::MATCH_PORTABLE
        .goals()
        .iter()
        .find(|g| g.id.as_str() == "midfield")
        .unwrap();
    // Robot parked in front of Midfield goal along +Y camera view.
    let pose = scene::Pose {
        x: 0.0,
        y: -0.65,
        h: 0.0,
    };
    let origin = scene::ground(0.0, -1.6, 0.25);
    let goal_pt = scene::ground(midfield.center.x as f32, midfield.center.y as f32, 0.15);
    let step = (goal_pt - origin) * 2.0;
    assert_eq!(
        hit_test_field(Some((origin, step)), Some((pose, &cfg)), true, None),
        FieldHitTarget::Robot {
            x: pose.x,
            y: pose.y,
            h: pose.h,
        }
    );
}

#[test]
fn field_context_menus_adapt_to_robot_loader_goal_toggle_and_empty_targets() {
    let pose = scene::Pose {
        x: 0.2,
        y: 0.3,
        h: 0.0,
    };
    let robot_menu = build_field_robot_menu(1, pose, true, Some((BrainDock::Corner, false)));
    assert_eq!(headers(&robot_menu), vec!["ROBOT"]);
    assert_eq!(
        shortcut_of(&robot_menu, "Inspect Robot (DevTools)…"),
        Some(ShortcutAction::InspectRobot)
    );
    assert!(has_action(&robot_menu, "Follow Robot"));
    assert!(has_action(&robot_menu, "Focus Camera on Robot"));
    assert!(has_action(&robot_menu, "Copy Robot Pose"));
    assert!(has_action(&robot_menu, "Pop Out V5 Brain…"));

    let status_with_stock = Status {
        heights_m: [0.0, 0.12, 0.0, 0.0],
        controls: Some(Controls {
            west: true,
            lifts: [Lift::Auto, Lift::Down],
            pending: [0, 0],
            pins: vec![(Pin::Red, 3)],
            cups: 2,
        }),
    };
    let loader_menu =
        build_field_loader_menu(1, LoaderId::WestNorth, Some(&status_with_stock), true);
    assert_eq!(headers(&loader_menu)[0], "RED NORTH LOADER");
    assert!(has_action(&loader_menu, "Raise Loader"));
    assert!(has_action(&loader_menu, "Lower Loader"));
    assert!(has_action(&loader_menu, "Auto Lift"));
    assert!(actions(&loader_menu)
        .iter()
        .any(|(l, _, enabled)| l == "Quick Drop" && *enabled));
    assert!(has_action(&loader_menu, "Focus Camera Here"));

    let status_pending = Status {
        heights_m: [0.0, 0.12, 0.0, 0.0],
        controls: Some(Controls {
            west: true,
            lifts: [Lift::Auto, Lift::Up],
            pending: [0, 2],
            pins: vec![],
            cups: 0,
        }),
    };
    let pending_menu = build_field_loader_menu(1, LoaderId::WestNorth, Some(&status_pending), true);
    assert!(has_action(&pending_menu, "Cancel Pending (2)"));
    assert!(!has_action(&pending_menu, "Quick Drop"));

    let mut details = Details::default();
    details
        .toggle_states
        .insert(ToggleId::North.quadrant().into(), ToggleState::Red);
    let goal = *OverrideField::MATCH_PORTABLE
        .goals()
        .iter()
        .find(|g| g.id.as_str() == "north_east")
        .unwrap();
    let goal_menu = build_field_goal_menu(1, goal, Some(&details));
    assert_eq!(headers(&goal_menu)[0], "NORTH-EAST BLUE GOAL");
    assert!(headers(&goal_menu)[1].contains("Red toggle"));
    assert!(has_action(&goal_menu, "Focus Camera Here"));

    let toggle_menu = build_field_toggle_menu(1, ToggleId::North, Some(&details));
    assert_eq!(headers(&toggle_menu)[0], "BLUE NORTH TOGGLE");
    assert_eq!(headers(&toggle_menu)[1], "State: Red");
    assert!(has_action(&toggle_menu, "Focus Camera Here"));

    let empty_menu = build_field_empty_menu(1, true, false, Some(false), true, true);
    assert_eq!(headers(&empty_menu), vec!["FIELD VIEW"]);
    assert_eq!(
        shortcut_of(&empty_menu, "Fit Field"),
        Some(ShortcutAction::FitView)
    );
    assert_eq!(
        shortcut_of(&empty_menu, "Reset Camera"),
        Some(ShortcutAction::ResetCamera)
    );
    assert_eq!(
        shortcut_of(&empty_menu, "Inspect Robot…"),
        Some(ShortcutAction::InspectRobot)
    );
    assert_eq!(
        shortcut_of(&empty_menu, "Quick Actions…"),
        Some(ShortcutAction::QuickActions)
    );
    assert!(has_action(&empty_menu, "Export to Blender…"));
    assert!(has_action(&empty_menu, "Scoring Overlays"));

    let empty_no_history = build_field_empty_menu(1, false, false, Some(false), true, false);
    assert!(!has_action(&empty_no_history, "Export to Blender…"));
}

#[test]
fn robot_viewport_context_menu_switches_between_cad_part_and_empty_space() {
    let part = PickedCadPart {
        occurrence: vec!["chassis".into(), "rail_left".into()],
        label: "Left Drive Rail".into(),
        body_id: "chassis".into(),
        center_drivetrain_m: [-0.15, 0.0, 0.08],
        volume_m3: 0.001,
        min_thickness_m: 0.012,
        planar_area_m2: 0.02,
    };
    let part_menu = build_robot_viewport_menu(
        RobotHitTarget::CadPart {
            part,
            surface_hit: Some(vec3(-0.15, 0.10, -0.02)),
        },
        false,
        true,
        true,
    );
    assert_eq!(headers(&part_menu), vec!["Left Drive Rail"]);
    assert!(has_action(&part_menu, "Select & Edit Part"));
    assert!(has_action(&part_menu, "Place AprilTag Here"));
    assert_eq!(
        shortcut_of(&part_menu, "Fit View"),
        Some(ShortcutAction::FitView)
    );
    assert_eq!(
        shortcut_of(&part_menu, "Reset Camera"),
        Some(ShortcutAction::ResetCamera)
    );

    let empty_menu = build_robot_viewport_menu(RobotHitTarget::EmptySpace, true, true, true);
    assert_eq!(headers(&empty_menu), vec!["ROBOT VIEWPORT"]);
    assert!(has_action(&empty_menu, "Show Field Perimeter"));
    assert!(has_action(&empty_menu, "Switch to Perspective"));
    assert_eq!(
        shortcut_of(&empty_menu, "Fit View"),
        Some(ShortcutAction::FitView)
    );
    assert_eq!(
        shortcut_of(&empty_menu, "Reset Camera"),
        Some(ShortcutAction::ResetCamera)
    );
}

#[test]
fn transport_tab_terminal_global_and_view_menus_expose_all_shortcuts() {
    let transport = build_transport_menu(1, 30.0, true, false, 1.0, true);
    for (label, expected_shortcut) in [
        ("Play / Pause", ShortcutAction::PlayPause),
        ("Seek Back 5s", ShortcutAction::SeekBack),
        ("Seek Forward 5s", ShortcutAction::SeekForward),
        ("Previous Sample", ShortcutAction::StepPrev),
        ("Next Sample", ShortcutAction::StepNext),
        ("Slower", ShortcutAction::SpeedSlower),
        ("Faster", ShortcutAction::SpeedFaster),
        ("Jump to Start", ShortcutAction::JumpStart),
        ("Jump to End", ShortcutAction::JumpEnd),
        ("Inspect Robot…", ShortcutAction::InspectRobot),
    ] {
        assert_eq!(
            shortcut_of(&transport, label),
            Some(expected_shortcut),
            "missing or wrong shortcut for transport action `{label}`"
        );
    }
    assert!(has_action(&transport, "Export to Blender…"));

    let tab_menu = build_tab_menu(1, true, true);
    assert_eq!(
        shortcut_of(&tab_menu, "Inspect Robot…"),
        Some(ShortcutAction::InspectRobot)
    );
    assert_eq!(
        shortcut_of(&tab_menu, "Close Tab"),
        Some(ShortcutAction::CloseTabOrProject)
    );
    assert!(has_action(&tab_menu, "Export to Blender…"));
    assert!(has_action(&tab_menu, "Open Second View"));

    let term_menu = build_terminal_menu();
    assert!(has_action(&term_menu, "Copy Output"));
    assert!(has_action(&term_menu, "Clear Output"));
    assert_eq!(
        shortcut_of(&term_menu, "Toggle Terminal"),
        Some(ShortcutAction::ToggleTerminal)
    );

    let global_menu = build_global_menu(true, false);
    assert_eq!(
        shortcut_of(&global_menu, "Quick Actions…"),
        Some(ShortcutAction::QuickActions)
    );
    assert_eq!(
        shortcut_of(&global_menu, "Toggle Terminal"),
        Some(ShortcutAction::ToggleTerminal)
    );
    assert_eq!(
        shortcut_of(&global_menu, "Settings"),
        Some(ShortcutAction::OpenSettings)
    );
    assert!(has_action(&global_menu, "Toggle Inspector"));
    assert!(!has_action(&global_menu, "Diagnostics"));

    let view_dropdown = build_view_dropdown_items(1, true, false, Some(false), false);
    assert!(has_action(&view_dropdown, "Rendering settings…"));
    assert!(!has_action(&view_dropdown, "Export to Blender…"));
    assert_eq!(
        shortcut_of(&view_dropdown, "Fit Field"),
        Some(ShortcutAction::FitView)
    );
    assert_eq!(
        shortcut_of(&view_dropdown, "Reset Camera"),
        Some(ShortcutAction::ResetCamera)
    );
}
