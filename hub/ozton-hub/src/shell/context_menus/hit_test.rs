//! Pure 3D ray hit-testing for context-dependent Field and Robot viewport right-click menus.

use glam::{vec3, Vec3};
use ozton_simulator::games::override_game::{
    controls::drop_blocker,
    loaders::{Controls, DropPlan, Loader, Status},
    Goal, GoalKind, LoaderId, OverrideField, ToggleId,
};

use crate::{scene, workspaces::robot::PickedCadPart};

/// Resolved target under a right-click inside a 3D Field viewport.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum FieldHitTarget {
    Robot { x: f32, y: f32, h: f32 },
    Loader { id: LoaderId },
    Goal { goal: Goal },
    Toggle { id: ToggleId },
    EmptyField,
}

/// Resolved target under a right-click inside the 3D Robot setup viewport.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RobotHitTarget {
    CadPart {
        part: PickedCadPart,
        surface_hit: Option<Vec3>,
    },
    RubberBand {
        id: String,
        legacy: bool,
    },
    EmptySpace,
}

/// Slab ray-segment vs. AABB intersection returning entry parameter `t` in `[0.0, 1.0]`.
pub(crate) fn ray_aabb_enter(origin: Vec3, step: Vec3, min: Vec3, max: Vec3) -> Option<f32> {
    let mut enter = 0.0_f32;
    let mut exit = 1.0_f32;
    for axis in 0..3 {
        let start = origin[axis];
        let delta = step[axis];
        if delta.abs() < 1e-9 {
            if start < min[axis] || start > max[axis] {
                return None;
            }
            continue;
        }
        let a = (min[axis] - start) / delta;
        let b = (max[axis] - start) / delta;
        enter = enter.max(a.min(b));
        exit = exit.min(a.max(b));
    }
    (enter <= exit).then_some(enter)
}

fn robot_ray_hit(origin: Vec3, step: Vec3, pose: scene::Pose, cfg: &scene::Config) -> Option<f32> {
    let inv = pose.transform(cfg.clockwise_heading).inverse();
    let local_origin = inv.transform_point3(origin);
    let local_step = inv.transform_vector3(step);
    let hx = cfg.robot_width_m.max(0.28) * 0.5 + 0.04;
    let hz = cfg.robot_length_m.max(0.28) * 0.5 + 0.04;
    let min = vec3(
        cfg.robot_center_right_m - hx,
        -0.02,
        -cfg.robot_center_forward_m - hz,
    );
    let max = vec3(
        cfg.robot_center_right_m + hx,
        cfg.robot_height_m.max(0.24),
        -cfg.robot_center_forward_m + hz,
    );
    ray_aabb_enter(local_origin, local_step, min, max)
}

/// Hit-test a 3D pick ray `(origin, step)` against the robot and Override field geometry,
/// selecting the closest intersected element along the ray.
pub(crate) fn hit_test_field(
    ray: Option<(Vec3, Vec3)>,
    robot: Option<(scene::Pose, &scene::Config)>,
    override_field: bool,
    loader_status: Option<&Status>,
) -> FieldHitTarget {
    let Some((origin, step)) = ray else {
        return FieldHitTarget::EmptyField;
    };

    let mut best: Option<(f32, FieldHitTarget)> = None;
    let mut consider = |t: Option<f32>, target: FieldHitTarget| {
        if let Some(t) = t {
            if best.as_ref().is_none_or(|(best_t, _)| t < *best_t) {
                best = Some((t, target));
            }
        }
    };

    if let Some((pose, cfg)) = robot {
        consider(
            robot_ray_hit(origin, step, pose, cfg),
            FieldHitTarget::Robot {
                x: pose.x,
                y: pose.y,
                h: pose.h,
            },
        );
    }

    if override_field {
        for id in LoaderId::ALL {
            let [cx, cy] = id.center_m().map(|v| v as f32);
            let (west, end) = loader_parts(id);
            let slide = loader_status
                .map(|s| s.height(!west, end == Loader::North).max(0.0) as f32)
                .unwrap_or(0.0);
            let half_x = 0.22;
            let half_y = 0.22;
            let top = (0.58 + slide).max(0.58);
            let min = vec3(cx - half_x, 0.0, -cy - half_y);
            let max = vec3(cx + half_x, top, -cy + half_y);
            consider(
                ray_aabb_enter(origin, step, min, max),
                FieldHitTarget::Loader { id },
            );
        }

        for &goal in OverrideField::MATCH_PORTABLE.goals() {
            let [gx, gy] = goal.center.to_array().map(|v| v as f32);
            let half = (Goal::HOUSING_WIDTH.value as f32 * 0.5).max(0.14) + 0.03;
            let top = (goal.kind.height().value as f32).max(0.20) + 0.04;
            let min = vec3(gx - half, 0.0, -gy - half);
            let max = vec3(gx + half, top, -gy + half);
            consider(
                ray_aabb_enter(origin, step, min, max),
                FieldHitTarget::Goal { goal },
            );
        }

        for id in ToggleId::ALL {
            let [tx, ty] = id.position().to_array();
            let [ax, ay, az] = id.axle();
            let cx = ((tx + ax) * 0.5) as f32;
            let cy = ((ty + ay) * 0.5) as f32;
            let (hx, hy) = match id {
                ToggleId::North | ToggleId::South => (0.24_f32, 0.16_f32),
                ToggleId::East | ToggleId::West => (0.16_f32, 0.24_f32),
            };
            let top = (az as f32 + 0.18).max(0.40);
            let min = vec3(cx - hx, 0.0, -cy - hy);
            let max = vec3(cx + hx, top, -cy + hy);
            consider(
                ray_aabb_enter(origin, step, min, max),
                FieldHitTarget::Toggle { id },
            );
        }
    }

    best.map_or(FieldHitTarget::EmptyField, |(_, target)| target)
}

/// Split a `LoaderId` into `(is_west_red, Loader::{North, South})`.
pub(crate) fn loader_parts(id: LoaderId) -> (bool, Loader) {
    match id {
        LoaderId::WestNorth => (true, Loader::North),
        LoaderId::WestSouth => (true, Loader::South),
        LoaderId::EastNorth => (false, Loader::North),
        LoaderId::EastSouth => (false, Loader::South),
    }
}

pub(crate) fn loader_header(id: LoaderId) -> &'static str {
    match id {
        LoaderId::WestNorth => "RED NORTH LOADER",
        LoaderId::WestSouth => "RED SOUTH LOADER",
        LoaderId::EastNorth => "BLUE NORTH LOADER",
        LoaderId::EastSouth => "BLUE SOUTH LOADER",
    }
}

pub(crate) fn goal_header(goal: Goal) -> &'static str {
    match (goal.id.as_str(), goal.kind) {
        ("midfield", _) => "MIDFIELD GOAL",
        ("north_west", GoalKind::Neutral) => "NORTH-WEST NEUTRAL GOAL",
        ("north_east", GoalKind::Blue) => "NORTH-EAST BLUE GOAL",
        ("west_north", GoalKind::Neutral) => "WEST-NORTH NEUTRAL GOAL",
        ("east_north", GoalKind::Blue) => "EAST-NORTH BLUE GOAL",
        ("west_south", GoalKind::Red) => "WEST-SOUTH RED GOAL",
        ("east_south", GoalKind::Neutral) => "EAST-SOUTH NEUTRAL GOAL",
        ("south_west", GoalKind::Red) => "SOUTH-WEST RED GOAL",
        ("south_east", GoalKind::Neutral) => "SOUTH-EAST NEUTRAL GOAL",
        _ => "FIELD GOAL",
    }
}

pub(crate) fn toggle_header(id: ToggleId) -> &'static str {
    match id {
        ToggleId::North => "BLUE NORTH TOGGLE",
        ToggleId::South => "RED SOUTH TOGGLE",
        ToggleId::East => "BLUE EAST TOGGLE",
        ToggleId::West => "RED WEST TOGGLE",
    }
}

/// Build a single-item quick-drop plan from available match-load inventory for `loader`.
pub(crate) fn quick_drop_plan(loader: Loader, controls: &Controls) -> Option<DropPlan> {
    let mut plan = DropPlan {
        loader,
        quantity: 1,
        ..Default::default()
    };
    if let Some(&(pin, _)) = controls.pins.iter().find(|(_, count)| *count > 0) {
        plan.pin = Some(pin);
    } else if controls.cups > 0 {
        plan.cup = true;
    } else {
        return None;
    }
    drop_blocker(&plan, controls).is_none().then_some(plan)
}
