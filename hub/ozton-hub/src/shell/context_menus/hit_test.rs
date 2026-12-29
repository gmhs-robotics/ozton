//! Pure 3D ray hit-testing for context-dependent Field and Robot viewport right-click menus.

use glam::{vec3, Vec3};
use ozton_simulator::games::override_game::{
    controls::drop_blocker,
    loaders::{Controls, DropPlan, Loader},
    wire::Details,
    Goal, GoalKind, LoaderId, ToggleId,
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
    scene::field_picking::ray_hits_aabb(local_origin, local_step, min, max)
}

/// Hit-test a 3D pick ray `(origin, step)` against the robot and Override field geometry,
/// selecting the closest intersected element along the ray.
pub(crate) fn hit_test_field(
    ray: Option<(Vec3, Vec3)>,
    robot: Option<(scene::Pose, &scene::Config)>,
    override_field: bool,
    details: Option<&Details>,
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
        if let Some(hit) = scene::field_picking::pick(origin, step, details) {
            let target = match hit.target {
                scene::FieldPickTarget::Loader(id) => FieldHitTarget::Loader { id },
                scene::FieldPickTarget::Goal(goal) => FieldHitTarget::Goal { goal },
                scene::FieldPickTarget::Toggle(id) => FieldHitTarget::Toggle { id },
            };
            consider(Some(hit.distance_t), target);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn menu_uses_the_live_toggle_and_respects_empty_layout() {
        let id = ToggleId::North;
        let mut details = Details::default();
        details
            .toggle_offsets_m
            .insert(id.quadrant().into(), [0.4, 0., 0.]);
        let target = scene::FieldPickTarget::Toggle(id);
        let [x, y, z] = target.anchor_m(Some(&details));
        let ray = (vec3(x as f32, z as f32 + 0.5, -y as f32), -Vec3::Y);
        assert_eq!(
            scene::field_picking::pick(ray.0, ray.1, Some(&details))
                .unwrap()
                .target,
            target
        );
        assert_eq!(
            hit_test_field(Some(ray), None, true, Some(&details)),
            FieldHitTarget::Toggle { id }
        );
        assert_eq!(
            hit_test_field(Some(ray), None, false, None),
            FieldHitTarget::EmptyField
        );
    }
}
