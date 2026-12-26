//! Direct 3D raycast hit-testing and subtle highlights for live Override field elements.

use std::sync::OnceLock;

use ozton_sim_core::{
    games::override_game::{
        loaders::{Loader, Status},
        wire::Details,
        Goal, LoaderId, OverrideCompetitionField, OverrideField, ToggleId,
    },
    ColliderShape, CompetitionField, MatchMode,
};

use super::{ground, overlays, Color, Vec3};

const LOADER_PICK_PAD_M: f32 = 0.015;
const GOAL_PICK_PAD_M: f32 = 0.015;
const TOGGLE_LENGTH_PAD_M: f32 = 0.015;
const TOGGLE_CROSS_PAD_M: f32 = 0.025;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum FieldPickTarget {
    Loader(LoaderId),
    Goal(Goal),
    Toggle(ToggleId),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FieldPickHit {
    pub target: FieldPickTarget,
    pub anchor_m: [f64; 3],
    pub distance_t: f32,
}

#[derive(Clone, Copy, Debug)]
struct LoaderBounds {
    id: LoaderId,
    /// Base AABB in field coordinates `[x, y, z]` at slide height `0`.
    min_m: [f32; 3],
    max_m: [f32; 3],
}

#[derive(Clone, Copy, Debug)]
struct ToggleBounds {
    id: ToggleId,
    center_m: [f32; 3],
    half_extents_m: [f32; 3],
    face_width_m: f32,
}

struct OverrideGeometry {
    loaders: [LoaderBounds; 4],
    toggles: [ToggleBounds; 4],
    loader_top_m: f64,
}

fn override_geometry() -> &'static OverrideGeometry {
    static GEOM: OnceLock<OverrideGeometry> = OnceLock::new();
    GEOM.get_or_init(|| {
        let spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
        let mut loader_top_m = 0.0_f64;
        let loaders = LoaderId::ALL.map(|id| {
            let prefix = id.zone_id();
            let mut min_m = [f32::INFINITY; 3];
            let mut max_m = [f32::NEG_INFINITY; 3];
            for obstacle in &spec.static_obstacles {
                if !obstacle.id.starts_with(prefix) {
                    continue;
                }
                if let ColliderShape::Box { half_extents_m } = obstacle.shape {
                    for axis in 0..3 {
                        let lo = (obstacle.pos_m[axis] - half_extents_m[axis]) as f32;
                        let hi = (obstacle.pos_m[axis] + half_extents_m[axis]) as f32;
                        min_m[axis] = min_m[axis].min(lo);
                        max_m[axis] = max_m[axis].max(hi);
                    }
                }
            }
            debug_assert!(
                min_m[0].is_finite() && max_m[2].is_finite(),
                "missing static colliders for loader {prefix}"
            );
            loader_top_m = loader_top_m.max(f64::from(max_m[2]));
            LoaderBounds { id, min_m, max_m }
        });

        let toggles = ToggleId::ALL.map(|id| {
            let found = spec.toggles.iter().find(|t| t.id == id.as_str());
            let (center_m, length_m, face_width_m, hinge_axis) = match found {
                Some(t) => (
                    t.center_m.map(|v| v as f32),
                    t.length_m as f32,
                    t.face_width_m as f32,
                    t.hinge_axis.map(|v| v as f32),
                ),
                None => {
                    let [nx, ny] = id.normal().to_array();
                    (
                        id.axle().map(|v| v as f32),
                        0.45,
                        0.08,
                        [ny as f32, -nx as f32, 0.0],
                    )
                }
            };
            let along_x = hinge_axis[0].abs() >= hinge_axis[1].abs();
            let half_len = length_m * 0.5 + TOGGLE_LENGTH_PAD_M;
            let half_cross = face_width_m * 0.5 + TOGGLE_CROSS_PAD_M;
            let half_extents_m = if along_x {
                [half_len, half_cross, half_cross]
            } else {
                [half_cross, half_len, half_cross]
            };
            ToggleBounds {
                id,
                center_m,
                half_extents_m,
                face_width_m,
            }
        });

        OverrideGeometry {
            loaders,
            toggles,
            loader_top_m,
        }
    })
}

/// Stroke height of an Override match loader slide (metres).
pub(crate) fn loader_stroke_m() -> f64 {
    0.21
}

/// Top height of the Override match loader chute at height `0` (metres).
#[cfg(test)]
fn loader_top_m() -> f64 {
    override_geometry().loader_top_m
}

impl FieldPickTarget {
    pub(crate) fn loader_is_west(self) -> Option<bool> {
        match self {
            Self::Loader(id) => Some(id.center_m()[0] < 0.0),
            _ => None,
        }
    }

    pub(crate) fn loader_end(self) -> Option<Loader> {
        match self {
            Self::Loader(id) => Some(if id.center_m()[1] > 0.0 {
                Loader::North
            } else {
                Loader::South
            }),
            _ => None,
        }
    }

    pub(crate) fn is_controllable_loader(self, status: Option<&Status>) -> bool {
        let Some(west) = self.loader_is_west() else {
            return false;
        };
        status
            .and_then(|s| s.controls.as_ref())
            .is_some_and(|c| c.west == west)
    }

    pub(crate) fn anchor_m(self, details: Option<&Details>) -> [f64; 3] {
        let geom = override_geometry();
        match self {
            Self::Loader(id) => {
                let [x, y] = id.center_m();
                let height = loader_live_height(id, details.and_then(|d| d.loaders.as_ref()));
                [x, y, geom.loader_top_m + height]
            }
            Self::Goal(goal) => {
                let [x, y] = goal.center.to_array();
                [x, y, goal.kind.height().value]
            }
            Self::Toggle(id) => {
                let bounds = toggle_bounds(id);
                let offset = details
                    .and_then(|d| d.toggle_offsets_m.get(id.quadrant()).copied())
                    .unwrap_or([0.0; 3]);
                [
                    f64::from(bounds.center_m[0]) + offset[0],
                    f64::from(bounds.center_m[1]) + offset[1],
                    f64::from(bounds.center_m[2])
                        + offset[2]
                        + f64::from(bounds.face_width_m) * 0.5,
                ]
            }
        }
    }
}

pub(crate) fn loader_live_height(id: LoaderId, status: Option<&Status>) -> f64 {
    let [x, y] = id.center_m();
    status
        .map(|s| s.height(x > 0.0, y > 0.0).max(0.0))
        .unwrap_or(0.0)
}

pub(crate) fn nearest_alliance_loader(point_xy: [f64; 2], west: bool) -> LoaderId {
    let candidates = if west {
        [LoaderId::WestNorth, LoaderId::WestSouth]
    } else {
        [LoaderId::EastNorth, LoaderId::EastSouth]
    };
    candidates
        .into_iter()
        .min_by(|a, b| {
            let da = dist_sq(point_xy, a.center_m());
            let db = dist_sq(point_xy, b.center_m());
            da.total_cmp(&db)
        })
        .unwrap_or(candidates[0])
}

fn dist_sq(a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    dx * dx + dy * dy
}

fn loader_world_aabb(bounds: LoaderBounds, height_m: f32) -> (Vec3, Vec3) {
    let min_x = bounds.min_m[0] - LOADER_PICK_PAD_M;
    let max_x = bounds.max_m[0] + LOADER_PICK_PAD_M;
    let min_y = bounds.min_m[1] - LOADER_PICK_PAD_M;
    let max_y = bounds.max_m[1] + LOADER_PICK_PAD_M;
    let min_z = bounds.min_m[2] + height_m;
    let max_z = bounds.max_m[2] + height_m;
    // Scene world coordinates: ground(x, y, z) = vec3(x, z, -y).
    (
        Vec3::new(min_x, min_z, -max_y),
        Vec3::new(max_x, max_z, -min_y),
    )
}

fn toggle_bounds(id: ToggleId) -> ToggleBounds {
    let geom = override_geometry();
    geom.toggles
        .iter()
        .copied()
        .find(|t| t.id == id)
        .unwrap_or(geom.toggles[0])
}

fn toggle_world_aabb(bounds: ToggleBounds, offset_m: [f64; 3]) -> (Vec3, Vec3) {
    let cx = bounds.center_m[0] + offset_m[0] as f32;
    let cy = bounds.center_m[1] + offset_m[1] as f32;
    let cz = bounds.center_m[2] + offset_m[2] as f32;
    let [hx, hy, hz] = bounds.half_extents_m;
    (
        Vec3::new(cx - hx, cz - hz, -(cy + hy)),
        Vec3::new(cx + hx, cz + hz, -(cy - hy)),
    )
}

/// Cast a world-space pick ray segment `(origin, step)` against all Override field
/// loaders, goals, and toggles at their live positions and heights.
pub(crate) fn pick(origin: Vec3, step: Vec3, details: Option<&Details>) -> Option<FieldPickHit> {
    let geom = override_geometry();
    let status = details.and_then(|d| d.loaders.as_ref());
    let mut best: Option<FieldPickHit> = None;

    let mut consider = |t: f32, target: FieldPickTarget| {
        if best.is_none_or(|prev| t < prev.distance_t) {
            best = Some(FieldPickHit {
                target,
                anchor_m: target.anchor_m(details),
                distance_t: t,
            });
        }
    };

    for bounds in geom.loaders {
        let height = loader_live_height(bounds.id, status) as f32;
        let (min, max) = loader_world_aabb(bounds, height);
        if let Some(t) = ray_hits_aabb(origin, step, min, max) {
            consider(t, FieldPickTarget::Loader(bounds.id));
        }
    }

    let goal_radius = (Goal::HOUSING_WIDTH.value * 0.5) as f32 + GOAL_PICK_PAD_M;
    for &goal in OverrideField::MATCH_PORTABLE.goals() {
        let [gx, gy] = goal.center.to_array();
        let top = goal.kind.height().value as f32;
        if let Some(t) =
            ray_hits_cylinder(origin, step, [gx as f32, -gy as f32], 0.0, top, goal_radius)
        {
            consider(t, FieldPickTarget::Goal(goal));
        }
    }

    for bounds in geom.toggles {
        let offset = details
            .and_then(|d| d.toggle_offsets_m.get(bounds.id.quadrant()).copied())
            .unwrap_or([0.0; 3]);
        let (min, max) = toggle_world_aabb(bounds, offset);
        if let Some(t) = ray_hits_aabb(origin, step, min, max) {
            consider(t, FieldPickTarget::Toggle(bounds.id));
        }
    }

    best
}

/// Render a subtle 3D hover or selection highlight around a picked field element.
pub(crate) fn draw_highlight(target: FieldPickTarget, details: Option<&Details>, selected: bool) {
    let status = details.and_then(|d| d.loaders.as_ref());
    let (color, width) = match target {
        FieldPickTarget::Loader(_) => {
            let controllable = target.is_controllable_loader(status);
            if selected {
                if controllable {
                    (Color::new(0.96, 0.77, 0.09, 0.98), 2.4)
                } else {
                    (Color::new(0.76, 0.80, 0.86, 0.88), 2.0)
                }
            } else if controllable {
                (Color::new(0.33, 0.85, 0.96, 0.92), 1.8)
            } else {
                (Color::new(0.68, 0.73, 0.80, 0.72), 1.5)
            }
        }
        FieldPickTarget::Goal(_) | FieldPickTarget::Toggle(_) => {
            if selected {
                (Color::new(0.96, 0.77, 0.09, 0.96), 2.2)
            } else {
                (Color::new(0.33, 0.85, 0.96, 0.88), 1.7)
            }
        }
    };

    match target {
        FieldPickTarget::Loader(id) => {
            let geom = override_geometry();
            if let Some(bounds) = geom.loaders.iter().copied().find(|b| b.id == id) {
                let height = loader_live_height(id, status) as f32;
                let (min, max) = loader_world_aabb(bounds, height);
                draw_wire_box(min, max, width, color);
                let [x, y] = id.center_m();
                overlays::target_ring(ground(x as f32, y as f32, 0.010), 0.095, color);
            }
        }
        FieldPickTarget::Goal(goal) => {
            let [x, y] = goal.center.to_array();
            let top = goal.kind.height().value as f32;
            let upper_r = (Goal::UPPER_WIDTH.value * 0.54) as f32;
            let base_r = (Goal::HOUSING_WIDTH.value * 0.54) as f32;
            overlays::target_ring(ground(x as f32, y as f32, top + 0.004), upper_r, color);
            let faint = Color {
                a: color.a * 0.55,
                ..color
            };
            overlays::target_ring(ground(x as f32, y as f32, 0.010), base_r, faint);
        }
        FieldPickTarget::Toggle(id) => {
            let bounds = toggle_bounds(id);
            let offset = details
                .and_then(|d| d.toggle_offsets_m.get(id.quadrant()).copied())
                .unwrap_or([0.0; 3]);
            let (min, max) = toggle_world_aabb(bounds, offset);
            draw_wire_box(min, max, width, color);
        }
    }
}

fn draw_wire_box(min: Vec3, max: Vec3, width_px: f32, color: Color) {
    let corners = [
        Vec3::new(min.x, min.y, min.z),
        Vec3::new(max.x, min.y, min.z),
        Vec3::new(max.x, min.y, max.z),
        Vec3::new(min.x, min.y, max.z),
        Vec3::new(min.x, max.y, min.z),
        Vec3::new(max.x, max.y, min.z),
        Vec3::new(max.x, max.y, max.z),
        Vec3::new(min.x, max.y, max.z),
    ];
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (a, b) in edges {
        overlays::stroke(corners[a], corners[b], width_px, color, true);
    }
}

fn ray_hits_aabb(origin: Vec3, step: Vec3, min: Vec3, max: Vec3) -> Option<f32> {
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
        if enter > exit {
            return None;
        }
    }
    Some(enter)
}

fn ray_hits_cylinder(
    origin: Vec3,
    step: Vec3,
    center_xz: [f32; 2],
    y_min: f32,
    y_max: f32,
    radius: f32,
) -> Option<f32> {
    // 1. Intersect Y slab [y_min, y_max]
    let (y_enter, y_exit) = if step.y.abs() < 1e-9 {
        if origin.y < y_min || origin.y > y_max {
            return None;
        }
        (0.0_f32, 1.0_f32)
    } else {
        let a = (y_min - origin.y) / step.y;
        let b = (y_max - origin.y) / step.y;
        (a.min(b), a.max(b))
    };

    // 2. Intersect infinite vertical cylinder in XZ
    let ox = origin.x - center_xz[0];
    let oz = origin.z - center_xz[1];
    let dx = step.x;
    let dz = step.z;
    let a = dx * dx + dz * dz;
    let r2 = radius * radius;
    let (c_enter, c_exit) = if a < 1e-12 {
        if ox * ox + oz * oz > r2 {
            return None;
        }
        (0.0_f32, 1.0_f32)
    } else {
        let b = 2.0 * (ox * dx + oz * dz);
        let c = ox * ox + oz * oz - r2;
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let sqrt_disc = disc.sqrt();
        ((-b - sqrt_disc) / (2.0 * a), (-b + sqrt_disc) / (2.0 * a))
    };

    let enter = 0.0_f32.max(y_enter).max(c_enter);
    let exit = 1.0_f32.min(y_exit).min(c_exit);
    (enter <= exit).then_some(enter)
}

#[cfg(test)]
mod tests {
    use ozton_sim_core::games::override_game::loaders::{Controls, Lift};

    use super::*;

    fn details_with_heights(heights_m: [f64; 4], controls: Option<Controls>) -> Details {
        Details {
            loaders: Some(Status {
                heights_m,
                controls,
            }),
            ..Default::default()
        }
    }

    #[test]
    fn picks_loaders_at_low_and_raised_heights_and_distinguishes_alliance() {
        let red_controls = Controls {
            lifts: [Lift::Auto; 2],
            pending: [0; 2],
            pins: Vec::new(),
            cups: 0,
            west: true,
        };
        let low = details_with_heights([0.0; 4], Some(red_controls.clone()));
        let raised = details_with_heights([0.0, 0.21, 0.0, 0.0], Some(red_controls));

        let [lx, ly] = LoaderId::WestNorth.center_m();
        let top = loader_top_m() as f32;

        // Horizontal ray near the floor (z = 0.05) hits when down, misses under the raised chute.
        let low_origin = ground(0.0, ly as f32, 0.05);
        let low_step = ground(lx as f32 - 0.5, ly as f32, 0.05) - low_origin;
        let hit_low = pick(low_origin, low_step, Some(&low)).expect("hits lowered WestNorth");
        assert_eq!(hit_low.target, FieldPickTarget::Loader(LoaderId::WestNorth));
        assert!(hit_low.target.is_controllable_loader(low.loaders.as_ref()));
        assert_eq!(hit_low.target.loader_end(), Some(Loader::North));
        assert!((hit_low.anchor_m[2] - loader_top_m()).abs() < 1e-4);

        assert!(
            pick(low_origin, low_step, Some(&raised)).is_none(),
            "ray passing through side gap under raised chute should miss"
        );

        // Horizontal ray above the lowered lip (z = top + 0.14) misses when down, hits when raised.
        let high_z = top + 0.14;
        let high_origin = ground(0.0, ly as f32, high_z);
        let high_step = ground(lx as f32 - 0.5, ly as f32, high_z) - high_origin;
        assert!(
            pick(high_origin, high_step, Some(&low)).is_none(),
            "ray above lowered chute should miss"
        );
        let hit_raised =
            pick(high_origin, high_step, Some(&raised)).expect("hits raised WestNorth");
        assert_eq!(
            hit_raised.target,
            FieldPickTarget::Loader(LoaderId::WestNorth)
        );
        assert!((hit_raised.anchor_m[2] - (loader_top_m() + 0.21)).abs() < 1e-4);

        // Opponent loader (EastNorth when west == true) is pickable but not controllable.
        let [ex, ey] = LoaderId::EastNorth.center_m();
        let opp_origin = ground(ex as f32, ey as f32, 2.0);
        let opp_hit =
            pick(opp_origin, Vec3::new(0.0, -3.0, 0.0), Some(&low)).expect("hits opponent loader");
        assert_eq!(opp_hit.target, FieldPickTarget::Loader(LoaderId::EastNorth));
        assert!(!opp_hit.target.is_controllable_loader(low.loaders.as_ref()));
    }

    #[test]
    fn picks_all_goals_at_their_heights_and_misses_above_lip() {
        for &goal in OverrideField::MATCH_PORTABLE.goals() {
            let [gx, gy] = goal.center.to_array();
            let top = goal.kind.height().value as f32;

            // Vertical ray down through goal center hits goal.
            let hit = pick(
                ground(gx as f32, gy as f32, 2.5),
                Vec3::new(0.0, -3.0, 0.0),
                None,
            )
            .expect("vertical ray hits goal");
            assert_eq!(hit.target, FieldPickTarget::Goal(goal));
            assert!((hit.anchor_m[2] - goal.kind.height().value).abs() < 1e-5);

            // Horizontal ray slightly above the goal lip misses.
            let over_origin = ground(gx as f32 - 0.5, gy as f32, top + 0.08);
            let over_step = Vec3::new(1.0, 0.0, 0.0);
            assert_ne!(
                pick(over_origin, over_step, None).map(|h| h.target),
                Some(FieldPickTarget::Goal(goal)),
                "ray above goal lip should miss {}",
                goal.id.as_str()
            );
        }
    }

    #[test]
    fn picks_all_toggles_and_respects_live_offsets() {
        for id in ToggleId::ALL {
            let [tx, ty, tz] = id.axle();
            let hit = pick(
                ground(tx as f32, ty as f32, 2.0),
                Vec3::new(0.0, -3.0, 0.0),
                None,
            )
            .expect("vertical ray hits toggle");
            assert_eq!(hit.target, FieldPickTarget::Toggle(id));
            assert!(hit.anchor_m[2] > tz);
        }

        // Shift North toggle upward by 0.20 m and verify hit follows the offset.
        let mut details = Details::default();
        details
            .toggle_offsets_m
            .insert(ToggleId::North.quadrant().into(), [0.0, 0.0, 0.20]);
        let [tx, ty, tz] = ToggleId::North.axle();
        let lifted_origin = ground(tx as f32, ty as f32 - 0.5, (tz + 0.20) as f32);
        let lifted_step = ground(tx as f32, ty as f32 + 0.5, (tz + 0.20) as f32) - lifted_origin;
        assert!(
            pick(lifted_origin, lifted_step, None).is_none(),
            "without offset, ray 20 cm above axle misses"
        );
        let hit = pick(lifted_origin, lifted_step, Some(&details))
            .expect("with offset, ray hits lifted toggle");
        assert_eq!(hit.target, FieldPickTarget::Toggle(ToggleId::North));
    }

    #[test]
    fn empty_floor_returns_none() {
        // Midpoint between midfield and WestNorth goal has no goal, toggle, or loader.
        let hit = pick(ground(-0.35, 0.9, 2.5), Vec3::new(0.0, -3.0, 0.0), None);
        assert!(hit.is_none(), "expected miss on open floor, got {hit:?}");
    }
}
