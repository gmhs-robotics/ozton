//! Interactive starting-pose manipulation and visual handle on the field.
use super::*;

pub(crate) const FIELD_HALF_M: f32 = 1.83;
const HANDLE_GAP_M: f32 = 0.22;
const HANDLE_RING_RADIUS_M: f32 = 0.062;
const HANDLE_PICK_RADIUS_M: f32 = 0.105;
const BODY_PICK_PAD_M: f32 = 0.04;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PlacementPart {
    Body,
    Handle,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct PlacementState {
    pub hover: Option<PlacementPart>,
    pub active: Option<PlacementPart>,
}

/// World-space center of the rotate handle positioned ahead of the robot's front edge.
pub(crate) fn rotate_handle_pos(pose: Pose, cfg: &Config) -> Vec3 {
    let front = cfg.robot_center_forward_m + cfg.robot_length_m * 0.5 + HANDLE_GAP_M;
    pose.at(cfg.robot_center_right_m, front, 0.024, cfg)
}

/// Intersect a ray segment `(origin, step)` with horizontal plane `y = height_y`,
/// returning field coordinates `[x, y]`.
pub(crate) fn ray_ground_point(origin: Vec3, step: Vec3, height_y: f32) -> Option<[f32; 2]> {
    if step.y.abs() < 1e-6 {
        return None;
    }
    let t = (height_y - origin.y) / step.y;
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    let hit = origin + step * t;
    Some([hit.x, -hit.z])
}

/// Compute field heading (radians) facing from `robot_xy` toward `target_xy`.
pub(crate) fn heading_toward(
    robot_xy: [f32; 2],
    target_xy: [f32; 2],
    clockwise_heading: bool,
) -> Option<f32> {
    let dx = target_xy[0] - robot_xy[0];
    let dy = target_xy[1] - robot_xy[1];
    if dx * dx + dy * dy < 1e-6 {
        return None;
    }
    let heading = if clockwise_heading {
        dx.atan2(dy)
    } else {
        (-dx).atan2(dy)
    };
    Some(heading)
}

/// Hit-test the rotate handle (priority) or robot body/footprint along a pick ray segment.
pub(crate) fn hit_test(
    origin: Vec3,
    step: Vec3,
    pose: Pose,
    cfg: &Config,
) -> Option<PlacementPart> {
    let handle = rotate_handle_pos(pose, cfg);
    if ray_hits_sphere(origin, step, handle, HANDLE_PICK_RADIUS_M) {
        return Some(PlacementPart::Handle);
    }

    let inv = pose.world_transform(cfg).inverse();
    let local_origin = inv.transform_point3(origin);
    let local_step = inv.transform_vector3(step);
    let hx = cfg.robot_width_m * 0.5 + BODY_PICK_PAD_M;
    let hz = cfg.robot_length_m * 0.5 + BODY_PICK_PAD_M;
    let min = vec3(
        cfg.robot_center_right_m - hx,
        -0.02,
        -cfg.robot_center_forward_m - hz,
    );
    let max = vec3(
        cfg.robot_center_right_m + hx,
        cfg.robot_height_m.max(0.18),
        -cfg.robot_center_forward_m + hz,
    );
    if ray_hits_box(local_origin, local_step, min, max) {
        return Some(PlacementPart::Body);
    }

    if let Some(hit_xy) = ray_ground_point(origin, step, 0.02) {
        let local = inv.transform_point3(ground(hit_xy[0], hit_xy[1], 0.02));
        if (local.x - cfg.robot_center_right_m).abs() <= hx
            && (-local.z - cfg.robot_center_forward_m).abs() <= hz
        {
            return Some(PlacementPart::Body);
        }
    }
    None
}

/// Render the robot at its starting pose with an interactive footprint and heading handle.
pub(crate) fn draw_start_placement(
    pose: Pose,
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
    state: PlacementState,
) {
    chassis(pose, cfg, robot_model);

    let body_hot = state.active == Some(PlacementPart::Body)
        || (state.active.is_none() && state.hover == Some(PlacementPart::Body));
    let handle_hot = state.active == Some(PlacementPart::Handle)
        || (state.active.is_none() && state.hover == Some(PlacementPart::Handle));

    let body_color = if body_hot {
        Color::new(0.33, 0.85, 0.96, 1.0)
    } else {
        Color::new(0.33, 0.80, 0.91, 0.85)
    };
    let handle_color = if handle_hot {
        Color::new(0.99, 0.84, 0.25, 1.0)
    } else {
        Color::new(0.96, 0.77, 0.09, 0.92)
    };

    overlays::footprint(
        |right, forward| pose.at(right, forward, 0.014, cfg),
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m,
        cfg.robot_width_m * 0.5 + 0.018,
        cfg.robot_length_m * 0.5 + 0.018,
        body_color,
        body_hot,
    );

    let bumper = pose.at(
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m + cfg.robot_length_m * 0.5,
        0.024,
        cfg,
    );
    let handle = rotate_handle_pos(pose, cfg);
    let dir = (handle - bumper).normalize_or_zero();
    let stem_end = handle - dir * HANDLE_RING_RADIUS_M;
    overlays::stroke(
        bumper,
        stem_end,
        if handle_hot { 2.8 } else { 2.0 },
        handle_color,
        true,
    );
    let ring_r = if handle_hot {
        HANDLE_RING_RADIUS_M * 1.12
    } else {
        HANDLE_RING_RADIUS_M
    };
    overlays::target_ring(handle, ring_r, handle_color);
}

fn ray_hits_sphere(origin: Vec3, step: Vec3, center: Vec3, radius: f32) -> bool {
    let len_sq = step.length_squared();
    if len_sq < 1e-12 {
        return false;
    }
    let t = ((center - origin).dot(step) / len_sq).clamp(0.0, 1.0);
    let closest = origin + step * t;
    closest.distance_squared(center) <= radius * radius
}

fn ray_hits_box(origin: Vec3, step: Vec3, min: Vec3, max: Vec3) -> bool {
    let mut enter = 0.0_f32;
    let mut exit = 1.0_f32;
    for axis in 0..3 {
        let start = origin[axis];
        let delta = step[axis];
        if delta.abs() < 1e-9 {
            if start < min[axis] || start > max[axis] {
                return false;
            }
            continue;
        }
        let a = (min[axis] - start) / delta;
        let b = (max[axis] - start) / delta;
        enter = enter.max(a.min(b));
        exit = exit.min(a.max(b));
    }
    enter <= exit
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_cfg() -> Config {
        Config {
            robot_width_m: 0.36,
            robot_length_m: 0.38,
            robot_height_m: 0.30,
            clockwise_heading: false,
            ..Default::default()
        }
    }

    #[test]
    fn heading_toward_matches_field_sign_convention() {
        let origin = [0.0, 0.0];
        let fwd = heading_toward(origin, [0.0, 1.0], false).unwrap();
        let left = heading_toward(origin, [-1.0, 0.0], false).unwrap();
        let right = heading_toward(origin, [1.0, 0.0], false).unwrap();
        assert!(fwd.abs() < 1e-5, "forward should be 0, got {fwd}");
        assert!(
            (left - std::f32::consts::FRAC_PI_2).abs() < 1e-5,
            "left should be +pi/2, got {left}"
        );
        assert!(
            (right + std::f32::consts::FRAC_PI_2).abs() < 1e-5,
            "right should be -pi/2, got {right}"
        );

        let cw_right = heading_toward(origin, [1.0, 0.0], true).unwrap();
        assert!((cw_right - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert!(heading_toward(origin, origin, false).is_none());
    }

    #[test]
    fn hit_test_prioritizes_rotate_handle_and_hits_rotated_body() {
        let cfg = test_cfg();
        let pose = Pose {
            x: 0.6,
            y: -0.4,
            h: std::f32::consts::FRAC_PI_2, // facing left (-X)
        };
        let handle = rotate_handle_pos(pose, &cfg);
        assert_eq!(
            hit_test(
                vec3(handle.x, 3.0, handle.z),
                vec3(0.0, -5.0, 0.0),
                pose,
                &cfg
            ),
            Some(PlacementPart::Handle)
        );
        let body = ground(pose.x, pose.y, 0.0);
        assert_eq!(
            hit_test(vec3(body.x, 3.0, body.z), vec3(0.0, -5.0, 0.0), pose, &cfg),
            Some(PlacementPart::Body)
        );
        assert_eq!(
            hit_test(vec3(-1.2, 3.0, -1.2), vec3(0.0, -5.0, 0.0), pose, &cfg),
            None
        );
    }

    #[test]
    fn ray_ground_point_converts_world_to_field_coords() {
        let hit = ray_ground_point(vec3(0.5, 2.0, -0.75), vec3(0.0, -4.0, 0.0), 0.0).unwrap();
        assert!((hit[0] - 0.5).abs() < 1e-5);
        assert!((hit[1] - 0.75).abs() < 1e-5);
        assert!(ray_ground_point(vec3(0.0, 1.0, 0.0), vec3(1.0, 0.0, 0.0), 0.0).is_none());
    }
}
