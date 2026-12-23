use super::*;

pub(super) fn draw_rotated_box(
    world: Mat4,
    local_center: Vec3,
    half_extents: Vec3,
    faces_color: Color,
    wire_color: Option<Color>,
) {
    let hx = half_extents.x;
    let hy = half_extents.y;
    let hz = half_extents.z;
    let local_corners = [
        vec3(-hx, -hy, -hz),
        vec3(hx, -hy, -hz),
        vec3(hx, -hy, hz),
        vec3(-hx, -hy, hz),
        vec3(-hx, hy, -hz),
        vec3(hx, hy, -hz),
        vec3(hx, hy, hz),
        vec3(-hx, hy, hz),
    ];
    let world_pts: [Vec3; 8] =
        std::array::from_fn(|i| world.transform_point3(local_center + local_corners[i]));

    let shades = [
        ([0, 3, 2, 1], 0.55),
        ([4, 5, 6, 7], 1.00),
        ([0, 1, 5, 4], 0.80),
        ([1, 2, 6, 5], 0.72),
        ([2, 3, 7, 6], 0.88),
        ([3, 0, 4, 7], 0.66),
    ];
    let mut vertices = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    for (face, shade) in shades {
        let base = vertices.len() as u16;
        let col = Color::new(
            (faces_color.r * shade).min(1.0),
            (faces_color.g * shade).min(1.0),
            (faces_color.b * shade).min(1.0),
            faces_color.a,
        );
        for idx in face {
            vertices.push(Vertex::new2(world_pts[idx], Vec2::ZERO, col));
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    draw_mesh(&Mesh {
        vertices,
        indices,
        texture: None,
    });
    if let Some(wc) = wire_color {
        for (a, b) in [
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
        ] {
            line(world_pts[a], world_pts[b], wc);
        }
    }
}

pub(super) fn outline_world(p: TruthPose3D, world: Mat4, cfg: &Config, h: f32, c: Color) {
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)];
    for i in 0..4 {
        let (x, y) = corners[i];
        let (u, v) = corners[(i + 1) % 4];
        line(
            p.at_world(
                world,
                x + cfg.robot_center_right_m,
                y + cfg.robot_center_forward_m,
                h,
            ),
            p.at_world(
                world,
                u + cfg.robot_center_right_m,
                v + cfg.robot_center_forward_m,
                h,
            ),
            c,
        );
    }
    line(
        p.at_world(world, 0.0, 0.0, h),
        p.at_world(
            world,
            cfg.robot_center_right_m,
            b + cfg.robot_center_forward_m + 0.12,
            h,
        ),
        c,
    );
    line(
        p.at_world(world, 0.0, b + 0.12, h),
        p.at_world(
            world,
            cfg.robot_center_right_m - 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
        ),
        c,
    );
    line(
        p.at_world(world, 0.0, b + 0.12, h),
        p.at_world(
            world,
            cfg.robot_center_right_m + 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
        ),
        c,
    );
}

fn center_markers_world(p: TruthPose3D, world: Mat4, cfg: &Config) {
    let center = p.at_world(
        world,
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m,
        0.016,
    );
    let origin = p.at_world(world, 0.0, 0.0, 0.016);
    draw_sphere(
        center,
        screen_radius(center, 0.0045, 0.0015, 0.022),
        None,
        WHITE,
    );
    if (cfg.robot_center_right_m.abs() > 1e-4) || (cfg.robot_center_forward_m.abs() > 1e-4) {
        draw_sphere(
            origin,
            screen_radius(origin, 0.0045, 0.0015, 0.022),
            None,
            YELLOW,
        );
        line(origin, center, YELLOW);
    }
}

pub(super) fn chassis_3d(
    p: TruthPose3D,
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
    bodies: Option<&std::collections::BTreeMap<String, ozton_sim_core::protocol::BodyPose>>,
    outline_only: bool,
) -> Mat4 {
    let world = p.world_transform();
    if let Some(model) = robot_model {
        model.draw_sim(world, bodies);
        outline_world(p, world, cfg, 0.008, WHITE);
        center_markers_world(p, world, cfg);
        return world;
    }
    // The generic solid box can obscure components on snapshot imports without a GLB.
    if outline_only {
        outline_world(p, world, cfg, 0.008, WHITE);
        center_markers_world(p, world, cfg);
        return world;
    }
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let h = cfg.robot_height_m;
    let local_center = vec3(
        cfg.robot_center_right_m,
        h * 0.5,
        -cfg.robot_center_forward_m,
    );
    draw_rotated_box(
        world,
        local_center,
        vec3(a, h * 0.5, b),
        Color::new(0.28, 0.58, 0.78, 1.0),
        Some(WHITE),
    );
    outline_world(p, world, cfg, h + 0.001, WHITE);
    center_markers_world(p, world, cfg);
    world
}
