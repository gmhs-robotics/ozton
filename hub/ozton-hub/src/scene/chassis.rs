use super::*;

pub(super) fn outline(p: Pose, cfg: &Config, h: f32, c: Color) {
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)];
    for i in 0..4 {
        let (x, y) = corners[i];
        let (u, v) = corners[(i + 1) % 4];
        line(
            p.at(
                x + cfg.robot_center_right_m,
                y + cfg.robot_center_forward_m,
                h,
                cfg,
            ),
            p.at(
                u + cfg.robot_center_right_m,
                v + cfg.robot_center_forward_m,
                h,
                cfg,
            ),
            c,
        );
    }
    line(
        p.at(0.0, 0.0, h, cfg),
        p.at(
            cfg.robot_center_right_m,
            b + cfg.robot_center_forward_m + 0.12,
            h,
            cfg,
        ),
        c,
    );
    line(
        p.at(0.0, b + 0.12, h, cfg),
        p.at(
            cfg.robot_center_right_m - 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
            cfg,
        ),
        c,
    );
    line(
        p.at(0.0, b + 0.12, h, cfg),
        p.at(
            cfg.robot_center_right_m + 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
            cfg,
        ),
        c,
    );
}
pub(super) fn center_markers(p: Pose, cfg: &Config) {
    let center = p.at(
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m,
        0.016,
        cfg,
    );
    let origin = p.at(0.0, 0.0, 0.016, cfg);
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
pub(super) fn chassis(p: Pose, cfg: &Config, robot_model: Option<&crate::models::RobotModel>) {
    if let Some(model) = robot_model {
        model.draw(p.world_transform(cfg));
        outline(p, cfg, 0.008, WHITE);
        center_markers(p, cfg);
        return;
    }
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let h = cfg.robot_height_m;
    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)];
    let mut vertices = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    let point = |i: usize| {
        let (x, y) = corners[i % 4];
        p.at(
            x + cfg.robot_center_right_m,
            y + cfg.robot_center_forward_m,
            if i < 4 { 0.0 } else { h },
            cfg,
        )
    };
    let faces = [
        ([0, 1, 2, 3], Color::new(0.13, 0.26, 0.36, 1.0)),
        ([4, 7, 6, 5], Color::new(0.36, 0.72, 0.93, 1.0)),
        ([0, 4, 5, 1], Color::new(0.20, 0.43, 0.60, 1.0)),
        ([1, 5, 6, 2], Color::new(0.25, 0.52, 0.73, 1.0)),
        ([2, 6, 7, 3], Color::new(0.30, 0.62, 0.83, 1.0)),
        ([3, 7, 4, 0], Color::new(0.18, 0.39, 0.55, 1.0)),
    ];
    for (face, color) in faces {
        let i = vertices.len() as u16;
        for v in face {
            vertices.push(Vertex::new2(point(v), Vec2::ZERO, color));
        }
        indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }
    draw_mesh(&Mesh {
        vertices,
        indices,
        texture: None,
    });
    for i in 0..4 {
        line(point(i), point(i + 4), WHITE);
    }
    outline(p, cfg, h + 0.001, WHITE);
    center_markers(p, cfg);
}
