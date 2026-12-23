use super::*;

pub fn draw_field(cfg: &Config, assets: &crate::models::Assets, layout: FieldLayout) {
    assets.draw_field(layout);
    for obstacle in &cfg.obstacles {
        draw_cube(
            ground(obstacle.x_m, obstacle.y_m, obstacle.height_m / 2.0),
            vec3(obstacle.width_m, obstacle.height_m, obstacle.length_m),
            None,
            BROWN,
        );
    }
}
pub(super) fn draw_field_maybe_dynamic(
    cfg: &Config,
    assets: &crate::models::Assets,
    layout: FieldLayout,
    dynamic_pieces: Option<&[DynamicPiece]>,
) {
    if let Some(pieces) = dynamic_pieces.filter(|_| layout != FieldLayout::Empty) {
        assets.draw_field_dynamic(pieces);
        for obstacle in &cfg.obstacles {
            draw_cube(
                ground(obstacle.x_m, obstacle.y_m, obstacle.height_m / 2.0),
                vec3(obstacle.width_m, obstacle.height_m, obstacle.length_m),
                None,
                BROWN,
            );
        }
    } else {
        draw_field(cfg, assets, layout);
    }
}
pub(super) fn draw_toggle_indicators(
    assets: &crate::models::Assets,
    score: Option<&ozton_sim_core::ScoreBreakdown>,
) {
    assets.draw_bars(score);
}

/// Render the historical solver witness, even when the robot has moved on.
pub(super) fn draw_judgments(report: &ozton_sim_core::field::judging::Report) {
    use ozton_sim_core::field::judging::Decision;
    let mut mesh = Mesh {
        vertices: Vec::new(),
        indices: Vec::new(),
        texture: None,
    };
    for row in &report.findings {
        let Some(mark) = &row.mark else { continue };
        let [x, y, z] = mark.point_m.map(|v| v as f32);
        let point = ground(x, y, z.max(0.012));
        let tint = if row.decision == Decision::Review {
            Color::new(1., 0.62, 0.08, 1.)
        } else {
            Color::new(1., 0.12, 0.18, 1.)
        };
        let rotation = Mat4::from_rotation_y(std::f32::consts::FRAC_PI_4);
        draw_rotated_box(
            Mat4::from_translation(point) * rotation,
            Vec3::ZERO,
            Vec3::splat(0.012),
            tint,
            None,
        );
        let edge = |[x, y]: [f64; 2]| ground(x as f32, y as f32, 0.006);
        let outline = &mark.outline;
        let center = if outline.len() >= 3 {
            outline.iter().copied().map(edge).sum::<Vec3>() / outline.len() as f32
        } else {
            ground(x, y, 0.006)
        };
        // A contact has no area. Give it a small target ring at floor level.
        let ring = |i: usize| {
            let (sin, cos) = (std::f32::consts::TAU * i as f32 / 32.).sin_cos();
            center + vec3(sin, 0., cos) * 0.048
        };
        let mut tri = |points: [Vec3; 3], alpha: [f32; 3]| {
            for (p, a) in points.into_iter().zip(alpha) {
                mesh.indices.push(mesh.vertices.len() as u16);
                mesh.vertices
                    .push(Vertex::new2(p, Vec2::ZERO, Color { a, ..tint }));
            }
        };
        for i in 0..32 {
            let (a, b) = (ring(i), ring(i + 1));
            tri([center, a, b], [0.9, 0.1, 0.1]);
            tri([a, b, center + 1.16 * (b - center)], [1.; 3]);
            tri(
                [
                    a,
                    center + 1.16 * (b - center),
                    center + 1.16 * (a - center),
                ],
                [1.; 3],
            );
        }
        for (a, b) in outline.iter().zip(outline.iter().cycle().skip(1)) {
            let (a, b) = (edge(*a), edge(*b));
            let (c, d) = (vec3(a.x, point.y, a.z), vec3(b.x, point.y, b.z));
            tri([center, a, b], [0.42, 0.8, 0.8]);
            tri([a, b, c], [0.58, 0.58, 0.05]);
            tri([c, b, d], [0.05, 0.58, 0.05]);
        }
    }
    if !mesh.indices.is_empty() {
        draw_mesh(&mesh);
    }
}
