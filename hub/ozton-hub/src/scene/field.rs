use super::*;

pub fn draw_field(cfg: &Config, assets: &crate::models::Assets, layout: FieldLayout) {
    assets.draw_field(layout);
    draw_obstacles(cfg);
}

pub(crate) fn draw_obstacles(cfg: &Config) {
    for obstacle in &cfg.obstacles {
        draw_cube(
            ground(obstacle.x_m, obstacle.y_m, obstacle.height_m / 2.0),
            vec3(obstacle.width_m, obstacle.height_m, obstacle.length_m),
            None,
            BROWN,
        );
    }
}
/// Recorded and live views never substitute initial game pieces for a missing channel.
pub(crate) struct FieldState<'a> {
    pub fixtures: bool,
    pub pieces: &'a [DynamicPiece],
    fixtures_state: Option<&'a ozton_simulator::ScoreRecord>,
    pub score: Option<&'a ozton_simulator::ScoreRecord>,
}

impl<'a> FieldState<'a> {
    pub fn new(scene: &'a ozton_scene::resolution::Scene<'_>, layout: FieldLayout) -> Self {
        let fixtures = layout != FieldLayout::Empty;
        let score = scene
            .score
            .as_ref()
            .ok()
            .map(|s| &s.value)
            .filter(|s| crate::sim_events::score_matches(s, Some(layout)));
        let pieces = scene
            .pieces
            .as_ref()
            .ok()
            .filter(|_| fixtures && (scene.score.is_err() || score.is_some()))
            .map_or(&[][..], |p| p.value.as_slice());
        Self {
            fixtures,
            pieces,
            score,
            fixtures_state: score,
        }
    }

    pub fn with_estimate(
        mut self,
        frame: Option<&'a crate::workspaces::field::estimate::Frame>,
    ) -> Self {
        if let Some(frame) =
            frame.filter(|_| self.fixtures && self.pieces.is_empty() && self.score.is_none())
        {
            self.pieces = &frame.pieces;
            self.fixtures_state = frame.fixtures.as_ref();
        }
        self
    }
    pub fn draw(&self, assets: &crate::models::Assets) {
        if self.fixtures {
            assets.draw_field_dynamic(self.pieces);
            assets.draw_moving(self.fixtures_state);
        } else {
            assets.draw_field(FieldLayout::Empty);
        }
    }
}

/// Render the historical solver witness, even when the robot has moved on.
pub(crate) fn draw_judgments(findings: &[ozton_simulator::field::judging::Finding]) {
    use ozton_simulator::field::judging::Decision::*;
    let mut mesh = Mesh {
        vertices: Vec::new(),
        indices: Vec::new(),
        texture: None,
    };
    for row in findings {
        let Some(mark) = &row.mark else { continue };
        let [x, y, z] = mark.point_m.map(|v| v as f32);
        let point = ground(x, y, z.max(0.012));
        let tint = match row.decision {
            Info => Color::new(0.35, 0.80, 1., 1.),
            Pass => Color::new(0.36, 0.88, 0.64, 1.),
            Review => Color::new(1., 0.67, 0.24, 1.),
            Fail | Violation => Color::new(1., 0.28, 0.34, 1.),
        };
        if let Some(sizing) = mark.sizing {
            draw_box(
                sizing.measured,
                sizing.limit_m,
                Color::new(0.35, 0.80, 1., 0.85),
                1.4,
            );
            draw_box(sizing.measured, sizing.measured.span_m, tint, 2.0);
            continue;
        }
        let base = ground(x, y, 0.012);
        let faint = Color { a: 0.45, ..tint };
        if point.y > base.y {
            draw_line_styled(base, point, 1.6, faint, tint);
        }
        for segment in mark.boundary.windows(2) {
            let [a, b] = [segment[0], segment[1]].map(|[x, y]| ground(x as f32, y as f32, 0.014));
            draw_line_styled(a, b, 2.2, tint, tint);
            if mark.boundary.len() == 2 && point.y > base.y {
                let top = |p: Vec3| vec3(p.x, point.y, p.z);
                draw_line_styled(top(a), top(b), 1.2, faint, faint);
                draw_line_styled(a, top(a), 1.2, tint, faint);
                draw_line_styled(b, top(b), 1.2, tint, faint);
            }
        }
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
            draw_line_styled(a, c, 1.1, tint, faint);
            draw_line_styled(c, d, 1.1, tint, tint);
            tri([center, a, b], [0.42, 0.8, 0.8]);
            tri([a, b, c], [0.58, 0.58, 0.05]);
            tri([c, b, d], [0.05, 0.58, 0.05]);
        }
        draw_mesh(&mesh);
        mesh.indices.clear();
        mesh.vertices.clear();
    }
}

fn draw_box(
    envelope: ozton_simulator::field::judging::Envelope,
    [x, y, z]: [f64; 3],
    tint: Color,
    width: f32,
) {
    let [bx, by, bz] = envelope.base_m.map(|v| v as f32);
    let origin = ground(bx, by, bz);
    let rotation = Mat4::from_rotation_y(envelope.yaw_rad as f32);
    let base = [[-x, -y], [x, -y], [x, y], [-x, y]].map(|[x, y]| {
        origin + rotation.transform_vector3(ground(x as f32 * 0.5, y as f32 * 0.5, 0.))
    });
    let up = Vec3::Y * z as f32;
    for index in 0..4 {
        let a = base[index];
        let b = base[(index + 1) % 4];
        draw_line_styled(a, b, width, tint, tint);
        draw_line_styled(a + up, b + up, width, tint, tint);
        draw_line_styled(a, a + up, width, tint, tint);
    }
}
