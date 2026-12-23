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
pub(super) fn draw_toggle_indicators(score: &ozton_sim_core::ScoreBreakdown) {
    use ozton_sim_core::ToggleState;
    let toggles = [
        ("blue_north", vec3(0.0, 0.34, -1.815), true),
        ("red_south", vec3(0.0, 0.34, 1.815), true),
        ("blue_east", vec3(1.815, 0.34, 0.0), false),
        ("red_west", vec3(-1.815, 0.34, 0.0), false),
    ];
    for (quadrant, pos, along_x) in toggles {
        let Some(&state) = score.toggle_states.get(quadrant) else {
            continue;
        };
        let (color, tilt) = match state {
            ToggleState::Red => (Color::new(0.92, 0.22, 0.24, 0.95), -25.0_f32.to_radians()),
            ToggleState::Blue => (Color::new(0.22, 0.48, 0.96, 0.95), 25.0_f32.to_radians()),
            ToggleState::Neutral => (Color::new(0.96, 0.80, 0.16, 0.92), 0.0),
        };
        let world = if along_x {
            Mat4::from_translation(pos) * Mat4::from_rotation_x(tilt)
        } else {
            Mat4::from_translation(pos)
                * Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2)
                * Mat4::from_rotation_x(tilt)
        };
        draw_rotated_box(
            world,
            Vec3::ZERO,
            vec3(0.32, 0.018, 0.035),
            color,
            Some(WHITE),
        );
    }
}
