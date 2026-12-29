use super::*;

pub(super) fn outline(p: Pose, cfg: &Config, h: f32, c: Color, primary: bool) {
    overlays::footprint(
        |right, forward| p.at(right, forward, h, cfg),
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m,
        cfg.robot_width_m / 2.0,
        cfg.robot_length_m / 2.0,
        c,
        primary,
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
    let show_offset =
        (cfg.robot_center_right_m.abs() > 1e-4) || (cfg.robot_center_forward_m.abs() > 1e-4);
    overlays::center_markers(origin, center, show_offset);
}
pub(super) fn chassis(
    p: Pose,
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
    gizmos: Gizmos,
    motion: Option<&ozton_scene::reconstruction::Frame>,
) {
    if let Some(model) = robot_model {
        let world = p.world_transform(cfg);
        model.draw_sim_in_frame(world, motion.map(|f| &f.bodies), world, None);
        if gizmos.outline {
            outline(p, cfg, 0.008, Color::new(0.95, 0.96, 0.98, 0.95), true);
        }
        if gizmos.centers {
            center_markers(p, cfg);
        }
    }
}
