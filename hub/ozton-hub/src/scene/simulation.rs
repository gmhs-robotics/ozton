use super::*;

#[allow(clippy::too_many_arguments)]
pub(crate) fn draw(
    s: Option<&Session>,
    cfg: &Config,
    trail: Trail,
    gizmos: Gizmos,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    field: &FieldState<'_>,
    scene: &ozton_scene::resolution::Scene<'_>,
    history: Option<&Session>,
) {
    let primary = scene.primary.as_ref().ok();
    let truth = scene
        .truth
        .as_ref()
        .ok()
        .filter(|_| {
            primary
                .is_some_and(|p| p.evidence.channel == ozton_scene::simulation::TRUTH_POSE_STREAM)
        })
        .map(|t| t.value);
    let estimate = if truth.is_some() {
        scene.estimate.as_ref().ok()
    } else {
        primary
    }
    .map(|e| Pose::from(e.value));
    if let Some(assets) = assets {
        field.draw(assets);
        draw_obstacles(cfg);
    }
    if let Some(session) = s {
        draw_inner(
            session,
            history.unwrap_or(session),
            cfg,
            trail,
            gizmos,
            robot_model.filter(|_| truth.is_none()),
            scene,
            truth.is_none(),
            estimate,
        );
    }
    if let Some(score) = field.score.filter(|_| gizmos.judgments) {
        field::draw_judgments(&score.referee.findings);
    }
    let Some(truth) = truth else {
        return;
    };
    // Draw true physics trail in bright cyan
    let trail_color = Color::new(0.15, 0.95, 0.85, 0.95);
    if let Some(session) = s.filter(|_| gizmos.layers[0]) {
        trail.draw_simulation(session, trail_color);
    }

    // Draw actual robot CAD model & articulated mechanisms at the TRUE simulated 3D pose
    {
        let pose_3d = truth.pose;
        let world = chassis_3d(pose_3d, cfg, robot_model, scene, gizmos.centers);
        let contact = truth.colliding && gizmos.collisions;
        if gizmos.outline || contact {
            let ring = if contact {
                Color::new(0.88, 0.25, 0.29, 0.95)
            } else {
                trail_color
            };
            world::outline_world(pose_3d, world, cfg, 0.012, ring, true);
        }
        if gizmos.estimate {
            if let (Some(model), Some(pose)) = (robot_model, estimate) {
                // Only shift the planar pose. Keep the simulated height, tilt and joint angles.
                let actual = Mat4::from_translation(ground(pose_3d.x, pose_3d.y, 0.0))
                    * Mat4::from_rotation_y(pose_3d.heading);
                let shift = pose.world_transform(cfg) * actual.inverse();
                let motion = scene.motion.as_ref().ok().map(|m| &m.value);
                model.draw_sim_in_frame(
                    shift * world,
                    motion.map(|m| m.bodies.as_ref()),
                    motion.map_or(shift, |m| shift * world * m.to_chassis),
                    Some(Color { a: 0.22, ..YELLOW }),
                );
            }
        }
    }
}
