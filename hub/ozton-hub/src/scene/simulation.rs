use super::*;

#[allow(clippy::too_many_arguments)]
pub(crate) fn draw_sim(
    s: Option<&Session>,
    cfg: &Config,
    trail: Trail,
    gizmos: Gizmos,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    layout: FieldLayout,
    dynamic_pieces: Option<&[DynamicPiece]>,
    truth_3d: Option<TruthPose3D>,
    estimate: Option<Pose>,
    bodies: Option<&std::collections::BTreeMap<String, ozton_simulator::protocol::BodyPose>>,
    score: Option<&ozton_simulator::ScoreRecord>,
    colliding: bool,
) {
    if let Some(session) = s {
        draw_inner(
            session,
            session,
            cfg,
            trail,
            gizmos,
            assets,
            None,
            layout,
            dynamic_pieces,
            false,
            estimate,
        );
    } else if let Some(assets) = assets {
        draw_field_maybe_dynamic(cfg, assets, layout, dynamic_pieces);
    }

    if layout != FieldLayout::Empty {
        if dynamic_pieces.is_some() {
            if let Some(assets) = assets {
                draw_moving_fixtures(assets, score);
            }
        }
        if let Some(score) = score.filter(|_| gizmos.judgments) {
            field::draw_judgments(&score.referee.findings);
        }
    }

    // Draw true physics trail in bright cyan
    let trail_color = Color::new(0.15, 0.95, 0.85, 0.95);
    if let Some(session) = s.filter(|_| gizmos.layers[0]) {
        trail.draw_simulation(session, trail_color);
    }

    // Draw actual robot CAD model & articulated mechanisms at the TRUE simulated 3D pose
    if let Some(pose_3d) = truth_3d {
        let recording = s
            .filter(|_| bodies.is_none())
            .map(|session| ozton_scene::replay::Frame::at(session, trail.cursor));
        let world = chassis_3d(pose_3d, cfg, robot_model, bodies, recording, gizmos.centers);
        let contact = colliding && gizmos.collisions;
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
                model.draw_sim_in_frame(
                    shift * world,
                    bodies,
                    shift,
                    Some(Color { a: 0.22, ..YELLOW }),
                );
            }
        }
    }
}
