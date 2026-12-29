use rapier3d_f64::prelude::*;

use super::{PhysicsWorld, contact_materials::tag, world::PIECE};
use crate::{GamePieceKind, protocol::PieceDrag};

pub(super) struct Grab {
    anchor: RigidBodyHandle,
    point: Vector,
    normal: Vector,
}

impl PhysicsWorld {
    /// Manipulate a field piece with a colliderless pointer and a Rapier
    /// spherical joint. Removing the pointer leaves the piece's velocity intact.
    pub fn drag_piece(&mut self, action: PieceDrag) {
        if matches!(action, PieceDrag::Begin { .. } | PieceDrag::End)
            && let Some(grab) = self.engine.grab.take()
        {
            self.engine.sim.remove_body(grab.anchor);
        }
        let sim = &mut self.engine.sim;
        match action {
            PieceDrag::Begin { origin, step } => {
                let Some(ray) = pointer_ray(origin, step) else {
                    return;
                };
                let Some((hit, distance)) = sim
                    .query_pipeline_with_filter(QueryFilter::new().exclude_sensors())
                    .cast_ray(&ray, 1.0, true)
                else {
                    return;
                };
                let collider = &sim.colliders[hit];
                let Some(index) = tag(collider)
                    .checked_sub(PIECE)
                    .and_then(|i| usize::try_from(i).ok())
                else {
                    return;
                };
                let Some(piece) = self.pieces.get(index) else {
                    return;
                };
                if !matches!(piece.kind, GamePieceKind::Pin | GamePieceKind::Cup) {
                    return;
                }
                let body = self.engine.pieces[index];
                let point = ray.point_at(distance);
                let local_point = sim.bodies[body].position().inverse_transform_point(point);
                let anchor = sim
                    .insert_body(RigidBodyBuilder::kinematic_position_based().translation(point));
                // A critically damped grab absorbs discrete cursor updates.
                // Its period is longer than the live scene's frame interval.
                let joint = SphericalJointBuilder::new()
                    .local_anchor2(local_point)
                    .softness(SpringCoefficients::new(8.0, 1.0));
                sim.impulse_joints.insert(anchor, body, joint, true);
                self.engine.grab = Some(Grab {
                    anchor,
                    point,
                    normal: ray.dir.normalize(),
                });
            }
            PieceDrag::Move { origin, step } => {
                let (Some(grab), Some(ray)) = (&self.engine.grab, pointer_ray(origin, step)) else {
                    return;
                };
                let t = (grab.point - ray.origin).dot(grab.normal) / ray.dir.dot(grab.normal);
                if (0.0..=1.0).contains(&t) {
                    sim.bodies[grab.anchor].set_next_kinematic_translation(ray.point_at(t));
                }
            }
            PieceDrag::End => {}
        }
    }
}

fn pointer_ray(origin: [f64; 3], step: [f64; 3]) -> Option<Ray> {
    let origin = Vector::from(origin);
    let step = Vector::from(step);
    (origin.is_finite() && step.is_finite() && step.try_normalize().is_some())
        .then(|| Ray::new(origin, step))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check_grab(world: &mut PhysicsWorld, index: usize) {
        let piece = world.engine.pieces[index];
        let center = world.engine.sim.bodies[piece].translation();
        let start = center + Vector::new(0.005, 0.0, 0.35);
        let ray = Vector::NEG_Z;
        world.drag_piece(PieceDrag::Begin {
            origin: start.to_array(),
            step: ray.to_array(),
        });
        assert!(
            world.engine.grab.is_some(),
            "ray should pick the visible piece"
        );
        let initial_rotation = *world.engine.sim.bodies[piece].rotation();
        for frame in 1..=8 {
            let target = start + Vector::X * (frame as f64 * 0.004);
            world.drag_piece(PieceDrag::Move {
                origin: target.to_array(),
                step: ray.to_array(),
            });
            world.step(0.016, true);
        }
        let body = &world.engine.sim.bodies[piece];
        assert!(body.translation().x > center.x);
        assert_ne!(*body.rotation(), initial_rotation);
        let velocity = body.linvel();
        let angular_velocity = body.angvel();
        assert!(velocity.x > 0.0 && angular_velocity.length_squared() > 0.0);
        world.drag_piece(PieceDrag::End);
        assert!(world.engine.grab.is_none());
        assert_eq!(world.engine.sim.bodies[piece].linvel(), velocity);
        assert_eq!(world.engine.sim.bodies[piece].angvel(), angular_velocity);
    }

    #[test]
    fn pins_and_cups_follow_the_grab_and_keep_momentum() {
        for kind in [GamePieceKind::Pin, GamePieceKind::Cup] {
            let robot = super::super::setup_tests::drivetrain();
            let mut world = PhysicsWorld::new(robot, "override_match", (0., -1.2, 0.), 1).unwrap();
            let index = world
                .pieces
                .iter()
                .position(|piece| piece.kind == kind)
                .unwrap();
            // Put a stock piece in free air to test the point joint without fixture contacts.
            let body = world.engine.pieces[index];
            world.engine.sim.bodies[body].set_translation(Vector::new(0.0, 0.0, 0.65), true);
            world.step(0.004, true);
            check_grab(&mut world, index);
        }
    }
}
