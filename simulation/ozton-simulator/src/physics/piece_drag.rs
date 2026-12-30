use rapier3d_f64::prelude::*;

use super::PhysicsWorld;
use crate::protocol::PieceDrag;

pub(super) struct Grab {
    pub(super) body: RigidBodyHandle,
    anchor: RigidBodyHandle,
    point: Vector,
    normal: Vector,
}

impl PhysicsWorld {
    /// Manipulate any dynamic body with a colliderless pointer and a Rapier
    /// spherical joint. Removing the pointer leaves the body's velocity intact.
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
                // Check mobility after the hit so fixed surfaces still occlude a grab.
                let Some(body) = sim.colliders[hit].parent() else {
                    return;
                };
                if !sim.bodies[body].is_dynamic() {
                    return;
                }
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
                    body,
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
mod tests;
