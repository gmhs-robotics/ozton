//! Check the stowed rigid geometry before inserting a robot into field fixtures.
use rapier3d_f64::{
    parry::{bounding_volume::BoundingVolume, query},
    prelude::{Pose, Rotation, Vector},
};

use super::{CONTACT_TOLERANCE_M, PhysicsWorld, world};
use crate::SpecError;

impl PhysicsWorld {
    // Use installed shapes, including the CAD hulls and roller strips. A reset
    // uses the authored joint positions, never the previous live articulation.
    pub(super) fn validate_placement(
        &self,
        scene: &world::PhysicsScene,
        (x, y, heading): (f64, f64, f64),
    ) -> Result<(), SpecError> {
        if ![x, y, heading].into_iter().all(f64::is_finite) {
            return Err(SpecError::Validation("Start pose must be finite".into()));
        }
        let origin = Pose::from_parts(Vector::new(x, y, 0.), Rotation::from_rotation_z(heading));
        let starts = self.robot.starting_poses()?;
        let fixtures: Vec<_> = scene
            .structures
            .iter()
            .map(|&(handle, tag)| {
                let collider = &scene.sim.colliders[handle];
                (tag, collider, collider.compute_aabb())
            })
            .collect();
        for link in &self.robot.bodies {
            let pose = origin
                * starts.get(&link.id).copied().unwrap_or_else(|| {
                    world::pose(link.initial_pos_local_m, link.initial_quat_xyzw)
                });
            let body = &self.engine.sim.bodies[self.robot_physics.links[&link.id]];
            for &handle in body.colliders() {
                let part = &self.engine.sim.colliders[handle];
                if part.is_sensor() || !part.is_enabled() {
                    continue;
                }
                let at = pose * *part.position_wrt_parent().expect("attached collider");
                let bounds = part.shape().compute_aabb(&at);
                for &(tag, fixed, ref area) in &fixtures {
                    if !area.intersects(&bounds) || fixed.is_sensor() || !fixed.is_enabled() {
                        continue;
                    }
                    let contact =
                        query::contact(&at, part.shape(), fixed.position(), fixed.shape(), 0.)
                            .map_err(|_| {
                                SpecError::Validation(format!(
                                    "Cannot check start clearance for {}",
                                    link.id
                                ))
                            })?;
                    if let Some(hit) = contact
                        && hit.dist < -CONTACT_TOLERANCE_M
                    {
                        let fixture = match tag {
                            world::WALL => "perimeter",
                            world::GOAL.. => "goal",
                            _ => "field obstacle",
                        };
                        return Err(SpecError::Validation(format!(
                            "Start pose overlaps a {fixture} by {:.2} mm at {}. Move the robot clear before starting.",
                            -hit.dist * 1000.,
                            link.id
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}
