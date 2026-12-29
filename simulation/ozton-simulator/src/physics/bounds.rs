//! A second, chassis-aligned broad phase for the dense robot assembly.
//! World-axis boxes overlap heavily on long channels when the chassis turns.
//! These bounds only reject separated pairs. Rapier still resolves every
//! candidate against its actual shapes, including the deformable band wires.
use rapier3d_f64::{data::Coarena, parry::bounding_volume::BoundingVolume, prelude::*};

use super::robot::RobotPhysics;

pub(super) struct Bounds {
    rigid: Coarena<Aabb>,
    chassis: Coarena<Aabb>,
    bands: Vec<(SoftBodyHandle, Vec<Aabb>)>,
}

impl Default for Bounds {
    fn default() -> Self {
        Self {
            rigid: Coarena::new(),
            chassis: Coarena::new(),
            bands: Vec::new(),
        }
    }
}

impl Bounds {
    // Chassis geometry is fixed in this frame. Rebind on respawn or changes
    // to the prediction distance or the resolution of the deformable wires.
    pub(super) fn bind(&mut self, sim: &PhysicsWorld, robot: &RobotPhysics) {
        self.rigid = Coarena::new();
        self.update_link(sim, &sim.bodies[robot.chassis], Pose::IDENTITY, None);
        self.chassis = self.rigid.clone();
        self.bands = robot
            .rubber_bands
            .values()
            .map(|b| (b.handle(), Vec::new()))
            .collect();
    }

    fn update_link(
        &mut self,
        sim: &PhysicsWorld,
        body: &RigidBody,
        transform: Pose,
        next: Option<Pose>,
    ) {
        let padding = sim.integration_parameters.prediction_distance() * 0.5;
        for &c in body.colliders() {
            let col = &sim.colliders[c];
            let local = col.position_wrt_parent().expect("attached collider");
            let pos = transform * *local;
            let aabb = match next {
                Some(end) => col.shape().compute_swept_aabb(&pos, &(end * *local)),
                None => col.shape().compute_aabb(&pos),
            }
            .loosened(col.contact_skin() + padding);
            *self.rigid.ensure_element_exist(c.0, aabb) = aabb;
        }
    }

    pub(super) fn update(&mut self, sim: &PhysicsWorld, robot: &RobotPhysics, dt: f64) {
        let Some(chassis) = sim.bodies.get(robot.chassis) else {
            return;
        };
        let inv = chassis.position().inverse();
        for &handle in robot.links.values() {
            let body = &sim.bodies[handle];
            // Cover the same predicted motion as Rapier's world-space broad phase.
            let next = (body.soft_ccd_prediction() > 0.)
                .then(|| inv * body.predict_position_using_velocity_and_forces(dt));
            if handle == robot.chassis {
                // Chassis bounds are already in this frame. Sweep their cached
                // boxes conservatively instead of transforming hull vertices.
                if let Some(end) = next {
                    for (index, local) in self.chassis.iter() {
                        *self.rigid.get_mut(index).expect("attached collider") =
                            local.merged(&local.transform_by(&end));
                    }
                }
            } else {
                self.update_link(sim, body, inv * *body.position(), next);
            }
        }
        let padding = sim.integration_parameters.prediction_distance() * 0.5;
        for (id, edges) in &mut self.bands {
            let soft = sim.soft_bodies.get(*id).expect("installed band");
            edges.clear();
            // Rapier pads the full soft body by its fastest particle's travel.
            // Include the previous step's speculative margin when the rate changes.
            let speed = soft
                .particle_velocities()
                .map(|v| v.length_squared())
                .fold(0., f64::max)
                .sqrt();
            let margin = padding + speed * dt.max(sim.integration_parameters.dt);
            let mesh = soft.collision_mesh().expect("band wire");
            edges.extend(mesh.indices().iter().map(|&[a, b, _]| {
                let a = inv.transform_point(mesh.vertex(soft, a as usize));
                let b = inv.transform_point(mesh.vertex(soft, b as usize));
                Aabb::new(a.min(b), a.max(b)).loosened(margin)
            }));
        }
    }

    pub(super) fn intersects(&self, ctx: &PairFilterContext) -> bool {
        let (a, other) = match (
            self.rigid.get(ctx.collider1.0),
            self.rigid.get(ctx.collider2.0),
        ) {
            (Some(a), Some(b)) => return a.intersects(b),
            (Some(a), None) => (a, ctx.collider2),
            (None, Some(a)) => (a, ctx.collider1),
            _ => return true,
        };
        let other = &ctx.colliders[other];
        if let Some(mesh) = other.deformable_mesh_ref()
            && let Some((_, edges)) = self.bands.iter().find(|(id, _)| *id == mesh.body)
        {
            let a = a.loosened(other.contact_skin());
            return edges.iter().any(|e| a.intersects(e));
        }
        true
    }
}
