//! A second, chassis-aligned broad phase for the dense robot assembly.
//! World-axis boxes overlap heavily on long channels when the chassis turns.
//! These bounds only reject separated pairs. Rapier still resolves every
//! candidate against its actual shapes, including the deformable band wires.
use rapier3d_f64::{parry::bounding_volume::BoundingVolume, prelude::*};

use super::robot::RobotPhysics;

#[derive(Default)]
pub(super) struct Bounds {
    rigid: Vec<Option<Aabb>>,
    bands: Vec<(SoftBodyHandle, Vec<Aabb>)>,
}

impl Bounds {
    pub(super) fn update(&mut self, sim: &PhysicsWorld, robot: &RobotPhysics, dt: f64) {
        self.rigid.fill(None);
        let Some(chassis) = sim.bodies.get(robot.chassis) else {
            return;
        };
        let inv = chassis.position().inverse();
        let padding = sim.integration_parameters.prediction_distance() * 0.5;
        for &handle in robot.links.values() {
            let body = &sim.bodies[handle];
            // Rapier extends soft-CCD bounds along the predicted trajectory.
            if body.soft_ccd_prediction() > 0. {
                continue;
            }
            let transform = inv * *body.position();
            for &c in body.colliders() {
                let col = &sim.colliders[c];
                let pos = transform * *col.position_wrt_parent().expect("attached collider");
                let aabb = col.shape().compute_aabb(&pos);
                let idx = c.into_raw_parts().0 as usize;
                if idx >= self.rigid.len() {
                    self.rigid.resize(idx + 1, None);
                }
                self.rigid[idx] = Some(aabb.loosened(col.contact_skin() + padding));
            }
        }
        self.bands.truncate(robot.rubber_bands.len());
        for (i, band) in robot.rubber_bands.values().enumerate() {
            let soft = sim.soft_bodies.get(band.handle()).expect("installed band");
            if self.bands.len() == i {
                self.bands.push((band.handle(), Vec::new()));
            }
            let (id, edges) = &mut self.bands[i];
            *id = band.handle();
            edges.clear();
            let n = soft.num_particles();
            // Rapier pads the full soft body by its fastest particle's travel.
            // Include the previous step's speculative margin when the rate changes.
            let speed = (0..n)
                .map(|j| soft.particle_velocity(j).length_squared())
                .fold(0., f64::max)
                .sqrt();
            let margin = padding + speed * dt.max(sim.integration_parameters.dt);
            let mut prev = inv.transform_point(soft.particle_position(n - 1));
            for p in soft.particle_positions() {
                let next = inv.transform_point(p);
                edges.push(Aabb::new(prev.min(next), prev.max(next)).loosened(margin));
                prev = next;
            }
        }
    }

    pub(super) fn intersects(&self, ctx: &PairFilterContext) -> bool {
        let lookup = |id: ColliderHandle| {
            self.rigid
                .get(id.into_raw_parts().0 as usize)
                .copied()
                .flatten()
        };
        let (a, other) = match (lookup(ctx.collider1), lookup(ctx.collider2)) {
            (Some(a), Some(b)) => return a.intersects(&b),
            (Some(a), None) => (a, ctx.collider2),
            (None, Some(a)) => (a, ctx.collider1),
            _ => return true,
        };
        let other = &ctx.colliders[other];
        if let Some(h) = other.parent().and_then(|h| ctx.bodies[h].soft_body())
            && let Some((_, edges)) = self.bands.iter().find(|(id, _)| *id == h)
        {
            let a = a.loosened(other.contact_skin());
            return edges.iter().any(|e| a.intersects(e));
        }
        true
    }
}
