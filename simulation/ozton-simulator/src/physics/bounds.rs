//! A second, chassis-aligned broad phase for the dense robot assembly.
//! World-axis boxes overlap heavily on long channels when the chassis turns.
//! These bounds only reject separated pairs. Rapier still resolves every
//! candidate against its actual shapes, including the deformable band wires.
use rapier3d_f64::{data::Coarena, parry::bounding_volume::BoundingVolume, prelude::*};

use super::robot::RobotPhysics;

pub(super) struct Bounds {
    rigid: Coarena<Aabb>,
    local: Coarena<Aabb>,
    bands: Vec<(SoftBodyHandle, Vec<BandEdge>)>,
}

struct BandEdge {
    bounds: Aabb,
    points: [Vector; 2],
    velocities: [Vector; 2],
}

impl Default for Bounds {
    fn default() -> Self {
        Self {
            rigid: Coarena::new(),
            local: Coarena::new(),
            bands: Vec::new(),
        }
    }
}

impl Bounds {
    // Chassis geometry is fixed in this frame. Rebind on respawn or changes
    // to the prediction distance or the resolution of the deformable wires.
    pub(super) fn bind(&mut self, sim: &PhysicsWorld, robot: &RobotPhysics) {
        // Every rigid collider has a constant box in its own link frame.
        // Transforming this box can only admit extra narrow-phase candidates.
        self.local = Coarena::new();
        let padding = sim.integration_parameters.prediction_distance() * 0.5;
        for &handle in robot.links.values() {
            for &c in sim.bodies[handle].colliders() {
                let col = &sim.colliders[c];
                let pose = col.position_wrt_parent().expect("attached collider");
                let bounds = col
                    .shape()
                    .compute_aabb(pose)
                    .loosened(col.contact_skin() + padding);
                self.local.ensure_element_exist(c.0, bounds);
            }
        }
        self.rigid = self.local.clone();
        self.bands = robot
            .rubber_bands
            .iter()
            .map(|(_, b)| (b.handle(), Vec::new()))
            .collect();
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
            let current = (handle != robot.chassis).then(|| inv * *body.position());
            if current.is_none() && next.is_none() {
                continue;
            }
            for &c in body.colliders() {
                let local = self.local.get(c.0).expect("bound robot collider");
                let bounds = current.map_or(*local, |pose| local.transform_by(&pose));
                *self.rigid.get_mut(c.0).expect("bound robot collider") =
                    next.map_or(bounds, |end| bounds.merged(&local.transform_by(&end)));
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
                let vertices = [a as usize, b as usize];
                let points = vertices.map(|v| mesh.vertex(soft, v));
                let [a, b] = points.map(|point| inv.transform_point(point));
                BandEdge {
                    bounds: Aabb::new(a.min(b), a.max(b)).loosened(margin),
                    points,
                    velocities: vertices.map(|v| mesh.vertex_velocity(soft, v)),
                }
            }));
        }
    }

    pub(super) fn band_velocity(
        &self,
        mesh: SoftMeshRef,
        subshape: u32,
        point: Vector,
    ) -> Option<Vector> {
        let (_, edges) = self.bands.iter().find(|(id, _)| *id == mesh.body)?;
        let edge = edges.get(subshape as usize)?;
        let [a, b] = edge.points;
        let span = b - a;
        let length_sq = span.length_squared();
        let t = if length_sq > f64::EPSILON {
            ((point - a).dot(span) / length_sq).clamp(0., 1.)
        } else {
            0.5
        };
        Some(edge.velocities[0].lerp(edge.velocities[1], t))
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
            return edges.iter().any(|edge| a.intersects(&edge.bounds));
        }
        true
    }
}
