//! Keep the authored rest shape and both attachments across live quality changes.
use rapier3d_f64::prelude::*;

use super::InstalledBand;

pub(super) struct BandMesh {
    pub(super) rest_points: Vec<Vector>,
    pub(super) collider: ColliderBuilder,
    pub(super) bodies: [RigidBodyHandle; 2],
    pub(super) radius_m: f64,
    pub(super) mass_kg: f64,
    pub(super) closed: bool,
}

impl InstalledBand {
    pub(crate) fn set_resolution(&mut self, sim: &mut PhysicsWorld, segments: usize) {
        let current = sim.soft_bodies.get(self.handle).expect("installed band");
        if current.num_particles() == 2 * (segments + 1) {
            return;
        }
        let current = sim.remove_soft_body(self.handle).expect("installed band");
        let positions = resample(&current.particle_positions().collect::<Vec<_>>(), segments);
        let velocities = resample(
            &(0..current.num_particles())
                .map(|i| current.particle_velocity(i))
                .collect::<Vec<_>>(),
            segments,
        );
        (self.handle, self.particle_mass_kg) = self.mesh.insert(sim, positions);
        let soft = sim.soft_bodies.get_mut(self.handle).expect("inserted band");
        for (i, velocity) in velocities.into_iter().enumerate() {
            soft.set_particle_velocity(i, velocity);
        }
        self.update_elasticity(&mut sim.soft_bodies);
    }
}

// Interpolate each run separately. Crossing the turn would move an attachment.
fn resample(points: &[Vector], segments: usize) -> Vec<Vector> {
    let mut result = Vec::with_capacity(2 * (segments + 1));
    for run in points.chunks_exact(points.len() / 2) {
        for i in 0..segments {
            let index = i * (run.len() - 1);
            let j = index / segments;
            result.push(run[j].lerp(run[j + 1], (index % segments) as f64 / segments as f64));
        }
        result.push(run[run.len() - 1]);
    }
    result
}

impl BandMesh {
    pub(super) fn insert(
        &self,
        sim: &mut PhysicsWorld,
        points: Vec<Vector>,
    ) -> (SoftBodyHandle, f64) {
        let count = points.len();
        let half = count / 2;
        let particle_mass = self.mass_kg / count as f64;
        let edges: Vec<_> = (0..count as u32)
            .filter(|i| !(*i as usize + 1).is_multiple_of(half))
            .map(|i| [i, i + 1])
            .collect();
        let mut links = edges.clone();
        if self.closed {
            links.extend([[half as u32 - 1, half as u32], [count as u32 - 1, 0]]);
        }
        let handle = sim.insert_soft_body(
            SoftBodyBuilder::new(resample(&self.rest_points, half - 1))
                .edges(edges)
                .tension_only()
                .wire(links)
                .particle_mass(particle_mass)
                .particle_radius(self.radius_m)
                .surface_collider(self.collider.clone().contact_skin(self.radius_m))
                .self_contacts(true)
                .can_sleep(false),
        );
        let soft = sim.soft_bodies.get_mut(handle).expect("inserted band");
        for (i, point) in points.into_iter().enumerate() {
            soft.set_particle_position(i, point);
        }
        for (body, ends) in self
            .bodies
            .into_iter()
            .zip([[0, count - 1], [half - 1, half]])
        {
            for particle in ends {
                soft.attach_particle(particle, body, &sim.bodies);
            }
        }
        (handle, particle_mass)
    }
}
