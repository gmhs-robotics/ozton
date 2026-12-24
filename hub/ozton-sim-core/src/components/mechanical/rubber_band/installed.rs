use std::f64::consts::{PI, TAU};

use rapier3d_f64::prelude::*;

use super::{
    LoopGeometry, RubberBand,
    loop_geometry::{SPAN_POINTS, SPAN_SEGMENTS},
};
use crate::{materials::MaterialKind, physics::CONTACT_TOLERANCE_M};

mod routing;
#[cfg(test)]
mod tests;

pub(crate) struct InstalledBand {
    pub(crate) handle: SoftBodyHandle,
    pub(crate) mount_colliders: Vec<ColliderHandle>,
    band: RubberBand,
    rest_span_m: f64,
    particle_mass_kg: f64,
}

impl InstalledBand {
    pub(crate) fn new(
        band: &RubberBand,
        anchors: [(RigidBodyHandle, Vector); 2],
        collider: ColliderBuilder,
        sim: &mut PhysicsWorld,
    ) -> Self {
        let geometry = band.loop_geometry();
        let world = anchors.map(|(body, local)| sim.bodies[body].position().transform_point(local));
        let right = sim.bodies[anchors[0].0].rotation() * Vector::X;
        let mut points = geometry.centerline(world, right);
        // Rapier needs positive rest edges even for a legacy curve with zero slack spacing.
        let rest_span_m = geometry.slack_spacing_m.max(CONTACT_TOLERANCE_M);
        let rest_points = if world[0].distance(world[1]) < geometry.slack_spacing_m {
            // The initial sag already lays out the slack length, with no stored tension.
            points.iter().map(|point| point - world[0]).collect()
        } else {
            LoopGeometry {
                slack_spacing_m: rest_span_m,
                ..geometry
            }
            .centerline([Vector::ZERO, Vector::Y * rest_span_m], Vector::X)
        };
        let num_points = points.len();
        let mounts = [
            (anchors[0].0, [0, num_points - 1]),
            (anchors[1].0, [SPAN_SEGMENTS, SPAN_POINTS]),
        ];
        // The mate is the center of an implicit turn. Exempt only colliders that overlap
        // its fixed ends, leaving the free spans in contact with the rest of the assembly.
        let mount_colliders: Vec<_> = mounts
            .iter()
            .flat_map(|(handle, ends)| {
                let body = &sim.bodies[*handle];
                let ends = ends.map(|i| points[i]);
                let colliders = &sim.colliders;
                body.colliders().iter().copied().filter(move |handle| {
                    let collider = &colliders[*handle];
                    let Some(local) = collider.position_wrt_parent() else {
                        return false;
                    };
                    let pose = *body.position() * *local;
                    ends.iter().any(|&end| {
                        let projection = collider.shape().project_point(&pose, end, true);
                        projection.point.distance_squared(end) <= geometry.radius_m.powi(2)
                    })
                })
            })
            .collect();
        routing::fit(
            &mut points,
            geometry.radius_m,
            &collider,
            sim,
            &mount_colliders,
        );
        let particle_mass_kg = (2.0 * rest_span_m + 4.0 * geometry.radius_m)
            * PI
            * geometry.radius_m.powi(2)
            * MaterialKind::RUBBER_TPU.density_kg_m3()
            / num_points as f64;
        let links: Vec<_> = (0..num_points as u32)
            .map(|i| [i, (i + 1) % num_points as u32])
            .collect();
        // End turns move rigidly with the mounts. Only the two free spans stretch.
        let edges = links
            .iter()
            .copied()
            .filter(|[a, _]| !(*a as usize + 1).is_multiple_of(SPAN_POINTS))
            .collect();
        let handle = sim.insert_soft_body(
            SoftBodyBuilder::new(rest_points)
                .edges(edges)
                .tension_only()
                .wire(links)
                .particle_mass(particle_mass_kg)
                .particle_radius(geometry.radius_m)
                .surface_collider(collider.contact_skin(geometry.radius_m))
                .self_contacts(true)
                .can_sleep(false),
        );
        let soft = sim.soft_bodies.get_mut(handle).expect("inserted band");
        for (i, point) in points.into_iter().enumerate() {
            soft.set_particle_position(i, point);
        }
        for (body, ends) in mounts {
            for particle in ends {
                soft.attach_particle(particle, body, &sim.bodies);
            }
        }
        let installed = Self {
            handle,
            mount_colliders,
            band: band.clone(),
            rest_span_m,
            particle_mass_kg,
        };
        installed.update_elasticity(&mut sim.soft_bodies);
        installed
    }

    pub(crate) fn update_elasticity(&self, soft_bodies: &mut SoftBodySet) {
        let soft = soft_bodies.get_mut(self.handle).expect("installed band");
        let spacing = (span_length(soft.particle_positions().take(SPAN_POINTS))
            + span_length(soft.particle_positions().skip(SPAN_POINTS)))
            * 0.5;
        let extension = spacing - self.rest_span_m;
        let stiffness = if extension > f64::EPSILON {
            self.band.tension_at(spacing) / extension
        } else {
            let next = self
                .band
                .tension_curve
                .iter()
                .find(|sample| sample.tension_n > 0.0)
                .expect("validated band curve");
            next.tension_n / (next.spacing_m - self.rest_span_m).max(f64::EPSILON)
        };
        // Linearize the pin-to-pin curve with a secant through the relaxed length. The two
        // tension-only spans act in parallel. Each span's springs act in series.
        let edge_stiffness = stiffness * SPAN_SEGMENTS as f64 / 2.0;
        let reduced_mass = self.particle_mass_kg / 2.0;
        let frequency = (edge_stiffness / reduced_mass).sqrt() / TAU;
        let softness = SpringCoefficients::new(frequency, 1.0);
        if soft.material().edge_softness != softness {
            soft.material_mut().edge_softness = softness;
        }
    }
}

fn span_length(mut points: impl Iterator<Item = Vector>) -> f64 {
    let mut previous = points.next().expect("span has points");
    points
        .map(|point| {
            let length = previous.distance(point);
            previous = point;
            length
        })
        .sum()
}
