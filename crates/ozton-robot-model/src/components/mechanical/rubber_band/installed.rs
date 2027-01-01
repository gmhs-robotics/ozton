use std::f64::consts::{PI, TAU};

use ozton_rigid_body::CONTACT_TOLERANCE_M;
use rapier3d_f64::prelude::*;

use super::{
    LoopGeometry, RubberBand,
    loop_geometry::{SPAN_POINTS, SPAN_SEGMENTS},
};
use crate::engineering::bulk;

mod resolution {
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
        pub fn set_resolution(&mut self, sim: &mut PhysicsWorld, segments: usize) {
            let current = sim.soft_bodies.get(self.handle).expect("installed band");
            if current.num_particles() == 2 * (segments + 1) {
                return;
            }
            let current = sim.remove_soft_body(self.handle).expect("installed band");
            let positions = resample(&current.particle_positions().collect::<Vec<_>>(), segments);
            let velocities = resample(&current.particle_velocities().collect::<Vec<_>>(), segments);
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
}
mod routing;

pub struct InstalledBand {
    handle: SoftBodyHandle,
    mount_colliders: Vec<ColliderHandle>,
    band: RubberBand,
    rest_span_m: f64,
    particle_mass_kg: f64,
    mesh: resolution::BandMesh,
}

struct Spans {
    points: Vec<Vector>,
    rest_points: Vec<Vector>,
    rest_span_m: f64,
    mount_colliders: Vec<ColliderHandle>,
    mounts: [(RigidBodyHandle, [usize; 2]); 2],
}
impl InstalledBand {
    pub fn handle(&self) -> SoftBodyHandle {
        self.handle
    }

    pub fn is_mounted_to(&self, collider: ColliderHandle) -> bool {
        self.mount_colliders.contains(&collider)
    }

    pub fn new(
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
        let mount_colliders = mounts_at(sim, &mounts, &points, geometry.radius_m);
        routing::fit(
            &mut points,
            geometry.radius_m,
            &collider,
            sim,
            &mount_colliders,
        );
        Self::install(
            band,
            sim,
            collider,
            Spans {
                points,
                rest_points,
                rest_span_m,
                mount_colliders,
                mounts,
            },
            true,
        )
    }

    /// The end turns ride rigidly on the sprocket faces. The two loaded runs
    /// bend independently, with all four ends fixed in the measured grooves.
    pub fn roller(
        band: &RubberBand,
        body: RigidBodyHandle,
        strips: &[crate::ColliderSpec],
        stretch: f64,
        collider: ColliderBuilder,
        sim: &mut PhysicsWorld,
    ) -> Self {
        let rotor = &sim.bodies[body];
        let mut points = Vec::with_capacity(2 * SPAN_POINTS);
        for i in [0, 4] {
            let strip = &strips[i];
            let crate::ColliderShape::Box {
                half_extents_m: [half, _, skin],
            } = strip.shape
            else {
                unreachable!()
            };
            let center = Vector::from(strip.local_pos_m);
            let axis = Rotation::from_array(strip.local_quat_xyzw) * Vector::X;
            for j in 0..SPAN_POINTS {
                let t = 2. * j as f64 / SPAN_SEGMENTS as f64 - 1.;
                points.push(
                    rotor
                        .position()
                        .transform_point(center + axis * ((half - skin) * t)),
                );
            }
        }
        let rest_span_m = points[0].distance(points[SPAN_SEGMENTS]) / stretch;
        let rest_points = points.iter().map(|p| (*p - points[0]) / stretch).collect();
        let mounts = [
            (body, [0, 2 * SPAN_POINTS - 1]),
            (body, [SPAN_SEGMENTS, SPAN_POINTS]),
        ];
        let mount_colliders = mounts_at(sim, &mounts, &points, band.loop_geometry().radius_m);
        // The catalog curve uses spacing for a full loop. Allocate natural
        // length proportionally to the installed spans and fixed turns.
        let mut model = band.clone();
        let ratio = rest_span_m / band.loop_geometry().slack_spacing_m;
        for sample in &mut model.tension_curve {
            sample.spacing_m *= ratio;
        }
        Self::install(
            &model,
            sim,
            collider,
            Spans {
                points,
                rest_points,
                rest_span_m,
                mount_colliders,
                mounts,
            },
            false,
        )
    }

    fn install(
        band: &RubberBand,
        sim: &mut PhysicsWorld,
        collider: ColliderBuilder,
        spans: Spans,
        closed: bool,
    ) -> Self {
        let Spans {
            points,
            rest_points,
            rest_span_m,
            mount_colliders,
            mounts,
        } = spans;
        let mesh = resolution::BandMesh {
            rest_points,
            collider,
            closed,
            bodies: mounts.map(|(body, _)| body),
            radius_m: band.loop_geometry().radius_m,
            mass_kg: bulk::BANDS.density_kg_m3()
                * PI
                * band.loop_geometry().radius_m.powi(2)
                * 2.
                * rest_span_m,
        };
        let (handle, particle_mass_kg) = mesh.insert(sim, points);
        let installed = Self {
            handle,
            mount_colliders,
            band: band.clone(),
            rest_span_m,
            particle_mass_kg,
            mesh,
        };
        installed.update_elasticity(&mut sim.soft_bodies);
        installed
    }

    pub fn update_elasticity(&self, soft_bodies: &mut SoftBodySet) {
        let soft = soft_bodies.get_mut(self.handle).expect("installed band");
        let span_points = soft.num_particles() / 2;
        let spacing = (span_length(soft.particle_positions().take(span_points))
            + span_length(soft.particle_positions().skip(span_points)))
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
        let edge_stiffness = stiffness * (span_points - 1) as f64 / 2.0;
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

fn mounts_at(
    sim: &PhysicsWorld,
    mounts: &[(RigidBodyHandle, [usize; 2])],
    points: &[Vector],
    radius: f64,
) -> Vec<ColliderHandle> {
    mounts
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
                    projection.point.distance_squared(end) <= radius.powi(2)
                })
            })
        })
        .collect()
}
