//! Reduced-coordinate rigid link contacts. A link is constrained to its drive
//! path. Its contact velocity includes carrier motion and tangential feed.
use rapier3d_f64::{parry::query, prelude::*};

use super::{PhysicsWorld, contact_materials::material};
use crate::{
    components::mechanical::chain::{BEARING_RADIUS, OUTER_HALF_WIDTH},
    materials::{DEFAULT_PEAK_SLIP_MPS, friction_between},
};

struct Hit {
    carrier: RigidBodyHandle,
    rotor: RigidBodyHandle,
    other: Option<RigidBodyHandle>,
    point: Vector,
    axis: Vector,
    feed: Vector,
    normal: Vector,
    separation: f64,
    friction: crate::materials::FrictionPair,
}

impl Hit {
    fn relative(&self, bodies: &RigidBodySet) -> Vector {
        let parent = &bodies[self.carrier];
        let spin = (bodies[self.rotor].angvel() - parent.angvel()).dot(self.axis);
        parent.velocity_at_point(self.point) + self.feed * spin
            - self
                .other
                .map_or(Vector::ZERO, |h| bodies[h].velocity_at_point(self.point))
    }

    // Project the contact Jacobian onto the carrier and shaft. The shaft
    // torque is internal, so its opposite acts on the carrier too.
    fn solve_axis(&self, bodies: &mut RigidBodySet, dir: Vector, delta: f64, limit: f64) -> f64 {
        let parent = &bodies[self.carrier];
        let torque = self.axis * self.feed.dot(dir);
        let inverse = |body: &RigidBody, extra: Vector| {
            let moment = (self.point - body.center_of_mass()).cross(dir) + extra;
            ozton_rigid_body::inverse_mass(body, dir, moment)
        };
        let inv = inverse(parent, -torque)
            + torque.dot(
                bodies[self.rotor]
                    .mass_properties()
                    .effective_world_inv_inertia
                    * torque,
            )
            + self.other.map_or(0., |h| inverse(&bodies[h], Vector::ZERO));
        if inv <= 0. || delta <= 0. {
            return 0.;
        }
        let j = (delta / inv).min(limit);
        bodies[self.carrier].apply_impulse_at_point(dir * j, self.point, true);
        bodies[self.carrier].apply_torque_impulse(-torque * j, true);
        bodies[self.rotor].apply_torque_impulse(torque * j, true);
        if let Some(h) = self.other {
            bodies[h].apply_impulse_at_point(-dir * j, self.point, true);
        }
        j
    }

    fn solve(&self, bodies: &mut RigidBodySet) {
        let closing = self.separation - self.relative(bodies).dot(self.normal);
        let normal = self.solve_axis(bodies, self.normal, closing, f64::INFINITY);
        if normal > 0. {
            let v = self.relative(bodies);
            let slip = self.normal * v.dot(self.normal) - v;
            if let Some(t) = slip.try_normalize() {
                let mu = self.friction.at_slip(slip.length(), DEFAULT_PEAK_SLIP_MPS);
                self.solve_axis(bodies, t, slip.length(), mu * normal);
            }
        }
    }
}

impl PhysicsWorld {
    pub(super) fn solve_chain_contacts(&mut self, dt: f64) {
        if self
            .robot
            .cad
            .as_ref()
            .is_none_or(|cad| cad.chain_runs.is_empty())
        {
            return;
        }
        let sim = &mut self.engine.sim;
        let mut hits = Vec::new();
        for run in self.robot.cad.iter().flat_map(|cad| &cad.chain_runs) {
            if !run.collisions {
                continue;
            }
            let [a, b] = run.joints;
            let Some(hinge) = &self.robot_physics.hinges[a] else {
                continue;
            };
            let carrier = hinge.parent;
            let pose = sim.bodies[carrier].position();
            let local = run.local;
            let to_world =
                |v: glam::Vec3| pose.rotation * Vector::from(v.to_array().map(f64::from));
            let gravity = local.inverse().transform_vector3(glam::Vec3::from_array(
                (pose.rotation.inverse() * -Vector::Z)
                    .to_array()
                    .map(|x| x as f32),
            ));
            let angle = |i: usize, sign: f64| {
                let h = self.robot_physics.hinges[i].as_ref()?;
                let rel =
                    pose.rotation.inverse() * *sim.bodies[h.child].rotation() * h.inverse_reference;
                Some((super::world::hinge_angle(rel, h.axis) * sign) as f32)
            };
            let (Some(first), Some(second)) = (angle(a, run.signs[0]), angle(b, run.signs[1]))
            else {
                continue;
            };
            let lead = first - second;
            let filter = QueryFilter::default().exclude_sensors();
            let pitch = run.drive.pitch();
            // One oriented envelope per pin-to-pin section, at the bearing
            // diameter and outside plate width of the 276-2172 link.
            let link = Cuboid::new(Vector::new(
                f64::from(pitch) * 0.5,
                f64::from(BEARING_RADIUS),
                f64::from(OUTER_HALF_WIDTH),
            ));
            for transform in run.drive.loaded_transforms(first, lead, gravity) {
                let frame = local * transform;
                let along = to_world(frame.x_axis.truncate()).normalize();
                let rot = Rotation::from_mat3(&Matrix::from_cols(
                    along,
                    to_world(frame.y_axis.truncate()),
                    to_world(frame.z_axis.truncate()),
                ))
                .normalize();
                let center = pose.translation
                    + to_world(frame.transform_point3(glam::Vec3::X * (pitch * 0.5)));
                let at = Pose::from_parts(center, rot);
                for (_, other) in sim.intersect_aabb_conservative(link.compute_aabb(&at), filter) {
                    if other.parent() == Some(carrier)
                        || other.parent() == Some(hinge.child)
                        || self.robot_physics.hinges[b]
                            .as_ref()
                            .is_some_and(|h| other.parent() == Some(h.child))
                        || !other.is_enabled()
                    {
                        continue;
                    }
                    let Ok(Some(contact)) =
                        query::contact(&at, &link, other.position(), other.shape(), 0.)
                    else {
                        continue;
                    };
                    let depth = (-contact.dist - super::CONTACT_TOLERANCE_M).max(0.);
                    hits.push(Hit {
                        carrier,
                        rotor: hinge.child,
                        other: other.parent(),
                        point: contact.point1,
                        axis: pose.rotation * hinge.axis,
                        feed: along * (f64::from(run.drive.travel_per_rad()) * run.signs[0]),
                        normal: contact.normal2,
                        separation: (depth / dt)
                            .min(sim.integration_parameters.max_corrective_velocity()),
                        friction: friction_between(run.material, material(other)),
                    });
                }
            }
        }
        for hit in hits {
            hit.solve(&mut sim.bodies);
        }
    }
}
