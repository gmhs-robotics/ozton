//! Reduced-coordinate normal contacts for taut spans. The massless line has
//! no independent transverse velocity. Interpolate it from the two supports
//! and distribute the opposite impulse with the same weights (virtual work).
use rapier3d_f64::parry::query;

use super::*;

struct Contact {
    endpoints: [(RigidBodyHandle, Vector); 2],
    other: Option<RigidBodyHandle>,
    point: Vector,
    normal: Vector,
    depth: f64,
    t: f64,
}

impl Contact {
    fn solve(&self, bodies: &mut RigidBodySet, correction: f64, limit: f64) -> f64 {
        let [(a, x), (b, y)] = self.endpoints;
        // Combine loads on a shared support before forming J M^-1 Jᵀ.
        let mut terms = [
            (a, x, self.t - 1.),
            (b, y, -self.t),
            (self.other.unwrap_or(a), self.point, 1.),
        ];
        let mut speed = 0.;
        let mut inverse_mass = 0.;
        let mut loads = [(Vector::ZERO, Vector::ZERO); 3];
        if self.other.is_none() {
            terms[2].2 = 0.;
        }
        for (i, &(h, p, w)) in terms.iter().enumerate() {
            if w == 0. {
                continue;
            }
            let index = terms.iter().position(|(id, _, _)| *id == h).unwrap_or(i);
            let impulse = self.normal * w;
            loads[index].0 += impulse;
            loads[index].1 += (p - bodies[h].center_of_mass()).cross(impulse);
        }
        for ((handle, _, _), (force, torque)) in terms.into_iter().zip(loads) {
            let body = &bodies[handle];
            speed += force.dot(body.linvel()) + torque.dot(body.angvel());
            inverse_mass += ozton_rigid_body::inverse_mass(body, force, torque);
        }
        if inverse_mass <= 0. {
            return 0.;
        }
        let impulse = ((correction - speed) / inverse_mass).clamp(0., limit);
        if impulse > 0. {
            for ((handle, _, _), (force, torque)) in terms.into_iter().zip(loads) {
                let body = &mut bodies[handle];
                body.apply_impulse(force * impulse, true);
                body.apply_torque_impulse(torque * impulse, true);
            }
        }
        impulse
    }
}
impl InstalledCable {
    pub fn solve_contacts(&mut self, sim: &mut PhysicsWorld, dt: f64) {
        if self.state.broken || self.state.tension_n <= 0. {
            return;
        }
        // Collision queries use post-integration bodies and spans together.
        for (pose, pull) in self.poses.iter_mut().zip(&self.pulls) {
            *pose = *sim.bodies[pull.handle].position();
        }
        // Collect the complete route before applying any contact impulse.
        let mut contacts = Vec::new();
        let mut span_index = 0;
        let path = self.route.visit(
            |i| self.poses[i],
            |a, x, b, y| {
                let endpoints = [(self.pulls[a].handle, x), (self.pulls[b].handle, y)];
                let axis = y - x;
                let len2 = axis.length_squared();
                if len2 <= f64::EPSILON {
                    return;
                }
                let span = Capsule::new(x, y, self.radius);
                span_index += 1;
                for (_, other) in sim.intersect_aabb_conservative(
                    span.compute_local_aabb(),
                    QueryFilter::default().exclude_sensors(),
                ) {
                    if !other.is_enabled()
                        || endpoints.iter().any(|&(h, p)| {
                            other.parent() == Some(h)
                                && other.shape().distance_to_point(other.position(), p, true)
                                    <= self.radius + ozton_rigid_body::CONTACT_TOLERANCE_M
                        })
                    {
                        continue;
                    }
                    let Ok(Some(hit)) =
                        query::contact(&Pose::IDENTITY, &span, other.position(), other.shape(), 0.)
                    else {
                        continue;
                    };
                    let t = ((hit.point1 - x).dot(axis) / len2).clamp(0., 1.);
                    let depth = (-hit.dist - ozton_rigid_body::CONTACT_TOLERANCE_M).max(0.);
                    contacts.push((
                        span_index,
                        Contact {
                            endpoints,
                            other: other.parent(),
                            point: hit.point2,
                            normal: hit.normal1,
                            depth,
                            t,
                        },
                    ));
                }
            },
            |_| {},
        );
        if path.is_none() {
            self.state.unresolved = true;
            self.state.tension_n = 0.;
            return;
        }
        for span in contacts.chunk_by(|a, b| a.0 == b.0) {
            // Two strands meeting at a contact can transmit at most 2T.
            let mut limit = 2. * self.state.tension_n * dt;
            for (_, contact) in span {
                let correction =
                    (contact.depth / dt).min(sim.integration_parameters.max_corrective_velocity());
                limit -= contact.solve(&mut sim.bodies, correction, limit);
                if limit <= 0. {
                    break;
                }
            }
        }
    }
}

#[test]
fn taut_line_distributes_the_reaction_and_respects_tension_limit() {
    let mut sim = PhysicsWorld::default();
    let [a, b, target] = [0., 1., 0.25].map(|x| {
        let (h, _) = sim.insert(
            RigidBodyBuilder::dynamic().translation(Vector::X * x),
            ColliderBuilder::ball(0.01).mass(1.),
        );
        sim.bodies[h].recompute_mass_properties_from_colliders(&sim.colliders);
        h
    });
    let hit = Contact {
        endpoints: [(a, Vector::ZERO), (b, Vector::X)],
        other: Some(target),
        point: Vector::X * 0.25,
        normal: Vector::Z,
        depth: 0.001,
        t: 0.25,
    };
    let impulse = hit.solve(&mut sim.bodies, 1., 0.2);
    assert_eq!(impulse, 0.2);
    for (h, speed) in [(a, -0.15), (b, -0.05), (target, 0.2)] {
        assert!((sim.bodies[h].linvel().z - speed).abs() < 1e-10);
    }
    assert_eq!(hit.solve(&mut sim.bodies, 0., 0.2), 0.);
}
