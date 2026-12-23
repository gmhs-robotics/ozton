use std::collections::HashMap;

use rapier3d_f64::prelude::{PhysicsWorld as Scene, *};

use super::{PointKey, constraints::System};

impl System {
    pub fn contacts(&mut self, sim: &Scene, contacts: &mut HashMap<PointKey, usize>) {
        let params = &sim.integration_parameters;
        let dt = params.dt;
        for pair in sim
            .narrow_phase
            .contact_pairs()
            .filter(|p| p.has_any_active_contact())
        {
            for (m, manifold) in pair.solver_manifolds().iter().enumerate() {
                let data = &manifold.data;
                if !data
                    .solver_flags
                    .contains(SolverFlags::COMPUTE_RIGID_IMPULSES)
                {
                    continue;
                }
                let handles = [data.rigid_body1, data.rigid_body2];
                let bodies = handles.map(|h| h.and_then(|h| sim.bodies.get(h)));
                let first = self.rows.len();
                let n = data.normal;
                let softness = if bodies.iter().all(|b| b.is_some_and(RigidBody::is_dynamic)) {
                    params.contact_softness
                } else {
                    params.static_contact_softness
                };
                for point in &data.solver_contacts {
                    let (a, b) = data.solver_contact_world_points(point, &sim.bodies);
                    let center = (a + b) * 0.5;
                    let arms = bodies
                        .map(|body| body.map_or(Vector::ZERO, |rb| center - rb.center_of_mass()));
                    let [va, vb] = bodies
                        .map(|body| body.map_or(Vector::ZERO, |rb| rb.velocity_at_point(center)));
                    let new_contact =
                        point.contact_id[0] & rapier3d_f64::geometry::NEW_CONTACT_BIT != 0;
                    let bounce = if new_contact || data.restitution >= 1. {
                        (va - vb).dot(n) * data.restitution
                    } else {
                        0.
                    };
                    let distance = (b - a).dot(n);
                    let separation = if distance > 0. {
                        -distance / dt
                    } else {
                        let recovery = -(distance + params.allowed_linear_error()).min(0.)
                            * softness.erp_inv_dt(dt);
                        recovery.min(params.max_corrective_velocity()).max(bounce)
                    };
                    let point_id = point.contact_indices()[0] as usize;
                    contacts.insert(
                        (pair.collider1, pair.collider2, m, point_id),
                        self.rows.len(),
                    );
                    self.row(
                        bodies,
                        n,
                        arms.map(|r| r.cross(n)),
                        separation,
                        [0., f32::MAX as f64],
                        data.friction,
                    );
                    if data.friction > 0. {
                        let tangent = n.any_orthonormal_vector();
                        for axis in [tangent, n.cross(tangent)] {
                            self.row(
                                bodies,
                                axis,
                                arms.map(|r| r.cross(axis)),
                                point.tangent_velocity.dot(axis),
                                [f32::MIN as f64, f32::MAX as f64],
                                0.,
                            );
                        }
                    }
                }
                self.block(handles, first);
            }
        }
    }
}
