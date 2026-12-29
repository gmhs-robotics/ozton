//! Rapier resolves normal support and ordinary rigid wheel friction.
//! Finite-inertia rollers and the explicit no-slip mode need directional impulses.
//! All wheels report slip and apply rolling resistance on loaded patches.

use rapier3d_f64::prelude::*;

mod patches;

use patches::{Patch, patches};

use super::PhysicsWorld;
use crate::WheelSurfaceKind;

#[derive(Debug)]
pub(super) struct AnisotropicCollider {
    pub collider: ColliderHandle,
    pub body: RigidBodyHandle,
    pub parent_body: Option<RigidBodyHandle>,
    pub rollers: Option<crate::components::wheel::omni::RollerBank>,
    pub wheel: crate::components::wheel::Wheel,
    pub kind: WheelSurfaceKind,
    pub spin_axis_local: Vector,
    pub last_slip_mps: f64,
}

impl AnisotropicCollider {
    pub(super) fn rigid_friction(&self, wheel_slip: bool) -> bool {
        wheel_slip && self.rollers.is_none()
    }
}
impl PhysicsWorld {
    /// Solve anisotropic wheel & omniwheel roller contacts directly on Rapier's active manifolds.
    pub(super) fn step_contact_surfaces(&mut self, dt: f64) {
        let params = self.robot.physics;
        let fidelity = params.fidelity;
        if self.robot_physics.wheel_colliders.is_empty() && self.robot_physics.flex.is_empty() {
            return;
        }

        let mut supported = self.robot_physics.flex.solve(&mut self.engine.sim, dt);
        let ch_pose = *self.engine.sim.bodies[self.robot_physics.chassis].position();
        let mut slip_l = 0.0_f64;
        let mut slip_r = 0.0_f64;

        for entry in &mut self.robot_physics.wheel_colliders {
            if let Some(bank) = &mut entry.rollers {
                bank.coast(entry.wheel.drag(&params), dt);
            }
            let Some(wheel_col) = self.engine.sim.colliders.get(entry.collider) else {
                continue;
            };
            let wheel_col_pose = *wheel_col.position();
            let wheel_rb = &self.engine.sim.bodies[entry.body];
            let wheel_pose = *wheel_rb.position();
            let wheel_com = wheel_rb.center_of_mass();

            let wheel_rot = wheel_pose.rotation;
            let a_world = (wheel_rot * entry.spin_axis_local).normalize_or(Vector::X);

            let wheel_ii = wheel_rb.mass_properties().effective_world_inv_inertia;
            let inv_i_body_ax = (wheel_ii * a_world).dot(a_world);
            let mut max_wheel_slip = 0.0_f64;
            for Patch {
                other_body_h,
                n,
                p_world,
                traction_load,
                floor_load,
                friction,
            } in patches(
                entry.collider,
                &self.engine.sim.colliders,
                &self.engine.sim.narrow_phase,
                self.field_impl.as_ref(),
            ) {
                supported |= floor_load > 0.;
                let bodies = &self.engine.sim.bodies;
                let wheel = &bodies[entry.body];
                let other = other_body_h.map(|h| &bodies[h]);
                let v_rel = wheel.velocity_at_point(p_world)
                    - other.map_or(Vector::ZERO, |b| b.velocity_at_point(p_world));
                let a_proj = a_world - n * a_world.dot(n);
                let a_proj_len = a_proj.length();

                let r_w = p_world - wheel_com;
                // Rapier has already solved the hinges. Until the next solve the
                // impulse acts on the two free bodies, including off-axis rotation.
                let eff_k = |u: Vector| {
                    let inverse_mass =
                        |b: &RigidBody| ozton_rigid_body::point_inverse_mass(b, p_world, u);
                    (inverse_mass(wheel) + other.map_or(0., inverse_mass)).max(1e-6)
                };
                let other_is_dynamic = other.is_some_and(RigidBody::is_dynamic);

                let solved = entry.rigid_friction(fidelity.wheel_slip);
                let (j_tan, slip_along) =
                    if solved && (entry.kind != WheelSurfaceKind::Omni || a_proj_len < 1e-4) {
                        (Vector::ZERO, v_rel.dot(a_proj.cross(n).normalize_or_zero()))
                    } else if a_proj_len < 1e-4 {
                        let v_t = v_rel - n * v_rel.dot(n);
                        let speed = v_t.length();
                        if speed > 1e-6 {
                            let u = v_t / speed;
                            // An axle-end contact cannot roll about the tread.
                            let mu = entry.wheel.traction(speed, friction);
                            let j_mag = (speed / eff_k(u)).min(mu * traction_load);
                            (-u * j_mag, 0.0)
                        } else {
                            (Vector::ZERO, 0.0)
                        }
                    } else {
                        let a_tan = a_proj / a_proj_len;
                        // Tangent basis: `t_roll` along wheel rolling direction, `t_lat` along omni rollers.
                        let t_roll = a_tan.cross(n).normalize_or(Vector::Y);
                        let t_lat = -a_tan;

                        let v_roll = v_rel.dot(t_roll);
                        let v_lat = v_rel.dot(t_lat);

                        let patch = crate::components::wheel::Contact {
                            kind: entry.kind,
                            friction,
                            normal_impulse: traction_load,
                            // For free rollers Rapier handles traction. Only
                            // the small rolling resistance remains on the axle.
                            long_slip: if solved { 0. } else { v_roll },
                            lateral_slip: v_lat,
                            inv_mass_long: eff_k(t_roll),
                            inv_mass_lateral: eff_k(t_lat),
                        };
                        let roller = entry.rollers.as_mut().map(|bank| {
                            // The wheel cylinder's axis is local Y in Rapier.
                            let radial = wheel_col_pose.rotation.inverse() * -n;
                            bank.contact(libm::atan2(radial.z, radial.x))
                        });
                        let [j_long, j_lat] = entry.wheel.impulses(patch, &params, dt, roller);
                        (t_roll * j_long + t_lat * j_lat, v_roll)
                    };

                max_wheel_slip = max_wheel_slip.max(slip_along.abs());

                if j_tan.length_squared() > 1e-18 {
                    let wb_mut = &mut self.engine.sim.bodies[entry.body];
                    wb_mut.apply_impulse_at_point(j_tan, p_world, true);

                    if !solved
                        && fidelity.drag_and_stiction
                        && !other_is_dynamic
                        && params.contact_scrub_radius_m > 0.0
                    {
                        let target = entry.parent_body.unwrap_or(entry.body);
                        let body = &mut self.engine.sim.bodies[target];
                        let w_n = body.angvel().dot(n);
                        let inv_i = n.dot(body.mass_properties().effective_world_inv_inertia * n);
                        if inv_i > 0. {
                            let cap = params.contact_scrub_radius_m * traction_load;
                            let impulse =
                                (cap * libm::tanh(w_n / 0.35)).abs().min(w_n.abs() / inv_i);
                            body.apply_torque_impulse(-w_n.signum() * impulse * n, true);
                        }
                    }

                    if other_is_dynamic && let Some(oh) = other_body_h {
                        self.engine.sim.bodies[oh].apply_impulse_at_point(-j_tan, p_world, true);
                    }
                }
                if floor_load > 0. && a_proj_len >= 1e-4 {
                    let wb = &mut self.engine.sim.bodies[entry.body];
                    let radius = r_w.cross(n.cross(a_proj / a_proj_len)).dot(a_world).abs();
                    let j = entry.wheel.rolling_impulse(
                        &params,
                        floor_load,
                        radius,
                        wb.angvel().dot(a_world),
                        inv_i_body_ax,
                    );
                    if j != 0. {
                        wb.apply_torque_impulse(a_world * j, true);
                    }
                }
            }
            entry.last_slip_mps = max_wheel_slip;
            if ch_pose.inverse_transform_point(wheel_com).x < 0.0 {
                slip_l = slip_l.max(max_wheel_slip);
            } else {
                slip_r = slip_r.max(max_wheel_slip);
            }
        }

        let ch = &mut self.engine.sim.bodies[self.robot_physics.chassis];
        if fidelity.drag_and_stiction && params.viscous_lin_drag > 0.0 {
            let planar = ch.linvel().with_z(0.);
            ch.apply_impulse(-planar * params.viscous_lin_drag * dt, true);
        }
        if supported && fidelity.drag_and_stiction && params.viscous_yaw_drag > 0.0 {
            let torque = -params.viscous_yaw_drag * ch.angvel().z;
            ch.apply_torque_impulse(Vector::Z * (torque * dt), true);
        }

        self.robot_physics.slip_left_mps = slip_l;
        self.robot_physics.slip_right_mps = slip_r;
    }
}
