//! Anisotropic wheel & omniwheel roller contact friction solver.
//!
//! Normal support impulses (`J_n`) come from the selected constraint solver; this module
//! computes directional tangential friction directly on active contact manifolds:
//! - Longitudinal (`t_roll`): Stribeck rubber traction driving the robot forward/reverse and turning.
//! - Lateral (`t_lat`): low-friction free-spinning omniwheel roller rolling resistance + viscous
//!   roller bearing drag for `WheelSurfaceKind::Omni` (so lateral pushing glides smoothly), vs.
//!   high rubber lateral grip for `WheelSurfaceKind::Traction`.

use rapier3d_f64::prelude::*;

use super::{
    PhysicsWorld,
    contact_materials::{is_wheel, material, tag},
};
use crate::{WheelSurfaceKind, friction_between};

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

impl PhysicsWorld {
    /// Solve anisotropic wheel & omniwheel roller contacts directly on Rapier's active manifolds.
    pub(super) fn step_contact_surfaces(&mut self, dt: f64) {
        let params = self.robot.physics;
        let fidelity = params.fidelity;
        if self.robot_physics.wheel_colliders.is_empty() && self.robot_physics.flex.is_empty() {
            return;
        }

        let mut slip_accum = Vec::with_capacity(self.robot_physics.wheel_colliders.len());

        for entry in &mut self.robot_physics.wheel_colliders {
            if let Some(bank) = &mut entry.rollers {
                bank.coast(entry.wheel.drag(&params), dt);
            }
            let Some(wheel_col) = self.engine.sim.colliders.get(entry.collider) else {
                continue;
            };
            let wheel_col_pose = *wheel_col.position();
            let wheel_material = material(wheel_col);
            let wheel_rb = &self.engine.sim.bodies[entry.body];
            let wheel_pose = *wheel_rb.position();
            let wheel_com = wheel_rb.center_of_mass();
            let wheel_mass = wheel_rb.mass().max(0.02);
            let wheel_rot = wheel_pose.rotation;
            let a_world = (wheel_rot * entry.spin_axis_local).normalize_or(Vector::X);

            let wheel_ii = wheel_rb.mass_properties().effective_world_inv_inertia;
            let inv_i_body_ax = (wheel_ii * a_world).dot(a_world);
            let i_body_ax = if inv_i_body_ax > 1e-12 {
                1.0 / inv_i_body_ax
            } else {
                0.001
            };
            // Rotor inertia was already added to the Rapier body during assembly.
            let i_spin = i_body_ax.max(1e-9);

            let (sys_inv_mass, parent_com, parent_ii) = if let Some(ph) = entry.parent_body {
                let pb = &self.engine.sim.bodies[ph];
                let total_m = (pb.mass() + wheel_mass).max(0.05);
                (
                    1.0 / total_m,
                    pb.center_of_mass(),
                    pb.mass_properties().effective_world_inv_inertia,
                )
            } else {
                (1.0 / wheel_mass, wheel_com, wheel_ii)
            };

            let mut contacts = Vec::new();
            for pair in self
                .engine
                .sim
                .narrow_phase
                .contact_pairs_with(entry.collider)
            {
                if !pair.has_any_active_contact() {
                    continue;
                }
                let is_c1 = pair.collider1 == entry.collider;
                let other_col_h = if is_c1 {
                    pair.collider2
                } else {
                    pair.collider1
                };
                let other = &self.engine.sim.colliders[other_col_h];
                if is_wheel(other) {
                    continue;
                }
                let other_body_h = other.parent();
                let is_floor = tag(other) == super::world::FLOOR;
                let other_material = material(other);
                let friction = friction_between(wheel_material, other_material);

                for (m, manifold) in pair.manifolds().iter().enumerate() {
                    let mut j_n_sum = 0.0;
                    let mut p_weighted = Vector::ZERO;
                    for (p, pt) in manifold.points.iter().enumerate() {
                        let imp = self.solver.normal_impulse(pair, m, p).max(0.0);
                        if imp > 1e-12 {
                            let lp = if is_c1 { pt.local_p1 } else { pt.local_p2 };
                            let pw = wheel_col_pose.transform_point(lp);
                            j_n_sum += imp;
                            p_weighted += pw * imp;
                        }
                    }
                    if j_n_sum <= 1e-10 {
                        continue;
                    }
                    let p_world = p_weighted / j_n_sum;
                    let n = if is_c1 {
                        -manifold.data.normal
                    } else {
                        manifold.data.normal
                    }
                    .normalize_or(Vector::Z);
                    let grip = if is_floor {
                        self.field_impl
                            .components()
                            .map_or(1., |c| c.grip(p_world.x, p_world.y))
                    } else {
                        1.
                    };
                    let traction_load = j_n_sum * grip.max(0.);
                    let floor_load = if is_floor { j_n_sum } else { 0. };
                    contacts.push((
                        other_body_h,
                        n,
                        p_world,
                        traction_load,
                        floor_load,
                        friction,
                    ));
                }
            }

            let mut max_wheel_slip = 0.0_f64;

            for (other_body_h, n, p_world, traction_load, floor_load, friction) in contacts {
                let v_a = self.engine.sim.bodies[entry.body].velocity_at_point(p_world);
                let (v_b, other_inv_mass, other_com, other_ii, other_is_dynamic) =
                    if let Some(oh) = other_body_h {
                        let ob = &self.engine.sim.bodies[oh];
                        if ob.is_dynamic() {
                            (
                                ob.velocity_at_point(p_world),
                                1.0 / ob.mass().max(0.01),
                                ob.center_of_mass(),
                                ob.mass_properties().effective_world_inv_inertia,
                                true,
                            )
                        } else {
                            (
                                Vector::ZERO,
                                0.0,
                                Vector::ZERO,
                                AngularInertia::zero(),
                                false,
                            )
                        }
                    } else {
                        (
                            Vector::ZERO,
                            0.0,
                            Vector::ZERO,
                            AngularInertia::zero(),
                            false,
                        )
                    };

                let v_rel = v_a - v_b;
                let a_proj = a_world - n * a_world.dot(n);
                let a_proj_len = a_proj.length();

                let r_w = p_world - wheel_com;
                let r_p = p_world - parent_com;
                let r_b = p_world - other_com;

                let eff_k = |u: Vector| -> f64 {
                    let spin_arm = r_w.cross(u).dot(a_world);
                    let k_spin = (spin_arm * spin_arm) / i_spin;
                    let rpu = r_p.cross(u);
                    let k_parent_rot = (parent_ii * rpu).cross(r_p).dot(u).max(0.0);
                    let k_other = if other_is_dynamic {
                        let rbu = r_b.cross(u);
                        other_inv_mass + (other_ii * rbu).cross(r_b).dot(u).max(0.0)
                    } else {
                        0.0
                    };
                    (sys_inv_mass + k_spin + k_parent_rot + k_other).max(1e-6)
                };

                let (j_tan, slip_along) = if a_proj_len < 1e-4 {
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
                        long_slip: v_roll,
                        lateral_slip: v_lat,
                        inv_mass_long: eff_k(t_roll),
                        inv_mass_lateral: eff_k(t_lat),
                    };
                    let roller = entry.rollers.as_mut().map(|bank| {
                        // The wheel cylinder's axis is local Y in Rapier.
                        let radial = wheel_col_pose.rotation.inverse() * -n;
                        bank.contact(radial.z.atan2(radial.x))
                    });
                    let [j_long, j_lat] = entry.wheel.impulses(patch, &params, dt, roller);
                    (t_roll * j_long + t_lat * j_lat, v_roll)
                };

                max_wheel_slip = max_wheel_slip.max(slip_along.abs());

                if j_tan.length_squared() > 1e-18 {
                    let wb_mut = &mut self.engine.sim.bodies[entry.body];
                    wb_mut.apply_impulse_at_point(j_tan, p_world, true);

                    if fidelity.drag_and_stiction
                        && !other_is_dynamic
                        && params.contact_scrub_radius_m > 0.0
                    {
                        let w_n = wb_mut.angvel().dot(n);
                        if w_n.abs() > 1e-4 {
                            let scrub_cap = params.contact_scrub_radius_m * traction_load;
                            let scrub_imp = -(scrub_cap * (w_n / 0.35).tanh()) * n;
                            if let Some(ph) = entry.parent_body {
                                self.engine.sim.bodies[ph].apply_torque_impulse(scrub_imp, true);
                            } else {
                                wb_mut.apply_torque_impulse(scrub_imp, true);
                            }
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
            slip_accum.push((wheel_com, max_wheel_slip));
        }

        let ch = &mut self.engine.sim.bodies[self.robot_physics.chassis];
        let v_ch = ch.linvel();
        let w_ch = ch.angvel();
        if fidelity.drag_and_stiction && params.viscous_lin_drag > 0.0 {
            let f_visc = Vector::new(
                -params.viscous_lin_drag * v_ch.x,
                -params.viscous_lin_drag * v_ch.y,
                0.0,
            );
            ch.apply_impulse(f_visc * dt, true);
        }
        if fidelity.drag_and_stiction && params.viscous_yaw_drag > 0.0 {
            ch.apply_torque_impulse(
                Vector::new(0.0, 0.0, -params.viscous_yaw_drag * w_ch.z) * dt,
                true,
            );
        }

        let ch_pose = *self.engine.sim.bodies[self.robot_physics.chassis].position();
        let mut slip_l = 0.0_f64;
        let mut slip_r = 0.0_f64;
        for (wc, s) in slip_accum {
            let local_x = ch_pose.inverse_transform_point(wc).x;
            if local_x < 0.0 {
                slip_l = slip_l.max(s);
            } else {
                slip_r = slip_r.max(s);
            }
        }
        self.robot_physics.slip_left_mps = slip_l;
        self.robot_physics.slip_right_mps = slip_r;
    }
}
