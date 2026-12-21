//! General-purpose component-level anisotropic contact surface solver.
//!
//! Operates directly on Rapier 3D contact manifolds for any collider carrying a
//! `ColliderSurface::AnisotropicWheel` model (omni wheels, traction wheels, mecanum wheels,
//! passive tracking wheels, or spinning rubber rollers).
//!
//! Normal support forces (`J_n`) come strictly from Rapier's 3D contact solver; this module
//! computes component-level anisotropic tangential friction, rolling resistance, and
//! contact-patch scrub and applies equal-and-opposite impulses at the 3D contact point.

use rapier3d_f64::prelude::*;

use super::PhysicsWorld;
use crate::spec::WheelSurfaceKind;

#[derive(Clone, Copy, Debug)]
pub(super) struct AnisotropicCollider {
    pub collider: ColliderHandle,
    pub body: RigidBodyHandle,
    pub parent_body: Option<RigidBodyHandle>,
    pub joint_index: Option<usize>,
    pub kind: WheelSurfaceKind,
    pub spin_axis_local: Vector,
    pub mu_long: Option<f64>,
    pub mu_lat: Option<f64>,
    pub last_slip_mps: f64,
}

fn stribeck_mu(v_slip: f64, mu_peak: f64, mu_slide: f64) -> f64 {
    const V_PEAK: f64 = 0.06;
    let abs_s = v_slip.abs();
    if abs_s < 1e-6 {
        return mu_peak;
    }
    let ratio = abs_s / V_PEAK;
    if ratio <= 1.0 {
        mu_peak
    } else {
        let excess = ratio - 1.0;
        mu_slide + (mu_peak - mu_slide) * (-0.9 * excess).exp()
    }
}

impl PhysicsWorld {
    /// Solve anisotropic wheel/roller surface contacts directly on Rapier's active contact manifolds.
    pub(super) fn step_contact_surfaces(&mut self, dt: f64) {
        let params = self.robot.physics;
        if self.engine.wheel_colliders.is_empty() {
            return;
        }

        // Snapshot entries to iterate cleanly while mutating Rapier rigid bodies.
        let entries = self.engine.wheel_colliders.clone();
        let mut slip_accum = Vec::with_capacity(entries.len());

        for (entry_idx, entry) in entries.iter().enumerate() {
            let Some(wheel_col) = self.engine.sim.colliders.get(entry.collider) else {
                continue;
            };
            let wheel_col_pose = *wheel_col.position();
            let wheel_rb = &self.engine.sim.bodies[entry.body];
            let wheel_pose = *wheel_rb.position();
            let wheel_com = wheel_rb.center_of_mass();
            let wheel_mass = wheel_rb.mass().max(0.02);
            let wheel_rot = wheel_pose.rotation;
            let a_world = (wheel_rot * entry.spin_axis_local).normalize_or(Vector::X);

            // Effective axial spin inertia (wheel body + reflected share of connected shafts/motors).
            let wheel_ii = wheel_rb.mass_properties().effective_world_inv_inertia;
            let inv_i_body_ax = (wheel_ii * a_world).dot(a_world);
            let i_body_ax = if inv_i_body_ax > 1e-12 {
                1.0 / inv_i_body_ax
            } else {
                0.001
            };
            let reflected_ax = entry
                .joint_index
                .and_then(|ji| self.engine.mechanics.joint_reflected_inertia.get(ji).copied())
                .unwrap_or(0.0);
            let i_spin = (i_body_ax + reflected_ax).max(0.0004);

            // Effective translational & yaw inertia of the assembly carrying this wheel.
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

            // Collect active contact manifolds involving this anisotropic collider.
            let mut contacts: Vec<(Option<RigidBodyHandle>, Vector, Vector, f64)> = Vec::new();
            for pair in self.engine.sim.narrow_phase.contact_pairs_with(entry.collider) {
                if !pair.has_any_active_contact() {
                    continue;
                }
                let is_c1 = pair.collider1 == entry.collider;
                let other_col_h = if is_c1 { pair.collider2 } else { pair.collider1 };
                let other_body_h = self
                    .engine
                    .sim
                    .colliders
                    .get(other_col_h)
                    .and_then(|c| c.parent());

                for manifold in pair.manifolds() {
                    let mut j_n_sum = 0.0;
                    let mut p_weighted = Vector::ZERO;
                    for pt in &manifold.points {
                        let imp = pt.data.impulse.max(0.0);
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
                    // `manifold.data.normal` points from collider1 -> collider2; flip so `n` points INTO wheel.
                    let n = if is_c1 {
                        -manifold.data.normal
                    } else {
                        manifold.data.normal
                    }
                    .normalize_or(Vector::Z);
                    contacts.push((other_body_h, n, p_world, j_n_sum));
                }
            }

            let mut max_wheel_slip = 0.0_f64;

            for (other_body_h, n, p_world, j_n) in contacts {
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
                            (Vector::ZERO, 0.0, Vector::ZERO, AngularInertia::zero(), false)
                        }
                    } else {
                        (Vector::ZERO, 0.0, Vector::ZERO, AngularInertia::zero(), false)
                    };

                let v_rel = v_a - v_b;
                // Project wheel axle onto contact tangent plane.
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

                let mu_long_peak = entry.mu_long.unwrap_or(params.mu_long_peak).max(0.05);
                let mu_long_slide = (params.mu_long_slide
                    * (mu_long_peak / params.mu_long_peak.max(0.1)))
                    .min(mu_long_peak);

                let (j_tan, slip_along) = if a_proj_len < 1e-4 {
                    // Contact on flat side face of wheel: standard isotropic friction.
                    let v_t = v_rel - n * v_rel.dot(n);
                    let speed = v_t.length();
                    if speed > 1e-6 {
                        let u = v_t / speed;
                        let mu = entry.mu_lat.unwrap_or(params.mu_lat_omni);
                        let j_mag = (speed / eff_k(u)).min(mu * j_n);
                        (-u * j_mag, 0.0)
                    } else {
                        (Vector::ZERO, 0.0)
                    }
                } else {
                    let a_tan = a_proj / a_proj_len;
                    // Right-handed tangent basis: t_roll = a_tan x n (forward for a = -X, n = +Z), t_lat = -a_tan.
                    let t_roll = a_tan.cross(n).normalize_or(Vector::Y);
                    let t_lat = -a_tan;

                    let (u1, u2, mu1, mu2) = match entry.kind {
                        WheelSurfaceKind::Omni | WheelSurfaceKind::Traction => {
                            let v_s = v_rel.dot(t_roll);
                            let mu1 = stribeck_mu(v_s, mu_long_peak, mu_long_slide);
                            let mu2 = entry.mu_lat.unwrap_or(match entry.kind {
                                WheelSurfaceKind::Traction => params.mu_lat_traction,
                                _ => params.mu_lat_omni,
                            });
                            (t_roll, t_lat, mu1, mu2)
                        }
                        WheelSurfaceKind::Mecanum { roller_angle_rad } => {
                            let (sr, cr) = roller_angle_rad.sin_cos();
                            // Free roller axis r_dir; perpendicular high-traction axis n_dir.
                            let r_dir = (t_lat * sr + t_roll * cr).normalize_or(t_roll);
                            let n_dir = (t_lat * cr - t_roll * sr).normalize_or(t_lat);
                            let v_s = v_rel.dot(n_dir);
                            let mu_n = stribeck_mu(v_s, mu_long_peak, mu_long_slide);
                            let mu_r = entry.mu_lat.unwrap_or(0.06);
                            (n_dir, r_dir, mu_n, mu_r)
                        }
                    };

                    let v1 = v_rel.dot(u1);
                    let v2 = v_rel.dot(u2);
                    let cap1 = (mu1 * j_n).max(1e-9);
                    let cap2 = (mu2 * j_n).max(1e-9);

                    // Exact impulse-clamped sticking + Stribeck/Coulomb elliptical friction cone.
                    let mut j1 = (-v1 / eff_k(u1)).clamp(-cap1, cap1);
                    let mut j2 = (-v2 / eff_k(u2)).clamp(-cap2, cap2);
                    let cone = ((j1 / cap1).powi(2) + (j2 / cap2).powi(2)).sqrt();
                    if cone > 1.0 {
                        j1 /= cone;
                        j2 /= cone;
                    }

                    // Component-level rolling resistance opposing wheel hub motion along t_roll.
                    let v_hub = self.engine.sim.bodies[entry.body].linvel() - v_b;
                    let v_hub_roll = v_hub.dot(t_roll);
                    let j_rr = if v_hub_roll.abs() > 1e-4 && !other_is_dynamic {
                        let rr_cap = params.rolling_resistance_coeff * j_n;
                        let j_drag = -(v_hub_roll / (sys_inv_mass + 1e-6)) * (dt / 0.025).min(1.0);
                        j_drag.clamp(-rr_cap, rr_cap) * t_roll
                    } else {
                        Vector::ZERO
                    };

                    (u1 * j1 + u2 * j2 + j_rr, v_rel.dot(t_roll))
                };

                max_wheel_slip = max_wheel_slip.max(slip_along.abs());

                // Apply Newton's 3rd law: +j_tan at p_world on wheel, -j_tan at p_world on other body!
                if j_tan.length_squared() > 1e-18 {
                    let wb_mut = &mut self.engine.sim.bodies[entry.body];
                    wb_mut.apply_impulse_at_point(j_tan, p_world, true);

                    // Contact-patch foam indentation scrub torque around contact normal `n` (floor contacts).
                    if !other_is_dynamic && params.contact_scrub_radius_m > 0.0 {
                        let w_n = wb_mut.angvel().dot(n);
                        if w_n.abs() > 1e-4 {
                            let scrub_cap = params.contact_scrub_radius_m * j_n;
                            let scrub_imp = -(scrub_cap * (w_n / 0.35).tanh()) * n;
                            if let Some(ph) = entry.parent_body {
                                self.engine.sim.bodies[ph].apply_torque_impulse(scrub_imp, true);
                            } else {
                                wb_mut.apply_torque_impulse(scrub_imp, true);
                            }
                        }
                    }

                    if other_is_dynamic
                        && let Some(oh) = other_body_h
                    {
                        self.engine.sim.bodies[oh].apply_impulse_at_point(-j_tan, p_world, true);
                    }
                }
            }

            if let Some(e) = self.engine.wheel_colliders.get_mut(entry_idx) {
                e.last_slip_mps = max_wheel_slip;
            }
            slip_accum.push((wheel_com, max_wheel_slip));
        }

        // Gentle linear & yaw air/carpet viscous damping on grounded chassis body.
        let ch = &mut self.engine.sim.bodies[self.engine.chassis];
        let v_ch = ch.linvel();
        let w_ch = ch.angvel();
        if params.viscous_lin_drag > 0.0 {
            let f_visc = Vector::new(-params.viscous_lin_drag * v_ch.x, -params.viscous_lin_drag * v_ch.y, 0.0);
            ch.apply_impulse(f_visc * dt, true);
        }
        if params.viscous_yaw_drag > 0.0 {
            ch.apply_torque_impulse(Vector::new(0.0, 0.0, -params.viscous_yaw_drag * w_ch.z) * dt, true);
        }

        // Report max left/right contact slip for diagnostic telemetry (purely observational).
        let ch_pose = *self.engine.sim.bodies[self.engine.chassis].position();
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
        self.engine.slip_left_mps = slip_l;
        self.engine.slip_right_mps = slip_r;
    }
}
