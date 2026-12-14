//! General-purpose 3D drivetrain & multi-wheel contact force solver (Omni, Traction, Mecanum).
//!
//! Supports arbitrary drivetrain topologies (4/6/8-wheel differential, mecanum, X-drive, H-drive),
//! dynamic 3D normal load transfer, Stribeck/brush longitudinal traction, elliptical friction circle,
//! and motor/transmission coupling preserving software encoder taring.

use core::f64::consts::TAU;
use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{world::G, PhysicsWorld};
use crate::spec::{SimRobotSpec, TransmissionTarget, WheelKind};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Shaft {
    pub omega_radps: f64,
    pub angle_rad: f64,
}

#[derive(Clone, Debug, Default)]
pub(super) struct Drive {
    pub groups: BTreeMap<String, Shaft>,
    pub slip_left_mps: f64,
    pub slip_right_mps: f64,
}

impl Drive {
    pub fn new(robot: &SimRobotSpec) -> Self {
        let mut groups = BTreeMap::new();
        for w in &robot.wheels {
            if w.kind != WheelKind::Tracking {
                groups.entry(w.group.clone()).or_default();
            }
        }
        for tx in &robot.transmissions {
            if let TransmissionTarget::WheelGroup { group } = &tx.target {
                groups.entry(group.clone()).or_default();
            }
        }
        Self {
            groups,
            slip_left_mps: 0.0,
            slip_right_mps: 0.0,
        }
    }
}

fn longitudinal_mu(v_slip: f64, mu_peak: f64, mu_slide: f64) -> f64 {
    const V_PEAK: f64 = 0.055;
    let abs_s = v_slip.abs();
    if abs_s < 1e-6 {
        return 0.0;
    }
    let ratio = abs_s / V_PEAK;
    let mu_mag = if ratio <= 1.0 {
        mu_peak * (2.0 * ratio / (1.0 + ratio * ratio))
    } else {
        let excess = ratio - 1.0;
        mu_slide + (mu_peak - mu_slide) * (-0.9 * excess).exp()
    };
    v_slip.signum() * mu_mag
}

impl PhysicsWorld {
    pub(super) fn drive(&mut self, dt: f64) {
        let params = self.robot.physics;
        let battery_v = self.battery_v;

        // 1. Sum reflected motor torques for each wheel group.
        let mut group_torque: BTreeMap<String, f64> = BTreeMap::new();
        let mut group_stiction: BTreeMap<String, f64> = BTreeMap::new();
        let mut group_inertia: BTreeMap<String, f64> = BTreeMap::new();

        for tx in &self.robot.transmissions {
            let TransmissionTarget::WheelGroup { group } = &tx.target else {
                continue;
            };
            let shaft = self.engine.drive.groups.entry(group.clone()).or_default();
            let wheel_omega = shaft.omega_radps;
            let eff_cfg = tx.efficiency.min(params.drivetrain_efficiency).clamp(0.4, 1.0);

            // The reflected wheel inertia and motor back-EMF slope determine how
            // quickly a coupled shaft responds to the velocity controller.
            let damping: f64 = tx.motors.iter()
                .filter(|input| (1..=21).contains(&input.port) && input.ratio_out_per_motor.abs() >= 1e-9)
                .map(|input| {
                let motor = &self.motors[usize::from(input.port - 1)];
                motor.back_emf_damping() * eff_cfg / input.ratio_out_per_motor.powi(2)
            }).sum();
            let inertia = params.wheel_side_inertia.max(tx.reflected_inertia);
            let mut tau_sum = 0.0;
            for m_spec in &tx.motors {
                if !(1..=21).contains(&m_spec.port) || m_spec.ratio_out_per_motor.abs() < 1e-9 {
                    continue;
                }
                let motor = &mut self.motors[(m_spec.port - 1) as usize];
                let motor_rpm = (wheel_omega / m_spec.ratio_out_per_motor) * (60.0 / TAU);
                let m_tau = motor.compute_loaded_torque(motor_rpm, battery_v, dt, inertia / damping.max(1e-9));
                let eff = if m_tau * wheel_omega >= 0.0 {
                    eff_cfg
                } else {
                    1.0 / eff_cfg.max(0.5)
                };
                tau_sum += (m_tau / m_spec.ratio_out_per_motor) * eff.min(1.0);
            }
            *group_torque.entry(group.clone()).or_insert(0.0) += tau_sum;
            group_stiction
                .entry(group.clone())
                .or_insert(params.drivetrain_stiction_nm.max(tx.stiction_nm));
            group_inertia
                .entry(group.clone())
                .or_insert(params.wheel_side_inertia.max(tx.reflected_inertia));
        }

        // 2. Read 3D chassis rigid-body pose & velocity.
        let body = &self.engine.sim.bodies[self.engine.chassis];
        let body_pose = *body.position();
        let rot = body_pose.rotation;
        let inv_rot = rot.inverse();
        let v_orig_local = inv_rot * body.velocity_at_point(body_pose.translation);
        let w_local = inv_rot * body.angvel();
        let com = Vector::from(params.com_offset_m);

        // Chassis ground contact check: only apply tire forces when robot is near floor.
        let grounded = body_pose.translation.z <= 0.12 && self.chassis.pitch_rad.abs() < 0.7 && self.chassis.roll_rad.abs() < 0.7;
        let total_weight = params.mass_kg * G;

        // Compute wheel span for dynamic longitudinal & lateral weight transfer.
        let driven_wheels: Vec<usize> = self
            .robot
            .wheels
            .iter()
            .enumerate()
            .filter(|(_, w)| w.kind != WheelKind::Tracking)
            .map(|(i, _)| i)
            .collect();

        let (mut min_x, mut max_x, mut min_y, mut max_y) =
            (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        let mut share_sum = 0.0;
        for &idx in &driven_wheels {
            let w = &self.robot.wheels[idx];
            min_x = min_x.min(w.position_m[0]);
            max_x = max_x.max(w.position_m[0]);
            min_y = min_y.min(w.position_m[1]);
            max_y = max_y.max(w.position_m[1]);
            share_sum += w.load_share.max(0.01);
        }
        let track_w = (max_x - min_x).max(0.15);
        let wheelbase = (max_y - min_y).max(0.15);
        let mid_x = 0.5 * (min_x + max_x);
        let mid_y = 0.5 * (min_y + max_y);
        let com_h = params.com_offset_m[2].clamp(0.03, 0.35);

        let long_shift =
            ((params.mass_kg * self.engine.load_accel_fwd * com_h) / (wheelbase * total_weight))
                .clamp(-0.22, 0.22);
        let lat_shift =
            ((params.mass_kg * self.engine.load_accel_right * com_h) / (track_w * total_weight))
                .clamp(-0.22, 0.22);

        // Substep wheel spin and tire forces twice per 1 ms for traction-circle stability.
        let sub_dt = dt * 0.5;
        let mut f_body_acc = Vector::ZERO;
        let mut tau_body_acc = Vector::ZERO;
        let mut slip_left = 0.0;
        let mut slip_right = 0.0;

        for _ in 0..2 {
            let mut f_local = Vector::ZERO;
            let mut tau_com = Vector::ZERO;
            let mut group_tire_torque: BTreeMap<String, f64> = BTreeMap::new();

            if grounded && share_sum > 0.0 {
                for &idx in &driven_wheels {
                    let w = &self.robot.wheels[idx];
                    let base_frac = w.load_share.max(0.01) / share_sum;
                    let sx = ((w.position_m[0] - mid_x) / (0.5 * track_w)).clamp(-1.0, 1.0);
                    let sy = ((w.position_m[1] - mid_y) / (0.5 * wheelbase)).clamp(-1.0, 1.0);
                    let load_factor = (1.0 - sy * long_shift + sx * lat_shift).clamp(0.25, 1.75);
                    let n_i = total_weight * base_frac * load_factor;

                    let p_w = Vector::new(w.position_m[0], w.position_m[1], 0.0);
                    let r_com = Vector::new(p_w.x - com.x, p_w.y - com.y, 0.0);
                    // Local patch velocity: v_patch = v_origin + omega x p_w
                    let v_patch_x = v_orig_local.x - w_local.z * p_w.y;
                    let v_patch_y = v_orig_local.y + w_local.z * p_w.x;

                    let d_len = w.drive_axis_xy[0].hypot(w.drive_axis_xy[1]).max(1e-9);
                    let dx = w.drive_axis_xy[0] / d_len;
                    let dy = w.drive_axis_xy[1] / d_len;
                    // Right-normal perpendicular to drive axis: (dy, -dx)
                    let lx = dy;
                    let ly = -dx;

                    let w_omega = self
                        .engine
                        .drive
                        .groups
                        .get(&w.group)
                        .map_or(0.0, |s| s.omega_radps);
                    let v_wheel = w_omega * w.radius_m;

                    let mu_long = w.mu_long.unwrap_or(params.mu_long_peak);
                    let mu_slide = (params.mu_long_slide * (mu_long / params.mu_long_peak.max(0.1)))
                        .min(mu_long);

                    let (fx, fy, reaction_f) = match w.kind {
                        WheelKind::Mecanum { roller_angle_rad } => {
                            // Mecanum roller axis r_dir allows free rolling; traction acts along
                            // normal n_dir perpendicular to the roller axis.
                            let (sr, cr) = roller_angle_rad.sin_cos();
                            // In wheel (lat, drive) frame:
                            // roller axis = (sin(a), cos(a)), traction axis = (cos(a), -sin(a))
                            let rx = lx * sr + dx * cr;
                            let ry = ly * sr + dy * cr;
                            let nx = lx * cr - dx * sr;
                            let ny = ly * cr - dy * sr;

                            // Relative slip of roller contact against ground:
                            // v_rel = (v_wheel * d) - v_patch
                            let v_rel_x = v_wheel * dx - v_patch_x;
                            let v_rel_y = v_wheel * dy - v_patch_y;

                            let v_slip_n = v_rel_x * nx + v_rel_y * ny;
                            let v_roll_r = v_patch_x * rx + v_patch_y * ry;

                            let f_n_cap = (mu_long * n_i).max(1e-4);
                            let f_r_cap = (0.08 * n_i).max(1e-4);
                            let fn_force = longitudinal_mu(v_slip_n, mu_long, mu_slide) * n_i;
                            let fr_force = -f_r_cap * (v_roll_r / 0.12).tanh();
                            let fx = (fn_force * nx + fr_force * rx).clamp(-f_n_cap, f_n_cap);
                            let fy = (fn_force * ny + fr_force * ry).clamp(-f_n_cap, f_n_cap);
                            // Reaction along wheel drive axis resisting motor torque
                            let reaction = fx * dx + fy * dy;
                            (fx, fy, reaction)
                        }
                        WheelKind::Omni | WheelKind::Traction => {
                            let mu_lat = w.mu_lat.unwrap_or(match w.kind {
                                WheelKind::Traction => params.mu_lat_traction,
                                _ => params.mu_lat_omni,
                            });
                            let v_patch_drive = v_patch_x * dx + v_patch_y * dy;
                            let v_patch_lat = v_patch_x * lx + v_patch_y * ly;
                            let v_slip_drive = v_wheel - v_patch_drive;

                            let f_long_cap = (mu_long * n_i).max(1e-4);
                            let f_lat_cap = (mu_lat * n_i).max(1e-4);

                            let mut f_drive =
                                longitudinal_mu(v_slip_drive, mu_long, mu_slide) * n_i;
                            let mut f_lat = -f_lat_cap * (v_patch_lat / 0.10).tanh();

                            let norm =
                                ((f_lat / f_lat_cap).powi(2) + (f_drive / f_long_cap).powi(2))
                                    .sqrt();
                            if norm > 1.0 {
                                f_lat /= norm;
                                f_drive /= norm;
                            }
                            let fx = f_drive * dx + f_lat * lx;
                            let fy = f_drive * dy + f_lat * ly;
                            (fx, fy, f_drive)
                        }
                        WheelKind::Tracking => (0.0, 0.0, 0.0),
                    };

                    f_local.x += fx;
                    f_local.y += fy;
                    tau_com.z += r_com.x * fy - r_com.y * fx;
                    *group_tire_torque.entry(w.group.clone()).or_insert(0.0) +=
                        reaction_f * w.radius_m;

                    if w.group == "left" {
                        let v_patch_d = v_patch_x * dx + v_patch_y * dy;
                        slip_left = v_wheel - v_patch_d;
                    } else if w.group == "right" {
                        let v_patch_d = v_patch_x * dx + v_patch_y * dy;
                        slip_right = v_wheel - v_patch_d;
                    }
                }
            }

            // Integrate each wheel group's rotational dynamics.
            for (group, shaft) in &mut self.engine.drive.groups {
                let tau_drive = group_torque.get(group).copied().unwrap_or(0.0);
                let tau_tire = group_tire_torque.get(group).copied().unwrap_or(0.0);
                let stiction_mag = group_stiction
                    .get(group)
                    .copied()
                    .unwrap_or(params.drivetrain_stiction_nm);
                let inertia = group_inertia
                    .get(group)
                    .copied()
                    .unwrap_or(params.wheel_side_inertia)
                    .max(1e-4);
                let b_wheel = 0.0007;
                let stiction = stiction_mag * (shaft.omega_radps / 1.5).tanh();
                let alpha = (tau_drive - tau_tire - b_wheel * shaft.omega_radps - stiction) / inertia;
                shaft.omega_radps = (shaft.omega_radps + alpha * sub_dt).clamp(-80.0, 80.0);
                shaft.angle_rad += shaft.omega_radps * sub_dt;
            }

            f_body_acc += f_local * 0.5;
            tau_body_acc += tau_com * 0.5;
        }

        // 3. Rolling resistance + viscous linear/yaw drag + foam yaw scrub torque.
        if grounded {
            let v_com_r = v_orig_local.x - w_local.z * com.y;
            let v_com_f = v_orig_local.y + w_local.z * com.x;
            let speed = v_com_r.hypot(v_com_f);
            if speed > 1e-4 {
                let drag = params.rolling_drag_n * (speed / 0.05).min(1.0);
                f_body_acc.x -= drag * (v_com_r / speed);
                f_body_acc.y -= drag * (v_com_f / speed);
            }
            f_body_acc.x -= params.viscous_lin_drag * v_com_r;
            f_body_acc.y -= params.viscous_lin_drag * v_com_f;
            tau_body_acc.z -= params.viscous_yaw_drag * w_local.z;
            tau_body_acc.z -= params.yaw_scrub_torque_nm * (w_local.z / 0.35).tanh();
        }

        // 4. Apply world-frame impulses to Rapier chassis rigid body.
        let f_world = rot * f_body_acc;
        let tau_world = rot * tau_body_acc;
        let body_mut = &mut self.engine.sim.bodies[self.engine.chassis];
        body_mut.apply_impulse(f_world * dt, true);
        body_mut.apply_torque_impulse(tau_world * dt, true);

        self.engine.drive.slip_left_mps = slip_left;
        self.engine.drive.slip_right_mps = slip_right;

        // 5. Sync drivetrain motor encoders from wheel group shafts (preserving taring!).
        for tx in &self.robot.transmissions {
            let TransmissionTarget::WheelGroup { group } = &tx.target else {
                continue;
            };
            let Some(shaft) = self.engine.drive.groups.get(group) else {
                continue;
            };
            for m_spec in &tx.motors {
                if !(1..=21).contains(&m_spec.port) || m_spec.ratio_out_per_motor.abs() < 1e-9 {
                    continue;
                }
                let motor = &mut self.motors[(m_spec.port - 1) as usize];
                let shaft_rev = (shaft.angle_rad / m_spec.ratio_out_per_motor) / TAU;
                let vel_rpm = (shaft.omega_radps / m_spec.ratio_out_per_motor) * (60.0 / TAU);
                motor.sync_shaft(shaft_rev, vel_rpm);
            }
        }
    }
}
