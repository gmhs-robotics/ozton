//! Articulated mechanism actuation (lifts, arms, pivots), pneumatic joint forces,
//! intake roller capture/eject dynamics, Override toggle detent springs, and cup-pin dislodging.

use core::f64::consts::TAU;

use rapier3d_f64::prelude::*;

use super::{
    world::{hinge_angle, SEAT},
    PhysicsWorld,
};
use crate::spec::{JointKind, TransmissionTarget};

impl PhysicsWorld {
    // Sample the solved joint, including contact and hard stops, before publishing sensors.
    pub(super) fn sync_joint_motors(&mut self) {
        for tx in &self.robot.transmissions {
            let TransmissionTarget::Joint { joint_id, units_per_out_rev } = &tx.target else {
                continue;
            };
            let Some(joint) = self.joints.iter().find(|j| &j.id == joint_id) else {
                continue;
            };
            for input in &tx.motors {
                let travel = units_per_out_rev * input.ratio_out_per_motor;
                if (1..=21).contains(&input.port) && travel.abs() > 1e-12 {
                    self.motors[usize::from(input.port - 1)]
                        .sync_shaft(joint.position / travel, joint.velocity * 60.0 / travel);
                }
            }
        }
    }

    pub(super) fn actuate(&mut self, dt: f64) {
        let battery_v = self.battery_v;

        // 1. Motorized articulated joints & standalone roller/auxiliary transmissions.
        for (tx_idx, tx) in self.robot.transmissions.iter().enumerate() {
            match &tx.target {
                TransmissionTarget::Joint {
                    joint_id,
                    units_per_out_rev,
                } => {
                    let Some(j_idx) = self.robot.joints.iter().position(|j| &j.id == joint_id) else {
                        continue;
                    };
                    let j_spec = &self.robot.joints[j_idx];
                    if units_per_out_rev.abs() < 1e-9 {
                        continue;
                    }
                    // Compute total output torque/force from all coupled motors.
                    let mut out_effort = 0.0;
                    for m_spec in &tx.motors {
                        if !(1..=21).contains(&m_spec.port) || m_spec.ratio_out_per_motor.abs() < 1e-9
                        {
                            continue;
                        }
                        let motor = &mut self.motors[(m_spec.port - 1) as usize];
                        let m_tau = motor.compute_torque(motor.shaft_velocity_rpm(), battery_v, dt);
                        let out_tau = (m_tau / m_spec.ratio_out_per_motor) * tx.efficiency;
                        // Convert output shaft torque (N*m) to joint effort:
                        // For prismatic (m/rev): F = tau * (2*pi / m_per_rev)
                        // For revolute (rad/rev): T = tau * (2*pi / rad_per_rev)
                        out_effort += out_tau * (TAU / units_per_out_rev);
                    }

                    apply_joint_effort(
                        &mut self.engine.sim,
                        &self.engine.links,
                        j_spec,
                        out_effort,
                        dt,
                    );
                }
                TransmissionTarget::IntakeRoller { .. } | TransmissionTarget::Auxiliary => {
                    // Free-spinning shaft (intake rollers, flywheels, etc.)
                    let shaft = &mut self.engine.rollers[tx_idx];
                    let mut tau_sum = 0.0;
                    for m_spec in &tx.motors {
                        if !(1..=21).contains(&m_spec.port) || m_spec.ratio_out_per_motor.abs() < 1e-9
                        {
                            continue;
                        }
                        let motor_rpm = (shaft.omega_radps / m_spec.ratio_out_per_motor) * (60.0 / TAU);
                        let motor = &mut self.motors[(m_spec.port - 1) as usize];
                        let m_tau = motor.compute_torque(motor_rpm, battery_v, dt);
                        tau_sum += (m_tau / m_spec.ratio_out_per_motor) * tx.efficiency;
                    }
                    let inertia = tx.reflected_inertia.max(1e-4);
                    let drag = 0.004 * shaft.omega_radps + tx.stiction_nm * (shaft.omega_radps / 2.0).tanh();
                    let alpha = (tau_sum - drag) / inertia;
                    shaft.omega_radps = (shaft.omega_radps + alpha * dt).clamp(-150.0, 150.0);
                    shaft.angle_rad += shaft.omega_radps * dt;
                    for m_spec in &tx.motors {
                        if !(1..=21).contains(&m_spec.port) || m_spec.ratio_out_per_motor.abs() < 1e-9
                        {
                            continue;
                        }
                        let motor = &mut self.motors[(m_spec.port - 1) as usize];
                        motor.sync_shaft(
                            (shaft.angle_rad / m_spec.ratio_out_per_motor) / TAU,
                            (shaft.omega_radps / m_spec.ratio_out_per_motor) * (60.0 / TAU),
                        );
                    }
                }
                TransmissionTarget::WheelGroup { .. } => {}
            }
        }

        // 2. Pneumatic cylinder actuation on linked Rapier joints.
        let reg_p = self.pneumatics.regulated_pressure_psi();
        for cyl in &mut self.pneumatics.cylinders {
            let Some(joint_id) = &cyl.spec.joint_id else {
                continue;
            };
            let Some(j_idx) = self.robot.joints.iter().position(|j| &j.id == joint_id) else {
                continue;
            };
            let j_spec = &self.robot.joints[j_idx];
            let pos = self.engine.joint_positions.get(j_idx).copied().unwrap_or(0.0);
            let vel = self.engine.joint_velocities.get(j_idx).copied().unwrap_or(0.0);
            let stroke = cyl.spec.stroke_m.max(1e-4);
            cyl.extension = (pos / stroke).clamp(0.0, 1.0);
            cyl.velocity_mps = vel;
            let f_axial = cyl.axial_force_n(reg_p);
            apply_joint_effort(&mut self.engine.sim, &self.engine.links, j_spec, f_axial, dt);
        }

        // Passive forces belong to the joint, independent of the number of actuators.
        for (spec, state) in self.robot.joints.iter().zip(&self.joints) {
            let passive = -spec.damping * state.velocity
                - spec.stiffness * (state.position - spec.home_position);
            apply_joint_effort(&mut self.engine.sim, &self.engine.links, spec, passive, dt);
        }

        // 3. Intake roller tangential contact & capture zones.
        for intake in &self.robot.intakes {
            let Some(&body_h) = self.engine.links.get(&intake.body_id) else {
                continue;
            };
            let body_pose = *self.engine.sim.bodies[body_h].position();
            let body_vel = self.engine.sim.bodies[body_h].linvel();

            // Average surface speed of motors driving this intake.
            let mut sum_rpm = 0.0;
            let mut count = 0usize;
            for &port in &intake.motor_ports {
                if (1..=21).contains(&port) {
                    sum_rpm += self.motors[(port - 1) as usize].shaft_velocity_rpm();
                    count += 1;
                }
            }
            let avg_rpm = if count > 0 { sum_rpm / count as f64 } else { 0.0 };
            let roller_speed = (avg_rpm / 60.0) * TAU * intake.roller_radius_m;

            let center_w = body_pose.transform_point(Vector::from(intake.local_center_m));
            let dir_w = body_pose.rotation * Vector::from(intake.intake_dir_local).normalize_or(Vector::Y);
            let mut captured_count = self
                .engine
                .captured_by
                .iter()
                .filter(|c| c.as_deref() == Some(intake.id.as_str()))
                .count();

            for (p_idx, &ph) in self.engine.pieces.iter().enumerate() {
                let Some(piece_spec) = self.field_spec.pieces.get(p_idx) else {
                    continue;
                };
                if piece_spec.static_body {
                    continue;
                }
                let rb = &mut self.engine.sim.bodies[ph];
                let p_local = body_pose.inverse_transform_point(rb.position().translation);
                let rel = p_local - Vector::from(intake.local_center_m);
                let inside = rel.x.abs() <= intake.half_extents_m[0] + piece_spec.radius_m
                    && rel.y.abs() <= intake.half_extents_m[1] + piece_spec.radius_m
                    && rel.z.abs() <= intake.half_extents_m[2] + piece_spec.half_len_m;

                let is_captured = self.engine.captured_by[p_idx].as_deref() == Some(intake.id.as_str());
                if roller_speed.abs() > 0.05 && (inside || is_captured) {
                    if roller_speed < -0.15 && is_captured {
                        // Reverse rollers eject captured piece!
                        self.engine.captured_by[p_idx] = None;
                        captured_count = captured_count.saturating_sub(1);
                        rb.apply_impulse(dir_w * (-intake.tangential_force_n * 0.04), true);
                    } else if roller_speed > 0.15 && inside {
                        // Forward rollers pull piece into intake & capture if room.
                        let pull = dir_w * intake.tangential_force_n * dt;
                        rb.apply_impulse(pull, true);
                        if !is_captured && captured_count < intake.capture_capacity {
                            self.engine.captured_by[p_idx] = Some(intake.id.clone());
                            captured_count += 1;
                        }
                    }
                } else if is_captured {
                    // Gently hold captured piece near intake pocket when rollers idle/hold.
                    let err = center_w - rb.position().translation;
                    if err.length() > 0.16 {
                        self.engine.captured_by[p_idx] = None;
                        captured_count = captured_count.saturating_sub(1);
                    } else {
                        let hold_f = err * 32.0 + (body_vel - rb.linvel()) * 4.5;
                        rb.apply_impulse(hold_f * piece_spec.mass_kg * dt, true);
                    }
                }
            }
        }

        // 4. Override Toggle 3-state mechanical detent spring torque (seats at -25°, 0°, +25°).
        for (i, &th) in self.engine.toggles.iter().enumerate() {
            let axis = Vector::from(self.field_spec.toggles[i].hinge_axis).normalize_or(Vector::X);
            let rb = &mut self.engine.sim.bodies[th];
            let angle = hinge_angle(rb.position().rotation, axis);
            let w_ax = rb.angvel().dot(axis);
            let target = if angle < -SEAT * 0.55 {
                -SEAT
            } else if angle > SEAT * 0.55 {
                SEAT
            } else {
                0.0
            };
            let tau = (target - angle) * 1.6 - w_ax * 0.12;
            rb.apply_torque_impulse(axis * (tau * dt), true);
        }

        // 5. Dislodge nested pins from cups when parent cup tilts or jolts hard.
        for i in 0..self.engine.nests.len() {
            let Some(joint_h) = self.engine.nests[i] else {
                continue;
            };
            let Some(cup_idx) = self.field_spec.pieces[i].nested_in else {
                continue;
            };
            let cup_rb = &self.engine.sim.bodies[self.engine.pieces[cup_idx]];
            let up = cup_rb.position().rotation * Vector::Z;
            let tilt_cos = up.z.clamp(-1.0, 1.0);
            let speed = cup_rb.linvel().x.hypot(cup_rb.linvel().y);
            if tilt_cos < 0.94 || speed > 0.55 {
                self.engine.sim.remove_impulse_joint(joint_h);
                self.engine.nests[i] = None;
                let pin_rb = &mut self.engine.sim.bodies[self.engine.pieces[i]];
                pin_rb.apply_impulse(Vector::new(0.0, 0.0, 0.02), true);
            }
        }
    }
}

fn apply_joint_effort(
    sim: &mut rapier3d_f64::prelude::PhysicsWorld,
    links: &std::collections::BTreeMap<String, RigidBodyHandle>,
    j_spec: &crate::spec::JointSpec,
    effort: f64,
    dt: f64,
) {
    if !effort.is_finite() || effort.abs() < 1e-12 {
        return;
    }
    let (Some(&ph), Some(&ch)) = (links.get(&j_spec.parent_body), links.get(&j_spec.child_body)) else {
        return;
    };
    let p_rot = sim.bodies[ph].position().rotation;
    match j_spec.kind {
        JointKind::Prismatic { axis, .. } | JointKind::Cylindrical { axis, .. } => {
            let ax_w = p_rot * Vector::from(axis).normalize_or(Vector::Z);
            let imp = ax_w * (effort * dt);
            let anchor = sim.bodies[ch].position().transform_point(j_spec.child_anchor_m.into());
            sim.bodies[ch].apply_impulse_at_point(imp, anchor, true);
            sim.bodies[ph].apply_impulse_at_point(-imp, anchor, true);
        }
        JointKind::Revolute { axis, .. } => {
            let ax_w = p_rot * Vector::from(axis).normalize_or(Vector::X);
            let imp = ax_w * (effort * dt);
            sim.bodies[ch].apply_torque_impulse(imp, true);
            sim.bodies[ph].apply_torque_impulse(-imp, true);
        }
        JointKind::Fixed | JointKind::Spherical => {}
    }
}
