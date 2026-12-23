//! Explicit revolute-joint & gear-relation mechanical train solver.
//!
//! Motors drive ONLY their explicitly assigned revolute joints; torque and motion propagate
//! strictly through explicit Onshape `GEAR` relations (and future `Chain` relations) into
//! Rapier rigid bodies, with generalized momentum-conserving velocity & phase synchronization.

use core::f64::consts::TAU;
mod network;
mod transmission;
use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{
    PhysicsWorld,
    world::{SEAT, hinge_angle},
};
use crate::{components::gear::GearMesh, spec::JointKind};

#[derive(Clone, Debug)]
struct TrainMotor {
    port: u8,
    /// `omega_motor / omega_root`
    rho: f64,
    efficiency: f64,
}

#[derive(Clone, Debug)]
struct TrainJoint {
    index: usize,
    /// `omega_joint / omega_root`
    rho: f64,
    efficiency: f64,
}

#[derive(Clone, Debug)]
struct GearTrain {
    root_pos: f64,
    root_vel: f64,
    motors: Vec<TrainMotor>,
    joints: Vec<TrainJoint>,
}

#[derive(Default)]
pub(super) struct MechanicalNetwork {
    trains: Vec<GearTrain>,
    springs: Vec<(usize, crate::components::spring::Spring)>,
    meshes: Vec<GearMesh>,
    /// Unassigned motors (not yet mated to any revolute joint) spin free rotor shafts.
    unassigned_motors: Vec<(u8, f64, f64)>,
    /// Per-joint reflected motor rotor inertia share (kg*m^2).
    pub joint_reflected_inertia: Vec<f64>,
}

impl PhysicsWorld {
    /// Sync every motor's shaft encoder from Rapier's solved revolute joint motion.
    pub(super) fn sync_mechanical_encoders(&mut self) {
        for train in &mut self.robot_physics.mechanics.trains {
            let mut w_sum = 0.0;
            let mut pos_num = 0.0;
            let mut vel_num = 0.0;
            for tj in &train.joints {
                if tj.rho.abs() < 1e-9 {
                    continue;
                }
                let live_i = joint_effective_inertia(
                    &self.engine.sim,
                    &self.robot_physics.links,
                    &self.robot.joints[tj.index],
                );
                let j = &self.joints[tj.index];
                let w = live_i * tj.rho * tj.rho;
                w_sum += w;
                pos_num += w * (j.position / tj.rho);
                vel_num += w * (j.velocity / tj.rho);
            }
            if w_sum > 1e-12 {
                train.root_pos = pos_num / w_sum;
                train.root_vel = vel_num / w_sum;
            }
            for tm in &train.motors {
                if (1..=21).contains(&tm.port) {
                    let shaft_rev = (train.root_pos * tm.rho) / TAU;
                    let vel_rpm = (train.root_vel * tm.rho) * (60.0 / TAU);
                    self.motors[usize::from(tm.port - 1)].sync_shaft(shaft_rev, vel_rpm);
                }
            }
        }
        for &(port, pos_rad, vel_radps) in &self.robot_physics.mechanics.unassigned_motors {
            if (1..=21).contains(&port) {
                self.motors[usize::from(port - 1)]
                    .sync_shaft(pos_rad / TAU, vel_radps * (60.0 / TAU));
            }
        }
    }

    /// Transmit motor torques strictly through explicit revolute joints and Onshape gear relations
    /// into Rapier rigid bodies, keeping coupled gear trains kinematically synchronized.
    pub(super) fn step_mechanics(&mut self, dt: f64) {
        let battery_v = self.brain.bus_voltage_v;
        let params = self.robot.physics;
        let fidelity = params.fidelity;
        let eff_scale = (params.transmission_efficiency / 0.90).clamp(0.45, 1.15);

        let mut joint_efforts = vec![0.0_f64; self.robot.joints.len()];
        let mut joint_sync_impulses = vec![0.0_f64; self.robot.joints.len()];

        // 1. Free-spinning unassigned motors (if any).
        for (port, pos_rad, vel_radps) in &mut self.robot_physics.mechanics.unassigned_motors {
            let m = &mut self.motors[usize::from(*port - 1)];
            let i_rotor = m.rotor_inertia();
            let tau_mech = i_rotor / m.back_emf_damping().max(1e-9);
            let rpm = *vel_radps * (60.0 / TAU);
            let torque = m.compute_loaded_torque_with_fidelity(
                rpm,
                battery_v,
                dt,
                tau_mech,
                fidelity.thermal_simulation,
                fidelity.motor_current_limit,
            );
            let loss = if fidelity.drag_and_stiction {
                0.001 * *vel_radps + 0.004 * (*vel_radps / 1.5).tanh()
            } else {
                0.0
            };
            *vel_radps = (*vel_radps + ((torque - loss) / i_rotor) * dt).clamp(-200.0, 200.0);
            *pos_rad += *vel_radps * dt;
        }

        // 2. Solve every explicit coupled gear train using live Rapier reduced inertias so internal
        //    sync impulses strictly conserve generalized momentum (sum_i sync_imp_i * rho_i == 0).
        for train in &mut self.robot_physics.mechanics.trains {
            let mut live_inertias = Vec::with_capacity(train.joints.len());
            let mut w_sum = 0.0;
            let mut pos_num = 0.0;
            let mut vel_num = 0.0;
            for tj in &train.joints {
                let live_i = joint_effective_inertia(
                    &self.engine.sim,
                    &self.robot_physics.links,
                    &self.robot.joints[tj.index],
                );
                live_inertias.push(live_i);
                if tj.rho.abs() < 1e-9 {
                    continue;
                }
                let j = &self.joints[tj.index];
                let w = live_i * tj.rho * tj.rho;
                w_sum += w;
                pos_num += w * (j.position / tj.rho);
                vel_num += w * (j.velocity / tj.rho);
            }
            if w_sum <= 1e-12 {
                continue;
            }
            train.root_pos = pos_num / w_sum;
            train.root_vel = vel_num / w_sum;

            // The live bodies already include the rotors. Apply the inertia floor once.
            let i_tot = w_sum.max(params.shaft_inertia_kg_m2);
            let damping_tot: f64 = train
                .motors
                .iter()
                .map(|tm| {
                    let m = &self.motors[usize::from(tm.port - 1)];
                    m.back_emf_damping()
                        * (tm.efficiency * eff_scale).clamp(0.35, 1.0)
                        * tm.rho
                        * tm.rho
                })
                .sum();
            let tau_mech = i_tot / damping_tot.max(1e-9);

            let mut q_motor = 0.0;
            for tm in &train.motors {
                let motor = &mut self.motors[usize::from(tm.port - 1)];
                let motor_rpm = (train.root_vel * tm.rho) * (60.0 / TAU);
                let m_tau = motor.compute_loaded_torque_with_fidelity(
                    motor_rpm,
                    battery_v,
                    dt,
                    tau_mech,
                    fidelity.thermal_simulation,
                    fidelity.motor_current_limit,
                );
                let eff = (tm.efficiency * eff_scale).clamp(0.35, 1.0);
                let power_eff = if m_tau * (train.root_vel * tm.rho) >= 0.0 {
                    eff
                } else {
                    1.0 / eff.max(0.5)
                };
                q_motor += m_tau * tm.rho * power_eff.min(1.0);
            }

            let q_loss = if fidelity.drag_and_stiction {
                params.bearing_stiction_nm * (train.root_vel / 1.5).tanh()
            } else {
                0.0
            };
            let q_net = q_motor - q_loss;

            for (tj, &live_i) in train.joints.iter().zip(&live_inertias) {
                if tj.rho.abs() < 1e-9 {
                    continue;
                }
                let w = live_i * tj.rho * tj.rho;
                let share = w / w_sum;
                let j_eff = (q_net * share) / tj.rho;
                joint_efforts[tj.index] += j_eff * tj.efficiency.clamp(0.4, 1.0);

                if train.joints.len() > 1 {
                    let j_state = &self.joints[tj.index];
                    let dv = train.root_vel * tj.rho - j_state.velocity;
                    let dq = train.root_pos * tj.rho - j_state.position;
                    // Critically-damped internal constraint impulse locking gear train ratio.
                    let sync_imp = live_i * (0.85 * dv + (12.0 * dq * dt).clamp(-0.4, 0.4));
                    joint_sync_impulses[tj.index] += sync_imp;
                }
            }
        }

        for &(i, spring) in &self.robot_physics.mechanics.springs {
            let inertia = joint_effective_inertia(
                &self.engine.sim,
                &self.robot_physics.links,
                &self.robot.joints[i],
            );
            let state = &self.joints[i];
            joint_sync_impulses[i] += spring.impulse(state.position, state.velocity, inertia, dt);
        }

        // 3. Passive joint damping & spring stiffness.
        for (j_idx, (spec, state)) in self.robot.joints.iter().zip(&self.joints).enumerate() {
            if spec.damping > 0.0 {
                let live_i =
                    joint_effective_inertia(&self.engine.sim, &self.robot_physics.links, spec);
                let decay = 1.0 - (-(spec.damping / live_i.max(1e-7)) * dt).exp();
                joint_sync_impulses[j_idx] -= live_i * state.velocity * decay;
            }
            if spec.stiffness > 0.0 {
                joint_efforts[j_idx] -= spec.stiffness * (state.position - spec.home_position);
            }
        }

        if !self.robot_physics.mechanics.meshes.is_empty() {
            self.transmit_impulses(dt, &joint_efforts, &mut joint_sync_impulses);
        }

        // 4. Apply equal-and-opposite joint torque impulses to parent and child Rapier bodies.
        for (j_idx, j_spec) in self.robot.joints.iter().enumerate() {
            let total_imp = joint_efforts[j_idx] * dt + joint_sync_impulses[j_idx];
            if total_imp.is_finite() && total_imp.abs() > 1e-12 {
                apply_joint_impulse(
                    &mut self.engine.sim,
                    &self.robot_physics.links,
                    j_spec,
                    total_imp,
                );
            }
        }

        // 5. Field toggle detents (when simulating on a competition field).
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
    }
}

fn joint_effective_inertia(
    sim: &rapier3d_f64::prelude::PhysicsWorld,
    links: &BTreeMap<String, RigidBodyHandle>,
    j_spec: &crate::spec::JointSpec,
) -> f64 {
    let (Some(&ph), Some(&ch)) = (
        links.get(&j_spec.parent_body),
        links.get(&j_spec.child_body),
    ) else {
        return 1e-3;
    };
    let pb = &sim.bodies[ph];
    let cb = &sim.bodies[ch];
    let JointKind::Revolute { axis, .. } = j_spec.kind;
    let ax = pb.position().rotation * Vector::from(axis).normalize_or(Vector::X);
    let inv_p = ax.dot(pb.mass_properties().effective_world_inv_inertia * ax);
    let inv_c = ax.dot(cb.mass_properties().effective_world_inv_inertia * ax);
    let inv = inv_p + inv_c;
    if inv > 1e-12 {
        (1.0 / inv).max(1e-6)
    } else {
        1e-3
    }
}

fn apply_joint_impulse(
    sim: &mut rapier3d_f64::prelude::PhysicsWorld,
    links: &BTreeMap<String, RigidBodyHandle>,
    j_spec: &crate::spec::JointSpec,
    impulse: f64,
) {
    let (Some(&ph), Some(&ch)) = (
        links.get(&j_spec.parent_body),
        links.get(&j_spec.child_body),
    ) else {
        return;
    };
    let JointKind::Revolute { axis, .. } = j_spec.kind;
    let ax_w = sim.bodies[ph].position().rotation * Vector::from(axis).normalize_or(Vector::X);
    let imp = ax_w * impulse;
    sim.bodies[ch].apply_torque_impulse(imp, true);
    sim.bodies[ph].apply_torque_impulse(-imp, true);
}
