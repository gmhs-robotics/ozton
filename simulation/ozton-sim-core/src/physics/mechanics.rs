//! Explicit revolute-joint & gear-relation mechanical train solver.
//!
//! Motors drive ONLY their explicitly assigned revolute joints; torque and motion propagate
//! through explicit Onshape relations and recovered closed sprocket drives into
//! Rapier rigid bodies, with generalized momentum-conserving velocity & phase synchronization.

use core::f64::consts::TAU;
mod encoders;
mod network;
mod transmission;
use std::collections::BTreeMap;

use super::PhysicsWorld;
use crate::components::gear::GearMesh;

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

/// Reused for one substep. Body orientations and masses can change between steps.
#[derive(Clone, Copy, Default)]
struct JointStep {
    inertia: f64,
    effort: f64,
    impulse: f64,
}

struct ChainConstraint {
    mesh: GearMesh,
    radius: f64,
    tension_n: f64,
}
#[derive(Default)]
pub(super) struct MechanicalNetwork {
    steps: Vec<JointStep>,
    endpoints: Vec<(usize, f64)>,
    shafts: Vec<transmission::Shaft>,
    trains: Vec<GearTrain>,
    springs: Vec<(usize, crate::components::spring::Spring)>,
    meshes: Vec<GearMesh>,
    chains: Vec<ChainConstraint>,
    /// Unassigned motors (not yet mated to any revolute joint) spin free rotor shafts.
    unassigned_motors: Vec<(u8, f64, f64)>,
    /// Per-joint reflected motor rotor inertia share (kg*m^2).
    pub joint_reflected_inertia: Vec<f64>,
}

impl PhysicsWorld {
    /// Transmit motor torques through revolute joints, gear relations and chain drives
    /// into Rapier rigid bodies, keeping coupled gear trains kinematically synchronized.
    pub(super) fn step_mechanics(&mut self, dt: f64) {
        let battery_v = self.brain.bus_voltage_v;
        let params = self.robot.physics;
        let fidelity = params.fidelity;
        let eff_scale = (params.transmission_efficiency / 0.90).clamp(0.45, 1.15);

        let steps = &mut self.robot_physics.mechanics.steps;
        for (step, hinge) in steps.iter_mut().zip(&self.robot_physics.hinges) {
            *step = JointStep {
                inertia: hinge
                    .as_ref()
                    .map_or(1e-3, |h| h.inertia(&self.engine.sim.bodies)),
                ..Default::default()
            };
        }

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
                0.001 * *vel_radps + 0.004 * libm::tanh(*vel_radps / 1.5)
            } else {
                0.0
            };
            *vel_radps = (*vel_radps + ((torque - loss) / i_rotor) * dt).clamp(-200.0, 200.0);
            *pos_rad += *vel_radps * dt;
        }

        // 2. Solve every explicit coupled gear train using live Rapier reduced inertias so internal
        //    sync impulses strictly conserve generalized momentum (sum_i sync_imp_i * rho_i == 0).
        for train in &mut self.robot_physics.mechanics.trains {
            let w_sum = train.synchronize(&self.joints, |i| steps[i].inertia);
            if w_sum <= 1e-12 {
                continue;
            }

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
                params.bearing_stiction_nm * libm::tanh(train.root_vel / 1.5)
            } else {
                0.0
            };
            let q_net = q_motor - q_loss;

            for tj in &train.joints {
                let live_i = steps[tj.index].inertia;
                if tj.rho.abs() < 1e-9 {
                    continue;
                }
                let w = live_i * tj.rho * tj.rho;
                let share = w / w_sum;
                let j_eff = (q_net * share) / tj.rho;
                steps[tj.index].effort += j_eff * tj.efficiency.clamp(0.4, 1.0);

                if train.joints.len() > 1 {
                    let j_state = &self.joints[tj.index];
                    let dv = train.root_vel * tj.rho - j_state.velocity;
                    let dq = train.root_pos * tj.rho - j_state.position;
                    // Critically-damped internal constraint impulse locking gear train ratio.
                    let sync_imp = live_i * (0.85 * dv + (12.0 * dq * dt).clamp(-0.4, 0.4));
                    steps[tj.index].impulse += sync_imp;
                }
            }
        }

        for &(i, spring) in &self.robot_physics.mechanics.springs {
            let inertia = steps[i].inertia;
            let state = &self.joints[i];
            steps[i].impulse += spring.impulse(state.position, state.velocity, inertia, dt);
        }

        // 3. Passive joint damping & spring stiffness.
        for (j_idx, (spec, state)) in self.robot.joints.iter().zip(&self.joints).enumerate() {
            if spec.damping > 0.0 {
                let live_i = steps[j_idx].inertia;
                let decay = 1.0 - libm::exp(-(spec.damping / live_i.max(1e-7)) * dt);
                steps[j_idx].impulse -= live_i * state.velocity * decay;
            }
            if spec.stiffness > 0.0 {
                steps[j_idx].effort -= spec.stiffness * (state.position - spec.home_position);
            }
        }

        if !self.robot_physics.mechanics.meshes.is_empty()
            || !self.robot_physics.mechanics.chains.is_empty()
        {
            self.transmit_impulses(dt);
        }

        // 4. Apply equal-and-opposite torque impulses to both bodies.
        for (step, hinge) in self
            .robot_physics
            .mechanics
            .steps
            .iter()
            .zip(&self.robot_physics.hinges)
        {
            let impulse = step.effort * dt + step.impulse;
            if let Some(hinge) = hinge
                && impulse.is_finite()
                && impulse.abs() > 1e-12
            {
                hinge.apply_impulse(&mut self.engine.sim.bodies, impulse);
            }
        }
    }
}

impl PhysicsWorld {
    /// Difference between the loads on the two spans, in CAD chain order.
    pub fn chain_tensions_n(&self) -> impl Iterator<Item = f64> + '_ {
        self.robot_physics
            .mechanics
            .chains
            .iter()
            .map(|c| c.tension_n)
    }
}
