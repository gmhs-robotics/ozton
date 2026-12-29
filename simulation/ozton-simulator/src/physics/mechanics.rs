//! Motors and encoders share one projection of each signed shaft train.
//! Rapier couples joints within an articulation. Drives with clearance and
//! trains split across articulations need separate transmission impulses.

use core::f64::consts::TAU;
mod coupling;
mod encoders;
mod network;
mod transmission;
use std::collections::BTreeMap;

use super::PhysicsWorld;
use crate::{components::gear::GearMesh, spec::shafts::Member};

#[derive(Default)]
struct GearTrain {
    // Only split trains need a separate bearing and explicit ratio projection.
    bearings: Vec<rapier3d_f64::prelude::ImpulseJointHandle>,
    inertia: f64,
    root_pos: f64,
    root_vel: f64,
    motors: Vec<(u8, Member)>,
    joints: Vec<Member>,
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
    pub(super) springs: Vec<(usize, crate::components::spring::Spring)>,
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

        self.robot_physics
            .mechanics
            .step_free_motors(&mut self.motors, battery_v, dt, fidelity);
        let steps = &mut self.robot_physics.mechanics.steps;
        for step in steps.iter_mut() {
            step.effort = 0.;
            step.impulse = 0.;
        }

        // Reflect shaft loads through signed ratios for the motor model.
        for train in &self.robot_physics.mechanics.trains {
            let w_sum = train.inertia;
            if w_sum <= 1e-12 {
                continue;
            }

            // The live bodies already include the rotors. Apply the inertia floor once.
            let i_tot = w_sum.max(params.shaft_inertia_kg_m2);
            let damping_tot: f64 = train
                .motors
                .iter()
                .map(|&(port, shaft)| {
                    let m = &self.motors[usize::from(port - 1)];
                    m.back_emf_damping()
                        * (shaft.efficiency * eff_scale).clamp(0.35, 1.0)
                        * shaft.ratio
                        * shaft.ratio
                })
                .sum();
            let tau_mech = i_tot / damping_tot.max(1e-9);

            let mut q_motor = 0.0;
            for &(port, shaft) in &train.motors {
                let motor = &mut self.motors[usize::from(port - 1)];
                let speed = train.root_vel * shaft.ratio;
                let motor_rpm = speed * (60.0 / TAU);
                let m_tau = motor.compute_loaded_torque_with_fidelity(
                    motor_rpm,
                    battery_v,
                    dt,
                    tau_mech,
                    fidelity.thermal_simulation,
                    fidelity.motor_current_limit,
                );
                // Efficiency reduces driving torque. Braking never amplifies it.
                let power_eff = if m_tau * speed >= 0.0 {
                    (shaft.efficiency * eff_scale).clamp(0.35, 1.0)
                } else {
                    1.
                };
                if train.bearings.is_empty() {
                    // Apply torque only at the actual motor. Rapier transmits
                    // the load through the coupled joint coordinates.
                    steps[shaft.index].effort += m_tau * power_eff;
                } else {
                    q_motor += m_tau * shaft.ratio * power_eff;
                }
            }

            if train.bearings.is_empty() {
                continue;
            }
            // Split trains span different Rapier trees or impulse joints.
            for tj in &train.joints {
                let live_i = steps[tj.index].inertia;
                if tj.ratio.abs() < 1e-9 {
                    continue;
                }
                let w = live_i * tj.ratio * tj.ratio;
                let share = w / w_sum;
                let j_eff = (q_motor * share) / tj.ratio;
                steps[tj.index].effort += j_eff * tj.efficiency.clamp(0.4, 1.0);

                if train.joints.len() > 1 {
                    let j_state = &self.joints[tj.index];
                    let dv = train.root_vel * tj.ratio - j_state.velocity;
                    let dq = train.root_pos * tj.ratio - j_state.position;
                    // Project velocities to their inertia-weighted common
                    // shaft. Correct phase once over the next contact interval.
                    let interval = fidelity.resolution().contacts.interval_ms() as f64
                        * super::PHYSICS_TICK.as_secs_f64();
                    let sync_imp = live_i * (dv + dq / interval);
                    steps[tj.index].impulse += sync_imp;
                }
            }
        }

        for &(i, spring) in &self.robot_physics.mechanics.springs {
            let state = &self.joints[i];
            steps[i].impulse +=
                spring.impulse(state.position, state.velocity, steps[i].inertia, dt);
        }

        if !self.robot_physics.mechanics.meshes.is_empty()
            || !self.robot_physics.mechanics.chains.is_empty()
        {
            self.transmit_impulses(dt);
        }

        // Apply equal-and-opposite torque impulses to both bodies.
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
