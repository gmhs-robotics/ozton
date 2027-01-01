//! Motors and encoders share one projection of each signed shaft train.
//! Rapier couples joints within an articulation. Drives with clearance and
//! trains split across articulations need separate transmission impulses.

use core::f64::consts::TAU;
mod coupling;
mod encoders;
mod network {
    use super::*;
    use crate::SimRobotSpec;
    impl MechanicalNetwork {
        pub(in crate::physics) fn compile(robot: &SimRobotSpec) -> Result<Self, crate::ModelError> {
            let joint_map: BTreeMap<&str, usize> = robot
                .joints
                .iter()
                .enumerate()
                .map(|(i, j)| (j.id.as_str(), i))
                .collect();

            let rigid = robot.transmission();
            let couplings: Vec<_> = robot
                .couplings
                .iter()
                .copied()
                .filter(|coupling| {
                    coupling.half_gap_rad > 0. || coupling.tension_radius_m.is_some()
                })
                .map(|coupling| ClearanceCoupling {
                    coupling,
                    tension_n: 0.,
                })
                .collect();
            let mut joint_motors: Vec<Vec<_>> = vec![Vec::new(); robot.joints.len()];
            let mut unassigned_motors = Vec::new();
            for m in &robot.motors {
                if !(1..=21).contains(&m.port) {
                    continue;
                }
                if let Some(jid) = &m.joint_id
                    && let Some(&ji) = joint_map.get(jid.as_str())
                {
                    joint_motors[ji].push(m);
                } else {
                    unassigned_motors.push((m.port, 0.0, 0.0));
                }
            }

            let mut trains = Vec::new();
            let mut joint_reflected_inertia = vec![0.; robot.joints.len()];
            let mut endpoints = vec![(0, 0.); robot.joints.len()];
            for members in rigid.groups().ok_or("Conflicting shaft ratios")? {
                let seed = members[0].index;
                if members.len() == 1
                    && joint_motors[seed].is_empty()
                    && !couplings
                        .iter()
                        .any(|c| c.coupling.joint_a == seed || c.coupling.joint_b == seed)
                {
                    continue;
                }
                let mut motors = Vec::new();
                for member in &members {
                    let ji = member.index;
                    endpoints[ji] = (trains.len(), member.ratio);
                    for motor in &joint_motors[ji] {
                        motors.push((motor.port, *member));
                        let profile = robot
                            .components
                            .motors
                            .get(&motor.id)
                            .copied()
                            .unwrap_or_default();
                        joint_reflected_inertia[ji] += profile.rotor_inertia(motor.gearset);
                    }
                }

                trains.push(GearTrain {
                    motors,
                    joints: members,
                    ..Default::default()
                });
            }
            Ok(Self {
                steps: vec![JointStep::default(); robot.joints.len()],
                endpoints,
                shafts: Vec::with_capacity(trains.len()),
                springs: vec![],
                trains,
                couplings,
                unassigned_motors,
                joint_reflected_inertia,
            })
        }
    }
}
mod transmission {
    //! Map impulse constraints between rigid shaft groups and the body's hinge coordinates.
    use super::*;

    pub(super) struct Shaft {
        inertia: f64,
        velocity: f64,
        impulse: f64,
    }

    impl PhysicsWorld {
        pub(super) fn transmit_impulses(&mut self, dt: f64) {
            let net = &mut self.robot_physics.mechanics;
            let endpoints = &net.endpoints;
            let shafts = &mut net.shafts;
            shafts.clear();
            for t in &net.trains {
                let inertia = t.inertia;
                let mut applied = 0.;
                for j in &t.joints {
                    let step = &net.steps[j.index];
                    applied += step.impulse * j.ratio;
                }
                shafts.push(Shaft {
                    inertia,
                    velocity: t.root_vel + applied / inertia,
                    impulse: 0.,
                });
            }
            // Alternating sweeps allow a chain of idlers to load the motor in this step.
            let count = net.couplings.len();
            for constraint in &mut net.couplings {
                constraint.tension_n = 0.;
            }
            for sweep in 0..self.engine.sim.integration_parameters.num_solver_iterations {
                for k in 0..count {
                    let index = if sweep % 2 == 0 { k } else { count - 1 - k };
                    let constraint = &mut net.couplings[index];
                    let coupling = constraint.coupling;
                    let (a, ra) = endpoints[coupling.joint_a];
                    let (b, rb) = endpoints[coupling.joint_b];
                    if a == b {
                        continue;
                    }
                    let ja = -coupling.ratio * ra;
                    let jb = rb;
                    let phase = self.joints[coupling.joint_b].position
                        - coupling.ratio * self.joints[coupling.joint_a].position;
                    let speed = ja * shafts[a].velocity + jb * shafts[b].velocity;
                    let (fa, fb) = if speed * ja * shafts[a].velocity >= 0. {
                        (1., coupling.efficiency)
                    } else {
                        (coupling.efficiency, 1.)
                    };
                    let inv = fa * ja * ja / shafts[a].inertia + fb * jb * jb / shafts[b].inertia;
                    let lambda = coupling.impulse(phase, speed, inv, dt);
                    if let Some(radius) = coupling.tension_radius_m {
                        constraint.tension_n += lambda / (dt * radius);
                    }
                    for (idx, jac) in [(a, ja * fa), (b, jb * fb)] {
                        let shaft = &mut shafts[idx];
                        shaft.impulse += lambda * jac;
                        shaft.velocity += lambda * jac / shaft.inertia;
                    }
                }
            }
            for (t, s) in net.trains.iter().zip(shafts) {
                for j in &t.joints {
                    let step = &mut net.steps[j.index];
                    step.impulse += s.impulse * (step.inertia * j.ratio) / s.inertia;
                }
            }
        }
    }
}
use std::collections::BTreeMap;

use super::PhysicsWorld;
use crate::spec::{ShaftCoupling, shafts::Member};

#[derive(Default)]
struct GearTrain {
    // Only split trains need a separate bearing and explicit ratio projection.
    bearings: Vec<rapier3d_f64::prelude::ImpulseJointHandle>,
    inertia: f64,
    root_pos: f64,
    root_vel: f64,
    native: Option<rapier3d_f64::prelude::MultibodyIndex>,
    has_flex: bool,
    bearing_torque: f64,
    applied_impulse: f64,
    sticking: Option<coupling::BearingFriction>,
    motors: Vec<(u8, Member)>,
    joints: Vec<Member>,
}

/// Reused for one substep. Body orientations and masses can change between steps.
#[derive(Clone, Copy, Default)]
struct JointStep {
    inertia: f64,
    impulse: f64,
    native_link: Option<usize>,
}

struct ClearanceCoupling {
    coupling: ShaftCoupling,
    tension_n: f64,
}
#[derive(Default)]
pub(super) struct MechanicalNetwork {
    steps: Vec<JointStep>,
    endpoints: Vec<(usize, f64)>,
    shafts: Vec<transmission::Shaft>,
    trains: Vec<GearTrain>,
    pub(super) springs: Vec<(usize, crate::components::spring::Spring)>,
    couplings: Vec<ClearanceCoupling>,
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
        let fidelity = self.robot.physics.fidelity;
        self.brain.limit_motors(
            &mut self.motors,
            self.robot.motors.len(),
            if fidelity.battery_simulation && fidelity.motor_current_limit {
                self.battery.current_a
            } else {
                0.
            },
            dt,
        );

        self.robot_physics
            .mechanics
            .step_free_motors(&mut self.motors, battery_v, dt, fidelity);
        let steps = &mut self.robot_physics.mechanics.steps;

        // Reflect shaft loads through signed ratios for the motor model.
        for train in &self.robot_physics.mechanics.trains {
            let w_sum = train.inertia;
            if w_sum <= 1e-12 {
                continue;
            }

            let damping_tot: f64 = train
                .motors
                .iter()
                .map(|&(port, shaft)| {
                    let m = &self.motors[usize::from(port - 1)];
                    m.back_emf_damping() * shaft.efficiency * shaft.ratio * shaft.ratio
                })
                .sum();
            let tau_mech = w_sum / damping_tot.max(1e-9);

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
                    shaft.efficiency
                } else {
                    1.
                };
                if train.bearings.is_empty() {
                    // Apply torque only at the actual motor. Rapier transmits
                    // the load through the coupled joint coordinates.
                    steps[shaft.index].impulse += m_tau * power_eff * dt;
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
                steps[tj.index].impulse += j_eff * tj.efficiency * dt;
            }
        }
    }

    pub(super) fn load_shafts(&mut self, dt: f64) {
        // Several device ticks can see the same Rapier state. Accumulate motor
        // torques on those ticks, but correct each constraint only once per solve.
        let steps = &mut self.robot_physics.mechanics.steps;
        for train in &self.robot_physics.mechanics.trains {
            if train.bearings.is_empty() || train.joints.len() < 2 || train.inertia <= 1e-12 {
                continue;
            }
            for member in &train.joints {
                let state = &self.joints[member.index];
                let step = &mut steps[member.index];
                let velocity_error = train.root_vel * member.ratio - state.velocity;
                let phase_error = train.root_pos * member.ratio - state.position;
                step.impulse += step.inertia * (velocity_error + phase_error / dt);
            }
        }
        for &(i, spring) in &self.robot_physics.mechanics.springs {
            let state = &self.joints[i];
            steps[i].impulse +=
                spring.impulse(state.position, state.velocity, steps[i].inertia, dt);
        }

        if !self.robot_physics.mechanics.couplings.is_empty() {
            self.transmit_impulses(dt);
        }

        let physics = &mut self.robot_physics;
        for train in &mut physics.mechanics.trains {
            if train.bearing_torque > 0. {
                train.applied_impulse = train
                    .joints
                    .iter()
                    .map(|member| physics.mechanics.steps[member.index].impulse * member.ratio)
                    .sum();
            }
        }
        let bodies = &mut self.engine.sim.bodies;
        for (step, hinge) in physics.mechanics.steps.iter_mut().zip(&physics.hinges) {
            let torque = std::mem::take(&mut step.impulse) / dt;
            if let Some(hinge) = hinge
                && torque.is_finite()
                && torque != 0.
            {
                let moment = bodies[hinge.parent].rotation() * hinge.axis * torque;
                for (handle, load) in [(hinge.parent, -moment), (hinge.child, moment)] {
                    let body = &mut bodies[handle];
                    physics
                        .saved_loads
                        .push((handle, body.user_force(), body.user_torque()));
                    body.add_torque(load, true);
                }
            }
        }
    }
}

impl PhysicsWorld {
    /// Difference between the loads on the two spans, in CAD chain order.
    pub fn chain_tensions_n(&self) -> impl Iterator<Item = f64> + '_ {
        self.robot_physics
            .mechanics
            .couplings
            .iter()
            .filter(|c| c.coupling.tension_radius_m.is_some())
            .map(|c| c.tension_n)
    }
}
