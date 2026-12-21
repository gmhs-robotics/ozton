//! General-purpose mechanical network solver: motors, shafts, gears, sprockets/chains,
//! rack-and-pinion, rigid & tension-only cables, pneumatic cylinders, and passive joint elements.
//!
//! Zero subsystem classification: whether a mechanical train drives wheels, an elevator,
//! an arm, a claw, a roller, or a flywheel, forces and torques transmit strictly through
//! its mechanical connections and Rapier solves all resulting rigid-body motion.

use core::f64::consts::TAU;
use std::collections::{BTreeMap, VecDeque};

use rapier3d_f64::prelude::*;

use super::{
    world::{hinge_angle, SEAT},
    PhysicsWorld,
};
use crate::spec::{ConnectionKind, JointKind, MechanicalNode, SimRobotSpec};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(super) enum NodeKey {
    Shaft(usize),
    Joint(usize),
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct ShaftRuntime {
    pub angle_rad: f64,
    pub omega_radps: f64,
}

#[derive(Clone, Debug)]
struct TrainMotor {
    port: u8,
    /// `omega_motor / v_root`
    rho: f64,
    /// Cumulative transmission efficiency from motor to root `(0, 1]`.
    efficiency: f64,
}

#[derive(Clone, Debug)]
struct TrainShaft {
    index: usize,
    rho: f64,
}

#[derive(Clone, Debug)]
struct TrainJoint {
    index: usize,
    /// `v_joint / v_root` (dimensionless for revolute, m/rad for prismatic driven by rotary root).
    rho: f64,
    /// Cumulative transmission efficiency `(0, 1]`.
    efficiency: f64,
    /// Effective inertia/mass of this joint along its DOF (kg*m^2 or kg).
    eff_inertia: f64,
}

#[derive(Clone, Debug)]
struct RigidTrain {
    root_pos: f64,
    root_vel: f64,
    motors: Vec<TrainMotor>,
    shafts: Vec<TrainShaft>,
    joints: Vec<TrainJoint>,
    shaft_inertia_reflected: f64,
    shaft_damping_reflected: f64,
    shaft_stiction_reflected: f64,
}

#[derive(Clone, Debug)]
struct TensionCable {
    node_a: NodeKey,
    node_b: NodeKey,
    ratio_b_per_a: f64,
    efficiency: f64,
    stiffness: f64,
    damping: f64,
}

#[derive(Default)]
pub(super) struct MechanicalNetwork {
    pub shafts: Vec<ShaftRuntime>,
    trains: Vec<RigidTrain>,
    cables: Vec<TensionCable>,
    /// Per-joint reflected inertia share from coupled motor/shaft trains (used by contact solver).
    pub joint_reflected_inertia: Vec<f64>,
}

impl MechanicalNetwork {
    pub fn compile(robot: &SimRobotSpec) -> Self {
        let shaft_map: BTreeMap<&str, usize> = robot
            .shafts
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.as_str(), i))
            .collect();
        let joint_map: BTreeMap<&str, usize> = robot
            .joints
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.as_str(), i))
            .collect();

        let resolve = |n: &MechanicalNode| -> Option<NodeKey> {
            match n {
                MechanicalNode::Shaft { id } => shaft_map.get(id.as_str()).copied().map(NodeKey::Shaft),
                MechanicalNode::Joint { id } => joint_map.get(id.as_str()).copied().map(NodeKey::Joint),
            }
        };

        // Precompute each joint's physical DOF inertia from its child body spec.
        let joint_dof_inertia: Vec<f64> = robot
            .joints
            .iter()
            .map(|j| {
                let child = robot.bodies.iter().find(|b| b.id == j.child_body);
                match j.kind {
                    JointKind::Prismatic { .. } | JointKind::Cylindrical { .. } => {
                        child.map_or(0.5, |b| b.mass_kg.max(0.05))
                    }
                    JointKind::Revolute { axis, .. } => {
                        let ax = Vector::from(axis).normalize_or(Vector::X);
                        child.map_or(0.001, |b| {
                            let i = b.inertia_diag_kg_m2;
                            (i[0] * ax.x * ax.x + i[1] * ax.y * ax.y + i[2] * ax.z * ax.z).max(0.0004)
                        })
                    }
                    JointKind::Fixed | JointKind::Spherical => 0.01,
                }
            })
            .collect();

        // Build adjacency list for rigid connections & collect unilateral tension-only cables.
        let mut adj: BTreeMap<NodeKey, Vec<(NodeKey, f64, f64)>> = BTreeMap::new();
        let mut cables = Vec::new();
        for i in 0..robot.shafts.len() {
            adj.entry(NodeKey::Shaft(i)).or_default();
        }
        for i in 0..robot.joints.len() {
            adj.entry(NodeKey::Joint(i)).or_default();
        }

        for conn in &robot.connections {
            let (Some(a), Some(b)) = (resolve(&conn.node_a), resolve(&conn.node_b)) else {
                continue;
            };
            let eff = conn.efficiency.clamp(0.4, 1.0);
            if let Some(ratio) = conn.kind.rigid_ratio_b_per_a() {
                adj.entry(a).or_default().push((b, ratio, eff));
                adj.entry(b).or_default().push((a, 1.0 / ratio, eff));
            } else if let ConnectionKind::Cable {
                ratio_b_per_a,
                tension_only: true,
                stiffness,
                damping,
            } = conn.kind
            {
                cables.push(TensionCable {
                    node_a: a,
                    node_b: b,
                    ratio_b_per_a,
                    efficiency: eff,
                    stiffness: stiffness.max(10.0),
                    damping: damping.max(0.0),
                });
            }
        }

        // Index motors by attached node.
        let mut node_motors: BTreeMap<NodeKey, Vec<u8>> = BTreeMap::new();
        for m in &robot.motors {
            if let Some(k) = resolve(&m.node)
                && (1..=21).contains(&m.port)
            {
                node_motors.entry(k).or_default().push(m.port);
            }
        }

        // Partition rigid graph into connected mechanical trains via BFS.
        let mut visited: BTreeMap<NodeKey, ()> = BTreeMap::new();
        let mut trains = Vec::new();
        let mut joint_reflected_inertia = vec![0.0; robot.joints.len()];

        // Prefer starting BFS from shafts (or joints with motors) for clean root coordinates.
        let mut seeds: Vec<NodeKey> = (0..robot.shafts.len()).map(NodeKey::Shaft).collect();
        seeds.extend((0..robot.joints.len()).map(NodeKey::Joint));

        for seed in seeds {
            if visited.contains_key(&seed) {
                continue;
            }
            let has_edges = adj.get(&seed).is_some_and(|e| !e.is_empty());
            let has_motor = node_motors.contains_key(&seed);
            // Skip isolated passive joints with no motors or connections (Rapier handles them natively).
            if matches!(seed, NodeKey::Joint(_)) && !has_edges && !has_motor {
                visited.insert(seed, ());
                continue;
            }

            let mut queue = VecDeque::new();
            let mut members: Vec<(NodeKey, f64, f64)> = Vec::new();
            visited.insert(seed, ());
            queue.push_back((seed, 1.0, 1.0));

            while let Some((cur, rho, eff)) = queue.pop_front() {
                members.push((cur, rho, eff));
                if let Some(neighbors) = adj.get(&cur) {
                    for &(nxt, edge_ratio, edge_eff) in neighbors {
                        if !visited.contains_key(&nxt) {
                            visited.insert(nxt, ());
                            queue.push_back((nxt, rho * edge_ratio, (eff * edge_eff).clamp(0.35, 1.0)));
                        }
                    }
                }
            }

            let mut motors = Vec::new();
            let mut shafts = Vec::new();
            let mut joints = Vec::new();
            let mut shaft_inertia_reflected = 0.0;
            let mut shaft_damping_reflected = 0.0;
            let mut shaft_stiction_reflected = 0.0;

            for (node, rho, eff) in members {
                if let Some(ports) = node_motors.get(&node) {
                    for &port in ports {
                        motors.push(TrainMotor {
                            port,
                            rho,
                            efficiency: eff,
                        });
                        // Reflect V5 motor armature + planetary cartridge rotor inertia (~0.00035 kg*m^2).
                        shaft_inertia_reflected += 0.00035 * rho * rho;
                    }
                }
                match node {
                    NodeKey::Shaft(si) => {
                        let s = &robot.shafts[si];
                        shafts.push(TrainShaft { index: si, rho });
                        shaft_inertia_reflected += s.inertia_kg_m2.max(1e-5) * rho * rho;
                        shaft_damping_reflected += s.damping_nm_s_per_rad.max(0.0) * rho * rho;
                        shaft_stiction_reflected += s.stiction_nm.max(0.0) * rho.abs();
                    }
                    NodeKey::Joint(ji) => {
                        joints.push(TrainJoint {
                            index: ji,
                            rho,
                            efficiency: eff,
                            eff_inertia: joint_dof_inertia[ji],
                        });
                    }
                }
            }

            if !joints.is_empty() {
                let share = shaft_inertia_reflected / joints.len() as f64;
                for j in &joints {
                    if j.rho.abs() > 1e-9 {
                        joint_reflected_inertia[j.index] = share / (j.rho * j.rho);
                    }
                }
            }

            trains.push(RigidTrain {
                root_pos: 0.0,
                root_vel: 0.0,
                motors,
                shafts,
                joints,
                shaft_inertia_reflected,
                shaft_damping_reflected,
                shaft_stiction_reflected,
            });
        }

        Self {
            shafts: vec![ShaftRuntime::default(); robot.shafts.len()],
            trains,
            cables,
            joint_reflected_inertia,
        }
    }

    pub fn shaft_state(&self, index: usize) -> Option<ShaftRuntime> {
        self.shafts.get(index).copied()
    }
}

impl PhysicsWorld {
    /// Sync every motor's shaft encoder and free shaft state from Rapier's solved joint positions/velocities.
    pub(super) fn sync_mechanical_encoders(&mut self) {
        for train in &mut self.engine.mechanics.trains {
            if !train.joints.is_empty() {
                let mut w_sum = 0.0;
                let mut pos_num = 0.0;
                let mut vel_num = 0.0;
                for tj in &train.joints {
                    if tj.rho.abs() < 1e-9 {
                        continue;
                    }
                    let j = &self.joints[tj.index];
                    let w = tj.eff_inertia * tj.rho * tj.rho;
                    w_sum += w;
                    pos_num += w * (j.position / tj.rho);
                    vel_num += w * (j.velocity / tj.rho);
                }
                if w_sum > 1e-12 {
                    train.root_pos = pos_num / w_sum;
                    train.root_vel = vel_num / w_sum;
                }
            }
            for ts in &train.shafts {
                if let Some(sh) = self.engine.mechanics.shafts.get_mut(ts.index) {
                    sh.angle_rad = train.root_pos * ts.rho;
                    sh.omega_radps = train.root_vel * ts.rho;
                }
            }
            for tm in &train.motors {
                if (1..=21).contains(&tm.port) {
                    let shaft_rev = (train.root_pos * tm.rho) / TAU;
                    let vel_rpm = (train.root_vel * tm.rho) * (60.0 / TAU);
                    self.motors[usize::from(tm.port - 1)].sync_shaft(shaft_rev, vel_rpm);
                }
            }
        }
    }

    /// Transmit motor torques, gear/sprocket/rack/cable efforts, pneumatic cylinder forces,
    /// passive joint forces, and field-element detents into Rapier rigid bodies.
    pub(super) fn step_mechanics(&mut self, dt: f64) {
        let battery_v = self.battery_v;
        let params = self.robot.physics;
        let eff_scale = (params.transmission_efficiency / 0.86).clamp(0.45, 1.15);

        // Collect per-joint generalized efforts to apply cleanly to Rapier.
        let mut joint_efforts = vec![0.0_f64; self.robot.joints.len()];
        let mut joint_sync_impulses = vec![0.0_f64; self.robot.joints.len()];

        // 1. Solve every connected rigid mechanical train uniformly.
        for train in &mut self.engine.mechanics.trains {
            if train.joints.is_empty() {
                // Free-spinning shaft/gear train (no Rapier joints attached).
                let i_eff = train
                    .shaft_inertia_reflected
                    .max(params.shaft_inertia_kg_m2 * 0.25)
                    .max(1e-4);
                let damping_tot: f64 = train
                    .motors
                    .iter()
                    .map(|tm| {
                        let m = &self.motors[usize::from(tm.port - 1)];
                        m.back_emf_damping() * (tm.efficiency * eff_scale).clamp(0.35, 1.0) * tm.rho * tm.rho
                    })
                    .sum();
                let tau_mech = i_eff / damping_tot.max(1e-9);
                let mut q_motor = 0.0;
                for tm in &train.motors {
                    let motor = &mut self.motors[usize::from(tm.port - 1)];
                    let motor_rpm = (train.root_vel * tm.rho) * (60.0 / TAU);
                    let m_tau = motor.compute_loaded_torque(motor_rpm, battery_v, dt, tau_mech);
                    let eff = (tm.efficiency * eff_scale).clamp(0.35, 1.0);
                    q_motor += m_tau * tm.rho * eff;
                }
                let stiction = (train.shaft_stiction_reflected + params.bearing_stiction_nm * 0.25)
                    * (train.root_vel / 1.5).tanh();
                let viscous = (train.shaft_damping_reflected + 0.002) * train.root_vel;
                let alpha = (q_motor - viscous - stiction) / i_eff;
                train.root_vel = (train.root_vel + alpha * dt).clamp(-200.0, 200.0);
                train.root_pos += train.root_vel * dt;
                continue;
            }

            // Coupled train with 1 or more Rapier joints (wheels, lifts, arms, claws, rollers, etc.).
            let mut w_sum = 0.0;
            let mut pos_num = 0.0;
            let mut vel_num = 0.0;
            for tj in &train.joints {
                if tj.rho.abs() < 1e-9 {
                    continue;
                }
                let j = &self.joints[tj.index];
                let w = tj.eff_inertia * tj.rho * tj.rho;
                w_sum += w;
                pos_num += w * (j.position / tj.rho);
                vel_num += w * (j.velocity / tj.rho);
            }
            if w_sum <= 1e-12 {
                continue;
            }
            train.root_pos = pos_num / w_sum;
            train.root_vel = vel_num / w_sum;

            let i_tot = w_sum + train.shaft_inertia_reflected.max(params.shaft_inertia_kg_m2 * 0.25);
            let damping_tot: f64 = train
                .motors
                .iter()
                .map(|tm| {
                    let m = &self.motors[usize::from(tm.port - 1)];
                    m.back_emf_damping() * (tm.efficiency * eff_scale).clamp(0.35, 1.0) * tm.rho * tm.rho
                })
                .sum();
            let tau_mech = i_tot / damping_tot.max(1e-9);

            let mut q_motor = 0.0;
            for tm in &train.motors {
                let motor = &mut self.motors[usize::from(tm.port - 1)];
                let motor_rpm = (train.root_vel * tm.rho) * (60.0 / TAU);
                let m_tau = motor.compute_loaded_torque(motor_rpm, battery_v, dt, tau_mech);
                let eff = (tm.efficiency * eff_scale).clamp(0.35, 1.0);
                let power_eff = if m_tau * (train.root_vel * tm.rho) >= 0.0 {
                    eff
                } else {
                    1.0 / eff.max(0.5)
                };
                q_motor += m_tau * tm.rho * power_eff.min(1.0);
            }

            let stiction_mag = train.shaft_stiction_reflected.max(params.bearing_stiction_nm * 0.5);
            let q_loss = train.shaft_damping_reflected * train.root_vel
                + stiction_mag * (train.root_vel / 1.5).tanh();
            let q_net = q_motor - q_loss;

            // Distribute net generalized effort across coupled joints & enforce kinematic synchronization.
            for tj in &train.joints {
                if tj.rho.abs() < 1e-9 {
                    continue;
                }
                let w = tj.eff_inertia * tj.rho * tj.rho;
                let share = w / w_sum;
                let j_eff = (q_net * share) / tj.rho;
                joint_efforts[tj.index] += j_eff * tj.efficiency.clamp(0.4, 1.0);

                if train.joints.len() > 1 {
                    let j_state = &self.joints[tj.index];
                    let dv = train.root_vel * tj.rho - j_state.velocity;
                    let dq = train.root_pos * tj.rho - j_state.position;
                    let live_i = joint_effective_inertia(
                        &self.engine.sim,
                        &self.engine.links,
                        &self.robot.joints[tj.index],
                    );
                    // Critically-damped impulse coupling enforcing rigid gear/chain sync across joints
                    // using live Rapier reduced inertia so light gears stay unconditionally stable.
                    let sync_imp = live_i * (0.35 * dv + (6.0 * dq * dt).clamp(-0.5, 0.5));
                    joint_sync_impulses[tj.index] += sync_imp;
                }
            }
        }

        // 2. Unilateral / tension-only cables (e.g. winch cables, multi-stage cascade rigging).
        for cable in &self.engine.mechanics.cables {
            let (qa, va) = self.read_node(cable.node_a);
            let (qb, vb) = self.read_node(cable.node_b);
            let stretch = cable.ratio_b_per_a * qa - qb;
            if stretch > 0.0 {
                let stretch_dot = cable.ratio_b_per_a * va - vb;
                let tension = (cable.stiffness * stretch + cable.damping * stretch_dot).max(0.0);
                if tension > 0.0 {
                    if let NodeKey::Joint(jb) = cable.node_b {
                        joint_efforts[jb] += tension * cable.efficiency;
                    }
                    if let NodeKey::Joint(ja) = cable.node_a {
                        joint_efforts[ja] -= tension * cable.ratio_b_per_a / cable.efficiency.max(0.4);
                    }
                }
            }
        }

        // 3. Pneumatic cylinders acting on their coupled Rapier joints.
        let reg_p = self.pneumatics.regulated_pressure_psi();
        for cyl in &mut self.pneumatics.cylinders {
            let Some(joint_id) = &cyl.spec.joint_id else {
                continue;
            };
            let Some(j_idx) = self.robot.joints.iter().position(|j| &j.id == joint_id) else {
                continue;
            };
            let pos = self.engine.joint_positions.get(j_idx).copied().unwrap_or(0.0);
            let vel = self.engine.joint_velocities.get(j_idx).copied().unwrap_or(0.0);
            let stroke = cyl.spec.stroke_m.max(1e-4);
            cyl.extension = (pos / stroke).clamp(0.0, 1.0);
            cyl.velocity_mps = vel;
            joint_efforts[j_idx] += cyl.axial_force_n(reg_p);
        }

        // 4. Passive joint damping (unconditionally stable exact exponential decay) & spring stiffness.
        for (j_idx, (spec, state)) in self.robot.joints.iter().zip(&self.joints).enumerate() {
            if spec.damping > 0.0 {
                let live_i = joint_effective_inertia(&self.engine.sim, &self.engine.links, spec);
                let decay = 1.0 - (-(spec.damping / live_i.max(1e-7)) * dt).exp();
                joint_sync_impulses[j_idx] -= live_i * state.velocity * decay;
            }
            if spec.stiffness > 0.0 {
                joint_efforts[j_idx] -= spec.stiffness * (state.position - spec.home_position);
            }
        }

        // 5. Apply all net joint impulses to Rapier rigid bodies (action + equal-and-opposite reaction).
        for (j_idx, j_spec) in self.robot.joints.iter().enumerate() {
            let total_imp = joint_efforts[j_idx] * dt + joint_sync_impulses[j_idx];
            if total_imp.is_finite() && total_imp.abs() > 1e-12 {
                apply_joint_impulse(&mut self.engine.sim, &self.engine.links, j_spec, total_imp);
            }
        }

        // 6. Field-element mechanical detents & cup-pin nest breakaway.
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

    fn read_node(&self, key: NodeKey) -> (f64, f64) {
        match key {
            NodeKey::Shaft(si) => self
                .engine
                .mechanics
                .shaft_state(si)
                .map_or((0.0, 0.0), |s| (s.angle_rad, s.omega_radps)),
            NodeKey::Joint(ji) => self
                .joints
                .get(ji)
                .map_or((0.0, 0.0), |j| (j.position, j.velocity)),
        }
    }
}

fn joint_effective_inertia(
    sim: &rapier3d_f64::prelude::PhysicsWorld,
    links: &BTreeMap<String, RigidBodyHandle>,
    j_spec: &crate::spec::JointSpec,
) -> f64 {
    let (Some(&ph), Some(&ch)) = (links.get(&j_spec.parent_body), links.get(&j_spec.child_body))
    else {
        return 1e-3;
    };
    let pb = &sim.bodies[ph];
    let cb = &sim.bodies[ch];
    let p_rot = pb.position().rotation;
    match j_spec.kind {
        JointKind::Revolute { axis, .. } => {
            let ax = p_rot * Vector::from(axis).normalize_or(Vector::X);
            let inv_p = ax.dot(pb.mass_properties().effective_world_inv_inertia * ax);
            let inv_c = ax.dot(cb.mass_properties().effective_world_inv_inertia * ax);
            let inv = inv_p + inv_c;
            if inv > 1e-12 { (1.0 / inv).max(1e-6) } else { 1e-3 }
        }
        JointKind::Prismatic { .. } | JointKind::Cylindrical { .. } => {
            let inv = pb.mass_properties().effective_inv_mass.x
                + cb.mass_properties().effective_inv_mass.x;
            if inv > 1e-12 { (1.0 / inv).max(1e-3) } else { 0.25 }
        }
        JointKind::Fixed | JointKind::Spherical => 1e-3,
    }
}

fn apply_joint_impulse(
    sim: &mut rapier3d_f64::prelude::PhysicsWorld,
    links: &BTreeMap<String, RigidBodyHandle>,
    j_spec: &crate::spec::JointSpec,
    impulse: f64,
) {
    let (Some(&ph), Some(&ch)) = (links.get(&j_spec.parent_body), links.get(&j_spec.child_body))
    else {
        return;
    };
    let p_rot = sim.bodies[ph].position().rotation;
    match j_spec.kind {
        JointKind::Prismatic { axis, .. } | JointKind::Cylindrical { axis, .. } => {
            let ax_w = p_rot * Vector::from(axis).normalize_or(Vector::Z);
            let imp = ax_w * impulse;
            let anchor = sim.bodies[ch]
                .position()
                .transform_point(j_spec.child_anchor_m.into());
            sim.bodies[ch].apply_impulse_at_point(imp, anchor, true);
            sim.bodies[ph].apply_impulse_at_point(-imp, anchor, true);
        }
        JointKind::Revolute { axis, .. } => {
            let ax_w = p_rot * Vector::from(axis).normalize_or(Vector::X);
            let imp = ax_w * impulse;
            sim.bodies[ch].apply_torque_impulse(imp, true);
            sim.bodies[ph].apply_torque_impulse(-imp, true);
        }
        JointKind::Fixed | JointKind::Spherical => {}
    }
}
