use std::collections::VecDeque;

use super::*;
use crate::{
    components::gear::Gear,
    spec::{ConnectionKind, SimRobotSpec},
};
impl MechanicalNetwork {
    pub(in crate::physics) fn compile(robot: &SimRobotSpec) -> Self {
        let joint_map: BTreeMap<&str, usize> = robot
            .joints
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.as_str(), i))
            .collect();

        let mut adj: Vec<Vec<(usize, f64, f64)>> = vec![Vec::new(); robot.joints.len()];
        let mut meshes = Vec::new();
        let mut chains: Vec<_> = robot
            .cad
            .iter()
            .flat_map(|cad| &cad.chain_runs)
            .map(|run| {
                let [a, b] = run.joints;
                let radius = f64::from(run.drive.travel_per_rad());
                ChainConstraint {
                    mesh: GearMesh {
                        a,
                        b,
                        ratio: run.signs[0] * run.signs[1],
                        half_gap: f64::from(run.drive.slack()) / radius,
                        efficiency: 1.,
                    },
                    radius,
                    tension_n: 0.,
                }
            })
            .collect();
        for conn in &robot.connections {
            let (Some(&a), Some(&b)) = (
                joint_map.get(conn.joint_a.as_str()),
                joint_map.get(conn.joint_b.as_str()),
            ) else {
                continue;
            };
            let eff = conn.efficiency.clamp(0.4, 1.0);
            if let Some(ratio) = conn.kind.signed_ratio_b_per_a() {
                // Replace an existing CAD mate rather than solving it a second
                // time as a rigid gear. Preserve the specified efficiency.
                if let Some(chain) = chains
                    .iter_mut()
                    .find(|c| (c.mesh.a == a && c.mesh.b == b) || (c.mesh.a == b && c.mesh.b == a))
                {
                    chain.mesh.efficiency = eff;
                    if let ConnectionKind::Chain { slack_rad, .. } = conn.kind {
                        chain.mesh.half_gap = slack_rad * 0.5;
                    }
                    continue;
                }
                let half_gap = match conn.kind {
                    ConnectionKind::GearRelation { .. } => {
                        Gear::half_gap(&robot.components.gears, conn, ratio)
                    }
                    ConnectionKind::Chain { slack_rad, .. } => {
                        crate::components::mechanical::chain::Chain { slack_rad }.half_gap()
                    }
                };
                if half_gap > 0.0 {
                    meshes.push(GearMesh {
                        a,
                        b,
                        ratio,
                        half_gap,
                        efficiency: eff,
                    });
                    continue;
                }
                adj[a].push((b, ratio, eff));
                adj[b].push((a, 1.0 / ratio, eff));
            }
        }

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

        let mut visited = vec![false; robot.joints.len()];
        let mut trains = Vec::new();
        let mut joint_reflected_inertia = vec![0.0; robot.joints.len()];

        for seed in 0..robot.joints.len() {
            if visited[seed] {
                continue;
            }
            let has_edges = !adj[seed].is_empty();
            let has_motor = !joint_motors[seed].is_empty();
            if !has_edges
                && !has_motor
                && !chains.iter().any(|c| c.mesh.a == seed || c.mesh.b == seed)
                && !meshes.iter().any(|m| m.a == seed || m.b == seed)
            {
                visited[seed] = true;
                continue;
            }

            let mut queue = VecDeque::new();
            let mut members = Vec::new();
            visited[seed] = true;
            queue.push_back((seed, 1.0_f64, 1.0_f64));

            while let Some((cur, rho, eff)) = queue.pop_front() {
                members.push((cur, rho, eff));
                for &(nxt, edge_ratio, edge_eff) in &adj[cur] {
                    if !visited[nxt] {
                        visited[nxt] = true;
                        queue.push_back((nxt, rho * edge_ratio, (eff * edge_eff).clamp(0.35, 1.0)));
                    }
                }
            }

            let mut motors = Vec::new();
            let mut joints = Vec::new();
            let mut rotor_inertia_reflected = 0.0;

            for (ji, rho, eff) in members {
                for motor in &joint_motors[ji] {
                    motors.push(TrainMotor {
                        port: motor.port,
                        rho,
                        efficiency: eff,
                    });
                    let profile = robot
                        .components
                        .motors
                        .get(&motor.id)
                        .copied()
                        .unwrap_or_default();
                    rotor_inertia_reflected += profile.rotor_inertia() * rho * rho;
                }
                joints.push(TrainJoint {
                    index: ji,
                    rho,
                    efficiency: eff,
                });
            }

            if !joints.is_empty() && rotor_inertia_reflected > 0.0 {
                let share = rotor_inertia_reflected / joints.len() as f64;
                for j in &joints {
                    if j.rho.abs() > 1e-9 {
                        joint_reflected_inertia[j.index] = share / (j.rho * j.rho);
                    }
                }
            }

            trains.push(GearTrain {
                root_pos: 0.0,
                root_vel: 0.0,
                motors,
                joints,
            });
        }

        let mut endpoints = vec![(0, 0.); robot.joints.len()];
        for (index, train) in trains.iter().enumerate() {
            for joint in &train.joints {
                endpoints[joint.index] = (index, joint.rho);
            }
        }
        Self {
            steps: vec![JointStep::default(); robot.joints.len()],
            endpoints,
            shafts: Vec::with_capacity(trains.len()),
            springs: robot
                .joints
                .iter()
                .enumerate()
                .filter_map(|(i, j)| robot.components.springs.get(&j.id).map(|s| (i, *s)))
                .collect(),
            trains,
            meshes,
            chains,
            unassigned_motors,
            joint_reflected_inertia,
        }
    }
}
