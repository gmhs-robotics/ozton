use super::*;
use crate::SimRobotSpec;
impl MechanicalNetwork {
    pub(in crate::physics) fn compile(robot: &SimRobotSpec) -> Self {
        let joint_map: BTreeMap<&str, usize> = robot
            .joints
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.as_str(), i))
            .collect();

        let (rigid, meshes, chain_meshes) = robot.transmission();
        let chains: Vec<_> = chain_meshes
            .into_iter()
            .zip(robot.cad.iter().flat_map(|cad| &cad.chain_runs))
            .map(|(mesh, run)| ChainConstraint {
                mesh,
                radius: f64::from(run.drive.travel_per_rad()),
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
        for mut members in rigid.groups().expect("validated shaft ratios") {
            let seed = members[0].index;
            if members.len() == 1
                && joint_motors[seed].is_empty()
                && !chains.iter().any(|c| c.mesh.a == seed || c.mesh.b == seed)
                && !meshes.iter().any(|m| m.a == seed || m.b == seed)
            {
                continue;
            }
            let mut motors = Vec::new();
            for member in &mut members {
                let ji = member.index;
                endpoints[ji] = (trains.len(), member.ratio);
                member.efficiency = member.efficiency.clamp(0.35, 1.);
                for motor in &joint_motors[ji] {
                    motors.push((motor.port, *member));
                    let profile = robot
                        .components
                        .motors
                        .get(&motor.id)
                        .copied()
                        .unwrap_or_default();
                    joint_reflected_inertia[ji] += profile.rotor_inertia();
                }
            }

            trains.push(GearTrain {
                motors,
                joints: members,
                ..Default::default()
            });
        }
        Self {
            steps: vec![JointStep::default(); robot.joints.len()],
            endpoints,
            shafts: Vec::with_capacity(trains.len()),
            springs: vec![],
            trains,
            meshes,
            chains,
            unassigned_motors,
            joint_reflected_inertia,
        }
    }
}
