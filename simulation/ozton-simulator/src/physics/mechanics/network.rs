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
            .filter(|coupling| coupling.half_gap_rad > 0. || coupling.tension_radius_m.is_some())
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
