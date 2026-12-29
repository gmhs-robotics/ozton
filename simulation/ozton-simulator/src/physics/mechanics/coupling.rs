//! Rigid transmissions share Rapier coordinates within one articulation.
use rapier3d_f64::prelude::{
    GenericJointBuilder, JointAxesMask, JointAxis, MultibodyDofCoupling,
    PhysicsWorld as RapierWorld,
};

use super::{super::robot_joints::Hinge, *};
impl MechanicalNetwork {
    pub(in crate::physics) fn couple(&mut self, hinges: &[Option<Hinge>], sim: &mut RapierWorld) {
        let axis = JointAxis::AngX as usize;
        for train in &mut self.trains {
            let link = |j: &Member| hinges[j.index].as_ref()?.native;
            let root = link(&train.joints[0]);
            let Some(root) = root.filter(|root| {
                train
                    .joints
                    .iter()
                    .all(|j| link(j).is_some_and(|l| l.multibody == root.multibody))
            }) else {
                // A zero-speed constraint with a finite torque limit is a dry
                // bearing. It can stick at rest and slip under an external load.
                // Keep it independent of the hinge's viscous damper.
                for j in &train.joints {
                    let h = hinges[j.index].as_ref().expect("validated joint");
                    let bearing = GenericJointBuilder::new(JointAxesMask::empty())
                        .local_axis1(h.axis)
                        .local_axis2(h.inverse_reference * h.axis)
                        .motor_velocity(JointAxis::AngX, 0., f64::MAX)
                        .motor_max_force(JointAxis::AngX, 0.)
                        .contacts_enabled(true);
                    train
                        .bearings
                        .push(sim.insert_impulse_joint(h.parent, h.child, bearing));
                }
                // The impulse solver distributes torque across this train.
                // Preserve the total rotor inertia in the same coordinates.
                let inertia: f64 = train
                    .joints
                    .iter()
                    .map(|j| self.joint_reflected_inertia[j.index] * j.ratio * j.ratio)
                    .sum();
                for j in &train.joints {
                    self.joint_reflected_inertia[j.index] =
                        inertia / train.joints.len() as f64 / (j.ratio * j.ratio);
                }
                continue;
            };

            let mb = sim
                .multibody_joints
                .get_multibody_mut(root.multibody)
                .unwrap();
            for j in &train.joints[1..] {
                let other = link(j).unwrap();
                mb.add_dof_coupling(MultibodyDofCoupling {
                    link1: root.id,
                    link2: other.id,
                    dof1: 0,
                    dof2: 0,
                    axis1: axis,
                    axis2: axis,
                    coeff: j.ratio,
                    offset: 0.,
                });
            }
        }
    }

    pub(in crate::physics) fn set_bearing_friction(
        &self,
        hinges: &[Option<Hinge>],
        sim: &mut RapierWorld,
        motors: &[crate::motor::MotorState],
        bearing: Option<f64>,
    ) {
        for train in &self.trains {
            let torque = bearing.map_or(0., |loss| train.friction_torque(motors, loss));
            // Split trains distribute rotor inertia over their members. Share the
            // same input torque budget so every member can stick during a solve.
            if !train.bearings.is_empty() {
                for (&id, member) in train.bearings.iter().zip(&train.joints) {
                    let share = torque / (train.joints.len() as f64 * member.ratio.abs());
                    sim.impulse_joints
                        .get_mut(id, true)
                        .unwrap()
                        .data
                        .set_motor_max_force(JointAxis::AngX, share);
                }
                continue;
            }
            // The catalog loss is referred to the train's input shaft, once.
            let root = hinges[train.joints[0].index]
                .as_ref()
                .unwrap()
                .native
                .unwrap();
            let mb = sim
                .multibody_joints
                .get_multibody_mut(root.multibody)
                .unwrap();
            let dof = mb.link(root.id).unwrap().assembly_id();
            mb.frictions_mut()[dof] = torque;
        }
    }
}

impl GearTrain {
    /// Reflect motor losses to the input shaft. A fitted motor's share of
    /// the bearing loss is already included in its installed friction.
    fn friction_torque(&self, motors: &[crate::motor::MotorState], bearing: f64) -> f64 {
        if self.motors.is_empty() {
            return bearing;
        }
        let share = bearing / self.motors.len() as f64;
        self.motors
            .iter()
            .map(|&(port, shaft)| {
                let motor = &motors[usize::from(port - 1)];
                let extra = if motor.has_installed_friction() {
                    0.
                } else {
                    share
                };
                motor.friction_torque_nm() * shaft.ratio.abs() + extra
            })
            .sum()
    }
}

#[test]
fn opposing_gears_add_friction_without_counting_installed_drag_twice() {
    use crate::motor::{MotorGearset, MotorProfile, MotorState};
    let mut motors = [
        MotorState::new(MotorGearset::Green),
        MotorState::new(MotorGearset::Blue),
    ];
    let mut train = GearTrain::default();
    let bearing = 0.01;
    assert_eq!(train.friction_torque(&motors, bearing), bearing);
    for (index, ratio) in [1., -2.].into_iter().enumerate() {
        train.motors.push((
            index as u8 + 1,
            Member {
                index,
                ratio,
                efficiency: 1.,
            },
        ));
    }
    for fitted in 0..=motors.len() {
        let expected = motors[0].friction_torque_nm()
            + 2. * motors[1].friction_torque_nm()
            + bearing * (2 - fitted) as f64 / 2.;
        assert!((train.friction_torque(&motors, bearing) - expected).abs() < 1e-12);
        if let Some(motor) = motors.get_mut(fitted) {
            motor.configure(
                MotorProfile {
                    friction_current_a: Some(0.2),
                    ..Default::default()
                },
                &Default::default(),
            );
        }
    }
}
