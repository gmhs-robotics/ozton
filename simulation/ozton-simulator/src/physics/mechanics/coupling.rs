//! Rigid transmissions share Rapier coordinates within one articulation.
use rapier3d_f64::prelude::{
    GenericJointBuilder, JointAxesMask, JointAxis, Multibody, MultibodyDofCoupling, MultibodyIndex,
    PhysicsWorld as RapierWorld,
};

use super::{super::robot_joints::Hinge, *};
impl MechanicalNetwork {
    pub(in crate::physics) fn couple(
        &mut self,
        hinges: &[Option<Hinge>],
        flex: &crate::physics::flex::Treads,
        sim: &mut RapierWorld,
    ) {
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

            train.has_flex = train.joints.iter().any(|member| {
                hinges[member.index]
                    .as_ref()
                    .is_some_and(|hinge| flex.mounted_on(sim, hinge.child))
            });
            let mb = sim
                .multibody_joints
                .get_multibody_mut(root.multibody)
                .unwrap();
            train.native = Some(root.multibody);
            for member in &train.joints {
                self.steps[member.index].native_link = link(member).map(|link| link.id);
            }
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
        &mut self,
        sim: &mut RapierWorld,
        motors: &[crate::motor::MotorState],
        enabled: bool,
    ) {
        for train in &mut self.trains {
            let torque = if enabled {
                train.friction_torque(motors)
            } else {
                0.
            };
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
            let Some(id) = train.native else { continue };
            let Some(multibody) = sim.multibody_joints.get_multibody_mut(id) else {
                continue;
            };
            // Rigid trains are solved entirely by Rapier, with friction referred
            // to the input shaft. Only flex treads have a second contact solve.
            if !train.has_flex {
                if let Some(dof) = self.steps[train.joints[0].index].dof(multibody) {
                    multibody.frictions_mut()[dof] = torque;
                }
                continue;
            }
            // Place each motor's dry friction on its own shaft where its rotor
            // armature lives, avoiding high mass-ratio PGS stalls across couplings.
            train.bearing_torque = torque;
            for member in &train.joints {
                if let Some(dof) = self.steps[member.index].dof(multibody) {
                    multibody.frictions_mut()[dof] = 0.;
                }
            }
            if enabled {
                for &(port, shaft) in &train.motors {
                    let Some(dof) = self.steps[shaft.index].dof(multibody) else {
                        continue;
                    };
                    multibody.frictions_mut()[dof] +=
                        motors[usize::from(port - 1)].friction_torque_nm();
                }
            }
        }
    }
}

pub(super) struct BearingFriction {
    used: f64,
    limit: f64,
}

impl BearingFriction {
    fn slip(&mut self, momentum: f64) -> f64 {
        let total = self.used + momentum;
        self.used = total.clamp(-self.limit, self.limit);
        total - self.used
    }
}

impl MechanicalNetwork {
    pub(in crate::physics) fn begin_flex(&mut self, sim: &RapierWorld, dt: f64) {
        for train in &mut self.trains {
            let Some(id) = train.native else { continue };
            let limit = train.bearing_torque * dt;
            if limit <= 0. || train.inertia <= 1e-12 {
                continue;
            }
            // Rapier already spent the kinetic friction budget on moving shafts.
            // An external load may have balanced part of the motor torque at
            // rest. Never turn that excess into a new impulse during projection.
            let body = &sim.multibody_joints[id];
            let Some(momentum) =
                train.momentum(body, &self.steps, body.generalized_velocity().as_slice())
            else {
                continue;
            };
            if momentum.abs() <= 1e-6 * train.inertia {
                train.sticking = Some(BearingFriction {
                    used: train.applied_impulse.clamp(-limit, limit),
                    limit,
                });
            }
        }
    }

    pub(in crate::physics) fn end_flex(&mut self) {
        for train in &mut self.trains {
            train.sticking = None;
        }
    }

    pub(in crate::physics) fn project_trains(
        &mut self,
        tree: MultibodyIndex,
        body: &Multibody,
        delta: &mut [f64],
    ) {
        for train in &mut self.trains {
            if !train.has_flex
                || train.native != Some(tree)
                || train.inertia <= 1e-12
                || (train.joints.len() == 1 && train.sticking.is_none())
            {
                continue;
            }
            // External contact impulses bypass Rapier's native gear rows.
            // Project their momentum in the same shaft coordinates as the encoders.
            let Some(mut momentum) = train.momentum(body, &self.steps, delta) else {
                continue;
            };
            if let Some(friction) = &mut train.sticking {
                momentum = friction.slip(momentum);
            }
            let velocity = momentum / train.inertia;
            for member in &train.joints {
                if let Some(dof) = self.steps[member.index].dof(body) {
                    delta[dof] = member.ratio * velocity;
                }
            }
        }
    }
}

impl JointStep {
    // Fixing the base during a joint preview shifts all assembly offsets.
    fn dof(&self, body: &Multibody) -> Option<usize> {
        Some(body.link(self.native_link?)?.assembly_id())
    }
}

impl GearTrain {
    fn momentum(&self, body: &Multibody, steps: &[JointStep], velocity: &[f64]) -> Option<f64> {
        self.joints
            .iter()
            .map(|member| {
                let step = &steps[member.index];
                Some(step.inertia * member.ratio * velocity[step.dof(body)?])
            })
            .sum()
    }

    fn friction_torque(&self, motors: &[crate::motor::MotorState]) -> f64 {
        self.motors
            .iter()
            .map(|&(port, shaft)| {
                motors[usize::from(port - 1)].friction_torque_nm() * shaft.ratio.abs()
            })
            .sum()
    }
}

#[test]
fn contact_sweeps_share_the_remaining_bearing_impulse() {
    for sign in [-1., 1.] {
        let mut bearing = BearingFriction {
            used: sign * 0.75,
            limit: 1.,
        };
        assert_eq!(bearing.slip(sign * 0.25), 0.);
        assert_eq!(bearing.slip(sign * 0.5), sign * 0.5);
        assert_eq!(bearing.slip(-sign * 1.5), 0.);
        assert_eq!(bearing.slip(-sign * 0.75), -sign * 0.25);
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
    assert_eq!(train.friction_torque(&motors), 0.);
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
        let expected = motors[0].friction_torque_nm() + 2. * motors[1].friction_torque_nm();
        assert!((train.friction_torque(&motors) - expected).abs() < 1e-12);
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
