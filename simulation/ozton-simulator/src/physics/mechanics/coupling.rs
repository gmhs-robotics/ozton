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
                let h = hinges[train.joints[0].index]
                    .as_ref()
                    .expect("validated joint");
                let bearing = GenericJointBuilder::new(JointAxesMask::empty())
                    .local_axis1(h.axis)
                    .local_axis2(h.inverse_reference * h.axis)
                    .motor_velocity(JointAxis::AngX, 0., f64::MAX)
                    .motor_max_force(JointAxis::AngX, 0.)
                    .contacts_enabled(true);
                train.bearing = Some(sim.insert_impulse_joint(h.parent, h.child, bearing));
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
        torque: f64,
    ) {
        for train in &self.trains {
            if let Some(id) = train.bearing {
                sim.impulse_joints
                    .get_mut(id, true)
                    .unwrap()
                    .data
                    .set_motor_max_force(JointAxis::AngX, torque);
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
