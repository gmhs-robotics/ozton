//! Rapier joints for one robot’s local body graph.

use rapier3d_f64::prelude::{PhysicsWorld as RapierWorld, *};

use super::robot::RobotPhysics;
use crate::{JointKind, SimRobotSpec};

/// Immutable joint geometry, resolved once when the robot enters a world.
pub(super) struct Hinge {
    pub parent: RigidBodyHandle,
    pub child: RigidBodyHandle,
    pub axis: Vector,
    pub inverse_reference: Rotation,
    pub native: Option<MultibodyLinkId>,
    pub impulse: Option<ImpulseJointHandle>,
    pub armature: f64,
}

impl Hinge {
    pub fn inertia(&self, bodies: &RigidBodySet) -> f64 {
        let parent = &bodies[self.parent];
        let child = &bodies[self.child];
        let axis = parent.position().rotation * self.axis;
        let inv_p = axis.dot(parent.mass_properties().effective_world_inv_inertia * axis);
        let inv_c = axis.dot(child.mass_properties().effective_world_inv_inertia * axis);
        let inv = inv_p + inv_c;
        if inv > 1e-12 {
            (1.0 / inv).max(1e-6) + self.armature
        } else {
            1e-3
        }
    }

    pub fn apply_impulse(&self, bodies: &mut RigidBodySet, impulse: f64) {
        let axis = bodies[self.parent].position().rotation * self.axis;
        let torque = axis * impulse;
        bodies[self.child].apply_torque_impulse(torque, true);
        bodies[self.parent].apply_torque_impulse(-torque, true);
    }
}

impl RobotPhysics {
    pub(super) fn build_joints(
        &mut self,
        sim: &mut RapierWorld,
        robot: &SimRobotSpec,
        reference: &std::collections::BTreeMap<&str, Rotation>,
    ) {
        self.hinges.clear();
        self.joint_positions.clear();
        // Rapier 0.36 solves particle attachments against rigid solver slots.
        // A multibody link instead uses generalized velocity storage. Keep
        // the mount itself on impulse joints, including when it is the root.
        let mounts: std::collections::HashSet<_> = self
            .rubber_bands
            .values()
            .flat_map(|band| {
                sim.soft_bodies
                    .get(band.handle())
                    .expect("installed band")
                    .particle_attachments()
            })
            .map(|attachment| attachment.body)
            .collect();
        for j in &robot.joints {
            self.joint_positions.push(
                robot
                    .components
                    .start_joints_rad
                    .get(&j.id)
                    .copied()
                    .unwrap_or_default(),
            );
            let (Some(&parent), Some(&child)) = (
                self.links.get(&j.parent_body),
                self.links.get(&j.child_body),
            ) else {
                self.hinges.push(None);
                continue;
            };
            let q_p = reference[j.parent_body.as_str()];
            let q_c = reference[j.child_body.as_str()];
            let JointKind::Revolute { axis, limits_rad } = j.kind;
            let axis = Vector::from(axis).normalize_or(Vector::X);
            let basis1 = Rotation::from_rotation_arc(Vector::X, axis);
            let basis2 = (q_c.inverse() * q_p * basis1).normalize();
            let mut joint = GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                .local_frame1(Pose::from_parts(j.parent_anchor_m.into(), basis1))
                .local_frame2(Pose::from_parts(j.child_anchor_m.into(), basis2))
                .contacts_enabled(true);
            if let Some([lo, hi]) = limits_rad {
                joint = joint.limits(JointAxis::AngX, [lo, hi]);
            }
            // A loop-closing edge cannot be part of a reduced-coordinate tree.
            let native = if mounts.contains(&child) || mounts.contains(&parent) {
                None
            } else {
                sim.insert_multibody_joint(parent, child, joint.build())
            };
            let impulse = if native.is_none() {
                let damping = j.damping;
                if damping > 0. {
                    joint = joint
                        .motor_model(JointAxis::AngX, MotorModel::ForceBased)
                        .motor_velocity(JointAxis::AngX, 0., damping);
                }
                Some(sim.insert_impulse_joint(parent, child, joint))
            } else {
                None
            };

            self.hinges.push(Some(Hinge {
                parent,
                child,
                axis,
                impulse,
                native: native.map(|_| *sim.multibody_joints.rigid_body_link(child).unwrap()),
                armature: 0.,
                inverse_reference: (q_p.inverse() * q_c).normalize().inverse(),
            }));
        }
    }
}
