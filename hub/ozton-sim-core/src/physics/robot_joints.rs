//! Rapier joints for one robot’s local body graph.

use rapier3d_f64::prelude::{PhysicsWorld as RapierWorld, *};

use super::robot::RobotPhysics;
use crate::{JointKind, SimRobotSpec};

impl RobotPhysics {
    pub(super) fn build_joints(&mut self, sim: &mut RapierWorld, robot: &SimRobotSpec) {
        self.joints.clear();
        self.joint_init_rel_rot.clear();
        self.joint_positions.clear();
        self.joint_velocities.clear();
        for j in &robot.joints {
            let Some(&parent) = self.links.get(&j.parent_body) else {
                self.joints.push(None);
                self.joint_init_rel_rot.push(Rotation::IDENTITY);
                self.joint_positions.push(j.home_position);
                self.joint_velocities.push(0.0);
                continue;
            };
            let Some(&child) = self.links.get(&j.child_body) else {
                self.joints.push(None);
                self.joint_init_rel_rot.push(Rotation::IDENTITY);
                self.joint_positions.push(j.home_position);
                self.joint_velocities.push(0.0);
                continue;
            };
            let a1 = Vector::from(j.parent_anchor_m);
            let a2 = Vector::from(j.child_anchor_m);
            let q_p = sim.bodies[parent].position().rotation;
            let q_c = sim.bodies[child].position().rotation;
            self.joint_init_rel_rot
                .push((q_p.inverse() * q_c).normalize());
            let aligned_frames = |axis: [f64; 3], fallback: Vector| -> (Pose, Pose) {
                let ax1 = Vector::from(axis).normalize_or(fallback);
                let basis1 = Rotation::from_rotation_arc(Vector::X, ax1);
                let basis2 = (q_c.inverse() * q_p * basis1).normalize();
                (Pose::from_parts(a1, basis1), Pose::from_parts(a2, basis2))
            };
            let handle = match j.kind {
                JointKind::Revolute { axis, limits_rad } => {
                    let (f1, f2) = aligned_frames(axis, Vector::X);
                    let mut b = GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                        .local_frame1(f1)
                        .local_frame2(f2)
                        .contacts_enabled(crate::components::contact::enabled(
                            &robot.components.self_contacts,
                            &j.parent_body,
                            &j.child_body,
                        ));
                    if let Some([lo, hi]) = limits_rad {
                        b = b.limits(JointAxis::AngX, [lo, hi]);
                    }
                    Some(sim.insert_impulse_joint(parent, child, b))
                }
            };
            self.joints.push(handle);
            self.joint_positions.push(j.home_position);
            self.joint_velocities.push(0.0);
        }
    }
}
