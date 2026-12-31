//! Transfer Ozton's external impulses to Rapier’s generalized velocities.
//! A multibody overwrites its links' velocities during forward kinematics.
//! Project only changes since the last solve, using Rapier's Jacobian and
//! factorized inertia. Restore native gear ratios after each external impulse sweep.
use rapier3d_f64::{
    na::{DVector, SVector},
    prelude::*,
};

use super::robot::RobotPhysics;
use crate::SimRobotSpec;

pub(super) struct Tree {
    id: MultibodyIndex,
    velocities: Vec<RigidBodyVelocity<f64>>,
    impulse: DVector<f64>,
}

impl RobotPhysics {
    pub(super) fn initialize_trees(&mut self, sim: &mut PhysicsWorld, robot: &SimRobotSpec) {
        // Resolve IDs after all joints are inserted. Merging trees renumbers links.
        for (i, h) in self.hinges.iter_mut().enumerate() {
            let Some(h) = h else { continue };
            let spec = &robot.joints[i];
            let mut spring = robot.components.springs.get(&spec.id).copied().unwrap_or(
                crate::components::spring::Spring {
                    stiffness_nm_per_rad: 0.,
                    damping_nm_s_per_rad: 0.,
                    rest_rad: 0.,
                },
            );
            let total = spec.stiffness + spring.stiffness_nm_per_rad;
            if total > 0. {
                spring.rest_rad = (spec.stiffness * spec.home_position
                    + spring.stiffness_nm_per_rad * spring.rest_rad)
                    / total;
                spring.stiffness_nm_per_rad = total;
            }
            if h.native.is_none() {
                // Impulse joint motors wrap their angular target. Evaluate
                // multi-turn springs in continuous shaft coordinates instead.
                if total > 0. || spring.damping_nm_s_per_rad > 0. {
                    self.mechanics.springs.push((i, spring));
                }
                continue;
            }
            let link = *sim.multibody_joints.rigid_body_link(h.child).unwrap();
            h.native = Some(link);
            let mb = sim
                .multibody_joints
                .get_multibody_mut(link.multibody)
                .unwrap();
            let j = mb.link_mut(link.id).unwrap();
            let dof = j.assembly_id();
            j.joint.apply_displacement(&[self.joint_positions[i]]);
            if total > 0. {
                j.joint
                    .set_spring(JointAxis::AngX as usize, total, spring.rest_rad);
            }
            mb.damping_mut()[dof] = spec.damping + spring.damping_nm_s_per_rad;
            if !self.trees.iter().any(|tree| tree.id == link.multibody) {
                self.trees.push(Tree {
                    id: link.multibody,
                    velocities: vec![Default::default(); mb.num_links()],
                    impulse: DVector::zeros(mb.ndofs()),
                });
            }
        }
        self.mechanics.couple(&self.hinges, &self.flex, sim);
        for (hinge, &rotor) in self
            .hinges
            .iter_mut()
            .zip(&self.mechanics.joint_reflected_inertia)
        {
            let Some(h) = hinge else { continue };
            if rotor <= 0. {
                continue;
            }
            if let Some(link) = h.native {
                h.armature = rotor;
                let mb = sim
                    .multibody_joints
                    .get_multibody_mut(link.multibody)
                    .unwrap();
                let dof = mb.link(link.id).unwrap().assembly_id();
                mb.armature_mut()[dof] = rotor;
            } else if h.child != self.chassis {
                // An impulse joint has no armature slot. Use an equivalent
                // thin rotor aligned to the shaft. Its two transverse moments
                // are I/2 each by the perpendicular axis theorem. An axial
                // moment alone violates the rigid inertia triangle inequality.
                let body = &mut sim.bodies[h.child];
                body.recompute_mass_properties_from_colliders(&sim.colliders);
                let m = body.mass_properties().local_mprops;
                let axis = h.inverse_reference * h.axis;
                let inertia = m.reconstruct_inertia_matrix()
                    + (Matrix::IDENTITY
                        + Matrix::from_cols(axis * axis.x, axis * axis.y, axis * axis.z))
                        * (rotor * 0.5);
                body.set_additional_mass_properties(
                    MassProperties::with_inertia_matrix(m.local_com, m.mass(), inertia),
                    true,
                );
            }
        }
        for &handle in self.links.values() {
            sim.bodies[handle].recompute_mass_properties_from_colliders(&sim.colliders);
        }
        for tree in &self.trees {
            let mb = sim.multibody_joints.get_multibody_mut(tree.id).unwrap();
            mb.forward_kinematics(&sim.bodies, true);
            mb.update_rigid_bodies(&mut sim.bodies, true);
            // Factorize once before the first motor impulse, then reuse the solver's factors.
            mb.dof_inverse_inertia(&sim.bodies);
        }
    }

    pub(super) fn capture(&mut self, sim: &PhysicsWorld) {
        for tree in &mut self.trees {
            for (v, link) in tree
                .velocities
                .iter_mut()
                .zip(sim.multibody_joints[tree.id].links())
            {
                *v = *sim.bodies[link.rigid_body_handle()].vels();
            }
        }
    }
    pub(super) fn project(&mut self, sim: &mut PhysicsWorld) {
        for tree in &mut self.trees {
            let mb = sim.multibody_joints.get_multibody_mut(tree.id).unwrap();
            let delta = &mut tree.impulse;
            if delta.len() != mb.ndofs() {
                delta.resize_vertically_mut(mb.ndofs(), 0.);
            }
            delta.fill(0.);
            let mut changed = false;
            for (base, link) in tree.velocities.iter().zip(mb.links()) {
                let b = &sim.bodies[link.rigid_body_handle()];
                let dv = *b.vels() - *base;
                if dv.is_zero() {
                    continue;
                }
                changed = true;
                let mass = b.mass_properties();
                let p = mass.effective_mass() * dv.linvel;
                let l = mass.effective_angular_inertia() * dv.angvel;
                let load = SVector::<f64, 6>::new(p.x, p.y, p.z, l.x, l.y, l.z);
                delta.gemv_tr(1., mb.body_jacobian(link.link_id()), &load, 1.);
            }
            if !changed {
                continue;
            }
            assert!(
                mb.inv_augmented_mass().solve_mut(delta),
                "singular articulated inertia"
            );
            self.mechanics
                .project_trains(tree.id, mb, delta.as_mut_slice());
            mb.generalized_velocity_mut().axpy(1., delta, 1.);
            for (base, link) in tree.velocities.iter_mut().zip(mb.links()) {
                let v = mb.body_jacobian(link.link_id()) * mb.generalized_velocity();
                let b = &mut sim.bodies[link.rigid_body_handle()];
                b.set_linvel(Vector::new(v[0], v[1], v[2]), true);
                b.set_angvel(Vector::new(v[3], v[4], v[5]), true);
                *base = *b.vels();
            }
        }
    }
}
