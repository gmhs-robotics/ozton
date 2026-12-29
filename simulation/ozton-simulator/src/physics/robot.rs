//! Robot-local Rapier handles and bindings in an existing physics scene.

use std::collections::BTreeMap;

use rapier3d_f64::prelude::{PhysicsWorld as RapierWorld, *};

use super::{
    contact_materials::robot_collider_material,
    contacts::AnisotropicCollider,
    mechanics::MechanicalNetwork,
    world::{ROBOT, pose},
};
use crate::{ColliderSurface, SimRobotSpec, components::mechanical::rubber_band::InstalledBand};

#[derive(Default)]
pub(super) struct RobotPhysics {
    /// Installed handle, source body index and source collider index.
    pub(super) colliders: Vec<(ColliderHandle, usize, usize)>,
    pub chassis: RigidBodyHandle,
    pub links: BTreeMap<String, RigidBodyHandle>,
    pub trees: Vec<super::articulation::Tree>,
    pub hinges: Vec<Option<super::robot_joints::Hinge>>,
    pub slides: BTreeMap<String, ImpulseJointHandle>,
    pub joint_positions: Vec<f64>,
    pub mechanics: MechanicalNetwork,
    pub cables: BTreeMap<String, crate::components::mechanical::cable::InstalledCable>,
    pub saved_loads: Vec<(RigidBodyHandle, Vector, Vector)>,
    pub rubber_bands: BTreeMap<String, InstalledBand>,
    pub flex: super::flex::Treads,
    pub wheel_colliders: Vec<AnisotropicCollider>,
    pub fits: super::interfaces::Fits,
    pub sensors: super::sensors::Sampling,

    pub slip_left_mps: f64,
    pub slip_right_mps: f64,
}

impl RobotPhysics {
    pub(super) fn insert(
        sim: &mut RapierWorld,
        robot: &SimRobotSpec,
        start: (f64, f64, f64),
        hulls: &mut ozton_rigid_body::HullCache,
    ) -> Self {
        let mut physics = Self::default();
        let origin = Pose::from_parts(
            Vector::new(start.0, start.1, 0.0),
            Rotation::from_rotation_z(start.2),
        );
        // Rapier rejects same-body pairs. All independently moving links can touch.

        let mut chassis = None;
        let mut reference = BTreeMap::new();
        for (body_index, structure) in robot.structures().enumerate() {
            let link = structure.body;
            let handle = sim.insert_body(structure.build(origin));
            reference.insert(link.id.as_str(), sim.bodies[handle].position().rotation);
            if link.is_chassis {
                chassis = Some(handle);
            }
            physics.links.insert(link.id.clone(), handle);
            for (index, c) in link.colliders.iter().enumerate() {
                // The chain mass is already in the carrier inertia. Never
                // double-count its fixed decomposition with moving links.
                if robot.cad.as_ref().is_some_and(|cad| {
                    cad.chain_runs
                        .iter()
                        .any(|run| run.carrier == link.id && run.occurrence == c.occurrence)
                }) {
                    continue;
                }
                let flex = robot
                    .components
                    .flex_wheels
                    .get(&crate::components::wheel::FlexWheel::key(&c.occurrence));
                let is_aniso =
                    flex.is_none() && matches!(c.surface, ColliderSurface::AnisotropicWheel { .. });
                let cb = robot_collider_material(
                    hulls
                        .builder(&c.shape, pose(c.local_pos_m, c.local_quat_xyzw))
                        .expect("validated collision geometry")
                        .restitution(c.restitution)
                        .density(0.0)
                        .sensor(c.is_sensor),
                    ROBOT,
                    if flex.is_some() {
                        c.material.unwrap_or(crate::engineering::surfaces::FLEX)
                    } else {
                        c.contact_material()
                    },
                    is_aniso,
                    c.optically_clear,
                );
                let col_h = sim.insert_collider(cb, Some(handle));
                physics.colliders.push((col_h, body_index, index));
                if let Some(wheel) = flex
                    && let crate::ColliderShape::Cylinder {
                        radius_m,
                        half_height_m,
                    } = c.shape
                {
                    physics.flex.insert(
                        col_h,
                        c.occurrence.clone(),
                        wheel.tread(radius_m, 2. * half_height_m),
                        robot
                            .components
                            .wheels
                            .get(&link.id)
                            .copied()
                            .unwrap_or_default(),
                    );
                }
            }
        }
        physics.chassis = chassis.unwrap_or_else(|| {
            let handle = sim.insert_body(RigidBodyBuilder::dynamic().pose(origin).can_sleep(false));
            physics.links.insert("chassis".into(), handle);
            handle
        });
        physics.update_mass(sim, robot);
        physics.mechanics = MechanicalNetwork::compile(robot);
        physics.bind_wheels(sim, robot);
        physics.fits =
            super::interfaces::Fits::build(sim, robot, &physics.links, &physics.colliders);

        for (id, slide) in &robot.components.slides {
            let handle = slide.install(robot, &physics.links, sim);
            physics.slides.insert(id.clone(), handle);
        }
        for (id, transform) in robot.starting_poses().expect("validated starting pose") {
            sim.bodies[physics.links[&id]].set_position(origin * transform, true);
        }
        physics.install_supported_band_loops(robot, sim);
        physics.install_rubber_bands(robot, sim);
        physics.build_joints(sim, robot, &reference);
        physics.initialize_trees(sim, robot);
        for (id, cable) in &robot.components.cables {
            let line = crate::components::mechanical::cable::InstalledCable::new(
                cable,
                robot,
                &physics.links,
            );
            physics.cables.insert(id.clone(), line);
        }
        physics
    }

    fn bind_wheels(&mut self, sim: &RapierWorld, robot: &SimRobotSpec) {
        for &(collider, body_index, index) in &self.colliders {
            let link = &robot.bodies[body_index];
            let ColliderSurface::AnisotropicWheel {
                kind,
                spin_axis_local,
                ..
            } = link.colliders[index].surface
            else {
                continue;
            };
            if !super::contact_materials::is_wheel(&sim.colliders[collider]) {
                continue;
            }
            let parent_body = robot
                .joints
                .iter()
                .find(|j| j.child_body == link.id)
                .and_then(|j| self.links.get(&j.parent_body).copied());
            let wheel = robot
                .components
                .wheels
                .get(&link.id)
                .copied()
                .unwrap_or_default();
            self.wheel_colliders.push(AnisotropicCollider {
                collider,
                body: self.links[&link.id],
                parent_body,
                rollers: wheel
                    .rollers
                    .map(crate::components::wheel::omni::RollerBank::new),
                wheel,
                kind,
                spin_axis_local: Vector::from(spin_axis_local).normalize_or(Vector::X),
                last_slip_mps: 0.,
            });
        }
    }

    pub fn update_mass(&mut self, sim: &mut RapierWorld, robot: &SimRobotSpec) {
        let p = robot.physics;
        let default_restitution = crate::PhysicsParams::default().restitution;
        let mass = crate::components::chassis::mass_properties(robot);
        let b = &mut sim.bodies[self.chassis];
        b.set_additional_mass_properties(mass, true);
        b.recompute_mass_properties_from_colliders(&sim.colliders);
        for &(c_handle, body, index) in &self.colliders {
            let c_spec = &robot.bodies[body].colliders[index];
            // Preserve per-component authored restitution (e.g. wheels 0.05, polycarbonate 0.15),
            // while allowing global `PhysicsParams.restitution` tuning on default structural parts.
            let use_global = (c_spec.restitution - default_restitution).abs() < 1e-6;
            let target = if use_global {
                p.restitution
            } else {
                c_spec.restitution
            };
            sim.colliders[c_handle].set_restitution(target);
        }
    }
}
