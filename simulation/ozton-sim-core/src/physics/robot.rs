//! Robot-local Rapier handles and bindings in an existing physics scene.

use std::collections::BTreeMap;

use rapier3d_f64::prelude::{PhysicsWorld as RapierWorld, *};

use super::{
    contact_materials::robot_collider_material,
    contacts::AnisotropicCollider,
    mechanics::MechanicalNetwork,
    world::{ROBOT, collider, pose},
};
use crate::{
    ColliderSurface, JointKind, SimRobotSpec, components::mechanical::rubber_band::InstalledBand,
};

#[derive(Default)]
pub(super) struct RobotPhysics {
    pub chassis: RigidBodyHandle,
    pub links: BTreeMap<String, RigidBodyHandle>,
    pub hinges: Vec<Option<super::robot_joints::Hinge>>,
    pub joint_positions: Vec<f64>,
    pub mechanics: MechanicalNetwork,
    pub cables: BTreeMap<String, crate::components::mechanical::cable::InstalledCable>,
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
    ) -> Self {
        let mut physics = Self::default();
        let origin = Pose::from_parts(
            Vector::new(start.0, start.1, 0.0),
            Rotation::from_rotation_z(start.2),
        );
        // Rapier rejects same-body pairs. All independently moving links can touch.

        struct PendingWheel {
            collider: ColliderHandle,
            body: RigidBodyHandle,
            link_id: String,
            kind: crate::WheelSurfaceKind,
            spin_axis_local: [f64; 3],
        }
        let mut pending_wheels: Vec<PendingWheel> = Vec::new();

        let mut chassis = None;
        for structure in robot.structures() {
            let link = structure.body;
            let handle = sim.insert_body(structure.build(origin));
            if link.is_chassis {
                chassis = Some(handle);
            }
            physics.links.insert(link.id.clone(), handle);
            for c in &link.colliders {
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
                    collider(&c.shape, pose(c.local_pos_m, c.local_quat_xyzw))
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
                    continue;
                }
                if let ColliderSurface::AnisotropicWheel {
                    kind,
                    spin_axis_local,
                    ..
                } = c.surface
                {
                    pending_wheels.push(PendingWheel {
                        collider: col_h,
                        body: handle,
                        link_id: link.id.clone(),
                        kind,
                        spin_axis_local,
                    });
                }
            }
        }
        physics.chassis = chassis.unwrap_or_else(|| {
            let handle = sim.insert_body(RigidBodyBuilder::dynamic().pose(origin).can_sleep(false));
            physics.links.insert("chassis".into(), handle);
            handle
        });
        physics.update_mass(sim, robot);
        physics.build_joints(sim, robot);
        physics.mechanics = MechanicalNetwork::compile(robot);
        // Physically reflect coupled motor rotor + shaft inertia onto each revolute child body
        // so tiny CAD gears/wheels coupled to a V5 motor accelerate with true rotor+load inertia
        // while still transmitting 100% of static/stall motor torque.
        for (ji, &j_ref_i) in physics.mechanics.joint_reflected_inertia.iter().enumerate() {
            if j_ref_i <= 1e-7 {
                continue;
            }
            let Some(j_spec) = robot.joints.get(ji) else {
                continue;
            };
            if !matches!(j_spec.kind, JointKind::Revolute { .. }) {
                continue;
            }
            if let Some(&ch) = physics.links.get(&j_spec.child_body)
                && let Some(body_spec) = robot.bodies.iter().find(|b| b.id == j_spec.child_body)
                && !body_spec.is_chassis
            {
                let add_i = j_ref_i.clamp(0.0, 0.02);
                let mut diag = body_spec.inertia_diag_kg_m2;
                diag[0] += add_i;
                diag[1] += add_i;
                diag[2] += add_i;
                sim.bodies[ch].set_additional_mass_properties(
                    MassProperties::new(
                        body_spec.com_local_m.into(),
                        body_spec.mass_kg.max(0.01),
                        diag.into(),
                    ),
                    true,
                );
            }
        }

        // Rapier otherwise defers mass recomputation until after our first torque solve.
        for &handle in physics.links.values() {
            sim.bodies[handle].recompute_mass_properties_from_colliders(&sim.colliders);
        }
        for PendingWheel {
            collider: col_h,
            body: body_h,
            link_id,
            kind,
            spin_axis_local,
        } in pending_wheels
        {
            let joint_match = robot
                .joints
                .iter()
                .enumerate()
                .find(|(_, j)| j.child_body == link_id);
            let parent_body =
                joint_match.and_then(|(_, j)| physics.links.get(&j.parent_body).copied());
            let wheel = robot
                .components
                .wheels
                .get(&link_id)
                .copied()
                .unwrap_or_default();
            physics.wheel_colliders.push(AnisotropicCollider {
                collider: col_h,
                body: body_h,
                parent_body,
                rollers: None,
                wheel,
                kind,
                spin_axis_local: Vector::from(spin_axis_local).normalize_or(Vector::X),
                last_slip_mps: 0.0,
            });
        }
        physics.fits = super::interfaces::Fits::build(sim, robot, &physics.links);

        for slide in robot.components.slides.values() {
            slide.install(robot, &physics.links, sim);
        }
        for (id, transform) in robot.starting_poses().expect("validated starting pose") {
            sim.bodies[physics.links[&id]].set_position(origin * transform, true);
        }
        for (j, angle) in robot.joints.iter().zip(&mut physics.joint_positions) {
            if let Some(value) = robot.components.start_joints_rad.get(&j.id) {
                *angle = *value;
            }
        }
        physics.install_ties(robot, sim);
        physics.install_supported_band_loops(robot, sim);
        physics.install_rubber_bands(robot, sim);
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

    pub fn update_mass(&mut self, sim: &mut RapierWorld, robot: &SimRobotSpec) {
        let p = robot.physics;
        let default_restitution = crate::PhysicsParams::default().restitution;
        let mass = crate::components::chassis::mass_properties(robot);
        let b = &mut sim.bodies[self.chassis];
        b.set_additional_mass_properties(mass, true);
        b.recompute_mass_properties_from_colliders(&sim.colliders);
        for body_spec in &robot.bodies {
            let Some(&handle) = self.links.get(&body_spec.id) else {
                continue;
            };
            for (&c_handle, c_spec) in sim.bodies[handle]
                .colliders()
                .iter()
                .zip(&body_spec.colliders)
            {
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
}
