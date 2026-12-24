use rapier3d_f64::prelude::*;

use super::{
    contact_materials::robot_collider_material,
    robot::RobotPhysics,
    world::{ROBOT, collider, pose},
};
use crate::{ContactMaterial, SimRobotSpec, components::mechanical::rubber_band::InstalledBand};

impl RobotPhysics {
    pub(super) fn install_supported_band_loops(
        &self,
        robot: &SimRobotSpec,
        sim: &mut PhysicsWorld,
    ) {
        for net in robot.components.rubber_band_nets.values() {
            let geometry = net
                .geometry(robot)
                .expect("validated sprocket net geometry");
            self.install_band_strips(robot, sim, geometry);
        }
        for band in robot.components.rubber_bands.values() {
            if let Some(route) = &band.route {
                let model = band.spec.expect("validated catalog model").model;
                let geometry = route.geometry(robot, model).expect("validated routed band");
                self.install_band_strips(robot, sim, geometry);
            }
        }
    }

    fn install_band_strips(
        &self,
        robot: &SimRobotSpec,
        sim: &mut PhysicsWorld,
        geometry: crate::components::mechanical::rubber_band::net::NetGeometry<'_>,
    ) {
        let body = self.links[geometry.body_id];
        let groups =
            crate::components::contact::groups(&robot.components.self_contacts, geometry.body_id);
        for strip in geometry.strips {
            let shape = collider(&strip.shape, pose(strip.local_pos_m, strip.local_quat_xyzw))
                .density(0.0)
                .restitution(strip.restitution)
                .collision_groups(groups);
            sim.insert_collider(
                robot_collider_material(shape, ROBOT, strip.contact_material(), false, false),
                Some(body),
            );
        }
    }

    pub(super) fn install_rubber_bands(&mut self, robot: &SimRobotSpec, sim: &mut PhysicsWorld) {
        self.rubber_bands = robot
            .components
            .rubber_bands
            .iter()
            .filter(|(_, band)| band.route.is_none())
            .map(|(id, band)| {
                let anchors = band
                    .attachment_points(robot)
                    .expect("validated rubber band anchors")
                    .map(|anchor| {
                        (
                            self.links[&anchor.body_id],
                            Vector::from(anchor.position_body_m),
                        )
                    });
                let collider = robot_collider_material(
                    ColliderBuilder::ball(band.loop_geometry().radius_m)
                        .density(0.0)
                        .collision_groups(InteractionGroups::new(
                            Group::GROUP_2,
                            Group::ALL,
                            InteractionTestMode::And,
                        )),
                    ROBOT,
                    ContactMaterial::TRACTION_RUBBER,
                    false,
                    false,
                )
                .active_hooks(
                    ActiveHooks::MODIFY_SOLVER_CONTACTS | ActiveHooks::FILTER_CONTACT_PAIRS,
                );
                (id.clone(), InstalledBand::new(band, anchors, collider, sim))
            })
            .collect();
    }

    pub(super) fn step_rubber_bands(&self, soft_bodies: &mut SoftBodySet) {
        for band in self.rubber_bands.values() {
            band.update_elasticity(soft_bodies);
        }
    }
}
