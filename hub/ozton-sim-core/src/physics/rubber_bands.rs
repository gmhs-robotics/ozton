use rapier3d_f64::prelude::{PhysicsWorld, RigidBodySet, Vector};

use super::{
    contact_materials::robot_collider_material,
    robot::RobotPhysics,
    world::{ROBOT, collider, pose},
};
use crate::{SimRobotSpec, components::mechanical::rubber_band::InstalledBand};

impl RobotPhysics {
    pub(super) fn install_band_nets(&self, robot: &SimRobotSpec, sim: &mut PhysicsWorld) {
        for net in robot.components.rubber_band_nets.values() {
            let geometry = net
                .geometry(robot)
                .expect("validated sprocket net geometry");
            let body = self.links[geometry.body_id];
            let groups = crate::components::contact::groups(
                &robot.components.self_contacts,
                geometry.body_id,
            );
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
    }

    pub(super) fn install_rubber_bands(&mut self, robot: &SimRobotSpec) {
        self.rubber_bands = robot
            .components
            .rubber_bands
            .values()
            .map(|band| {
                let anchors = band
                    .attachment_points(robot)
                    .expect("validated rubber band anchors")
                    .map(|anchor| {
                        (
                            self.links[&anchor.body_id],
                            Vector::from(anchor.position_body_m),
                        )
                    });
                InstalledBand {
                    band: band.clone(),
                    anchors,
                }
            })
            .collect();
    }

    pub(super) fn step_rubber_bands(&self, bodies: &mut RigidBodySet, dt: f64) {
        for band in &self.rubber_bands {
            band.step(bodies, dt);
        }
    }
}
