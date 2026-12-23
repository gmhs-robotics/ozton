use rapier3d_f64::prelude::{RigidBodySet, Vector};

use super::robot::RobotPhysics;
use crate::{SimRobotSpec, components::mechanical::rubber_band::InstalledBand};

impl RobotPhysics {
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
