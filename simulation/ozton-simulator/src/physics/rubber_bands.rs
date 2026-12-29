use rapier3d_f64::prelude::*;

use super::{
    contact_materials::robot_collider_material,
    robot::RobotPhysics,
    world::{ROBOT, collider, pose},
};
use crate::{
    SimRobotSpec, components::mechanical::rubber_band::InstalledBand, engineering::surfaces::BANDS,
};

impl RobotPhysics {
    pub(super) fn install_supported_band_loops(
        &mut self,
        robot: &SimRobotSpec,
        sim: &mut PhysicsWorld,
    ) {
        for (id, net) in &robot.components.rubber_band_nets {
            let geometry = net
                .geometry(robot)
                .expect("validated sprocket net geometry");
            let band =
                RubberBand::from_spec(Default::default(), RubberBandSpec::new(net.model, 1, 1));
            self.install_band_strips(sim, geometry, id, &band, true);
        }
        for (id, band) in &robot.components.rubber_bands {
            if let Some(route) = &band.route {
                let model = band.spec.expect("validated catalog model").model;
                let geometry = route.geometry(robot, model).expect("validated routed band");
                self.install_band_strips(sim, geometry, id, band, false);
            }
        }
    }

    fn install_band_strips(
        &mut self,
        sim: &mut PhysicsWorld,
        geometry: crate::components::mechanical::rubber_band::net::NetGeometry<'_>,
        id: &str,
        band: &RubberBand,
        legacy: bool,
    ) {
        let body = self.links[geometry.body_id];
        for (i, strip) in geometry.strips.iter().enumerate() {
            if i % 4 == 0 {
                continue;
            }
            let shape = collider(&strip.shape, pose(strip.local_pos_m, strip.local_quat_xyzw))
                .density(0.0)
                .restitution(strip.restitution);
            sim.insert_collider(
                robot_collider_material(shape, ROBOT, strip.contact_material(), false, false),
                Some(body),
            );
        }
        for (i, strips) in geometry.strips.as_chunks::<8>().0.iter().enumerate() {
            let key = if legacy {
                format!("net/{id}/{i}")
            } else {
                id.to_owned()
            };
            let span = InstalledBand::roller(
                band,
                body,
                strips,
                geometry.min_stretch,
                band_collider(band),
                sim,
            );
            self.rubber_bands.insert(key, span);
        }
    }

    pub(super) fn install_rubber_bands(&mut self, robot: &SimRobotSpec, sim: &mut PhysicsWorld) {
        self.rubber_bands.extend(
            robot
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
                    let collider = band_collider(band);
                    (id.clone(), InstalledBand::new(band, anchors, collider, sim))
                }),
        );
    }

    pub(super) fn step_rubber_bands(&self, soft_bodies: &mut SoftBodySet) {
        for band in self.rubber_bands.values() {
            band.update_elasticity(soft_bodies);
        }
    }
}

use crate::components::mechanical::rubber_band::{RubberBand, RubberBandSpec};
fn band_collider(band: &RubberBand) -> ColliderBuilder {
    robot_collider_material(
        ColliderBuilder::ball(band.loop_geometry().radius_m)
            .density(0.0)
            // Soft-soft contacts combine collider coefficients directly. Rigid
            // contacts use the material pair in MaterialHooks instead.
            .friction(crate::friction_between(BANDS, BANDS).peak)
            .collision_groups(InteractionGroups::new(
                Group::GROUP_2,
                Group::ALL,
                InteractionTestMode::And,
            )),
        ROBOT,
        BANDS,
        false,
        false,
    )
}

#[cfg(test)]
mod tests;
