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
    pub(super) fn install_rubber_bands(
        &mut self,
        robot: &SimRobotSpec,
        sim: &mut PhysicsWorld,
    ) -> Result<(), crate::ModelError> {
        for (id, band) in &robot.components.rubber_bands {
            if let Some(route) = &band.route {
                let model = band
                    .spec
                    .ok_or_else(|| format!("Band {id} needs a model"))?
                    .model;
                let geometry = route.geometry(robot, model)?;
                self.install_band_strips(sim, geometry, id, band);
            } else {
                let anchors = band.attachment_points(robot)?.map(|anchor| {
                    (
                        self.links[&anchor.body_id],
                        Vector::from(anchor.position_body_m),
                    )
                });
                self.rubber_bands.push((
                    id.clone(),
                    InstalledBand::new(band, anchors, band_collider(band), sim),
                ));
            }
        }
        Ok(())
    }

    fn install_band_strips(
        &mut self,
        sim: &mut PhysicsWorld,
        geometry: crate::components::mechanical::rubber_band::net::NetGeometry<'_>,
        id: &str,
        band: &RubberBand,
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
        for strips in geometry.strips.as_chunks::<8>().0 {
            let span = InstalledBand::roller(
                band,
                body,
                strips,
                geometry.min_stretch,
                band_collider(band),
                sim,
            );
            self.rubber_bands.push((id.to_owned(), span));
        }
    }

    pub(super) fn step_rubber_bands(&self, soft_bodies: &mut SoftBodySet) {
        for (_, band) in &self.rubber_bands {
            band.update_elasticity(soft_bodies);
        }
    }
}

use crate::components::mechanical::rubber_band::RubberBand;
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
