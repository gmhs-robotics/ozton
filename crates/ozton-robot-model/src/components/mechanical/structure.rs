//! Welded members contribute mass and compound colliders to one rigid body.
//! Occurrence paths remain independently selectable, even for simplified collision hulls.
use rapier3d_f64::prelude::*;

use crate::{BodySpec, SimRobotSpec};

pub struct Structure<'a> {
    pub body: &'a BodySpec,
    pub occurrences: &'a [Vec<String>],
}
impl SimRobotSpec {
    pub fn structures(&self) -> impl Iterator<Item = Structure<'_>> {
        self.bodies.iter().map(|body| Structure {
            body,
            occurrences: self
                .cad
                .as_ref()
                .and_then(|cad| cad.body_occurrences.get(&body.id))
                .map_or(&[], Vec::as_slice),
        })
    }
}
impl Structure<'_> {
    pub fn build(&self, origin: Pose) -> RigidBodyBuilder {
        let link = self.body;
        RigidBodyBuilder::dynamic()
            .pose(origin * ozton_rigid_body::pose(link.initial_pos_local_m, link.initial_quat_xyzw))
            .additional_mass_properties(MassProperties::new(
                link.com_local_m.into(),
                super::chassis::body_mass_kg(link.mass_kg),
                link.inertia_diag_kg_m2.into(),
            ))
            .can_sleep(false)
    }
}
