pub mod cable;
pub mod chain;
pub mod chassis {
    //! Balance the chassis against the moving links at their assembled poses.
    use rapier3d_f64::prelude::*;

    use crate::SimRobotSpec;

    /// Preserve measured masses, including very light links. A massless dynamic
    /// body in Rapier would have zero inverse mass and resist all applied forces.
    pub fn body_mass_kg(mass: f64) -> f64 {
        if mass > 0. {
            mass
        } else {
            crate::engineering::cad::UNRESOLVED_BODY_MASS_KG
        }
    }

    pub fn mass_properties(robot: &SimRobotSpec) -> MassProperties {
        balance(robot, robot.physics).properties
    }

    /// Effective Rapier properties and the constraints used to derive them.
    /// Calibration and simulation jobs must not mistake a clamped or CAD-owned
    /// property for a successful override.
    pub struct Balance {
        pub properties: MassProperties,
        pub mass_clamped: bool,
        pub inertia_from_cad: bool,
    }

    pub fn balance(robot: &SimRobotSpec, p: crate::PhysicsParams) -> Balance {
        let mut remaining_mass = p.mass_kg;
        let mut moment = Vector::from(p.com_offset_m) * p.mass_kg;
        for b in robot.bodies.iter().filter(|b| !b.is_chassis) {
            let mass = body_mass_kg(b.mass_kg);
            let frame = ozton_rigid_body::pose(b.initial_pos_local_m, b.initial_quat_xyzw);
            remaining_mass -= mass;
            moment -= frame.transform_point(b.com_local_m.into()) * mass;
        }
        let mass = body_mass_kg(remaining_mass);
        let mut center = moment / mass;
        let mut inertia = p.inertia_diag_kg_m2.into();
        let mut inertia_from_cad = false;
        if let Some(body) = robot.bodies.iter().find(|b| b.is_chassis) {
            let frame = ozton_rigid_body::pose(body.initial_pos_local_m, body.initial_quat_xyzw);
            center = frame.inverse_transform_point(center);
            if robot.bodies.len() > 1 {
                inertia_from_cad = true;
                inertia =
                    Vector::from(body.inertia_diag_kg_m2) * (mass / body_mass_kg(body.mass_kg));
            }
        }
        Balance {
            properties: MassProperties::new(center, mass, inertia),
            mass_clamped: mass != remaining_mass,
            inertia_from_cad,
        }
    }
}
pub mod gears;
pub use gears as gear;
pub mod polycarbonate;
pub mod rubber_band;
pub mod spring {
    //! A passive torsion spring and damper mounted at a revolute joint.
    use serde::{Deserialize, Serialize};

    #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    pub struct Spring {
        pub rest_rad: f64,
        pub stiffness_nm_per_rad: f64,
        pub damping_nm_s_per_rad: f64,
    }

    impl Spring {
        pub(crate) fn valid(self) -> bool {
            self.rest_rad.is_finite()
                && [self.stiffness_nm_per_rad, self.damping_nm_s_per_rad]
                    .into_iter()
                    .all(|x| x.is_finite() && x >= 0.)
        }
        /// Implicit Euler avoids injecting energy even for a stiff spring on a light arm.
        pub fn impulse(self, angle: f64, speed: f64, inertia: f64, dt: f64) -> f64 {
            let k = self.stiffness_nm_per_rad;
            let damping = self.damping_nm_s_per_rad + dt * k;
            dt * (k * (self.rest_rad - angle) - damping * speed) / (1. + dt * damping / inertia)
        }
    }

    impl Spring {
        pub(crate) fn validate_all(
            profiles: &std::collections::BTreeMap<String, Self>,
            robot: &crate::SimRobotSpec,
        ) -> Result<(), crate::ModelError> {
            for (id, spring) in profiles {
                if !spring.valid() || !robot.joints.iter().any(|j| j.id == *id) {
                    return Err(format!("invalid spring or unknown hinge {id}").into());
                }
            }
            Ok(())
        }
    }
}
pub mod structure {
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
                .pose(
                    origin
                        * ozton_rigid_body::pose(link.initial_pos_local_m, link.initial_quat_xyzw),
                )
                .additional_mass_properties(MassProperties::new(
                    link.com_local_m.into(),
                    super::chassis::body_mass_kg(link.mass_kg),
                    link.inertia_diag_kg_m2.into(),
                ))
                .can_sleep(false)
        }
    }
}
pub mod wheels;
pub use wheels as wheel;
