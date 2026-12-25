//! Balance the chassis against the moving links at their assembled poses.
use rapier3d_f64::prelude::*;

use crate::SimRobotSpec;

pub(crate) fn mass_properties(robot: &SimRobotSpec) -> MassProperties {
    let p = robot.physics;
    let mut remaining_mass = p.mass_kg;
    let mut moment = Vector::from(p.com_offset_m) * p.mass_kg;
    for b in robot.bodies.iter().filter(|b| !b.is_chassis) {
        let mass = b.mass_kg.max(0.01);
        let frame = crate::physics::pose(b.initial_pos_local_m, b.initial_quat_xyzw);
        remaining_mass -= mass;
        moment -= frame.transform_point(b.com_local_m.into()) * mass;
    }
    let mass = remaining_mass.max(0.05);
    let mut center = moment / mass;
    let mut inertia = p.inertia_diag_kg_m2.into();
    if let Some(body) = robot.bodies.iter().find(|b| b.is_chassis) {
        let frame = crate::physics::pose(body.initial_pos_local_m, body.initial_quat_xyzw);
        center = frame.inverse_transform_point(center);
        if robot.bodies.len() > 1 {
            inertia = Vector::from(body.inertia_diag_kg_m2) * (mass / body.mass_kg.max(0.05));
        }
    }
    MassProperties::new(center, mass, inertia)
}
