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
            inertia = Vector::from(body.inertia_diag_kg_m2) * (mass / body_mass_kg(body.mass_kg));
        }
    }
    Balance {
        properties: MassProperties::new(center, mass, inertia),
        mass_clamped: mass != remaining_mass,
        inertia_from_cad,
    }
}
