//! Physics primitives shared by field definitions and the robot solver.

use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

pub mod materials;
pub mod rng;

include!(concat!(env!("OUT_DIR"), "/imu.rs"));
pub const GRAVITY: f64 = imu::STANDARD_GRAVITY_M_S2;
pub const CONTACT_TOLERANCE_M: f64 = 0.0001;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum ColliderShape {
    Box {
        half_extents_m: [f64; 3],
    },
    /// Cylinder whose local symmetry axis is Z (height along Z, circular radius in XY).
    Cylinder {
        half_height_m: f64,
        radius_m: f64,
    },
    Sphere {
        radius_m: f64,
    },
    ConvexPoints {
        points_m: Vec<[f64; 3]>,
    },
}

pub fn pose(p: [f64; 3], q: [f64; 4]) -> Pose {
    let rot = Rotation::from_array(q);
    let rot = if rot.length_squared() > 1e-12 {
        rot.normalize()
    } else {
        Rotation::IDENTITY
    };
    Pose::from_parts(p.into(), rot)
}

mod shapes;
pub use shapes::{HullCache, collider};

/// Inverse mass for a unit load and its moment about the center of mass.
pub fn inverse_mass(body: &RigidBody, force: Vector, torque: Vector) -> f64 {
    let m = body.mass_properties();
    force.dot(m.effective_inv_mass * force) + torque.dot(m.effective_world_inv_inertia * torque)
}
pub fn point_inverse_mass(body: &RigidBody, point: Vector, dir: Vector) -> f64 {
    inverse_mass(body, dir, (point - body.center_of_mass()).cross(dir))
}

pub fn hinge_angle(q: Rotation, axis: Vector) -> f64 {
    let q = q.normalize();
    let v = Vector::new(q.x, q.y, q.z);
    let proj = v.dot(axis);
    2.0 * libm::atan2(proj, q.w)
}

/// Extract intrinsic Z-Y-X `(yaw, pitch, roll)` from a Z-up quaternion.
pub fn quat_to_ypr(q: Rotation) -> (f64, f64, f64) {
    let q = q.normalize();
    let (x, y, z, w) = (q.x, q.y, q.z, q.w);
    let yaw = libm::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = libm::asin(sinp);
    let roll = libm::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    (yaw, pitch, roll)
}

#[test]
fn point_response_matches_rapier_on_locked_and_free_axes() {
    let mut world = PhysicsWorld::default();
    let (handle, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .enabled_translations(true, false, true)
            .enabled_rotations(false, true, true),
        ColliderBuilder::cuboid(0.4, 0.2, 0.1).mass(2.),
    );
    let body = &mut world.bodies[handle];
    body.recompute_mass_properties_from_colliders(&world.colliders);
    let point = Vector::new(0.2, 0.1, 0.);
    for dir in [Vector::X, Vector::Y, Vector::Z, -Vector::X] {
        let mut v = RigidBodyVelocity::default();
        v.apply_impulse_at_point(body.mass_properties(), dir, point);
        let response = v.velocity_at_point(point, body.center_of_mass()).dot(dir);
        assert!((point_inverse_mass(body, point, dir) - response).abs() < 1e-12);
        v.apply_impulse_at_point(body.mass_properties(), -dir, point);
        assert!(v.is_zero());
    }
}
