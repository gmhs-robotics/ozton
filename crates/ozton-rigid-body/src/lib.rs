//! Physics primitives shared by field definitions and the robot solver.
use core::f64::consts::FRAC_PI_2;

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

pub fn collider(shape: &ColliderShape, mut at: Pose) -> ColliderBuilder {
    let c = match *shape {
        ColliderShape::Box {
            half_extents_m: [x, y, z],
        } => ColliderBuilder::cuboid(x.max(1e-4), y.max(1e-4), z.max(1e-4)),
        ColliderShape::Cylinder {
            half_height_m,
            radius_m,
        } => {
            at.rotation *= Rotation::from_rotation_x(FRAC_PI_2);
            ColliderBuilder::cylinder(half_height_m.max(1e-4), radius_m.max(1e-4))
        }
        ColliderShape::Sphere { radius_m } => ColliderBuilder::ball(radius_m.max(1e-4)),
        ColliderShape::ConvexPoints { ref points_m } => {
            let points: Vec<_> = points_m.iter().copied().map(Vector::from).collect();
            ColliderBuilder::convex_hull(&points)
                .unwrap_or_else(|| ColliderBuilder::cuboid(0.05, 0.05, 0.05))
        }
    };
    c.position(at)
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
