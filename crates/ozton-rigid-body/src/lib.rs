//! Physics primitives shared by field definitions and the robot solver.

use core::f64::consts::FRAC_PI_2;
use std::collections::{HashMap, hash_map::Entry};

use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

pub mod materials;

pub mod rng {
    //! Deterministic PRNG for reproducible sensor noise, Monte Carlo sweeps, and optimization.

    #[derive(Clone, Copy, Debug)]
    pub struct SimRng {
        state: u64,
    }

    impl SimRng {
        pub const DEFAULT_SEED: u64 = 0x2800_2A00_CAFE_BABE;

        pub fn new(seed: u64) -> Self {
            Self {
                state: if seed == 0 { Self::DEFAULT_SEED } else { seed },
            }
        }

        pub fn from_env() -> Self {
            let seed = std::env::var("OZTON_SIM_SEED")
                .ok()
                .and_then(|s| s.parse::<u64>().ok())
                .unwrap_or(Self::DEFAULT_SEED);
            Self::new(seed)
        }

        /// SplitMix64 next u64 — fast, statistically strong, zero external deps.
        pub fn next_u64(&mut self) -> u64 {
            self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.state;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }

        /// Uniform in `[0, 1)`.
        pub fn next_f64(&mut self) -> f64 {
            ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
        }

        /// Uniform in `[lo, hi)`.
        pub fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.next_f64()
        }

        /// Standard normal sample `N(0, 1)` via Box-Muller transform.
        pub fn next_gaussian(&mut self) -> f64 {
            let u1 = self.next_f64().max(1e-12);
            let u2 = self.next_f64();
            (-2.0 * u1.ln()).sqrt() * (core::f64::consts::TAU * u2).cos()
        }

        /// Derive a deterministic child stream for parallel workers or subsystems.
        pub fn fork(&mut self, tag: u64) -> Self {
            Self::new(self.next_u64() ^ tag.wrapping_mul(0xD6E8_FEB8_6659_FD93))
        }
    }

    impl Default for SimRng {
        fn default() -> Self {
            Self::new(Self::DEFAULT_SEED)
        }
    }
}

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

/// Only geometry is shared. Every occurrence gets its own material and pose.
#[derive(Default)]
pub struct HullCache(HashMap<Vec<[u64; 3]>, SharedShape>);

impl HullCache {
    pub fn builder(&mut self, shape: &ColliderShape, mut at: Pose) -> Option<ColliderBuilder> {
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
                if points_m.len() < 4 || !points_m.iter().flatten().all(|x| x.is_finite()) {
                    return None;
                }
                let key = points_m.iter().map(|p| p.map(f64::to_bits)).collect();
                let hull = match self.0.entry(key) {
                    Entry::Occupied(e) => e.into_mut(),
                    Entry::Vacant(e) => {
                        let points: Vec<_> = points_m.iter().copied().map(Vector::from).collect();
                        let hull = SharedShape::convex_hull(&points)?;
                        let volume = hull.mass_properties(1.).mass();
                        if !volume.is_finite() || volume <= 0. {
                            return None;
                        }
                        e.insert(hull)
                    }
                };
                ColliderBuilder::new(hull.clone())
            }
        };
        Some(c.position(at))
    }
}

/// For validated geometry. Use HullCache::builder on untrusted input.
#[expect(
    clippy::expect_used,
    reason = "Invalid geometry must be rejected during model validation"
)]
pub fn collider(shape: &ColliderShape, at: Pose) -> ColliderBuilder {
    HullCache::default()
        .builder(shape, at)
        .expect("validated nondegenerate convex hull")
}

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

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn hulls_share_geometry_without_sharing_pose() {
        let mut cache = HullCache::default();
        let points = |v: Vec<_>| ColliderShape::ConvexPoints { points_m: v };
        assert!(
            cache
                .builder(&points(vec![[0.; 3]; 4]), Pose::IDENTITY)
                .is_none()
        );
        assert!(
            cache
                .builder(
                    &points(vec![[0.; 3], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.]]),
                    Pose::IDENTITY
                )
                .is_none()
        );
        let shape = points(vec![[0.; 3], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]);
        let a = cache.builder(&shape, Pose::IDENTITY).unwrap().build();
        let b = cache
            .builder(&shape, Pose::translation(1., 2., 3.))
            .unwrap()
            .build();
        assert!(std::ptr::eq(a.shape(), b.shape()));
        assert_ne!(a.position(), b.position());
    }
}
