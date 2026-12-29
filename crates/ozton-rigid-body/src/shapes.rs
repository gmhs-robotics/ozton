use core::f64::consts::FRAC_PI_2;
use std::collections::HashMap;

use super::*;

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
                use std::collections::hash_map::Entry;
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
