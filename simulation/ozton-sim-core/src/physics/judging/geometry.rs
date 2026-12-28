use rapier3d_f64::prelude::{Aabb, Collider, ColliderHandle};

use super::*;

pub(super) struct ScoringCollider {
    pub handle: ColliderHandle,
    // Computing the exact bounds of a convex hull transforms every vertex.
    // These padded bounds only reject work, so near-boundary cases use the exact shape.
    hull_bounds: Option<Aabb>,
}

impl PhysicsWorld {
    pub(super) fn scoring_colliders(&self) -> Vec<ScoringCollider> {
        let sim = &self.engine.sim;
        self.robot_physics
            .links
            .values()
            .flat_map(|&body| sim.bodies[body].colliders())
            .map(|&handle| ScoringCollider {
                handle,
                hull_bounds: sim.colliders[handle]
                    .shape()
                    .as_convex_polyhedron()
                    .map(|hull| {
                        hull.local_aabb()
                            .loosened(super::super::CONTACT_TOLERANCE_M)
                    }),
            })
            .collect()
    }
}

impl ScoringCollider {
    pub(super) fn extend_envelope(
        &self,
        collider: &Collider,
        level: &Pose,
        lo: &mut Vector,
        hi: &mut Vector,
    ) {
        let pose = *level * *collider.position();
        if let Some(local) = &self.hull_bounds {
            let outer = local.transform_by(&pose);
            if lo.cmple(outer.mins).all() && hi.cmpge(outer.maxs).all() {
                return;
            }
        }
        let exact = collider.shape().compute_aabb(&pose);
        *lo = lo.min(exact.mins);
        *hi = hi.max(exact.maxs);
    }

    pub(super) fn observe_zones(
        &self,
        collider: &Collider,
        zones: &[(Arc<str>, SharedShape, Aabb)],
        robot: &mut RobotScorePose,
    ) {
        if zones.is_empty() {
            return;
        }
        let (outer, mut exact) = match &self.hull_bounds {
            Some(local) => (local.transform_by(collider.position()), None),
            None => {
                let exact = collider.compute_aabb();
                (exact, Some(exact))
            }
        };
        for (name, prism, area) in zones {
            if !overlaps_xy(area, &outer) || robot.in_zone(name) {
                continue;
            }
            let exact = exact.get_or_insert_with(|| collider.compute_aabb());
            if !overlaps_xy(area, exact) {
                continue;
            }
            let at = Pose::from_translation(Vector::Z * exact.center().z);
            if let Ok(Some(contact)) = query::contact(
                &at,
                prism.as_ref(),
                collider.position(),
                collider.shape(),
                0.,
            ) && contact.dist < -1e-9
            {
                robot.projections.push(Projection {
                    id: name.clone(),
                    point_m: contact.point2.to_array(),
                    pose: *collider.position(),
                    shape: collider.shared_shape().clone(),
                });
            }
        }
    }
}

fn overlaps_xy(a: &Aabb, b: &Aabb) -> bool {
    a.maxs.x > b.mins.x && a.mins.x < b.maxs.x && a.maxs.y > b.mins.y && a.mins.y < b.maxs.y
}
