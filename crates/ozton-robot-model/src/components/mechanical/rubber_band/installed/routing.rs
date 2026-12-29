use ozton_rigid_body::CONTACT_TOLERANCE_M;
use rapier3d_f64::{
    parry::{
        bounding_volume::{Aabb, BoundingVolume},
        query::{ShapeCastOptions, cast_shapes},
    },
    prelude::*,
};

use super::{SPAN_POINTS, SPAN_SEGMENTS, span_length};

struct Obstacle<'a> {
    collider: &'a Collider,
    pose: Pose,
    bounds: Aabb,
}

/// Seed both free spans on the same side of an obstruction, then let the contact solver
/// conform the loop. Preserve the relaxed geometry supplied to the spring constraints.
pub(super) fn fit(
    points: &mut [Vector],
    radius: f64,
    band: &ColliderBuilder,
    sim: &PhysicsWorld,
    mounts: &[ColliderHandle],
) {
    let span = &points[..SPAN_POINTS];
    let (start, end) = (span[0], span[SPAN_SEGMENTS]);
    let axis = (end - start).normalize_or(Vector::Y);
    let down = (-Vector::Z + axis * axis.z).normalize_or(axis.any_orthonormal_vector());
    let side = axis.cross(down);
    let sag = (span[SPAN_SEGMENTS / 2] - start.midpoint(end)).length();
    // Limit automatic routing to local detours. A mate pair gives no intended threading
    // through holes or around remote features.
    let max_rise = span_length(span.iter().copied()).max(sag + radius);
    let search_bounds = Aabb::from_points(points.iter().copied()).loosened(max_rise + radius);
    let obstacles: Vec<_> = sim
        .colliders
        .iter()
        .filter(|(handle, collider)| {
            collider.is_enabled()
                && !collider.is_sensor()
                && band.collision_groups.test(collider.collision_groups())
                && band.solver_groups.test(collider.solver_groups())
                && !mounts.contains(handle)
        })
        .filter_map(|(_, collider)| {
            let pose = match (collider.parent(), collider.position_wrt_parent()) {
                (Some(parent), Some(local)) => *sim.bodies[parent].position() * *local,
                _ => *collider.position(),
            };
            let bounds = collider
                .shape()
                .compute_aabb(&pose)
                .loosened(collider.contact_skin());
            search_bounds.intersects(&bounds).then_some(Obstacle {
                collider,
                pose,
                bounds,
            })
        })
        .collect();
    let clear = |points: &[Vector]| {
        points.as_chunks::<SPAN_POINTS>().0.iter().all(|span| {
            span.windows(2).all(|edge| {
                let [start, end] = [edge[0], edge[1]];
                let bounds = Aabb::from_points([start, end]).loosened(radius);
                obstacles.iter().all(|obstacle| {
                    !bounds.intersects(&obstacle.bounds)
                        || !matches!(
                            cast_shapes(
                                &Pose::from_translation(start),
                                end - start,
                                &Ball::new(radius),
                                &obstacle.pose,
                                Vector::ZERO,
                                obstacle.collider.shape(),
                                ShapeCastOptions {
                                    target_distance: obstacle.collider.contact_skin(),
                                    compute_impact_geometry_on_penetration: false,
                                    ..ShapeCastOptions::with_max_time_of_impact(1.0)
                                },
                            ),
                            Ok(Some(_))
                        )
                })
            })
        })
    };
    if clear(points) {
        return;
    }

    let mut best = f64::INFINITY;
    let mut candidate = points.to_vec();
    let mut bow = |direction: Vector, rise: f64| {
        for (original, result) in points
            .as_chunks::<SPAN_POINTS>()
            .0
            .iter()
            .zip(candidate.as_chunks_mut::<SPAN_POINTS>().0)
        {
            for (index, point) in result.iter_mut().enumerate() {
                let t = index as f64 / SPAN_SEGMENTS as f64;
                *point = original[0].lerp(original[SPAN_SEGMENTS], t)
                    + direction * (4.0 * rise * t * (1.0 - t));
            }
        }
        clear(&candidate)
    };
    let mut route = None;
    for direction in [
        down,
        -down,
        side,
        -side,
        (down + side).normalize(),
        (down - side).normalize(),
        (-down + side).normalize(),
        (-down - side).normalize(),
    ] {
        let mut lower = sag;
        let mut upper = sag;
        let limit = max_rise.min(best);
        while upper < limit && !bow(direction, upper) {
            lower = upper;
            upper = (upper * 2.0).max(radius).min(limit);
        }
        if upper >= best || !bow(direction, upper) {
            continue;
        }
        while upper - lower > CONTACT_TOLERANCE_M {
            let mid = (lower + upper) * 0.5;
            if bow(direction, mid) {
                upper = mid;
            } else {
                lower = mid;
            }
        }
        best = upper;
        route = Some(direction);
    }
    if let Some(direction) = route {
        bow(direction, best);
        points.copy_from_slice(&candidate);
    }
}
