use rapier3d_f64::parry::shape::ConvexPolyhedron;

use super::{BodySpec, ColliderShape, Profile, Rotation, TOL, Vector};

/// A machined drum with a tie hole imports as several convex parts. Recover its
/// circular rim from outer vertices at the mate station, excluding the flanges.
/// Require samples around the axis, not just a single protruding corner.
pub(super) fn rim(body: &BodySpec, center: Vector, axis: Vector) -> Option<Profile<'_>> {
    let mut sections = std::collections::BTreeMap::<&[String], Vec<Vector>>::new();
    for col in &body.colliders {
        let ColliderShape::ConvexPoints { ref points_m } = col.shape else {
            continue;
        };
        if col.is_sensor || col.occurrence.is_empty() {
            continue;
        }
        let offset = Vector::from(col.local_pos_m) - center;
        if offset.cross(axis).length() > TOL {
            continue;
        }
        let rotation = Rotation::from_array(col.local_quat_xyzw);
        let vertices: Vec<_> = points_m
            .iter()
            .map(|&p| offset + rotation * Vector::from(p))
            .collect();
        let depth = |p: Vector| p.dot(axis);
        let mut push = |p: Vector| {
            sections
                .entry(&col.occurrence)
                .or_default()
                .push(p - axis * depth(p))
        };
        for &p in &vertices {
            if depth(p).abs() <= TOL {
                push(p)
            }
        }
        // On an extruded barrel there need not be any vertices in the
        // section. Intersect the actual convex edges with the mate plane.
        if vertices.iter().any(|&p| depth(p) > TOL)
            && vertices.iter().any(|&p| depth(p) < -TOL)
            && let Some(hull) = ConvexPolyhedron::from_convex_hull(&vertices)
        {
            for edge in hull.edges() {
                let [a, b] = edge.vertices.map(|i| hull.points()[i as usize]);
                let (u, v) = (depth(a), depth(b));
                if u * v < 0. {
                    push(a.lerp(b, u / (u - v)))
                }
            }
        }
    }
    sections
        .into_iter()
        .filter_map(|(occurrence, points)| {
            use std::f64::consts::{PI, TAU};
            let radius_m = points.iter().map(|p| p.length()).fold(0., f64::max);
            if radius_m <= TOL {
                return None;
            }
            let x = axis.any_orthonormal_vector();
            let y = axis.cross(x);
            let mut angles: Vec<_> = points
                .iter()
                .filter(|p| p.length() >= radius_m - TOL)
                .map(|p| p.dot(y).atan2(p.dot(x)))
                .collect();
            angles.sort_by(f64::total_cmp);
            angles.push(angles[0] + TAU);
            // More than a square's four corners, enclosing the shaft.
            if angles.windows(2).any(|w| w[1] - w[0] >= PI)
                || angles
                    .windows(2)
                    .filter(|w| (w[1] - w[0]) * radius_m > TOL)
                    .count()
                    < 5
            {
                return None;
            }
            Some(Profile {
                body_id: &body.id,
                to_body: rapier3d_f64::prelude::Pose::IDENTITY,
                center,
                axis,
                radius_m,
                occurrence,
            })
        })
        .max_by(|a, b| a.radius_m.total_cmp(&b.radius_m))
}
