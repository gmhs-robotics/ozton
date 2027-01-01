//! Import-time collision shape fitting balancing collision accuracy and Rapier CPU efficiency:
//! - Boxy VEX structural parts (C-channels, motors, Brain, Battery) -> tight OBB `Box`
//! - Sloped/curved convex custom parts -> tight `ConvexPoints` hull (capped vertex budget)
//! - Concave custom parts (cutouts, U-brackets, curved gussets, scoops) -> precomputed VHACD
//!   convex decomposition (compact multi-hull `ConvexPoints` saved once in `the robot model’s CAD constraints`).

use rapier3d_f64::{
    math::Vector,
    parry::transformation::{
        try_convex_hull,
        vhacd::{VHACD, VHACDParameters},
    },
};

use super::ColliderShape;

const MAX_SINGLE_HULL_VERTS: usize = 48;
const MAX_VHACD_HULLS: u32 = 6;
const MAX_VHACD_VERTS_PER_HULL: usize = 32;

/// Fit one or more optimal collision shapes in the mesh's local coordinate frame.
///
/// Returns `None` when the part is well-represented by a single oriented bounding box (`Box`),
/// or `Some(shapes)` containing one tight convex hull or a compact VHACD convex decomposition.
pub fn fit_custom_mesh_colliders(
    vertices: &[[f64; 3]],
    triangles: &[[u32; 3]],
    obb_volume: f64,
    mesh_volume: f64,
) -> Option<Vec<ColliderShape>> {
    if vertices.len() < 4 || triangles.is_empty() || !obb_volume.is_finite() || obb_volume <= 1e-12
    {
        return None;
    }

    let fill_in_obb = (mesh_volume / obb_volume).clamp(0.0, 1.0);
    // Nearly solid rectangular parts are exact as an OBB.
    if fill_in_obb >= 0.78 {
        return None;
    }

    let pts: Vec<Vector> = vertices.iter().copied().map(Vector::from).collect();
    let (hull_verts, hull_tris) = try_convex_hull(&pts).ok()?;
    let hull_vol =
        rapier3d_f64::parry::mass_properties::details::trimesh_signed_volume_and_center_of_mass(
            &hull_verts,
            &hull_tris,
        )
        .0
        .abs();
    if !hull_vol.is_finite() || hull_vol <= 1e-12 {
        return None;
    }

    // Concave part (cutouts, curved notches, L/U brackets, thin curved polycarbonate sheets):
    // decompose once at import time via VHACD. Thin sheets are affinely thickened along their
    // minimal axis during voxelization (exact because affine maps preserve convexity) then unscaled.
    let convexity = (mesh_volume / hull_vol).clamp(0.0, 1.0);
    if convexity < 0.85
        && triangles.len() >= 12
        && let Some(hulls) = decompose(&pts, triangles)
    {
        return Some(hulls);
    }

    // Convex non-boxy part (angled plates, gussets, beveled wedges, rounded brackets): tight convex hull.
    if hull_vol / obb_volume < 0.88 {
        let reduced = reduce_hull_vertices(&hull_verts, MAX_SINGLE_HULL_VERTS);
        if reduced.len() >= 4 {
            return Some(vec![ColliderShape::ConvexPoints { points_m: reduced }]);
        }
    }

    None
}

/// Small recesses in stock parts can matter even when the total missing
/// volume falls below the custom part classifier's threshold.
pub(super) fn decompose(pts: &[Vector], triangles: &[[u32; 3]]) -> Option<Vec<ColliderShape>> {
    let (scale_vec, inv_scale_vec) = thin_axis_normalization(pts);
    // A coarse hull can bridge several millimetres of a curved cutout even
    // when its volume error is small. Only pay for finer voxels on sheets,
    // not on long narrow stock with two short axes.
    let sheet = scale_vec.to_array().iter().filter(|&&s| s > 1.).count() == 1;
    let scaled_pts: Vec<Vector> = pts
        .iter()
        .map(|p| Vector::new(p.x * scale_vec.x, p.y * scale_vec.y, p.z * scale_vec.z))
        .collect();
    let params = VHACDParameters {
        concavity: if sheet { 0.002 } else { 0.015 },
        resolution: if sheet { 128 } else { 64 },
        max_convex_hulls: if sheet { 14 } else { MAX_VHACD_HULLS },
        fill_mode: rapier3d_f64::parry::transformation::voxelization::FillMode::FloodFill {
            detect_cavities: false,
        },
        ..VHACDParameters::default()
    };
    // Use source triangles for the final hulls. Voxel boundaries expand
    // mating parts into one another, especially at small mechanical stops.
    let decomp = VHACD::decompose(&params, &scaled_pts, triangles, true);
    let mut hulls = Vec::new();
    for (hv, _) in decomp.compute_exact_convex_hulls(&scaled_pts, triangles) {
        let unscaled: Vec<Vector> = hv
            .into_iter()
            .map(|v| {
                Vector::new(
                    v.x * inv_scale_vec.x,
                    v.y * inv_scale_vec.y,
                    v.z * inv_scale_vec.z,
                )
            })
            .collect();
        let reduced = reduce_hull_vertices(&unscaled, MAX_VHACD_VERTS_PER_HULL);
        if reduced.len() >= 4 {
            hulls.push(ColliderShape::ConvexPoints { points_m: reduced });
        }
    }

    (hulls.len() >= 2).then_some(hulls)
}

fn thin_axis_normalization(pts: &[Vector]) -> (Vector, Vector) {
    let mut min = Vector::splat(f64::INFINITY);
    let mut max = Vector::splat(f64::NEG_INFINITY);
    for &p in pts {
        min = min.min(p);
        max = max.max(p);
    }
    let ext = max - min;
    let max_e = ext.x.max(ext.y).max(ext.z).max(1e-6);
    let target = max_e * 0.16;
    let axis_scale = |e: f64| {
        if e > 1e-6 && e < target {
            (target / e).min(20.0)
        } else {
            1.0
        }
    };
    let s = Vector::new(axis_scale(ext.x), axis_scale(ext.y), axis_scale(ext.z));
    (s, Vector::new(1.0 / s.x, 1.0 / s.y, 1.0 / s.z))
}

/// Greedily retain the most geometrically extreme vertices of a convex hull so GJK stays tiny
/// and deterministic without exceeding `max_verts`.
fn reduce_hull_vertices(verts: &[Vector], max_verts: usize) -> Vec<[f64; 3]> {
    if verts.len() <= max_verts {
        return verts.iter().map(|v| [v.x, v.y, v.z]).collect();
    }
    let mut chosen: Vec<Vector> = Vec::with_capacity(max_verts);
    let mut min_dist_sq = vec![f64::INFINITY; verts.len()];

    // Seed with the point farthest from the centroid.
    let inv_n = 1.0 / (verts.len() as f64);
    let centroid = verts.iter().fold(Vector::ZERO, |acc, &v| acc + v) * inv_n;
    let first = verts
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| {
            (*a - centroid)
                .length_squared()
                .total_cmp(&(*b - centroid).length_squared())
        })
        .map_or(0, |(i, _)| i);

    let mut cur = first;
    for _ in 0..max_verts {
        let p = verts[cur];
        chosen.push(p);
        let mut next_idx = 0usize;
        let mut best_d = -1.0_f64;
        for (i, &v) in verts.iter().enumerate() {
            let d = (v - p).length_squared();
            if d < min_dist_sq[i] {
                min_dist_sq[i] = d;
            }
            if min_dist_sq[i] > best_d {
                best_d = min_dist_sq[i];
                next_idx = i;
            }
        }
        if best_d <= 1e-10 {
            break;
        }
        cur = next_idx;
    }
    chosen.into_iter().map(|v| [v.x, v.y, v.z]).collect()
}

#[test]
fn sheet_hulls_preserve_clearance_inside_a_round_opening() {
    use std::f64::consts::TAU;

    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let sides = 24;
    let radius = 0.03;
    for i in 0..sides {
        let (sin, cos) = (TAU * i as f64 / sides as f64).sin_cos();
        for r in [radius, 0.06] {
            for z in [0., 0.002] {
                vertices.push([cos * r, sin * r, z]);
            }
        }
        let a = 4 * i;
        let b = 4 * ((i + 1) % sides);
        for [u, v] in [[0, 2], [2, 3], [3, 1], [1, 0]] {
            triangles.push([a + u, b + u, b + v]);
            triangles.push([a + u, b + v, a + v]);
        }
    }

    let hulls = fit_custom_mesh_colliders(
        &vertices,
        &triangles,
        0.12 * 0.12 * 0.002,
        std::f64::consts::PI * (0.06_f64.powi(2) - radius.powi(2)) * 0.002,
    )
    .expect("annulus");
    for shape in hulls {
        let ColliderShape::ConvexPoints { points_m } = shape else {
            panic!("expected hull")
        };
        // A chord between any two vertices is solid in a convex collider.
        for p in &points_m {
            for q in &points_m {
                let clearance = (p[0] + q[0]).hypot(p[1] + q[1]) / 2.;
                assert!(clearance > radius - 0.003, "clearance {clearance}");
            }
        }
    }
}
