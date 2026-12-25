//! Import-time collision shape fitting balancing collision accuracy and Rapier CPU efficiency:
//! - Boxy VEX structural parts (C-channels, motors, Brain, Battery) -> tight OBB `Box`
//! - Sloped/curved convex custom parts -> tight `ConvexPoints` hull (capped vertex budget)
//! - Concave custom parts (cutouts, U-brackets, curved gussets, scoops) -> precomputed VHACD
//!   convex decomposition (compact multi-hull `ConvexPoints` saved once in `the robot model’s CAD constraints`).

use rapier3d_f64::{
    math::Vector,
    parry::transformation::{
        convex_hull,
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
    let (hull_verts, hull_tris) = convex_hull(&pts);
    let hull_vol = closed_mesh_volume(&hull_verts, &hull_tris);
    if !hull_vol.is_finite() || hull_vol <= 1e-12 {
        return None;
    }

    // Concave part (cutouts, curved notches, L/U brackets, thin curved polycarbonate sheets):
    // decompose once at import time via VHACD. Thin sheets are affinely thickened along their
    // minimal axis during voxelization (exact because affine maps preserve convexity) then unscaled.
    let convexity = (mesh_volume / hull_vol).clamp(0.0, 1.0);
    if convexity < 0.85 && triangles.len() >= 12 {
        let (scale_vec, inv_scale_vec) = thin_axis_normalization(&pts);
        let scaled_pts: Vec<Vector> = pts
            .iter()
            .map(|p| Vector::new(p.x * scale_vec.x, p.y * scale_vec.y, p.z * scale_vec.z))
            .collect();
        let params = VHACDParameters {
            concavity: 0.015,
            resolution: 64,
            max_convex_hulls: MAX_VHACD_HULLS,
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
        if hulls.len() >= 2 {
            return Some(hulls);
        }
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

fn closed_mesh_volume(verts: &[Vector], tris: &[[u32; 3]]) -> f64 {
    let Some(&origin) = verts.first() else {
        return 0.0;
    };
    let mut sum6 = 0.0;
    for t in tris {
        let (Some(&a), Some(&b), Some(&c)) = (
            verts.get(t[0] as usize),
            verts.get(t[1] as usize),
            verts.get(t[2] as usize),
        ) else {
            continue;
        };
        sum6 += (a - origin).dot((b - origin).cross(c - origin));
    }
    sum6.abs() / 6.0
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

#[cfg(test)]
mod tests {
    use super::*;

    fn box_mesh(
        hx: f64,
        hy: f64,
        hz: f64,
        ox: f64,
        oy: f64,
        oz: f64,
    ) -> (Vec<[f64; 3]>, Vec<[u32; 3]>) {
        let verts = vec![
            [ox - hx, oy - hy, oz - hz],
            [ox + hx, oy - hy, oz - hz],
            [ox + hx, oy + hy, oz - hz],
            [ox - hx, oy + hy, oz - hz],
            [ox - hx, oy - hy, oz + hz],
            [ox + hx, oy - hy, oz + hz],
            [ox + hx, oy + hy, oz + hz],
            [ox - hx, oy + hy, oz + hz],
        ];
        let tris = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ];
        (verts, tris)
    }

    #[test]
    fn keeps_obb_for_box_and_uses_convex_hull_for_wedge_and_vhacd_for_u_bracket() {
        // 1. Solid box -> None (use fast OBB)
        let (bv, bt) = box_mesh(0.05, 0.05, 0.05, 0.0, 0.0, 0.0);
        assert!(fit_custom_mesh_colliders(&bv, &bt, 0.001, 0.001).is_none());

        // 2. Triangular wedge (50% of OBB volume, 100% convex) -> 1 tight ConvexPoints hull
        let wv = vec![
            [0.0, 0.0, 0.0],
            [0.1, 0.0, 0.0],
            [0.0, 0.1, 0.0],
            [0.0, 0.0, 0.02],
            [0.1, 0.0, 0.02],
            [0.0, 0.1, 0.02],
        ];
        let wt = vec![
            [0, 2, 1],
            [3, 4, 5],
            [0, 1, 4],
            [0, 4, 3],
            [1, 2, 5],
            [1, 5, 4],
            [2, 0, 3],
            [2, 3, 5],
        ];
        let wedge = fit_custom_mesh_colliders(&wv, &wt, 0.0002, 0.0001).expect("wedge hull");
        assert_eq!(wedge.len(), 1);
        assert!(matches!(wedge[0], ColliderShape::ConvexPoints { .. }));

        // 3. Concave U-bracket (3 joined bars enclosing an open center notch) -> multi-hull VHACD!
        let mut uv = Vec::new();
        let mut ut = Vec::new();
        for (hx, hy, hz, ox, oy, oz) in [
            (0.06, 0.01, 0.015, 0.0, -0.04, 0.0),  // bottom bar
            (0.01, 0.04, 0.015, -0.05, 0.01, 0.0), // left arm
            (0.01, 0.04, 0.015, 0.05, 0.01, 0.0),  // right arm
        ] {
            let base = uv.len() as u32;
            let (v, t) = box_mesh(hx, hy, hz, ox, oy, oz);
            uv.extend(v);
            ut.extend(t.into_iter().map(|tri| tri.map(|i| i + base)));
        }
        let u_vol = (0.12 * 0.02 + 2.0 * 0.02 * 0.08) * 0.03;
        let obb_vol = 0.12 * 0.10 * 0.03;
        let hulls = fit_custom_mesh_colliders(&uv, &ut, obb_vol, u_vol).expect("U-bracket VHACD");
        assert!(
            hulls.len() >= 2,
            "concave U-bracket must decompose into >=2 convex hulls, got {}",
            hulls.len()
        );

        // 4. Thin 1.8 mm concave polycarbonate U-plate -> thin-axis-normalized VHACD preserves thickness
        let mut pv = Vec::new();
        let mut pt = Vec::new();
        for (hx, hy, hz, ox, oy, oz) in [
            (0.06, 0.01, 0.0009, 0.0, -0.04, 0.0),
            (0.01, 0.04, 0.0009, -0.05, 0.01, 0.0),
            (0.01, 0.04, 0.0009, 0.05, 0.01, 0.0),
        ] {
            let base = pv.len() as u32;
            let (v, t) = box_mesh(hx, hy, hz, ox, oy, oz);
            pv.extend(v);
            pt.extend(t.into_iter().map(|tri| tri.map(|i| i + base)));
        }
        let thin_vol = (0.12 * 0.02 + 2.0 * 0.02 * 0.08) * 0.0018;
        let thin_obb = 0.12 * 0.10 * 0.0018;
        let thin_hulls =
            fit_custom_mesh_colliders(&pv, &pt, thin_obb, thin_vol).expect("thin polycarb VHACD");
        assert!(
            thin_hulls.len() >= 2,
            "thin 1.8mm concave polycarbonate plate must decompose into >=2 convex hulls, got {}",
            thin_hulls.len()
        );
        for h in &thin_hulls {
            let ColliderShape::ConvexPoints { points_m } = h else {
                panic!("expected ConvexPoints from VHACD");
            };
            let z_min = points_m.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
            let z_max = points_m
                .iter()
                .map(|p| p[2])
                .fold(f64::NEG_INFINITY, f64::max);
            assert!(
                (z_max - z_min) <= 0.0025,
                "unscaled VHACD hull thickness must stay ~1.8mm, got {:.4}m",
                z_max - z_min
            );
        }
    }
}
