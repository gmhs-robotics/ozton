//! Model the compressed lip of interlocking EVA at the actual CAD seams.
//! Only affects the visual mesh. The field asset's playing face is local -Y.
use std::collections::BTreeSet;

use crate::render3d::{Mat4, Mesh, Vec3, Vertex};

pub(super) fn bevel(mesh: &mut Mesh) {
    // Visual estimates from match photos, in metres. Keep the lip narrower
    // than the smallest radius on the die-cut tabs.
    const WIDTH: f32 = 0.00065;
    const DEPTH: f32 = 0.0012;
    let top = mesh
        .vertices
        .iter()
        .map(|v| v.position.y)
        .fold(f32::INFINITY, f32::min);
    let mut edges = BTreeSet::new();
    let mut inset = vec![Vec3::ZERO; mesh.vertices.len()];
    let mut front = vec![false; mesh.vertices.len()];
    for &[a, b, c] in mesh.indices.as_chunks::<3>().0 {
        if [a, b, c]
            .iter()
            .any(|&i| mesh.vertices[i as usize].position.y > top + 1e-6)
        {
            continue;
        }
        for (i, j) in [(a, b), (b, c), (c, a)] {
            front[i as usize] = true;
            if !edges.remove(&(j, i)) {
                edges.insert((i, j));
            }
        }
    }
    if mesh.vertices.len() + edges.len() * 4 > u16::MAX as usize {
        return;
    }
    let inward = |a, b| {
        Vec3::NEG_Y
            .cross(mesh.vertices[b as usize].position - mesh.vertices[a as usize].position)
            .normalize_or_zero()
    };
    for &(a, b) in &edges {
        let n = inward(a, b);
        inset[a as usize] += n;
        inset[b as usize] += n;
    }
    let mut lip = Vec::with_capacity(4 * edges.len());
    for (a, b) in edges {
        let normal = (Vec3::NEG_Y * WIDTH - inward(a, b) * DEPTH).normalize();
        let corner = |i: u16, inner| {
            let mut v = mesh.vertices[i as usize];
            v.position += if inner {
                inset[i as usize].normalize_or_zero() * WIDTH
            } else {
                Vec3::Y * DEPTH
            };
            v.normal = normal.to_array();
            v
        };
        let start = (mesh.vertices.len() + lip.len()) as u16;
        lip.extend([
            corner(a, true),
            corner(a, false),
            corner(b, false),
            corner(b, true),
        ]);
        mesh.indices.extend([0, 1, 2, 0, 2, 3].map(|i| start + i));
    }
    for (i, v) in mesh.vertices.iter_mut().enumerate() {
        if front[i] {
            v.position += inset[i].normalize_or_zero() * WIDTH;
        } else if v.position.y <= top + 1e-6 {
            v.position.y += DEPTH;
        }
    }
    mesh.vertices.extend(lip);
}

/// Sparse cosmetic damage, stable across sessions and independent of draw order.
/// Leave intact tiles instanced. Only a tile with a gouge needs its own geometry.
pub(super) fn chipped(source: &[Mesh], transform: Mat4) -> Option<Vec<Mesh>> {
    let [x, _, z, _] = transform.w_axis.to_array().map(f32::to_bits);
    let mut rng = fastrand::Rng::with_seed((u64::from(x) << 32) | u64::from(z));
    if rng.f32() > 0.35 {
        return None;
    }
    let mut meshes = source.to_vec();
    let mesh = meshes.first_mut()?;
    let (min, max) = mesh.vertices.iter().fold(
        (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
        |(lo, hi), v| (lo.min(v.position), hi.max(v.position)),
    );
    let top = min.y;
    // Diameter of a few millimetres. Keep the whole cut inside one top face
    // so the die-cut seam and neighbouring triangles are never disturbed.
    let radius = 0.002 + rng.f32() * 0.0045;
    let depth = radius * (0.5 + rng.f32() * 0.5);
    for _ in 0..12 {
        let p = min + (max - min) * Vec3::new(rng.f32(), 0., rng.f32());
        let face = mesh.indices.as_chunks::<3>().0.iter().position(|tri| {
            let [a, b, c] = tri.map(|i| mesh.vertices[i as usize].position);
            [a, b, c].iter().all(|v| v.y < top + 1e-6)
                && [(a, b), (b, c), (c, a)].iter().all(|&(u, v)| {
                    Vec3::NEG_Y.cross(v - u).normalize_or_zero().dot(p - u) > radius * 1.5
                })
        });
        if let Some(i) = face {
            gouge(mesh, i, p, radius, depth, &mut rng);
            return Some(meshes);
        }
    }
    None
}

fn gouge(mesh: &mut Mesh, index: usize, p: Vec3, radius: f32, depth: f32, rng: &mut fastrand::Rng) {
    let tri = mesh.indices.as_chunks::<3>().0[index].map(|i| mesh.vertices[i as usize]);

    // Subdivide each angular sector about the cut, projecting the outer ring
    // onto the original triangle. The irregular inner ring slopes into the tear.
    let mut ring = vec![];
    for i in 0..3 {
        let a = tri[i].position - p;
        let b = tri[(i + 1) % 3].position - p;
        let theta = a.z.atan2(a.x);
        let angle = (b.z.atan2(b.x) - theta).rem_euclid(std::f32::consts::TAU);
        let steps = (angle / 0.62).ceil() as usize;
        let edge = Vec3::NEG_Y.cross(b - a);
        for j in 0..steps {
            let (sin, cos) = (theta + angle * j as f32 / steps as f32).sin_cos();
            let dir = Vec3::new(cos, 0., sin);
            let outer = if j == 0 {
                tri[i].position
            } else {
                p + dir * (edge.dot(a) / edge.dot(dir))
            };
            let cut = dir * radius * (0.5 + 0.5 * rng.f32());
            ring.push([
                outer,
                p + cut,
                p + cut * 0.66 + Vec3::Y * depth * (0.7 + 0.3 * rng.f32()),
            ]);
        }
    }
    if mesh.vertices.len() + 15 * ring.len() > usize::from(u16::MAX) {
        return;
    }
    mesh.indices.drain(3 * index..3 * index + 3);
    for i in 0..ring.len() {
        let [a, b, c] = ring[i];
        let [d, e, f] = ring[(i + 1) % ring.len()];
        for [u, v, w] in [
            [a, d, e],
            [a, e, b],
            [b, e, f],
            [b, f, c],
            [c, f, p + Vec3::Y * depth],
        ] {
            let normal = (v - u).cross(w - u).normalize_or_zero().to_array();
            for position in [u, v, w] {
                mesh.indices.push(mesh.vertices.len() as u16);
                mesh.vertices.push(Vertex {
                    position,
                    normal,
                    ..tri[0]
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use ozton_scene::field::Layout;

    use super::*;
    use crate::models::Model;

    #[test]
    fn worn_tiles_keep_their_footprint_and_have_sparse_recesses() -> Result<(), crate::HubError> {
        let layout = Layout::default();
        let model = Model::bundled(layout.base_model().1)?;
        let tile = model.instance(&layout, "tile", Some("tile"))?;
        let area = |mesh: &Mesh| -> f64 {
            mesh.indices
                .as_chunks::<3>()
                .0
                .iter()
                .map(|face| {
                    let [a, b, c] = face.map(|i| mesh.vertices[i as usize].position);
                    (b - a).cross(c - a).y.abs() as f64
                })
                .sum()
        };
        let mut count = 0;
        let mut total = 0;
        for piece in layout.base(3.6, 3.6).iter().filter(|p| p.root == "tile") {
            total += 1;
            if let Some(worn) = chipped(&tile, piece.transform) {
                count += 1;
                assert!((area(&worn[0]) - area(&tile[0])).abs() < 1e-6);
                let extra = &worn[0].vertices[tile[0].vertices.len()..];
                assert!(extra
                    .iter()
                    .all(|v| v.position.is_finite() && Vec3::from_array(v.normal).is_normalized()));
                assert!(extra.iter().any(|v| v.position.y > 0.0005));
            }
        }
        assert!(count > 0 && count < total / 2);
        Ok(())
    }
}
