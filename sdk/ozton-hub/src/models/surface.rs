//! Reconstruct shading across CAD triangle boundaries without rounding the mesh.
use std::collections::HashMap;

use macroquad::prelude::*;

#[derive(Clone, Copy)]
pub(super) struct Face {
    pub indices: [usize; 3],
    pub normal: Vec3,
}

const SMOOTH_COSINE: f32 = 0.866_025_4; // Preserve creases of 30 degrees or more.

pub(super) fn prepare(
    positions: &[Vec3],
    indices: &[u32],
) -> Result<Vec<(Face, [Vec3; 3])>, String> {
    // CAD exports can split vertices even on a continuous surface. Weld for
    // topology only at micron precision, retaining the original coordinates.
    let keys: Vec<_> = positions
        .iter()
        .map(|p| {
            p.to_array()
                .map(|v| (f64::from(v) * 1_000_000.0).round() as i64)
        })
        .collect();
    let mut faces = Vec::<Face>::new();
    let mut unique = HashMap::new();
    let mut two_sided = Vec::new();
    let mut incident = HashMap::<_, Vec<usize>>::new();
    for triangle in indices.as_chunks::<3>().0 {
        let vertices = triangle.map(|v| v as usize);
        let [Some(&a), Some(&b), Some(&c)] = vertices.map(|v| positions.get(v)) else {
            return Err("GLB index outside POSITION".into());
        };
        let normal = (b - a).cross(c - a).normalize_or_zero();
        let mut key = vertices.map(|v| keys[v]);
        key.sort_unstable();
        if normal == Vec3::ZERO || key[0] == key[1] || key[1] == key[2] {
            continue;
        }
        let index = faces.len();
        let &mut slot = unique.entry(key).or_insert(index);
        if slot != index {
            if faces[slot].normal.dot(normal) < 0.0 {
                two_sided[slot] = true;
            }
            continue;
        }
        for v in vertices {
            incident.entry(keys[v]).or_default().push(index);
        }
        faces.push(Face {
            indices: vertices,
            normal,
        });
        two_sided.push(false);
    }

    // A duplicate with opposite winding describes one thin surface. Use the
    // winding of neighboring single-sided faces, when the export has any.
    for (i, doubled) in two_sided.iter().copied().enumerate() {
        if !doubled {
            continue;
        }
        let face = &faces[i];
        let neighbors = face.indices.iter().flat_map(|&v| &incident[&keys[v]]);
        let alignment: f32 = neighbors
            .filter(|&&j| !two_sided[j])
            .map(|&j| faces[j].normal.dot(face.normal))
            .filter(|dot| dot.abs() >= SMOOTH_COSINE)
            .sum();
        if alignment < 0.0 || (alignment == 0.0 && face.normal.dot(vec3(0.4, 1.0, 0.6)) < 0.0) {
            faces[i].indices.swap(1, 2);
            faces[i].normal = -faces[i].normal;
        }
    }

    Ok(faces
        .iter()
        .map(|&face| {
            let normals = face.indices.map(|v| {
                incident[&keys[v]]
                    .iter()
                    .filter_map(|&i| {
                        let neighbor = faces[i];
                        if neighbor.normal.dot(face.normal) < SMOOTH_COSINE {
                            return None;
                        }
                        // Corner angle weights avoid bias from denser tessellation.
                        let corner = neighbor.indices.iter().position(|&j| keys[j] == keys[v])?;
                        let origin = positions[neighbor.indices[corner]];
                        let p = positions[neighbor.indices[(corner + 1) % 3]] - origin;
                        let q = positions[neighbor.indices[(corner + 2) % 3]] - origin;
                        Some(neighbor.normal * p.cross(q).length().atan2(p.dot(q)))
                    })
                    .sum::<Vec3>()
                    .try_normalize()
                    .unwrap_or(face.normal)
            });
            (face, normals)
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merges_opposite_coplanar_faces_preserving_a_square_edge() {
        let positions = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO];
        let mesh = prepare(&positions, &[0, 1, 2, 4, 2, 1, 0, 3, 1, 0, 4, 1]).unwrap();
        assert_eq!(mesh.len(), 2);
        assert_eq!(mesh[0].1, [Vec3::Z; 3]);
        assert_eq!(mesh[1].1, [Vec3::Y; 3]);
    }
}
