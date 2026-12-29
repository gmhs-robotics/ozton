//! Recover the contact contour in part coordinates. Each mesh is fitted once
//! per compilation, including when several retainers share the same geometry.
use super::{ColliderShape, Part, Vector, hull};
use crate::spec::collider_fit::decompose;

pub(super) fn profile(part: &Part<'_>, bytes: &[u8]) -> Option<Vec<(f32, ColliderShape)>> {
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for primitive in part.mesh.primitives() {
        let reader = primitive.reader(|b| (b.index() == 0).then_some(bytes));
        let offset = u32::try_from(vertices.len()).ok()?;
        vertices.extend(
            reader
                .read_positions()?
                .map(|p| Vector::from(p.map(f64::from))),
        );

        if primitive.mode() != gltf::mesh::Mode::Triangles {
            return None;
        }
        let end = u32::try_from(vertices.len()).ok()?;
        let indices: Vec<_> = match reader.read_indices() {
            Some(indices) => indices
                .into_u32()
                .map(|i| i.checked_add(offset))
                .collect::<Option<_>>()?,
            None => (offset..end).collect(),
        };
        let (faces, remainder) = indices.as_chunks::<3>();
        if !remainder.is_empty() || indices.iter().any(|&i| i >= end) {
            return None;
        }
        triangles.extend_from_slice(faces);
    }
    if vertices.len() < 4 || vertices.iter().any(|p| !p.is_finite()) {
        return None;
    }
    // One hull bridges both the retainer recess and the step in a motor housing.
    if !triangles.is_empty()
        && let Some(shapes) = decompose(&vertices, &triangles)
    {
        return Some(shapes.into_iter().map(|shape| (0., shape)).collect());
    }
    Some(vec![(0., hull(&vertices)?)])
}
