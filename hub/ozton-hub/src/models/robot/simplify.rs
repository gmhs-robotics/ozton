//! Derive independent index sets from each original CAD primitive at load time.
use meshopt::SimplifyOptions;

use super::glb::PrimitiveData;
use crate::{
    models::gpu::{GpuMesh, GpuVertex},
    render3d::Vec3,
};

pub(super) fn build(prims: &[PrimitiveData], min: Vec3, max: Vec3) -> GpuMesh {
    let (_, original) = level(prims, None);
    let mut levels = Vec::new();
    let mut previous = original.triangles();
    // Keep complete markings, fasteners and other small primitives. The medium
    // level preserves normal seams. Only the distant level can collapse seams.
    for (tolerance, options) in [
        (0.0015, SimplifyOptions::None),
        (0.008, SimplifyOptions::Permissive),
    ] {
        if previous < 512 {
            break;
        }
        let (error, mesh) = level(prims, Some((tolerance, options)));
        if mesh.triangles() * 10 < previous * 9 {
            previous = mesh.triangles();
            levels.push((error, mesh));
        }
    }
    original.with_levels(min, max, levels)
}

fn level(prims: &[PrimitiveData], settings: Option<(f32, SimplifyOptions)>) -> (f32, GpuMesh) {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let mut error = 0f32;
    for p in prims {
        let offset = vertices.len() as u32;
        vertices.extend_from_slice(&p.vertices);
        if let Some((tolerance, options)) = settings.filter(|_| p.indices.len() > 3 * 256) {
            let normals: Vec<_> = p.vertices.iter().flat_map(|v| v.normal).collect();
            let mut relative = 0.;
            let positions = meshopt::VertexDataAdapter::new(
                bytemuck::cast_slice(&p.vertices),
                size_of::<GpuVertex>(),
                std::mem::offset_of!(GpuVertex, pos),
            )
            .expect("GpuVertex positions");
            let reduced = meshopt::simplify_with_attributes_and_locks(
                &p.indices,
                &positions,
                &normals,
                &[0.01; 3],
                std::mem::size_of::<[f32; 3]>(),
                &vec![false; p.vertices.len()],
                (p.indices.len() / 30).max(128) * 3,
                tolerance,
                options,
                Some(&mut relative),
            );
            if !reduced.is_empty() && reduced.len() < p.indices.len() {
                error = error.max(relative * meshopt::simplify_scale(&positions));
                indices.extend(reduced.into_iter().map(|i| offset + i));
                continue;
            }
        }
        indices.extend(p.indices.iter().map(|&i| offset + i));
    }
    meshopt::optimize_vertex_cache_in_place(&mut indices, vertices.len());
    let used = meshopt::optimize_vertex_fetch_in_place(&mut indices, &mut vertices);
    vertices.truncate(used);
    vertices.shrink_to_fit();
    (error, GpuMesh::from_indexed(vertices, indices))
}
