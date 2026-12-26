use glam::{Mat4, Vec3};

use super::Motion;
use crate::{
    models::gpu::{GpuMesh, GpuVertex},
    render3d::MeshDraw,
};

impl Motion {
    pub fn trail(&self) -> Option<MeshDraw> {
        // A separate renderable ribbon, 12 mm across and 3 mm above the tiles.
        let mut vertices = vec![];
        let mut indices = vec![];
        for pair in self.keys.windows(2) {
            if pair[1].discontinuity {
                continue;
            }
            let Some(side) = (pair[1].position - pair[0].position)
                .cross(Vec3::Y)
                .try_normalize()
            else {
                continue;
            };
            let offset = side * 0.006;
            let [a, b] = [pair[0].position, pair[1].position].map(|v| Vec3::new(v.x, 0.003, v.z));
            let base = vertices.len() as u32;
            for p in [a - offset, a + offset, b + offset, b - offset] {
                vertices.push(GpuVertex::lit(
                    p.to_array(),
                    Vec3::Y.to_array(),
                    [0.96, 0.77, 0.09, 1.],
                    0.,
                    0.6,
                ));
            }
            indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
        (!indices.is_empty()).then(|| {
            (
                GpuMesh::from_indexed(vertices, indices).into_data(),
                Mat4::IDENTITY,
                None,
            )
        })
    }
}
