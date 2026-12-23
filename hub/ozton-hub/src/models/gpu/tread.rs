//! Only deform the contacted occurrence. Meshes are shared across all
//! instances, so the original geometry also serves as the unloaded shape.
use super::*;

fn flatten(position: &mut Vec3, normal: &mut Vec3, outward: Vec3, plane: f32) {
    let excess = position.dot(outward) - plane;
    if excess > 0. {
        *position -= outward * excess;
        if normal.dot(outward) > 0. {
            *normal = outward;
        }
    }
}

impl GpuMesh {
    pub(in crate::models) fn draw_compressed<'a>(
        &self,
        body_view: Mat4,
        local_mesh: Mat4,
        tint: Option<render3d::Color>,
        patches: impl Iterator<Item = &'a ozton_sim_core::protocol::TreadPatch> + Clone,
    ) {
        let normal_to_body = local_mesh.inverse().transpose();
        render3d::record_triangles(self.data.indices.iter().map(|&index| {
            let mut v = self.data.vertices[index as usize];
            let mut position = local_mesh.transform_point3(Vec3::from_array(v.pos));
            let mut normal = normal_to_body.transform_vector3(Vec3::from_array(v.normal));
            for patch in patches.clone() {
                flatten(
                    &mut position,
                    &mut normal,
                    Vec3::from_array(patch.outward),
                    patch.plane_m,
                );
            }
            v.pos = body_view.transform_point3(position).to_array();
            v.normal = body_view
                .transform_vector3(normal)
                .normalize_or_zero()
                .to_array();
            if let Some(color) = tint {
                v.color = color.to_f32_array();
            }
            v
        }));
    }
}

#[test]
fn tread_flattening_preserves_the_unloaded_side_and_shaft() {
    for (y, expected) in [(-1., -1.), (0., 0.), (1., 0.8)] {
        let mut p = Vec3::new(0.2, y, 0.1);
        let mut n = Vec3::Z;
        flatten(&mut p, &mut n, Vec3::Y, 0.8);
        assert_eq!(p, Vec3::new(0.2, expected, 0.1));
        assert_eq!(n, Vec3::Z);
    }
}
