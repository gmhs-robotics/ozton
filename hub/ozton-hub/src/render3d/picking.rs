//! Pick the nearest surface from the same geometry and projection as the displayed frame.
use super::{Mat4, MeshDraw, ScenePass, TexturedDraw, Vec2, Vec3};
use crate::models::gpu::GpuVertex;

pub(crate) struct Picking {
    inverse_projection: Mat4,
    meshes: Vec<MeshDraw>,
    triangles: Vec<GpuVertex>,
    textured: Vec<TexturedDraw>,
    pub eye: Vec3,
    pub target: Option<Vec3>,
}

impl Picking {
    pub(super) fn from_pass(pass: ScenePass) -> Self {
        Self {
            inverse_projection: pass.view_proj.inverse(),
            meshes: pass.static_draws,
            triangles: pass.triangles,
            textured: pass.textured,
            eye: pass.camera_pos,
            target: pass.orbit_target,
        }
    }

    pub fn ray_at(&self, pointer: Vec2) -> Option<(Vec3, Vec3)> {
        if pointer.abs().max_element() > 1. {
            return None;
        }
        let near = self.inverse_projection.project_point3(pointer.extend(-1.));
        let far = self.inverse_projection.project_point3(pointer.extend(1.));
        Some((near, far - near))
    }

    pub fn surface_at(&self, pointer: Vec2) -> Option<Vec3> {
        let (origin, step) = self.ray_at(pointer)?;
        let ray = Ray { origin, step };
        let mut nearest = 1.;
        for (mesh, world, _) in &self.meshes {
            let inverse = world.inverse();
            let local = Ray {
                origin: inverse.transform_point3(ray.origin),
                step: inverse.transform_vector3(ray.step),
            };
            if local.crosses_box(mesh.bounds, nearest) {
                for indices in mesh.indices.as_chunks::<3>().0 {
                    let triangle =
                        std::array::from_fn(|i| mesh.vertices[indices[i] as usize].pos.into());
                    local.hit(triangle, mesh.cull_back, &mut nearest);
                }
            }
        }
        for vertices in self.triangles.as_chunks::<3>().0 {
            ray.hit(vertices.map(|v| v.pos.into()), false, &mut nearest);
        }
        for draw in &self.textured {
            for indices in draw.indices.as_chunks::<3>().0 {
                let triangle =
                    std::array::from_fn(|i| draw.vertices[indices[i] as usize].pos.into());
                ray.hit(triangle, false, &mut nearest);
            }
        }
        (nearest < 1.).then(|| ray.origin + ray.step * nearest)
    }
}

struct Ray {
    origin: Vec3,
    // A segment from the near to the far plane. Its parameter stays the same
    // when transformed into an instance's local coordinates.
    step: Vec3,
}

impl Ray {
    fn crosses_box(&self, (min, max): (Vec3, Vec3), limit: f32) -> bool {
        let mut enter = 0.0_f32;
        let mut exit = limit;
        for axis in 0..3 {
            let start = self.origin[axis];
            let step = self.step[axis];
            if step == 0. {
                if start < min[axis] || start > max[axis] {
                    return false;
                }
                continue;
            }
            let a = (min[axis] - start) / step;
            let b = (max[axis] - start) / step;
            enter = enter.max(a.min(b));
            exit = exit.min(a.max(b));
        }
        enter <= exit
    }

    // Möller–Trumbore intersection, with either triangle winding for double-sided meshes.
    fn hit(&self, [a, b, c]: [Vec3; 3], cull_back: bool, nearest: &mut f32) {
        let edge = b - a;
        let side = c - a;
        let p = self.step.cross(side);
        let det = edge.dot(p);
        let tolerance = f32::EPSILON * edge.length() * p.length();
        if det.abs() <= tolerance || (cull_back && det < 0.) {
            return;
        }
        let offset = self.origin - a;
        let u = offset.dot(p) / det;
        let q = offset.cross(edge);
        let v = self.step.dot(q) / det;
        let t = side.dot(q) / det;
        if u >= 0. && v >= 0. && u + v <= 1. && t >= 0. && t < *nearest {
            *nearest = t;
        }
    }
}

#[test]
fn picks_the_frontmost_surface_at_the_pointer() {
    use super::{set_camera, take_scene_pass, Camera, Camera3D, Projection};
    use crate::models::gpu::GpuMesh;

    for projection in [Projection::Orthographics, Projection::Perspective] {
        let camera = Camera3D {
            position: Vec3::Z * 5.,
            target: Vec3::ZERO,
            projection,
            fovy: if projection == Projection::Perspective {
                0.8
            } else {
                4.
            },
            ..Default::default()
        };
        set_camera(&camera, Default::default());
        let mesh = GpuMesh::from_triangles(
            &[[-1., -1., 0.], [1., -1., 0.], [0., 1., 0.]].map(|p| GpuVertex::unlit(p, [1.; 4])),
            true,
        )
        .unwrap();
        mesh.draw(Mat4::from_translation(Vec3::NEG_Z));
        mesh.draw(Mat4::from_translation(Vec3::Z));
        let expected = Vec3::new(0.2, -0.1, 1.);
        let pointer = camera.matrix().project_point3(expected).truncate();
        let picking = Picking::from_pass(take_scene_pass().unwrap());
        assert!(picking
            .surface_at(pointer)
            .unwrap()
            .abs_diff_eq(expected, 1e-5));
        assert!(picking.surface_at(Vec2::splat(0.95)).is_none());
    }
}
