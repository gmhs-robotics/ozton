//! Persistent GPU-resident static meshes uploaded lazily into WebGPU VRAM buffers.
mod tread {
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
            patches: impl Iterator<Item = &'a ozton_simulator::protocol::TreadPatch> + Clone,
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
}
use std::sync::{
    atomic::{AtomicU64, Ordering},
    Arc,
};

use crate::render3d::{self, Mat4, Mesh, Vec3};

static NEXT_MESH_ID: AtomicU64 = AtomicU64::new(1);

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub struct GpuVertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    pub material: [f32; 4],
}

impl GpuVertex {
    pub const fn lit(
        pos: [f32; 3],
        normal: [f32; 3],
        color: [f32; 4],
        metallic: f32,
        roughness: f32,
    ) -> Self {
        Self {
            pos,
            normal,
            color,
            material: [metallic, roughness, 0., 1.],
        }
    }

    pub const fn unlit(pos: [f32; 3], color: [f32; 4]) -> Self {
        Self {
            pos,
            normal: [0.0, 0.0, 0.0],
            color,
            material: [0.0, 1.0, 0., 1.],
        }
    }
}

pub(crate) struct Detail {
    pub center: Vec3,
    pub half: Vec3,
    pub levels: Vec<(f32, Arc<GpuMeshData>)>,
}
pub(crate) struct GpuMeshData {
    pub detail: Option<Detail>,
    pub id: u64,
    pub cull_back: bool,
    pub has_transparency: bool,
    pub vertices: Vec<GpuVertex>,
    pub indices: Vec<u32>,
    pub bounds: (Vec3, Vec3),
}

fn vertex_bounds(vertices: &[GpuVertex]) -> (Vec3, Vec3) {
    vertices.iter().map(|v| Vec3::from_array(v.pos)).fold(
        (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
        |(min, max), point| (min.min(point), max.max(point)),
    )
}

pub struct GpuMesh {
    data: Arc<GpuMeshData>,
}

impl GpuMesh {
    pub(crate) fn data(&self) -> &Arc<GpuMeshData> {
        &self.data
    }

    pub(crate) fn into_data(self) -> Arc<GpuMeshData> {
        self.data
    }

    /// Stores indexed geometry once so repeated CAD parts share GPU buffers.
    pub fn from_indexed(vertices: Vec<GpuVertex>, indices: Vec<u32>) -> Self {
        let has_transparency = vertices.iter().any(|v| v.color[3] < 0.99);
        Self {
            data: Arc::new(GpuMeshData {
                detail: None,
                id: NEXT_MESH_ID.fetch_add(1, Ordering::Relaxed),
                cull_back: false,
                bounds: vertex_bounds(&vertices),
                has_transparency,
                vertices,
                indices,
            }),
        }
    }
    pub fn triangles(&self) -> usize {
        self.data.indices.len() / 3
    }
    pub(super) fn source_triangles(&self) -> impl Iterator<Item = [[f64; 3]; 3]> + Clone + '_ {
        self.data
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|tri| tri.map(|i| self.data.vertices[i as usize].pos.map(f64::from)))
    }
    pub fn with_levels(mut self, min: Vec3, max: Vec3, levels: Vec<(f32, Self)>) -> Self {
        Arc::get_mut(&mut self.data).expect("new mesh").detail = Some(Detail {
            center: (min + max) * 0.5,
            half: (max - min) * 0.5,
            levels: levels.into_iter().map(|(e, m)| (e, m.data)).collect(),
        });
        self
    }

    /// Converts CPU meshes into persistent GPU-backed indexed mesh buffers.
    pub fn from_meshes(meshes: &[Mesh]) -> Result<Self, crate::HubError> {
        let total_verts: usize = meshes.iter().map(|m| m.vertices.len()).sum();
        let total_indices: usize = meshes.iter().map(|m| m.indices.len()).sum();
        let mut verts = Vec::with_capacity(total_verts);
        let mut indices = Vec::with_capacity(total_indices);
        for mesh in meshes {
            let base = verts.len() as u32;
            for v in &mesh.vertices {
                verts.push(GpuVertex {
                    pos: [v.position.x, v.position.y, v.position.z],
                    normal: v.normal,
                    color: [
                        f32::from(v.color[0]) / 255.0,
                        f32::from(v.color[1]) / 255.0,
                        f32::from(v.color[2]) / 255.0,
                        f32::from(v.color[3]) / 255.0,
                    ],
                    material: v.material,
                });
            }
            for &idx in &mesh.indices {
                indices.push(base + u32::from(idx));
            }
        }
        Ok(Self::from_indexed(verts, indices))
    }

    pub fn draw_calls(&self) -> usize {
        usize::from(!self.data.indices.is_empty())
    }

    /// Records this static mesh for GPU rendering with zero per-frame vertex copies.
    pub fn draw(&self, world: Mat4) {
        if self.data.indices.is_empty() {
            return;
        }
        render3d::record_gpu_mesh(&self.data, world, None);
    }

    /// Records many `(mesh, world)` instances inside the active GPU render pass.
    pub fn draw_instances<'a>(items: impl IntoIterator<Item = (&'a Self, Mat4)>) {
        Self::draw_tinted(items, None);
    }

    pub fn draw_tinted<'a>(
        items: impl IntoIterator<Item = (&'a Self, Mat4)>,
        tint: Option<render3d::Color>,
    ) {
        for (mesh, world) in items {
            if !mesh.data.indices.is_empty() {
                render3d::record_gpu_mesh(&mesh.data, world, tint);
            }
        }
    }

    pub fn draw_tinted_single(&self, world: Mat4, tint: Option<render3d::Color>) {
        if !self.data.indices.is_empty() {
            render3d::record_gpu_mesh(&self.data, world, tint);
        }
    }

    /// Ray-mesh intersection in mesh-local coordinates (`ray(t) = origin + step * t`, `0 <= t < limit`).
    pub fn ray_hit(&self, origin: Vec3, step: Vec3, limit: f32) -> Option<f32> {
        let (min, max) = self.data.bounds;
        let mut enter = 0.0_f32;
        let mut exit = limit;
        for axis in 0..3 {
            let start = origin[axis];
            let dir = step[axis];
            if dir == 0.0 {
                if start < min[axis] || start > max[axis] {
                    return None;
                }
                continue;
            }
            let a = (min[axis] - start) / dir;
            let b = (max[axis] - start) / dir;
            enter = enter.max(a.min(b));
            exit = exit.min(a.max(b));
        }
        if enter > exit {
            return None;
        }
        let mut nearest = limit;
        let cull = self.data.cull_back;
        for tri in self.data.indices.as_chunks::<3>().0 {
            let a = Vec3::from_array(self.data.vertices[tri[0] as usize].pos);
            let b = Vec3::from_array(self.data.vertices[tri[1] as usize].pos);
            let c = Vec3::from_array(self.data.vertices[tri[2] as usize].pos);
            if let Some(t) = ray_triangle(origin, step, [a, b, c], cull).filter(|&t| t < nearest) {
                nearest = t;
            }
        }
        (nearest < limit).then_some(nearest)
    }
}

pub(super) fn ray_triangle(
    origin: Vec3,
    step: Vec3,
    [a, b, c]: [Vec3; 3],
    cull: bool,
) -> Option<f32> {
    let edge = b - a;
    let side = c - a;
    let p = step.cross(side);
    let det = edge.dot(p);
    let tol = f32::EPSILON * edge.length() * p.length();
    if det.abs() <= tol || (cull && det < 0.0) {
        return None;
    }
    let offset = origin - a;
    let u = offset.dot(p) / det;
    let q = offset.cross(edge);
    let v = step.dot(q) / det;
    let t = side.dot(q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t >= 0.0).then_some(t)
}
