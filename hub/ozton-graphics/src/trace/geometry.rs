//! Immutable, indexed triangle meshes. Instances share one BLAS and one range
//! of shading attributes. Positions are only needed during BLAS construction.
use wgpu::{util::DeviceExt, *};

use super::GpuVertex;

pub struct Instance<'a> {
    /// Unique immutable mesh revision, shared by all copies of this geometry.
    pub id: u64,
    pub vertices: &'a [GpuVertex],
    pub indices: &'a [u32],
    pub transform: glam::Mat4,
    pub tint: Option<[f32; 4]>,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub(super) struct Face {
    normals: [u32; 3],
    color: u32,
    material: [f32; 4],
}

fn normal(v: &GpuVertex) -> u32 {
    let [x, y, z] = glam::Vec3::from(v.normal)
        .normalize_or_zero()
        .to_array()
        .map(|n| (n * 127.).round() as i8 as u8);
    u32::from_le_bytes([x, y, z, 0])
}

impl Instance<'_> {
    pub(super) fn validate(&self, limits: &Limits) -> Result<(), &'static str> {
        if self.indices.is_empty()
            || !self.indices.len().is_multiple_of(3)
            || self.indices.len() / 3 > limits.max_blas_primitive_count as usize
            || size_of_val(self.vertices) as u64 > limits.max_buffer_size
            || size_of_val(self.indices) as u64 > limits.max_buffer_size
            || self
                .indices
                .iter()
                .any(|&i| i as usize >= self.vertices.len())
            || self
                .vertices
                .iter()
                .any(|v| !glam::Vec3::from(v.pos).is_finite())
        {
            return Err("Invalid or oversized path mesh");
        }
        Ok(())
    }

    pub(super) fn faces(&self) -> Vec<Face> {
        self.indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|tri| {
                let [a, b, c] = tri.map(|i| &self.vertices[i as usize]);
                Face {
                    normals: [normal(a), normal(b), normal(c)],
                    color: u32::from_le_bytes(a.color.map(|v| (v * 255.).round() as u8)),
                    material: a.material,
                }
            })
            .collect()
    }

    pub(super) fn build(&self, device: &Device, encoder: &mut CommandEncoder) -> Blas {
        let desc = BlasTriangleGeometrySizeDescriptor {
            vertex_format: VertexFormat::Float32x3,
            vertex_count: self.vertices.len() as u32,
            index_format: Some(IndexFormat::Uint32),
            index_count: Some(self.indices.len() as u32),
            flags: AccelerationStructureGeometryFlags::OPAQUE,
        };
        let blas = device.create_blas(
            &CreateBlasDescriptor {
                label: Some("Path mesh"),
                flags: AccelerationStructureFlags::PREFER_FAST_TRACE,
                update_mode: AccelerationStructureUpdateMode::Build,
            },
            BlasGeometrySizeDescriptors::Triangles {
                descriptors: vec![desc.clone()],
            },
        );
        let input = |contents| {
            device.create_buffer_init(&util::BufferInitDescriptor {
                label: Some("Path mesh input"),
                contents,
                usage: BufferUsages::BLAS_INPUT,
            })
        };
        let vertices = input(bytemuck::cast_slice(self.vertices));
        let indices = input(bytemuck::cast_slice(self.indices));
        let triangles = BlasTriangleGeometry {
            size: &desc,
            vertex_buffer: &vertices,
            first_vertex: 0,
            vertex_stride: size_of::<GpuVertex>() as u64,
            index_buffer: Some(&indices),
            first_index: Some(0),
            transform_buffer: None,
            transform_buffer_offset: None,
        };
        encoder.build_acceleration_structures(
            [&BlasBuildEntry {
                blas: &blas,
                geometry: BlasGeometries::TriangleGeometries(vec![triangles]),
            }],
            [],
        );
        blas
    }
}
