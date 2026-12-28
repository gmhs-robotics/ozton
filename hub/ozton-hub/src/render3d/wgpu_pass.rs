//! Persistent WebGPU pipelines, instance buffers and multisampled scene targets.
use std::{collections::HashMap, sync::atomic::Ordering};

use glam::Mat4;

use super::{MeshDraw, ScenePass, TexturedVertex};
use crate::models::gpu::GpuVertex;

const GL_TO_WGPU: Mat4 = Mat4::from_cols_array(&[
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 0.5, 0.0, //
    0.0, 0.0, 0.5, 1.0,
]);

const COLOR_SHADER: &str = concat!(
    include_str!("surface.wgsl"),
    "\n",
    include_str!("lighting.wgsl"),
    "\n",
    include_str!("world.wgsl")
);
const LINE_SHADER: &str = include_str!("line.wgsl");
const GRID_SHADER: &str = include_str!("grid.wgsl");
const SHADOW_SHADER: &str = include_str!("shadow.wgsl");

const TEXTURED_SHADER: &str = include_str!("textured.wgsl");

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrameUniforms {
    view_proj: [[f32; 4]; 4],
    camera_pos: [f32; 4],
    viewport: [f32; 4],
    light_view_proj: [[f32; 4]; 4],
    shadow_params: [f32; 4],
    inverse_vp: [[f32; 4]; 4],
    world: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct InstanceRaw {
    model: [[f32; 4]; 4],
    normal_mat: [[f32; 3]; 3],
    tint: [f32; 4],
}

impl InstanceRaw {
    fn from_model(model: Mat4, tint: Option<super::Color>) -> Self {
        let upper3 = glam::Mat3::from_mat4(model);
        let normal_mat = if upper3.determinant().abs() > 1e-10 {
            upper3.inverse().transpose()
        } else {
            glam::Mat3::IDENTITY
        };
        Self {
            model: model.to_cols_array_2d(),
            tint: tint.map_or([0.; 4], super::Color::to_f32_array),
            normal_mat: normal_mat.to_cols_array_2d(),
        }
    }
}

mod buffer;
use buffer::ResizableBuffer;
mod frame;
mod pipeline;
mod shadow;
mod target;
use shadow::{PreparedShadow, ShadowPipelines, ShadowTarget};
struct CachedMesh {
    source: std::sync::Weak<crate::models::gpu::GpuMeshData>,
    vbuf: wgpu::Buffer,
    ibuf: wgpu::Buffer,
    index_count: u32,
}

impl CachedMesh {
    fn ensure(
        device: &wgpu::Device,
        meshes: &mut HashMap<u64, Self>,
        mesh: &std::sync::Arc<crate::models::gpu::GpuMeshData>,
    ) {
        use wgpu::util::DeviceExt;
        meshes.entry(mesh.id).or_insert_with(|| {
            let vbuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("ozton-static-vbuf"),
                contents: bytemuck::cast_slice(&mesh.vertices),
                usage: wgpu::BufferUsages::VERTEX,
            });
            let ibuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("ozton-static-ibuf"),
                contents: bytemuck::cast_slice(&mesh.indices),
                usage: wgpu::BufferUsages::INDEX,
            });
            CachedMesh {
                source: std::sync::Arc::downgrade(mesh),
                vbuf,
                ibuf,
                index_count: mesh.indices.len() as u32,
            }
        });
    }
}

struct CachedTexture {
    version: u64,
    bind_group: wgpu::BindGroup,
}

struct OffscreenTarget {
    width: u32,
    height: u32,
    output: [u32; 2],
    upscale: Option<ozton_graphics::UpscaleTarget>,
    msaa_color_view: Option<wgpu::TextureView>,
    resolve_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    shadow: ShadowTarget,
    presentation: super::presentation::Target,
    frame_uniform_buf: wgpu::Buffer,
    frame_bg: wgpu::BindGroup,
    instance_buf: ResizableBuffer,
    dyn_tri_buf: ResizableBuffer,
    overlay_tri_buf: ResizableBuffer,
    grid_buf: ResizableBuffer,
    underlay_line_buf: ResizableBuffer,
    dyn_line_buf: ResizableBuffer,
}

pub(crate) struct SceneRenderer {
    offscreen_format: wgpu::TextureFormat,
    surfaces: wgpu::TextureView,
    grain_sampler: wgpu::Sampler,
    uniform_bgl: wgpu::BindGroupLayout,
    tex_bgl: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    shadow: ShadowPipelines,
    pipelines: [Pipelines; 2],
    upscaler: Option<ozton_graphics::Upscaler>,
    panorama: Option<std::sync::Arc<ozton_graphics::Panorama>>,
    radiance: wgpu::TextureView,
    environment_sampler: wgpu::Sampler,
    meshes: HashMap<u64, CachedMesh>,
    textures: HashMap<u64, CachedTexture>,
    targets: HashMap<u64, OffscreenTarget>,
}

struct Pipelines {
    sky: wgpu::RenderPipeline,
    tri_inst_double: wgpu::RenderPipeline,
    tri_inst_cull: wgpu::RenderPipeline,
    tri_inst_trans_double: wgpu::RenderPipeline,
    tri_inst_trans_cull: wgpu::RenderPipeline,
    dyn_tri_pipe: wgpu::RenderPipeline,
    overlay_tri_pipe: wgpu::RenderPipeline,
    grid_pipe: wgpu::RenderPipeline,
    lines_pipe: wgpu::RenderPipeline,
    textured_pipe: wgpu::RenderPipeline,
}

impl SceneRenderer {
    pub(super) fn release_target(&mut self, key: u64) {
        self.targets.remove(&key);
    }
}

pub(super) struct Frame {
    pub target_key: u64,
    pub output: [u32; 2],
    pub panorama: Option<std::sync::Arc<ozton_graphics::Panorama>>,
    pub size: [u32; 2],
    pub scale_factor: f32,
    pub bg: [f64; 4],
    pub pass: ScenePass,
}
