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

const MSAA_SAMPLES: u32 = 4;

const COLOR_SHADER: &str = concat!(
    include_str!("surface.wgsl"),
    "\n",
    include_str!("lighting.wgsl")
);
const LINE_SHADER: &str = include_str!("line.wgsl");
const GRID_SHADER: &str = include_str!("grid.wgsl");
const SHADOW_SHADER: &str = include_str!("shadow.wgsl");

#[cfg(test)]
#[test]
fn scene_shaders_validate() {
    for source in [
        COLOR_SHADER,
        TEXTURED_SHADER,
        LINE_SHADER,
        GRID_SHADER,
        SHADOW_SHADER,
    ] {
        let module = naga::front::wgsl::parse_str(source)
            .unwrap_or_else(|error| panic!("{}", error.emit_to_string(source)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap();
    }
}

const TEXTURED_SHADER: &str = include_str!("textured.wgsl");

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrameUniforms {
    view_proj: [[f32; 4]; 4],
    camera_pos: [f32; 4],
    viewport: [f32; 4],
    light_view_proj: [[f32; 4]; 4],
    shadow_params: [f32; 4],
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
use shadow::{PreparedShadow, ShadowPipelines, ShadowTarget};
struct CachedMesh {
    source: std::sync::Weak<crate::models::gpu::GpuMeshData>,
    vbuf: wgpu::Buffer,
    ibuf: wgpu::Buffer,
    index_count: u32,
}

struct CachedTexture {
    version: u64,
    bind_group: wgpu::BindGroup,
}

struct OffscreenTarget {
    width: u32,
    height: u32,
    msaa_color_view: wgpu::TextureView,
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
    tri_inst_double: wgpu::RenderPipeline,
    tri_inst_cull: wgpu::RenderPipeline,
    tri_inst_trans_double: wgpu::RenderPipeline,
    tri_inst_trans_cull: wgpu::RenderPipeline,
    dyn_tri_pipe: wgpu::RenderPipeline,
    overlay_tri_pipe: wgpu::RenderPipeline,
    grid_pipe: wgpu::RenderPipeline,
    lines_pipe: wgpu::RenderPipeline,
    textured_pipe: wgpu::RenderPipeline,
    meshes: HashMap<u64, CachedMesh>,
    textures: HashMap<u64, CachedTexture>,
    targets: HashMap<u64, OffscreenTarget>,
}

impl SceneRenderer {
    pub(super) fn release_target(&mut self, key: u64) {
        self.targets.remove(&key);
    }

    fn ensure_target(&mut self, device: &wgpu::Device, key: u64, width: u32, height: u32) {
        let needs_new = self
            .targets
            .get(&key)
            .is_none_or(|t| t.width != width || t.height != height);
        if !needs_new {
            return;
        }
        let msaa_color_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("ozton-3d-msaa-color-target"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: MSAA_SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: self.offscreen_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let msaa_color_view = msaa_color_tex.create_view(&Default::default());
        let resolve_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("ozton-3d-color-target"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.offscreen_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let resolve_view = resolve_tex.create_view(&Default::default());
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("ozton-3d-depth-target"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: MSAA_SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let shadow = ShadowTarget::new(device, &self.shadow);
        let frame_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ozton-3d-frame-uniform"),
            size: std::mem::size_of::<FrameUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let frame_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ozton-3d-frame-bg"),
            layout: &self.uniform_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: frame_uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&self.surfaces),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&self.grain_sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&shadow.view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::Sampler(&self.shadow.sampler),
                },
            ],
        });
        self.targets.insert(
            key,
            OffscreenTarget {
                width,
                height,
                msaa_color_view,
                resolve_view,
                depth_view,
                shadow,
                presentation: super::presentation::Target::new(device, resolve_tex),
                frame_uniform_buf,
                frame_bg,
                instance_buf: ResizableBuffer::new(
                    "ozton-3d-instances",
                    wgpu::BufferUsages::VERTEX,
                ),
                dyn_tri_buf: ResizableBuffer::new("ozton-dyn-tris", wgpu::BufferUsages::VERTEX),
                overlay_tri_buf: ResizableBuffer::new(
                    "ozton-overlay-tris",
                    wgpu::BufferUsages::VERTEX,
                ),
                grid_buf: ResizableBuffer::new("ozton-grid", wgpu::BufferUsages::VERTEX),
                underlay_line_buf: ResizableBuffer::new(
                    "ozton-underlay-lines",
                    wgpu::BufferUsages::VERTEX,
                ),
                dyn_line_buf: ResizableBuffer::new("ozton-dyn-lines", wgpu::BufferUsages::VERTEX),
            },
        );
    }
}

pub(super) struct Frame {
    pub target_key: u64,
    pub size: [u32; 2],
    pub scale_factor: f32,
    pub bg: [f64; 4],
    pub pass: ScenePass,
}
