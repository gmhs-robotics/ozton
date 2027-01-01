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
    light: [f32; 4],
    ambient: [f32; 4],
    panels: [[[f32; 4]; 2]; 4],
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

mod buffer {
    pub(super) struct ResizableBuffer {
        buf: Option<wgpu::Buffer>,
        capacity: usize,
        usage: wgpu::BufferUsages,
        label: &'static str,
    }

    impl ResizableBuffer {
        pub(super) fn new(label: &'static str, usage: wgpu::BufferUsages) -> Self {
            Self {
                buf: None,
                capacity: 0,
                usage: usage | wgpu::BufferUsages::COPY_DST,
                label,
            }
        }

        pub(super) fn write(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, bytes: &[u8]) {
            if bytes.is_empty() {
                return;
            }
            if bytes.len() > self.capacity {
                let cap = bytes.len().next_power_of_two().max(4096);
                self.buf = Some(device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(self.label),
                    size: cap as u64,
                    usage: self.usage,
                    mapped_at_creation: false,
                }));
                self.capacity = cap;
            }
            if let Some(buf) = &self.buf {
                queue.write_buffer(buf, 0, bytes);
            }
        }

        pub(super) fn buffer(&self) -> Option<&wgpu::Buffer> {
            self.buf.as_ref()
        }
    }
}
use buffer::ResizableBuffer;
mod frame;
mod pipeline;
mod screen;
mod shadow;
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
    screen: screen::Buffers,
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
    wear: wgpu::TextureView,
    grain_sampler: wgpu::Sampler,
    uniform_bgl: wgpu::BindGroupLayout,
    tex_bgl: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    shadow: ShadowPipelines,
    pipelines: [Pipelines; 2],
    upscaler: Option<ozton_graphics::Upscaler>,
    meshes: HashMap<u64, CachedMesh>,
    textures: HashMap<u64, CachedTexture>,
    targets: HashMap<u64, OffscreenTarget>,
}

struct Pipelines {
    composite: wgpu::RenderPipeline,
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
    pub size: [u32; 2],
    pub scale_factor: f32,
    pub bg: [f64; 4],
    pub pass: ScenePass,
}

impl SceneRenderer {
    fn ensure_target(&mut self, device: &wgpu::Device, frame: &Frame) {
        let key = frame.target_key;
        let [width, height] = frame.size;
        let effects = frame.pass.effects;
        let samples = if effects.msaa { 4 } else { 1 };
        let shadow_size = if effects.shadows {
            effects
                .shadow_size
                .pixels()
                .min(device.limits().max_texture_dimension_2d)
        } else {
            1
        };
        if self.targets.get(&key).is_some_and(|t| {
            t.width == width
                && t.height == height
                && t.output == frame.output
                && t.msaa_color_view.is_some() == effects.msaa
                && t.shadow.size == shadow_size
        }) {
            return;
        }
        let msaa_color_view = effects.msaa.then(|| {
            let msaa_color_tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("ozton-3d-msaa-color-target"),
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: samples,
                dimension: wgpu::TextureDimension::D2,
                format: self.offscreen_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });
            msaa_color_tex.create_view(&Default::default())
        });
        let resolve_tex_descriptor = wgpu::TextureDescriptor {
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
        };
        let resolve_tex = device.create_texture(&resolve_tex_descriptor);
        let resolve_view = resolve_tex.create_view(&Default::default());
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("ozton-3d-depth-target"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: samples,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let shadow = ShadowTarget::new(device, &self.shadow, shadow_size);
        let (presentation_tex, upscale) = if frame.output == frame.size {
            (resolve_tex, None)
        } else {
            let mut desc = resolve_tex_descriptor.clone();
            desc.size.width = frame.output[0];
            desc.size.height = frame.output[1];
            let output = device.create_texture(&desc);
            let upscaler = self.upscaler.get_or_insert_with(|| {
                ozton_graphics::Upscaler::new(device, self.offscreen_format)
            });
            let target = upscaler.bind(device, &resolve_view, &output);
            (output, Some(target))
        };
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
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&self.wear),
                },
            ],
        });
        self.targets.insert(
            key,
            OffscreenTarget {
                width,
                height,
                output: frame.output,
                upscale,
                msaa_color_view,
                resolve_view,
                screen: screen::Buffers::new(
                    device,
                    &self.pipelines[usize::from(effects.msaa)].composite,
                    &frame_uniform_buf,
                    &resolve_tex_descriptor,
                    &depth_view,
                    samples,
                ),
                depth_view,
                shadow,
                presentation: crate::render3d::presentation::Target::new(device, presentation_tex),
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
