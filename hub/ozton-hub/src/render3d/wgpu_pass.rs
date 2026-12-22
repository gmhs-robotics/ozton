//! Offscreen WebGPU 3D pass + blit into egui_wgpu viewports (main & detached windows).
use std::{collections::HashMap, sync::atomic::Ordering};

use eframe::{
    egui as eg,
    egui_wgpu::{self, wgpu},
};
use glam::Mat4;

use super::{ScenePass, TexturedVertex};
use crate::models::gpu::GpuVertex;

const GL_TO_WGPU: Mat4 = Mat4::from_cols_array(&[
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 0.5, 0.0, //
    0.0, 0.0, 0.5, 1.0,
]);

const MSAA_SAMPLES: u32 = 4;

const COLOR_SHADER: &str = r#"
struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
};
@group(0) @binding(0) var<uniform> frame: FrameUniforms;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) material: vec2<f32>,
};

@vertex
fn vs_static(
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) material: vec2<f32>,
    @location(4) m0: vec4<f32>,
    @location(5) m1: vec4<f32>,
    @location(6) m2: vec4<f32>,
    @location(7) m3: vec4<f32>,
    @location(8) n0: vec3<f32>,
    @location(9) n1: vec3<f32>,
    @location(10) n2: vec3<f32>,
    @location(11) tint: vec4<f32>,
) -> VsOut {
    let model = mat4x4<f32>(m0, m1, m2, m3);
    let normal_mat = mat3x3<f32>(n0, n1, n2);
    let world_p = model * vec4<f32>(pos, 1.0);
    var out: VsOut;
    out.pos = frame.view_proj * world_p;
    out.world_pos = world_p.xyz;
    let n_len = length(normal);
    if (n_len > 0.05) {
        out.world_normal = normalize(normal_mat * normal);
    } else {
        out.world_normal = vec3<f32>(0.0, 0.0, 0.0);
    }
    out.color = select(color, tint, tint.a > 0.0);
    out.material = material;
    return out;
}

@vertex
fn vs_dynamic(
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) material: vec2<f32>,
) -> VsOut {
    var out: VsOut;
    out.pos = frame.view_proj * vec4<f32>(pos, 1.0);
    out.world_pos = pos;
    let n_len = length(normal);
    if (n_len > 0.05) {
        out.world_normal = normalize(normal);
    } else {
        out.world_normal = vec3<f32>(0.0, 0.0, 0.0);
    }
    out.color = color;
    out.material = material;
    return out;
}

@fragment
fn fs_main(in: VsOut, @builtin(front_facing) front_facing: bool) -> @location(0) vec4<f32> {
    let n_len = length(in.world_normal);
    if (n_len < 0.1) {
        return in.color;
    }

    var n = in.world_normal / n_len;
    if (!front_facing) {
        n = -n;
    }

    let albedo = in.color.rgb;
    let metallic = clamp(in.material.x, 0.0, 1.0);
    let roughness = clamp(in.material.y, 0.14, 0.95);
    let v = normalize(frame.camera_pos.xyz - in.world_pos);

    // Three-point studio CAD lighting + hemisphere ambient.
    let key_dir = normalize(vec3<f32>(0.42, 0.86, 0.52));
    let fill_dir = normalize(vec3<f32>(-0.68, 0.44, -0.46));
    let rim_dir = normalize(vec3<f32>(-0.25, 0.35, -0.90));

    let hemi_t = clamp(n.y * 0.5 + 0.5, 0.0, 1.0);
    let hemi = mix(vec3<f32>(0.28, 0.30, 0.35), vec3<f32>(0.58, 0.61, 0.67), hemi_t);

    let ndl_key = max(dot(n, key_dir), 0.0);
    let ndl_fill = max(dot(n, fill_dir), 0.0);
    let ndl_rim = max(dot(n, rim_dir), 0.0);
    let diffuse_light = hemi
        + vec3<f32>(0.72, 0.70, 0.67) * ndl_key
        + vec3<f32>(0.28, 0.32, 0.38) * ndl_fill
        + vec3<f32>(0.16, 0.18, 0.22) * ndl_rim;

    // Specular sheen driven by roughness and metallic factor.
    let shininess = mix(96.0, 8.0, roughness * roughness);
    let h_key = normalize(key_dir + v);
    let h_fill = normalize(fill_dir + v);
    let spec_key = pow(max(dot(n, h_key), 0.0), shininess) * ndl_key;
    let spec_fill = pow(max(dot(n, h_fill), 0.0), shininess * 0.6) * ndl_fill;
    let f0 = mix(vec3<f32>(0.04, 0.04, 0.04), albedo, metallic);
    let spec_strength = mix(0.28, 0.95, 1.0 - roughness);
    let specular = f0 * (spec_key * 1.15 + spec_fill * 0.35) * spec_strength;

    // Grazing Fresnel rim separates dark chassis/wheels from the dark viewport backdrop.
    let fresnel = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    let rim = mix(vec3<f32>(0.14, 0.16, 0.20), albedo * 0.45 + vec3<f32>(0.16), metallic)
        * fresnel * (0.45 + 0.55 * (1.0 - roughness));

    // Subtle ground-plane contact depth cue (no expensive shadow map pass).
    let height_ao = mix(0.84, 1.0, smoothstep(0.0, 0.16, max(in.world_pos.y, 0.0)));
    let diff_weight = mix(1.0, 0.55, metallic);
    var lit = (albedo * diffuse_light * diff_weight + specular + rim) * height_ao;

    // Gentle highlight rolloff to prevent specular clipping on brushed aluminum.
    lit = lit / (vec3<f32>(1.0) + max(lit - vec3<f32>(0.85), vec3<f32>(0.0)) * 0.55);
    return vec4<f32>(clamp(lit, vec3<f32>(0.0), vec3<f32>(1.0)), in.color.a);
}
"#;

const TEXTURED_SHADER: &str = r#"
struct FrameUniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
};
@group(0) @binding(0) var<uniform> frame: FrameUniforms;
@group(1) @binding(0) var t_tex: texture_2d<f32>;
@group(1) @binding(1) var s_tex: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
};

@vertex
fn vs_main(@location(0) pos: vec3<f32>, @location(1) uv: vec2<f32>, @location(2) color: vec4<f32>) -> VsOut {
    var out: VsOut;
    out.pos = frame.view_proj * vec4<f32>(pos, 1.0);
    out.uv = uv;
    out.color = color;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(t_tex, s_tex, in.uv) * in.color;
}
"#;

const BLIT_SHADER: &str = r#"
@group(0) @binding(0) var t_src: texture_2d<f32>;
@group(0) @binding(1) var s_src: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) idx: u32) -> VsOut {
    var pts = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    var out: VsOut;
    let p = pts[idx];
    out.pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(t_src, s_src, in.uv);
}
"#;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrameUniforms {
    view_proj: [[f32; 4]; 4],
    camera_pos: [f32; 4],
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

struct ResizableBuffer {
    buf: Option<wgpu::Buffer>,
    capacity: usize,
    usage: wgpu::BufferUsages,
    label: &'static str,
}

impl ResizableBuffer {
    fn new(label: &'static str, usage: wgpu::BufferUsages) -> Self {
        Self {
            buf: None,
            capacity: 0,
            usage: usage | wgpu::BufferUsages::COPY_DST,
            label,
        }
    }

    fn write(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, bytes: &[u8]) {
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

    fn buffer(&self) -> Option<&wgpu::Buffer> {
        self.buf.as_ref()
    }
}

struct CachedMesh {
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
    blit_bg: wgpu::BindGroup,
    frame_uniform_buf: wgpu::Buffer,
    frame_bg: wgpu::BindGroup,
    instance_buf: ResizableBuffer,
    dyn_tri_buf: ResizableBuffer,
    dyn_line_buf: ResizableBuffer,
}

pub(crate) struct SceneRenderer {
    offscreen_format: wgpu::TextureFormat,
    uniform_bgl: wgpu::BindGroupLayout,
    tex_bgl: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    tri_inst_double: wgpu::RenderPipeline,
    tri_inst_cull: wgpu::RenderPipeline,
    dyn_tri_pipe: wgpu::RenderPipeline,
    lines_pipe: wgpu::RenderPipeline,
    textured_pipe: wgpu::RenderPipeline,
    blit_pipe: wgpu::RenderPipeline,
    meshes: HashMap<u64, CachedMesh>,
    textures: HashMap<u64, CachedTexture>,
    targets: HashMap<u64, OffscreenTarget>,
}

impl SceneRenderer {
    fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let offscreen_format = wgpu::TextureFormat::Rgba8Unorm;
        let uniform_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ozton-3d-uniform-bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ozton-3d-tex-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("ozton-3d-sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let color_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ozton-3d-color"),
            source: wgpu::ShaderSource::Wgsl(COLOR_SHADER.into()),
        });
        let color_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("ozton-3d-color-layout"),
            bind_group_layouts: &[&uniform_bgl],
            push_constant_ranges: &[],
        });
        let vertex_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<GpuVertex>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 12,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 24,
                    shader_location: 2,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 40,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x2,
                },
            ],
        };
        let instance_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<InstanceRaw>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 4,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 16,
                    shader_location: 5,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 32,
                    shader_location: 6,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 48,
                    shader_location: 7,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 64,
                    shader_location: 8,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 76,
                    shader_location: 9,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 88,
                    shader_location: 10,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: std::mem::offset_of!(InstanceRaw, tint) as u64,
                    shader_location: 11,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        };
        let make_color_pipe =
            |label, entry, buffers: &[wgpu::VertexBufferLayout<'_>], topology, cull_mode| {
                device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                    label: Some(label),
                    layout: Some(&color_layout),
                    vertex: wgpu::VertexState {
                        module: &color_shader,
                        entry_point: Some(entry),
                        buffers,
                        compilation_options: Default::default(),
                    },
                    fragment: Some(wgpu::FragmentState {
                        module: &color_shader,
                        entry_point: Some("fs_main"),
                        targets: &[Some(wgpu::ColorTargetState {
                            format: offscreen_format,
                            blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                            write_mask: wgpu::ColorWrites::ALL,
                        })],
                        compilation_options: Default::default(),
                    }),
                    primitive: wgpu::PrimitiveState {
                        topology,
                        front_face: wgpu::FrontFace::Ccw,
                        cull_mode,
                        ..Default::default()
                    },
                    depth_stencil: Some(wgpu::DepthStencilState {
                        format: wgpu::TextureFormat::Depth32Float,
                        depth_write_enabled: true,
                        depth_compare: wgpu::CompareFunction::LessEqual,
                        stencil: Default::default(),
                        bias: Default::default(),
                    }),
                    multisample: wgpu::MultisampleState {
                        count: MSAA_SAMPLES,
                        mask: !0,
                        alpha_to_coverage_enabled: false,
                    },
                    multiview: None,
                    cache: None,
                })
            };

        let inst_buffers = [vertex_layout.clone(), instance_layout];
        let dyn_buffers = [vertex_layout];
        let tri_inst_double = make_color_pipe(
            "ozton-3d-tri-inst-double",
            "vs_static",
            &inst_buffers,
            wgpu::PrimitiveTopology::TriangleList,
            None,
        );
        let tri_inst_cull = make_color_pipe(
            "ozton-3d-tri-inst-cull",
            "vs_static",
            &inst_buffers,
            wgpu::PrimitiveTopology::TriangleList,
            Some(wgpu::Face::Back),
        );
        let dyn_tri_pipe = make_color_pipe(
            "ozton-3d-dyn-tri",
            "vs_dynamic",
            &dyn_buffers,
            wgpu::PrimitiveTopology::TriangleList,
            None,
        );
        let lines_pipe = make_color_pipe(
            "ozton-3d-lines",
            "vs_dynamic",
            &dyn_buffers,
            wgpu::PrimitiveTopology::LineList,
            None,
        );

        let tex_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ozton-3d-textured"),
            source: wgpu::ShaderSource::Wgsl(TEXTURED_SHADER.into()),
        });
        let tex_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("ozton-3d-tex-layout"),
            bind_group_layouts: &[&uniform_bgl, &tex_bgl],
            push_constant_ranges: &[],
        });
        let textured_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("ozton-3d-tex-pipe"),
            layout: Some(&tex_layout),
            vertex: wgpu::VertexState {
                module: &tex_shader,
                entry_point: Some("vs_main"),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<TexturedVertex>() as wgpu::BufferAddress,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            offset: 0,
                            shader_location: 0,
                            format: wgpu::VertexFormat::Float32x3,
                        },
                        wgpu::VertexAttribute {
                            offset: 12,
                            shader_location: 1,
                            format: wgpu::VertexFormat::Float32x2,
                        },
                        wgpu::VertexAttribute {
                            offset: 20,
                            shader_location: 2,
                            format: wgpu::VertexFormat::Float32x4,
                        },
                    ],
                }],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &tex_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: offscreen_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: MSAA_SAMPLES,
                mask: !0,
                alpha_to_coverage_enabled: false,
            },
            multiview: None,
            cache: None,
        });

        let blit_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ozton-3d-blit"),
            source: wgpu::ShaderSource::Wgsl(BLIT_SHADER.into()),
        });
        let blit_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("ozton-3d-blit-layout"),
            bind_group_layouts: &[&tex_bgl],
            push_constant_ranges: &[],
        });
        let blit_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("ozton-3d-blit-pipe"),
            layout: Some(&blit_layout),
            vertex: wgpu::VertexState {
                module: &blit_shader,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &blit_shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Self {
            offscreen_format,
            uniform_bgl,
            tex_bgl,
            sampler,
            tri_inst_double,
            tri_inst_cull,
            dyn_tri_pipe,
            lines_pipe,
            textured_pipe,
            blit_pipe,
            meshes: HashMap::new(),
            textures: HashMap::new(),
            targets: HashMap::new(),
        }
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
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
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
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let blit_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ozton-3d-blit-bg"),
            layout: &self.tex_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&resolve_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
            ],
        });
        let frame_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ozton-3d-frame-uniform"),
            size: std::mem::size_of::<FrameUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let frame_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ozton-3d-frame-bg"),
            layout: &self.uniform_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: frame_uniform_buf.as_entire_binding(),
            }],
        });
        self.targets.insert(
            key,
            OffscreenTarget {
                width,
                height,
                msaa_color_view,
                resolve_view,
                depth_view,
                blit_bg,
                frame_uniform_buf,
                frame_bg,
                instance_buf: ResizableBuffer::new(
                    "ozton-3d-instances",
                    wgpu::BufferUsages::VERTEX,
                ),
                dyn_tri_buf: ResizableBuffer::new("ozton-dyn-tris", wgpu::BufferUsages::VERTEX),
                dyn_line_buf: ResizableBuffer::new("ozton-dyn-lines", wgpu::BufferUsages::VERTEX),
            },
        );
    }
}

pub fn init_renderer(render_state: &egui_wgpu::RenderState) {
    let renderer = SceneRenderer::new(&render_state.device, render_state.target_format);
    render_state
        .renderer
        .write()
        .callback_resources
        .insert(renderer);
}

struct SceneCallback {
    target_key: u64,
    rect: eg::Rect,
    bg: [f64; 4],
    pass: ScenePass,
}

impl egui_wgpu::CallbackTrait for SceneCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        screen_descriptor: &egui_wgpu::ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        use wgpu::util::DeviceExt;
        let Some(renderer) = callback_resources.get_mut::<SceneRenderer>() else {
            return Vec::new();
        };
        let ppp = screen_descriptor.pixels_per_point.max(1.0);
        let max_dim = device.limits().max_texture_dimension_2d.max(1);
        let width = ((self.rect.width() * ppp).round() as u32).clamp(1, max_dim);
        let height = ((self.rect.height() * ppp).round() as u32).clamp(1, max_dim);
        renderer.ensure_target(device, self.target_key, width, height);

        // Upload any new static meshes once into immutable VRAM buffers.
        for (mesh, ..) in &self.pass.static_draws {
            renderer.meshes.entry(mesh.id).or_insert_with(|| {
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
                    vbuf,
                    ibuf,
                    index_count: mesh.indices.len() as u32,
                }
            });
        }

        // Upload any updated textures (e.g., V5 Brain LCD).
        for draw in &self.pass.textured {
            let ver = draw.texture.inner.version.load(Ordering::Acquire);
            let needs_upload = renderer
                .textures
                .get(&draw.texture.inner.id)
                .is_none_or(|c| c.version != ver);
            if needs_upload {
                if let Ok(guard) = draw.texture.inner.state.read() {
                    let (tw, th, ref bytes) = *guard;
                    if tw > 0 && th > 0 && bytes.len() == (tw * th * 4) as usize {
                        let tex = device.create_texture(&wgpu::TextureDescriptor {
                            label: Some("ozton-3d-user-tex"),
                            size: wgpu::Extent3d {
                                width: tw,
                                height: th,
                                depth_or_array_layers: 1,
                            },
                            mip_level_count: 1,
                            sample_count: 1,
                            dimension: wgpu::TextureDimension::D2,
                            format: wgpu::TextureFormat::Rgba8Unorm,
                            usage: wgpu::TextureUsages::TEXTURE_BINDING
                                | wgpu::TextureUsages::COPY_DST,
                            view_formats: &[],
                        });
                        queue.write_texture(
                            wgpu::TexelCopyTextureInfo {
                                texture: &tex,
                                mip_level: 0,
                                origin: wgpu::Origin3d::ZERO,
                                aspect: wgpu::TextureAspect::All,
                            },
                            bytes,
                            wgpu::TexelCopyBufferLayout {
                                offset: 0,
                                bytes_per_row: Some(tw * 4),
                                rows_per_image: Some(th),
                            },
                            wgpu::Extent3d {
                                width: tw,
                                height: th,
                                depth_or_array_layers: 1,
                            },
                        );
                        let view = tex.create_view(&Default::default());
                        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("ozton-3d-user-tex-bg"),
                            layout: &renderer.tex_bgl,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: wgpu::BindingResource::TextureView(&view),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: wgpu::BindingResource::Sampler(&renderer.sampler),
                                },
                            ],
                        });
                        renderer.textures.insert(
                            draw.texture.inner.id,
                            CachedTexture {
                                version: ver,
                                bind_group: bg,
                            },
                        );
                    }
                }
            }
        }

        let vp_wgpu = GL_TO_WGPU * self.pass.view_proj;
        let eye = self.pass.camera_pos;
        let frame_uniforms = FrameUniforms {
            view_proj: vp_wgpu.to_cols_array_2d(),
            camera_pos: [eye.x, eye.y, eye.z, 1.0],
        };

        // Group static meshes into hardware-instanced draw batches: opaque first, then
        // translucent, keyed by (has_transparency, cull_back, mesh_id).
        struct InstancedBatch {
            mesh_id: u64,
            cull_back: bool,
            start: u32,
            end: u32,
        }
        let mut grouped: HashMap<(bool, bool, u64), Vec<InstanceRaw>> = HashMap::new();
        for (mesh, world, tint) in &self.pass.static_draws {
            grouped
                .entry((
                    mesh.has_transparency || tint.is_some(),
                    mesh.cull_back,
                    mesh.id,
                ))
                .or_default()
                .push(InstanceRaw::from_model(*world, *tint));
        }
        let mut group_keys: Vec<(bool, bool, u64)> = grouped.keys().copied().collect();
        group_keys.sort_unstable();
        let mut instances: Vec<InstanceRaw> = Vec::with_capacity(self.pass.static_draws.len());
        let mut batches: Vec<InstancedBatch> = Vec::with_capacity(group_keys.len());
        for key in group_keys {
            if let Some(list) = grouped.remove(&key) {
                let start = instances.len() as u32;
                instances.extend(list);
                let end = instances.len() as u32;
                batches.push(InstancedBatch {
                    mesh_id: key.2,
                    cull_back: key.1,
                    start,
                    end,
                });
            }
        }

        let tex_bufs: Vec<(u64, wgpu::Buffer, wgpu::Buffer, u32)> = self
            .pass
            .textured
            .iter()
            .filter(|d| !d.vertices.is_empty() && !d.indices.is_empty())
            .map(|d| {
                let vb = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("ozton-tex-vb"),
                    contents: bytemuck::cast_slice(&d.vertices),
                    usage: wgpu::BufferUsages::VERTEX,
                });
                let ib = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("ozton-tex-ib"),
                    contents: bytemuck::cast_slice(&d.indices),
                    usage: wgpu::BufferUsages::INDEX,
                });
                (d.texture.inner.id, vb, ib, d.indices.len() as u32)
            })
            .collect();

        let Some(target) = renderer.targets.get_mut(&self.target_key) else {
            return Vec::new();
        };
        queue.write_buffer(
            &target.frame_uniform_buf,
            0,
            bytemuck::bytes_of(&frame_uniforms),
        );
        target
            .instance_buf
            .write(device, queue, bytemuck::cast_slice(&instances));
        target
            .dyn_tri_buf
            .write(device, queue, bytemuck::cast_slice(&self.pass.triangles));
        target
            .dyn_line_buf
            .write(device, queue, bytemuck::cast_slice(&self.pass.lines));

        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("ozton-3d-offscreen-pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &target.msaa_color_view,
                resolve_target: Some(&target.resolve_view),
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color {
                        r: self.bg[0],
                        g: self.bg[1],
                        b: self.bg[2],
                        a: self.bg[3],
                    }),
                    store: wgpu::StoreOp::Discard,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &target.depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });

        rpass.set_bind_group(0, &target.frame_bg, &[]);

        if let Some(inst_buf) = target.instance_buf.buffer() {
            let mut active_cull: Option<bool> = None;
            rpass.set_vertex_buffer(1, inst_buf.slice(..));
            for batch in &batches {
                let Some(cached) = renderer.meshes.get(&batch.mesh_id) else {
                    continue;
                };
                if active_cull != Some(batch.cull_back) {
                    rpass.set_pipeline(if batch.cull_back {
                        &renderer.tri_inst_cull
                    } else {
                        &renderer.tri_inst_double
                    });
                    active_cull = Some(batch.cull_back);
                }
                rpass.set_vertex_buffer(0, cached.vbuf.slice(..));
                rpass.set_index_buffer(cached.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                rpass.draw_indexed(0..cached.index_count, 0, batch.start..batch.end);
            }
        }

        if !self.pass.triangles.is_empty() {
            if let Some(vb) = target.dyn_tri_buf.buffer() {
                rpass.set_pipeline(&renderer.dyn_tri_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..self.pass.triangles.len() as u32, 0..1);
            }
        }

        if !self.pass.lines.is_empty() {
            if let Some(vb) = target.dyn_line_buf.buffer() {
                rpass.set_pipeline(&renderer.lines_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..self.pass.lines.len() as u32, 0..1);
            }
        }

        for (tex_id, vb, ib, count) in &tex_bufs {
            let Some(cached_tex) = renderer.textures.get(tex_id) else {
                continue;
            };
            rpass.set_pipeline(&renderer.textured_pipe);
            rpass.set_bind_group(1, &cached_tex.bind_group, &[]);
            rpass.set_vertex_buffer(0, vb.slice(..));
            rpass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint16);
            rpass.draw_indexed(0..*count, 0, 0..1);
        }

        Vec::new()
    }

    fn paint(
        &self,
        _info: eg::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(renderer) = callback_resources.get::<SceneRenderer>() else {
            return;
        };
        let Some(target) = renderer.targets.get(&self.target_key) else {
            return;
        };
        render_pass.set_pipeline(&renderer.blit_pipe);
        render_pass.set_bind_group(0, &target.blit_bg, &[]);
        render_pass.draw(0..3, 0..1);
    }
}

pub(super) fn paint_pass(ui: &eg::Ui, rect: eg::Rect, bg: eg::Color32, pass: ScenePass) {
    let target_key = {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        ui.ctx().viewport_id().hash(&mut h);
        rect.min.x.to_bits().hash(&mut h);
        rect.min.y.to_bits().hash(&mut h);
        rect.width().to_bits().hash(&mut h);
        rect.height().to_bits().hash(&mut h);
        h.finish()
    };
    let cb = SceneCallback {
        target_key,
        rect,
        bg: [
            f64::from(bg.r()) / 255.0,
            f64::from(bg.g()) / 255.0,
            f64::from(bg.b()) / 255.0,
            1.0,
        ],
        pass,
    };
    ui.painter()
        .add(egui_wgpu::Callback::new_paint_callback(rect, cb));
}
