//! Directional shadow map fitting, GPU targets, pipelines and depth-only rendering.
use std::collections::HashMap;

use glam::{Mat4, Vec3};

use super::{buffer::ResizableBuffer, CachedMesh, GpuVertex, InstanceRaw, MeshDraw, GL_TO_WGPU};

pub(super) const SHADOW_MAP_SIZE: u32 = 2048;
/// Matches `normalize(vec3(-0.52, 0.78, 0.36))` in `surface.wgsl` and `grid.wgsl`.
const KEY_LIGHT_DIR_RAW: Vec3 = Vec3::new(-0.52, 0.78, 0.36);

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct ShadowUniforms {
    light_view_proj: [[f32; 4]; 4],
}

pub(super) struct ShadowPipelines {
    pub bgl: wgpu::BindGroupLayout,
    pub sampler: wgpu::Sampler,
    pub inst_double: wgpu::RenderPipeline,
    pub inst_cull: wgpu::RenderPipeline,
    pub dyn_pipe: wgpu::RenderPipeline,
}

impl ShadowPipelines {
    pub(super) fn new(device: &wgpu::Device, shader_src: &str) -> Self {
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ozton-3d-shadow-bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("ozton-3d-shadow-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ozton-3d-shadow-shader"),
            source: wgpu::ShaderSource::Wgsl(shader_src.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("ozton-3d-shadow-layout"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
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
            ],
        };
        let make = |label, entry, buffers: &[Option<wgpu::VertexBufferLayout<'_>>], cull_mode| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some(entry),
                    buffers,
                    compilation_options: Default::default(),
                },
                fragment: None,
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Ccw,
                    cull_mode,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: Default::default(),
                    bias: wgpu::DepthBiasState {
                        constant: 2,
                        slope_scale: 1.5,
                        clamp: 0.0,
                    },
                }),
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        let inst_buffers = [Some(vertex_layout.clone()), Some(instance_layout)];
        let dyn_buffers = [Some(vertex_layout)];
        Self {
            bgl,
            sampler,
            inst_double: make(
                "ozton-3d-shadow-inst-double",
                "vs_shadow_static",
                &inst_buffers,
                None,
            ),
            inst_cull: make(
                "ozton-3d-shadow-inst-cull",
                "vs_shadow_static",
                &inst_buffers,
                Some(wgpu::Face::Back),
            ),
            dyn_pipe: make(
                "ozton-3d-shadow-dyn",
                "vs_shadow_dynamic",
                &dyn_buffers,
                None,
            ),
        }
    }
}

pub(super) struct ShadowTarget {
    pub size: u32,
    pub view: wgpu::TextureView,
    pub uniform_buf: wgpu::Buffer,
    pub bg: wgpu::BindGroup,
    pub instance_buf: ResizableBuffer,
}

impl ShadowTarget {
    pub(super) fn new(device: &wgpu::Device, pipelines: &ShadowPipelines) -> Self {
        let size = SHADOW_MAP_SIZE.min(device.limits().max_texture_dimension_2d);
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("ozton-3d-shadow-map"),
            size: wgpu::Extent3d {
                width: size,
                height: size,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let view = tex.create_view(&Default::default());
        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ozton-3d-shadow-uniform"),
            size: std::mem::size_of::<ShadowUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ozton-3d-shadow-bg"),
            layout: &pipelines.bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buf.as_entire_binding(),
            }],
        });
        Self {
            size,
            view,
            uniform_buf,
            bg,
            instance_buf: ResizableBuffer::new(
                "ozton-3d-shadow-instances",
                wgpu::BufferUsages::VERTEX,
            ),
        }
    }
}

pub(super) struct ShadowFit {
    pub light_view_proj: Mat4,
    pub params: [f32; 4],
}

impl ShadowFit {
    pub(super) const DISABLED: Self = Self {
        light_view_proj: Mat4::IDENTITY,
        params: [0.0, 0.0, 0.0, 0.0],
    };
}

fn expand_box(min: &mut Vec3, max: &mut Vec3, point: Vec3) {
    if point.is_finite() {
        *min = min.min(point);
        *max = max.max(point);
    }
}

fn world_aabb(local_min: Vec3, local_max: Vec3, world: Mat4) -> Option<(Vec3, Vec3)> {
    if !local_min.is_finite() || !local_max.is_finite() || local_min.x > local_max.x {
        return None;
    }
    let center = world.transform_point3((local_min + local_max) * 0.5);
    let half_local = (local_max - local_min) * 0.5;
    let half = Vec3::new(
        world.x_axis.x.abs() * half_local.x
            + world.y_axis.x.abs() * half_local.y
            + world.z_axis.x.abs() * half_local.z,
        world.x_axis.y.abs() * half_local.x
            + world.y_axis.y.abs() * half_local.y
            + world.z_axis.y.abs() * half_local.z,
        world.x_axis.z.abs() * half_local.x
            + world.y_axis.z.abs() * half_local.y
            + world.z_axis.z.abs() * half_local.z,
    );
    (center.is_finite() && half.is_finite()).then_some((center - half, center + half))
}

fn fit_bounds(min: Vec3, max: Vec3, map_size: u32) -> Option<ShadowFit> {
    if min.x > max.x || !min.is_finite() || !max.is_finite() || map_size == 0 {
        return None;
    }
    let center = (min + max) * 0.5;
    let light_dir = KEY_LIGHT_DIR_RAW.normalize();
    let up = if light_dir.y.abs() > 0.99 {
        Vec3::Z
    } else {
        Vec3::Y
    };
    let base_view = Mat4::look_to_rh(center, -light_dir, up);
    let mut lmin = Vec3::splat(f32::INFINITY);
    let mut lmax = Vec3::splat(f32::NEG_INFINITY);
    for sx in [min.x, max.x] {
        for sy in [min.y, max.y] {
            for sz in [min.z, max.z] {
                let p = base_view.transform_point3(Vec3::new(sx, sy, sz));
                lmin = lmin.min(p);
                lmax = lmax.max(p);
            }
        }
    }
    // Snap the orthographic window center to shadow-map texels to prevent edge swimming.
    let span = (lmax.x - lmin.x).max(lmax.y - lmin.y).max(0.30) * 1.06;
    let texel_world_m = span / map_size as f32;
    let cx = (((lmin.x + lmax.x) * 0.5) / texel_world_m).floor() * texel_world_m;
    let cy = (((lmin.y + lmax.y) * 0.5) / texel_world_m).floor() * texel_world_m;
    let half = span * 0.5;

    let z_pad = (lmax.z - lmin.z).max(0.30) * 0.25 + 0.35;
    let z_near_view = lmax.z + z_pad;
    let z_far_view = lmin.z - z_pad;
    let depth = (z_near_view - z_far_view).max(0.25);
    let view = Mat4::from_translation(Vec3::new(0.0, 0.0, -z_near_view)) * base_view;
    let proj = Mat4::orthographic_rh_gl(cx - half, cx + half, cy - half, cy + half, 0.0, depth);
    let light_view_proj = GL_TO_WGPU * proj * view;

    // Gentle PCF kernel width (~1.25 texels) and NDC depth bias scaled for the fitted depth span.
    let pcf_step_uv = 1.25 / map_size as f32;
    let depth_bias = (0.0008 / depth).clamp(0.00015, 0.0012);
    Some(ShadowFit {
        light_view_proj,
        params: [1.0, texel_world_m, pcf_step_uv, depth_bias],
    })
}

pub(super) struct PreparedShadow {
    pub fit: ShadowFit,
    batches: Vec<(bool, u64, u32, u32)>,
    instances: Vec<InstanceRaw>,
}

impl PreparedShadow {
    pub(super) fn prepare(
        static_draws: &[MeshDraw],
        dyn_tris: &[GpuVertex],
        full_cad: bool,
        map_size: u32,
    ) -> Self {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for (mesh, world, tint) in static_draws {
            if mesh.has_transparency || tint.is_some_and(|c| c.a < 0.99) {
                continue;
            }
            if let Some((bmin, bmax)) = world_aabb(mesh.bounds.0, mesh.bounds.1, *world) {
                expand_box(&mut min, &mut max, bmin);
                expand_box(&mut min, &mut max, bmax);
            }
        }
        let mut has_lit_dyn = false;
        for v in dyn_tris {
            if Vec3::from_array(v.normal).length_squared() >= 0.0025 {
                has_lit_dyn = true;
                expand_box(&mut min, &mut max, Vec3::from_array(v.pos));
            }
        }
        let Some(fit) = fit_bounds(min, max, map_size) else {
            return Self {
                fit: ShadowFit::DISABLED,
                batches: Vec::new(),
                instances: Vec::new(),
            };
        };
        let texel_world_m = fit.params[1];
        let mut grouped: HashMap<(bool, u64), Vec<InstanceRaw>> = HashMap::new();
        for (mesh, world, tint) in static_draws {
            if mesh.has_transparency || tint.is_some_and(|c| c.a < 0.99) {
                continue;
            }
            let chosen = if !full_cad {
                mesh.detail
                    .as_ref()
                    .and_then(|d| {
                        d.levels
                            .iter()
                            .rev()
                            .find(|(err, _)| *err <= texel_world_m * 0.75)
                            .map(|(_, level)| level.as_ref())
                    })
                    .unwrap_or(mesh.as_ref())
            } else {
                mesh.as_ref()
            };
            grouped
                .entry((chosen.cull_back, chosen.id))
                .or_default()
                .push(InstanceRaw::from_model(*world, None));
        }
        let mut keys: Vec<(bool, u64)> = grouped.keys().copied().collect();
        keys.sort_unstable();
        let mut instances = Vec::new();
        let mut batches = Vec::with_capacity(keys.len());
        for key in keys {
            if let Some(list) = grouped.remove(&key) {
                let start = instances.len() as u32;
                instances.extend(list);
                let end = instances.len() as u32;
                batches.push((key.0, key.1, start, end));
            }
        }
        if batches.is_empty() && !has_lit_dyn {
            return Self {
                fit: ShadowFit::DISABLED,
                batches,
                instances,
            };
        }
        Self {
            fit,
            batches,
            instances,
        }
    }

    pub(super) fn upload_missing_meshes(
        device: &wgpu::Device,
        static_draws: &[MeshDraw],
        full_cad: bool,
        texel_world_m: f32,
        meshes: &mut HashMap<u64, CachedMesh>,
    ) {
        use wgpu::util::DeviceExt;
        for (mesh, _, tint) in static_draws {
            if mesh.has_transparency || tint.is_some_and(|c| c.a < 0.99) {
                continue;
            }
            let chosen = if !full_cad {
                mesh.detail
                    .as_ref()
                    .and_then(|d| {
                        d.levels
                            .iter()
                            .rev()
                            .find(|(err, _)| *err <= texel_world_m * 0.75)
                            .map(|(_, level)| level)
                    })
                    .unwrap_or(mesh)
            } else {
                mesh
            };
            meshes.entry(chosen.id).or_insert_with(|| {
                let vbuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("ozton-static-vbuf"),
                    contents: bytemuck::cast_slice(&chosen.vertices),
                    usage: wgpu::BufferUsages::VERTEX,
                });
                let ibuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("ozton-static-ibuf"),
                    contents: bytemuck::cast_slice(&chosen.indices),
                    usage: wgpu::BufferUsages::INDEX,
                });
                CachedMesh {
                    source: std::sync::Arc::downgrade(chosen),
                    vbuf,
                    ibuf,
                    index_count: chosen.indices.len() as u32,
                }
            });
        }
    }

    pub(super) fn enabled(&self) -> bool {
        self.fit.params[0] > 0.5
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn render(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target: &mut ShadowTarget,
        dyn_tri_buf: &ResizableBuffer,
        dyn_tri_count: u32,
        pipelines: &ShadowPipelines,
        meshes: &HashMap<u64, CachedMesh>,
    ) {
        if !self.enabled() {
            return;
        }
        queue.write_buffer(
            &target.uniform_buf,
            0,
            bytemuck::bytes_of(&ShadowUniforms {
                light_view_proj: self.fit.light_view_proj.to_cols_array_2d(),
            }),
        );
        target
            .instance_buf
            .write(device, queue, bytemuck::cast_slice(&self.instances));

        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("ozton-3d-shadow-pass"),
            multiview_mask: None,
            color_attachments: &[],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &target.view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        pass.set_bind_group(0, &target.bg, &[]);

        if let Some(inst_buf) = target.instance_buf.buffer() {
            let mut active_cull: Option<bool> = None;
            pass.set_vertex_buffer(1, inst_buf.slice(..));
            for &(cull_back, mesh_id, start, end) in &self.batches {
                let Some(cached) = meshes.get(&mesh_id) else {
                    continue;
                };
                if active_cull != Some(cull_back) {
                    pass.set_pipeline(if cull_back {
                        &pipelines.inst_cull
                    } else {
                        &pipelines.inst_double
                    });
                    active_cull = Some(cull_back);
                }
                pass.set_vertex_buffer(0, cached.vbuf.slice(..));
                pass.set_index_buffer(cached.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..cached.index_count, 0, start..end);
            }
        }

        if dyn_tri_count > 0 {
            if let Some(vb) = dyn_tri_buf.buffer() {
                pass.set_pipeline(&pipelines.dyn_pipe);
                pass.set_vertex_buffer(0, vb.slice(..));
                pass.draw(0..dyn_tri_count, 0..1);
            }
        }
    }
}
