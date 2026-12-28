//! Directional shadow map fitting, GPU targets, pipelines and depth-only rendering.
use std::collections::HashMap;

use glam::{Mat4, Vec3};

use super::{buffer::ResizableBuffer, CachedMesh, GpuVertex, MeshDraw, GL_TO_WGPU};

type ShadowInstance = [[f32; 4]; 4];

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct ShadowUniforms {
    light_view_proj: [[f32; 4]; 4],
}

mod bounds;
mod resources;
use bounds::{expand_box, fit_bounds, world_aabb, ShadowFit};
pub(super) use resources::{ShadowPipelines, ShadowTarget};

pub(super) struct PreparedShadow {
    pub fit: ShadowFit,
    batches: Vec<(bool, u64, u32, u32)>,
    instances: Vec<ShadowInstance>,
}

impl PreparedShadow {
    pub(super) fn prepare(
        static_draws: &[MeshDraw],
        dyn_tris: &[GpuVertex],
        effects: crate::render3d::Effects,
        map_size: u32,
        device: &wgpu::Device,
        meshes: &mut HashMap<u64, CachedMesh>,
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
        let Some(fit) = fit_bounds(min, max, map_size, effects.world.key_light()) else {
            return Self {
                fit: ShadowFit::DISABLED,
                batches: Vec::new(),
                instances: Vec::new(),
            };
        };
        let texel_world_m = fit.params[1];
        let mut grouped: HashMap<(bool, u64), Vec<ShadowInstance>> = HashMap::new();
        for (mesh, world, tint) in static_draws {
            if mesh.has_transparency || tint.is_some_and(|c| c.a < 0.99) {
                continue;
            }
            let chosen = if !effects.full_cad {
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
            grouped
                .entry((chosen.cull_back, chosen.id))
                .or_insert_with(|| {
                    CachedMesh::ensure(device, meshes, chosen);
                    Vec::new()
                })
                .push(world.to_cols_array_2d());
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
