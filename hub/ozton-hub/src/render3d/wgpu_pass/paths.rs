use std::hash::{DefaultHasher, Hasher};

use super::*;

pub(super) struct Traced {
    pub image: trace::Resolve,
    pub overlays: Vec<GpuVertex>,
    pub triangles: u64,
}

pub(super) fn translucent((mesh, _, tint): &MeshDraw) -> bool {
    mesh.has_transparency || tint.is_some_and(|c| c.a < 0.99)
}

impl Frame {
    pub(super) fn trace(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        renderer: &mut SceneRenderer,
        uniforms: FrameUniforms,
    ) -> Result<Option<Traced>, &'static str> {
        let target = renderer
            .targets
            .get_mut(&self.target_key)
            .ok_or("Missing scene target")?;
        if !self.pass.effects.high_quality {
            target.history = None;
            return Ok(None);
        }
        let mut instances = Vec::with_capacity(self.pass.static_draws.len() + 1);
        for (mesh, transform, tint) in self
            .pass
            .static_draws
            .iter()
            .filter(|draw| !translucent(draw))
        {
            if !mesh.indices.is_empty() {
                instances.push(trace::Instance {
                    id: mesh.id,
                    vertices: &mesh.vertices,
                    indices: &mesh.indices,
                    transform: *transform,
                    tint: tint.map(super::super::Color::to_f32_array),
                });
            }
        }
        // Deforming surfaces are world-space triangles. Debug marks and other
        // transparent annotations stay in the depth-tested overlay pass.
        let mut vertices = Vec::new();
        let mut overlays = Vec::new();
        for tri in self.pass.triangles.as_chunks::<3>().0 {
            if tri
                .iter()
                .all(|v| v.normal != [0.; 3] && v.color[3] >= 0.99)
            {
                vertices.extend_from_slice(tri);
            } else {
                overlays.extend_from_slice(tri);
            }
        }
        let indices: Vec<u32> = (0..vertices.len() as u32).collect();
        if !vertices.is_empty() {
            let mut hash = DefaultHasher::new();
            hash.write(bytemuck::cast_slice(&vertices));
            instances.push(trace::Instance {
                id: hash.finish() | (1 << 63),
                vertices: &vertices,
                indices: &indices,
                transform: Mat4::IDENTITY,
                tint: None,
            });
        }
        if instances.is_empty() {
            target.history = None;
            return Ok(None);
        }
        let tracer = renderer
            .tracer
            .get_or_insert_with(|| trace::Tracer::new(device, renderer.offscreen_format));
        let history = target
            .history
            .get_or_insert_with(|| trace::History::new(device, self.size));
        let image = tracer.trace(
            device,
            queue,
            encoder,
            history,
            trace::Inputs {
                uniforms,
                tiles: &renderer.surfaces,
                tile_sampler: &renderer.grain_sampler,
                panorama: &renderer.radiance,
                world_sampler: &renderer.environment_sampler,
                instances: &instances,
                limit: self.pass.effects.samples,
            },
        )?;
        let triangles = instances.iter().map(|i| i.indices.len() as u64 / 3).sum();
        Ok(Some(Traced {
            image,
            overlays,
            triangles,
        }))
    }
}
