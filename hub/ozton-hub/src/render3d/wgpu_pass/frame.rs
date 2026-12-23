use super::*;

impl Frame {
    pub fn draw(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        renderer: &mut SceneRenderer,
    ) -> Result<crate::render3d::presentation::Image, String> {
        use wgpu::util::DeviceExt;
        let mut encoder = device.create_command_encoder(&Default::default());
        let [width, height] = self.size;
        renderer.ensure_target(device, self.target_key, width, height);

        renderer.meshes.retain(|_, m| m.source.strong_count() != 0);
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
                    source: std::sync::Arc::downgrade(mesh),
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
                            texture_binding_view_dimension: None,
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
            camera_pos: [
                eye.x,
                eye.y,
                eye.z,
                f32::from(self.pass.effects.detail)
                    + 2.0 * f32::from(self.pass.effects.reflections),
            ],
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

        let target = renderer
            .targets
            .get_mut(&self.target_key)
            .ok_or("Missing scene target")?;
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
            multiview_mask: None,
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                depth_slice: None,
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

        drop(rpass);
        target.presentation.present(device, queue, encoder)
    }
}
