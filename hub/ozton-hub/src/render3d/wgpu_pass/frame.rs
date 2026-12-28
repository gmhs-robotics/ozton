use super::*;
use crate::render3d::stats::DrawStats;

impl Frame {
    pub fn draw(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        renderer: &mut SceneRenderer,
        shadow_draws: Option<&[MeshDraw]>,
    ) -> Result<(crate::render3d::presentation::Image, DrawStats), crate::HubError> {
        use wgpu::util::DeviceExt;
        let mut encoder = device.create_command_encoder(&Default::default());
        let [width, height] = self.size;
        renderer.ensure_target(device, self);
        let pipes = &renderer.pipelines[usize::from(self.pass.effects.msaa)];

        renderer.meshes.retain(|_, m| m.source.strong_count() != 0);
        // Upload any new static meshes once into immutable VRAM buffers.
        for (mesh, ..) in &self.pass.static_draws {
            CachedMesh::ensure(device, &mut renderer.meshes, mesh);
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

        let prepared_shadow = shadow_draws.map(|draws| {
            let map_size = renderer
                .targets
                .get(&self.target_key)
                .map_or(self.pass.effects.shadow_size.pixels(), |t| t.shadow.size);
            PreparedShadow::prepare(
                draws,
                &self.pass.triangles,
                self.pass.effects,
                map_size,
                device,
                &mut renderer.meshes,
            )
        });
        let (light_view_proj, shadow_params) = prepared_shadow
            .as_ref()
            .filter(|p| p.enabled())
            .map_or((Mat4::IDENTITY, [0.0; 4]), |p| {
                (p.fit.light_view_proj, p.fit.params)
            });

        let vp_wgpu = GL_TO_WGPU * self.pass.view_proj;
        let eye = self.pass.camera_pos;
        let luma = 0.2126 * self.bg[0] + 0.7152 * self.bg[1] + 0.0722 * self.bg[2];
        let rig = self.pass.effects.world.rig();
        let frame_uniforms = FrameUniforms {
            ambient: glam::Vec3::from_array(rig.ambient)
                .extend(rig.panels.len() as f32)
                .to_array(),
            panels: rig.uniforms(),
            view_proj: vp_wgpu.to_cols_array_2d(),
            camera_pos: [
                eye.x,
                eye.y,
                eye.z,
                f32::from(self.pass.effects.detail)
                    + 2.0 * f32::from(self.pass.effects.reflections),
            ],
            viewport: [
                width as f32,
                height as f32,
                self.scale_factor,
                if luma < 0.5 { 1.0 } else { 0.0 },
            ],
            light_view_proj: light_view_proj.to_cols_array_2d(),
            shadow_params,
            inverse_vp: vp_wgpu.inverse().to_cols_array_2d(),
            light: self
                .pass
                .effects
                .world
                .key_light()
                .extend(ozton_scene::texture::WEAR_SPAN_M.recip())
                .to_array(),
            world: [
                self.pass.effects.world as u8 as f32,
                2f32.powi(self.pass.effects.exposure.into()),
                f32::from(self.pass.effects.occlusion),
                f32::from(self.pass.effects.reflections),
            ],
        };

        // Partition static meshes into:
        // 1. Opaque batches (depth-writing, hardware-instanced by `(cull_back, mesh_id)`), drawn
        //    before the floor grid and underlay lines.
        // 2. Translucent batches (depth-read-only, premultiplied Fresnel blending, sorted back to
        //    front by distance to camera), drawn AFTER the floor grid and underlay lines so clear
        //    polycarbonate never erases the grid/axes or self-occludes on mirrored/flipped plates.
        struct InstancedBatch {
            mesh_id: u64,
            cull_back: bool,
            start: u32,
            end: u32,
        }
        let mut opaque_grouped: HashMap<(bool, u64), Vec<InstanceRaw>> = HashMap::new();
        let mut translucent_items: Vec<(f32, bool, u64, InstanceRaw)> = Vec::new();
        for (mesh, world, tint) in &self.pass.static_draws {
            let is_translucent = mesh.has_transparency || tint.is_some_and(|color| color.a < 0.99);
            let raw = InstanceRaw::from_model(*world, *tint);
            if is_translucent {
                let center_local = (mesh.bounds.0 + mesh.bounds.1) * 0.5;
                let center_world = world.transform_point3(center_local);
                let dist_sq = center_world.distance_squared(eye);
                translucent_items.push((dist_sq, mesh.cull_back, mesh.id, raw));
            } else {
                opaque_grouped
                    .entry((mesh.cull_back, mesh.id))
                    .or_default()
                    .push(raw);
            }
        }
        let mut opaque_keys: Vec<(bool, u64)> = opaque_grouped.keys().copied().collect();
        opaque_keys.sort_unstable();
        let mut instances: Vec<InstanceRaw> = Vec::with_capacity(self.pass.static_draws.len());
        let mut opaque_batches: Vec<InstancedBatch> = Vec::with_capacity(opaque_keys.len());
        for key in opaque_keys {
            if let Some(list) = opaque_grouped.remove(&key) {
                let start = instances.len() as u32;
                instances.extend(list);
                let end = instances.len() as u32;
                opaque_batches.push(InstancedBatch {
                    mesh_id: key.1,
                    cull_back: key.0,
                    start,
                    end,
                });
            }
        }
        translucent_items.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut translucent_batches: Vec<InstancedBatch> = Vec::new();
        for (_, cull_back, mesh_id, raw) in translucent_items {
            let idx = instances.len() as u32;
            instances.push(raw);
            if let Some(last) = translucent_batches
                .last_mut()
                .filter(|b| b.mesh_id == mesh_id && b.cull_back == cull_back)
            {
                last.end = idx + 1;
            } else {
                translucent_batches.push(InstancedBatch {
                    mesh_id,
                    cull_back,
                    start: idx,
                    end: idx + 1,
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
            .overlay_tri_buf
            .write(device, queue, bytemuck::cast_slice(&self.pass.overlay_tris));
        if let Some(grid) = &self.pass.grid {
            target
                .grid_buf
                .write(device, queue, bytemuck::bytes_of(grid));
        }
        target.underlay_line_buf.write(
            device,
            queue,
            bytemuck::cast_slice(&self.pass.underlay_lines),
        );
        target
            .dyn_line_buf
            .write(device, queue, bytemuck::cast_slice(&self.pass.lines));

        if let Some(prepared) = prepared_shadow.as_ref() {
            prepared.render(
                device,
                queue,
                &mut encoder,
                &mut target.shadow,
                &target.dyn_tri_buf,
                self.pass.triangles.len() as u32,
                &renderer.shadow,
                &renderer.meshes,
            );
        }

        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("ozton-3d-offscreen-pass"),
            multiview_mask: None,
            color_attachments: &[
                Some(wgpu::RenderPassColorAttachment {
                    depth_slice: None,
                    view: target
                        .msaa_color_view
                        .as_ref()
                        .unwrap_or(&target.screen.color),
                    resolve_target: target
                        .msaa_color_view
                        .as_ref()
                        .map(|_| &target.screen.color),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: self.bg[0],
                            g: self.bg[1],
                            b: self.bg[2],
                            a: self.bg[3],
                        }),
                        store: if target.msaa_color_view.is_some() {
                            wgpu::StoreOp::Discard
                        } else {
                            wgpu::StoreOp::Store
                        },
                    },
                }),
                Some(target.screen.material()),
            ],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &target.depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });

        let mut stats = DrawStats::default();
        rpass.set_bind_group(0, &target.frame_bg, &[]);

        if self.pass.effects.world != crate::render3d::World::Flat {
            rpass.set_pipeline(&pipes.sky);
            rpass.draw(0..3, 0..1);
            stats.record(3, 1);
        }
        if let Some(inst_buf) = target.instance_buf.buffer() {
            let mut active_cull: Option<bool> = None;
            rpass.set_vertex_buffer(1, inst_buf.slice(..));
            for batch in &opaque_batches {
                let Some(cached) = renderer.meshes.get(&batch.mesh_id) else {
                    continue;
                };
                if active_cull != Some(batch.cull_back) {
                    rpass.set_pipeline(if batch.cull_back {
                        &pipes.tri_inst_cull
                    } else {
                        &pipes.tri_inst_double
                    });
                    active_cull = Some(batch.cull_back);
                }
                rpass.set_vertex_buffer(0, cached.vbuf.slice(..));
                rpass.set_index_buffer(cached.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                rpass.draw_indexed(0..cached.index_count, 0, batch.start..batch.end);
                stats.record(cached.index_count, batch.end - batch.start);
            }
        }

        if !self.pass.triangles.is_empty() {
            if let Some(vb) = target.dyn_tri_buf.buffer() {
                rpass.set_pipeline(&pipes.dyn_tri_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..self.pass.triangles.len() as u32, 0..1);
                stats.record(self.pass.triangles.len() as u32, 1);
            }
        }

        drop(rpass);
        target.composite(&mut encoder, &pipes.composite);
        stats.record(3, 1);
        let mut rpass = target.overlay(&mut encoder);
        rpass.set_bind_group(0, &target.frame_bg, &[]);

        // The opaque LCD writes scene depth before translucent meshes blend over it.
        for (tex_id, vb, ib, count) in &tex_bufs {
            let Some(cached_tex) = renderer.textures.get(tex_id) else {
                continue;
            };
            rpass.set_pipeline(&pipes.textured_pipe);
            rpass.set_bind_group(1, &cached_tex.bind_group, &[]);
            rpass.set_vertex_buffer(0, vb.slice(..));
            rpass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint16);
            rpass.draw_indexed(0..*count, 0, 0..1);
            stats.record(*count, 1);
        }

        if self.pass.grid.is_some() {
            if let Some(vb) = target.grid_buf.buffer() {
                rpass.set_pipeline(&pipes.grid_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..6, 0..1);
                stats.record(6, 1);
            }
        }

        if !self.pass.underlay_lines.is_empty() {
            if let Some(vb) = target.underlay_line_buf.buffer() {
                rpass.set_pipeline(&pipes.lines_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..6, 0..self.pass.underlay_lines.len() as u32);
                stats.record(6, self.pass.underlay_lines.len() as u32);
            }
        }

        if !translucent_batches.is_empty() {
            if let Some(inst_buf) = target.instance_buf.buffer() {
                let mut active_cull: Option<bool> = None;
                rpass.set_vertex_buffer(1, inst_buf.slice(..));
                for batch in &translucent_batches {
                    let Some(cached) = renderer.meshes.get(&batch.mesh_id) else {
                        continue;
                    };
                    if active_cull != Some(batch.cull_back) {
                        rpass.set_pipeline(if batch.cull_back {
                            &pipes.tri_inst_trans_cull
                        } else {
                            &pipes.tri_inst_trans_double
                        });
                        active_cull = Some(batch.cull_back);
                    }
                    rpass.set_vertex_buffer(0, cached.vbuf.slice(..));
                    rpass.set_index_buffer(cached.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                    rpass.draw_indexed(0..cached.index_count, 0, batch.start..batch.end);
                    stats.record(cached.index_count, batch.end - batch.start);
                }
            }
        }

        if !self.pass.overlay_tris.is_empty() {
            if let Some(vb) = target.overlay_tri_buf.buffer() {
                rpass.set_pipeline(&pipes.overlay_tri_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..self.pass.overlay_tris.len() as u32, 0..1);
                stats.record(self.pass.overlay_tris.len() as u32, 1);
            }
        }

        if !self.pass.lines.is_empty() {
            if let Some(vb) = target.dyn_line_buf.buffer() {
                rpass.set_pipeline(&pipes.lines_pipe);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.draw(0..6, 0..self.pass.lines.len() as u32);
                stats.record(6, self.pass.lines.len() as u32);
            }
        }

        drop(rpass);
        if let (Some(upscaler), Some(bindings)) = (&renderer.upscaler, &target.upscale) {
            upscaler.encode(&mut encoder, bindings);
        }
        let image = target.presentation.present(device, queue, encoder)?;
        Ok((image, stats))
    }
}
