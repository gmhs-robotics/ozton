use super::*;

pub(super) fn placeholder(device: &wgpu::Device) -> wgpu::TextureView {
    device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("Empty panorama"),
            size: wgpu::Extent3d::default(),
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        })
        .create_view(&Default::default())
}

impl SceneRenderer {
    pub(super) fn ensure_target(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        frame: &Frame,
    ) {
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
        if self.panorama.as_ref().map(std::sync::Arc::as_ptr)
            != frame.panorama.as_ref().map(std::sync::Arc::as_ptr)
        {
            self.panorama = frame.panorama.clone();
            self.radiance = self
                .panorama
                .as_ref()
                .map_or_else(|| placeholder(device), |map| map.upload(device, queue));
            self.targets.clear();
        }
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
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let shadow = ShadowTarget::new(device, &self.shadow, shadow_size);
        let (presentation_tex, upscale) = if frame.output == frame.size {
            (resolve_tex, None)
        } else {
            let mut desc = resolve_tex_descriptor;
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
                    resource: wgpu::BindingResource::TextureView(&self.radiance),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::Sampler(&self.environment_sampler),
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
