//! Two-pass spatial reconstruction of opaque, display-referred RGB.
//! Both render passes use ordinary sampled 2D textures, including on integrated GPUs.
use wgpu::*;

pub struct Upscaler {
    easu: RenderPipeline,
    rcas: RenderPipeline,
    format: TextureFormat,
}

pub struct UpscaleTarget {
    first: BindGroup,
    intermediate: TextureView,
    second: BindGroup,
    destination: TextureView,
}

impl Upscaler {
    pub fn new(device: &Device, format: TextureFormat) -> Self {
        let module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("FSR 1 spatial reconstruction"),
            source: ShaderSource::Wgsl(include_str!("fsr.wgsl").into()),
        });
        let pipeline = |name| {
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(name),
                layout: None,
                vertex: VertexState {
                    module: &module,
                    entry_point: Some("fullscreen"),
                    buffers: &[],
                    compilation_options: Default::default(),
                },
                fragment: Some(FragmentState {
                    module: &module,
                    entry_point: Some(name),
                    targets: &[Some(format.into())],
                    compilation_options: Default::default(),
                }),
                depth_stencil: None,
                primitive: Default::default(),
                multisample: Default::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        Self {
            easu: pipeline("easu"),
            rcas: pipeline("rcas"),
            format,
        }
    }

    /// Rebuild only when the source or output target changes.
    pub fn bind(
        &self,
        device: &Device,
        source: &TextureView,
        destination: &Texture,
    ) -> UpscaleTarget {
        let intermediate = device
            .create_texture(&TextureDescriptor {
                label: Some("FSR 1 reconstructed color"),
                size: destination.size(),
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D2,
                format: self.format,
                usage: TextureUsages::TEXTURE_BINDING | TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
                texture_binding_view_dimension: None,
            })
            .create_view(&Default::default());
        let bind = |pipeline: &RenderPipeline, view: &TextureView| {
            device.create_bind_group(&BindGroupDescriptor {
                label: Some("FSR 1 input"),
                layout: &pipeline.get_bind_group_layout(0),
                entries: &[BindGroupEntry {
                    binding: 0,
                    resource: BindingResource::TextureView(view),
                }],
            })
        };
        UpscaleTarget {
            first: bind(&self.easu, source),
            second: bind(&self.rcas, &intermediate),
            intermediate,
            destination: destination.create_view(&Default::default()),
        }
    }

    pub fn encode(&self, encoder: &mut CommandEncoder, target: &UpscaleTarget) {
        for (pipeline, input, view) in [
            (&self.easu, &target.first, &target.intermediate),
            (&self.rcas, &target.second, &target.destination),
        ] {
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some("FSR 1"),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: Operations {
                        load: LoadOp::Clear(Color::BLACK),
                        store: StoreOp::Store,
                    },
                })],
                ..Default::default()
            });
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, input, &[]);
            pass.draw(0..3, 0..1);
        }
    }
}
