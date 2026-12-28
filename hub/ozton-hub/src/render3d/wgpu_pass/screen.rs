//! Composite opaque surfaces before drawing glass, the Brain screen and guides.
use wgpu::*;

use super::OffscreenTarget;

pub(super) const MATERIAL: TextureFormat = TextureFormat::Rgba8Unorm;

pub(super) fn pipeline(device: &Device, format: TextureFormat, samples: u32) -> RenderPipeline {
    let mut source = include_str!("../screen.wgsl").to_owned();
    if samples > 1 {
        source = source.replace("texture_depth_2d", "texture_depth_multisampled_2d");
    }
    let module = device.create_shader_module(ShaderModuleDescriptor {
        label: Some("Screen lighting"),
        source: ShaderSource::Wgsl(source.into()),
    });
    device.create_render_pipeline(&RenderPipelineDescriptor {
        label: Some("Screen lighting"),
        layout: None,
        vertex: VertexState {
            module: &module,
            entry_point: Some("fullscreen"),
            buffers: &[],
            compilation_options: Default::default(),
        },
        fragment: Some(FragmentState {
            module: &module,
            entry_point: Some("composite"),
            targets: &[Some(format.into())],
            compilation_options: Default::default(),
        }),
        depth_stencil: None,
        primitive: Default::default(),
        multisample: MultisampleState {
            count: samples,
            ..Default::default()
        },
        multiview_mask: None,
        cache: None,
    })
}

pub(super) struct Buffers {
    pub color: TextureView,
    material: TextureView,
    multisampled: Option<TextureView>,
    input: BindGroup,
}

impl Buffers {
    pub fn new(
        device: &Device,
        pipeline: &RenderPipeline,
        uniforms: &Buffer,
        desc: &TextureDescriptor,
        depth: &TextureView,
        samples: u32,
    ) -> Self {
        let texture = |format, sample_count| {
            device
                .create_texture(&TextureDescriptor {
                    label: Some("Opaque scene"),
                    format,
                    sample_count,
                    usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING,
                    ..desc.clone()
                })
                .create_view(&Default::default())
        };
        let color = texture(desc.format, 1);
        let material = texture(MATERIAL, 1);
        let multisampled = (samples > 1).then(|| texture(MATERIAL, samples));
        let input = device.create_bind_group(&BindGroupDescriptor {
            label: Some("Screen lighting inputs"),
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                BindGroupEntry {
                    binding: 0,
                    resource: uniforms.as_entire_binding(),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: BindingResource::TextureView(&color),
                },
                BindGroupEntry {
                    binding: 2,
                    resource: BindingResource::TextureView(&material),
                },
                BindGroupEntry {
                    binding: 3,
                    resource: BindingResource::TextureView(depth),
                },
            ],
        });
        Self {
            color,
            material,
            multisampled,
            input,
        }
    }

    pub fn material(&self) -> RenderPassColorAttachment<'_> {
        RenderPassColorAttachment {
            view: self.multisampled.as_ref().unwrap_or(&self.material),
            resolve_target: self.multisampled.as_ref().map(|_| &self.material),
            depth_slice: None,
            ops: Operations {
                load: LoadOp::Clear(Color::TRANSPARENT),
                store: if self.multisampled.is_some() {
                    StoreOp::Discard
                } else {
                    StoreOp::Store
                },
            },
        }
    }
}

impl OffscreenTarget {
    pub(super) fn composite(&self, encoder: &mut CommandEncoder, pipeline: &RenderPipeline) {
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("Reflections and contact shading"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: self.msaa_color_view.as_ref().unwrap_or(&self.resolve_view),
                resolve_target: None,
                depth_slice: None,
                ops: Operations {
                    load: LoadOp::Clear(Color::BLACK),
                    store: StoreOp::Store,
                },
            })],
            ..Default::default()
        });
        pass.set_pipeline(pipeline);
        pass.set_bind_group(0, &self.screen.input, &[]);
        pass.draw(0..3, 0..1);
    }

    pub(super) fn overlay<'a>(&self, encoder: &'a mut CommandEncoder) -> RenderPass<'a> {
        encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some("Glass, screens and overlays"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: self.msaa_color_view.as_ref().unwrap_or(&self.resolve_view),
                resolve_target: self.msaa_color_view.as_ref().map(|_| &self.resolve_view),
                depth_slice: None,
                ops: Operations {
                    load: LoadOp::Load,
                    store: if self.msaa_color_view.is_some() {
                        StoreOp::Discard
                    } else {
                        StoreOp::Store
                    },
                },
            })],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &self.depth_view,
                depth_ops: Some(Operations {
                    load: LoadOp::Load,
                    store: StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            ..Default::default()
        })
    }
}
