use wgpu::*;

pub struct Tracer {
    pub(super) trace: RenderPipeline,
    pub(super) resolve: RenderPipeline,
}

impl Tracer {
    pub fn new(device: &Device, format: TextureFormat) -> Self {
        let shader = device.create_shader_module(ShaderModuleDescriptor {
            label: Some("Path integrator"),
            source: ShaderSource::Wgsl(super::PATH_SHADER.into()),
        });
        let pipeline = |name, targets| {
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(name),
                layout: None,
                vertex: VertexState {
                    module: &shader,
                    entry_point: Some("vs_world"),
                    buffers: &[],
                    compilation_options: Default::default(),
                },
                fragment: Some(FragmentState {
                    module: &shader,
                    entry_point: Some(name),
                    targets,
                    compilation_options: Default::default(),
                }),
                depth_stencil: Some(DepthStencilState {
                    format: TextureFormat::Depth32Float,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(CompareFunction::Always),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                primitive: Default::default(),
                multisample: Default::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        Self {
            trace: pipeline(
                "fs_trace",
                &[
                    Some(TextureFormat::Rgba16Float.into()),
                    Some(TextureFormat::Rgba8Unorm.into()),
                ],
            ),
            resolve: pipeline("fs_resolve", &[Some(format.into())]),
        }
    }
}
