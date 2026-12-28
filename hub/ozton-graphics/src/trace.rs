//! Progressive opaque path tracing with GPU ray queries. The caller can
//! composite translucent surfaces and overlays against the primary depth.
mod geometry;
mod pipeline;
mod scene;
mod vertex;

pub use geometry::Instance;
pub use pipeline::Tracer;
pub use vertex::GpuVertex;
use wgpu::*;

pub const WORLD_SHADER: &str = include_str!("trace/world.wgsl");
const PATH_SHADER: &str = concat!(
    "enable wgpu_ray_query;\n",
    include_str!("trace/world.wgsl"),
    "\n",
    include_str!("trace/path.wgsl"),
    "\n",
    include_str!("trace/resolve.wgsl")
);

/// Request ray queries only on adapters advertising support. Call before
/// device creation. A device without these features can still rasterize.
pub fn enable(adapter: &Adapter, desc: &mut DeviceDescriptor<'_>) {
    if adapter
        .features()
        .contains(Features::EXPERIMENTAL_RAY_QUERY)
        && adapter.get_info().device_type != DeviceType::Cpu
    {
        desc.required_features |= Features::EXPERIMENTAL_RAY_QUERY;
        desc.required_limits = desc
            .required_limits
            .clone()
            .using_acceleration_structure_values(adapter.limits());
        // SAFETY: Opt into wgpu's experimental ray queries for our own
        // shaders and validated triangle inputs. No user shaders are run.
        desc.experimental_features = unsafe { ExperimentalFeatures::enabled() };
    }
}

#[repr(C)]
#[derive(Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Uniforms {
    pub view_proj: [[f32; 4]; 4],
    pub camera_pos: [f32; 4],
    pub viewport: [f32; 4],
    pub inverse_vp: [[f32; 4]; 4],
    pub world: [f32; 4],
    pub background: [f32; 4],
    /// Number of prior samples, bounces, key shadow visibility, paths per frame.
    pub tracing: [u32; 4],
}

pub struct Inputs<'a> {
    pub uniforms: Uniforms,
    pub tiles: &'a TextureView,
    pub tile_sampler: &'a Sampler,
    pub panorama: &'a TextureView,
    pub world_sampler: &'a Sampler,
    pub instances: &'a [Instance<'a>],
    pub limit: u32,
}

mod history;
pub use history::History;

pub struct Resolve {
    group: BindGroup,
    pub samples: u32,
    pub refining: bool,
    pub integrated: bool,
}

impl Tracer {
    pub fn trace(
        &self,
        device: &Device,
        queue: &Queue,
        encoder: &mut CommandEncoder,
        history: &mut History,
        input: Inputs<'_>,
    ) -> Result<Resolve, &'static str> {
        if input.instances.is_empty() || input.limit == 0 || input.uniforms.tracing[3] == 0 {
            return Err("Path tracing requires geometry and a nonzero sample budget");
        }
        let mut uniforms = input.uniforms;
        let (objects, attributes) =
            history
                .scene
                .prepare(device, queue, encoder, input.instances)?;
        let key = (objects.revision, uniforms);
        if history.previous != Some(key) || history.samples > input.limit {
            history.previous = Some(key);
            history.samples = 0;
        }
        uniforms.tracing[0] = history.samples;
        uniforms.tracing[3] = uniforms.tracing[3].min(input.limit.saturating_sub(history.samples));
        history.samples += uniforms.tracing[3];
        let buffer = device.create_buffer_init(&util::BufferInitDescriptor {
            label: Some("Path settings"),
            contents: bytemuck::bytes_of(&uniforms),
            usage: BufferUsages::UNIFORM,
        });
        fn entry(binding: u32, resource: BindingResource<'_>) -> BindGroupEntry<'_> {
            BindGroupEntry { binding, resource }
        }
        use BindingResource::{Sampler, TextureView as View};
        if uniforms.tracing[3] != 0 {
            let trace = device.create_bind_group(&BindGroupDescriptor {
                label: Some("Path inputs"),
                layout: &self.trace.get_bind_group_layout(0),
                entries: &[
                    entry(0, buffer.as_entire_binding()),
                    entry(1, View(input.tiles)),
                    entry(2, Sampler(input.tile_sampler)),
                    entry(5, View(input.panorama)),
                    entry(6, Sampler(input.world_sampler)),
                    entry(7, objects.tlas.as_binding()),
                    entry(8, objects.instances.as_entire_binding()),
                    entry(9, attributes.as_entire_binding()),
                    entry(10, View(&history.images[0])),
                ],
            });
            let color = |view| {
                Some(RenderPassColorAttachment {
                    view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: Default::default(),
                })
            };
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: Some("Path integration"),
                color_attachments: &[color(&history.images[1]), color(&history.guide)],
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &history.depth,
                    depth_ops: Some(Operations {
                        load: LoadOp::Clear(1.),
                        store: StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_pipeline(&self.trace);
            pass.set_bind_group(0, &trace, &[]);
            pass.draw(0..3, 0..1);
            drop(pass);
            history.images.swap(0, 1);
        }
        let group = device.create_bind_group(&BindGroupDescriptor {
            label: Some("Path resolve"),
            layout: &self.resolve.get_bind_group_layout(0),
            entries: &[
                entry(0, buffer.as_entire_binding()),
                entry(10, View(&history.images[0])),
                entry(11, View(&history.guide)),
                entry(12, View(&history.depth)),
            ],
        });
        Ok(Resolve {
            group,
            samples: history.samples,
            refining: history.samples < input.limit,
            integrated: uniforms.tracing[3] > 0,
        })
    }

    pub fn resolve(&self, pass: &mut RenderPass<'_>, image: &Resolve) {
        pass.set_pipeline(&self.resolve);
        pass.set_bind_group(0, &image.group, &[]);
        pass.draw(0..3, 0..1);
    }
}
use wgpu::util::DeviceExt;

#[cfg(test)]
mod tests;
