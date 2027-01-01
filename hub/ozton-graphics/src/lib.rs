//! Portable scene pacing and spatial reconstruction for wgpu.
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use wgpu::*;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SyncMode {
    #[default]
    On,
    Adaptive,
    Off,
}

impl SyncMode {
    pub fn present_mode(self) -> wgpu::PresentMode {
        match self {
            Self::On => wgpu::PresentMode::Fifo,
            Self::Adaptive => wgpu::PresentMode::AutoVsync,
            Self::Off => wgpu::PresentMode::AutoNoVsync,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Scaling {
    #[default]
    Native,
    Quality,
    Balanced,
    Performance,
}

impl Scaling {
    pub fn ratio(self) -> f32 {
        match self {
            Self::Native => 1.,
            Self::Quality => 1. / 1.5,
            Self::Balanced => 1. / 1.7,
            Self::Performance => 0.5,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ShadowSize {
    Low,
    #[default]
    High,
    Ultra,
}

impl ShadowSize {
    pub fn pixels(self) -> u32 {
        match self {
            Self::Low => 1024,
            Self::High => 2048,
            Self::Ultra => 4096,
        }
    }
}

/// Track a phase across refreshes. Late frames skip missed slots instead of
/// accumulating latency or queuing catch-up work on the renderer.
#[derive(Default)]
pub struct FramePacer {
    next: Option<Instant>,
    limit: u16,
}

impl FramePacer {
    pub fn admit(&mut self, now: Instant, fps: u16) -> bool {
        if fps != self.limit {
            self.next = None;
            self.limit = fps;
        }
        if fps == 0 {
            return true;
        }
        let interval = Duration::from_secs_f64(1. / f64::from(fps));
        let due = self.next.unwrap_or(now);
        if now < due {
            return false;
        }
        self.next = Some(if now >= due + interval { now } else { due } + interval);
        true
    }
}

/// Two-pass spatial reconstruction of opaque, display-referred RGB.
/// Both render passes use ordinary sampled 2D textures, including on integrated GPUs.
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn non_integer_refresh_and_stalls() {
        let start = Instant::now();
        let mut pacer = FramePacer::default();
        let count = (0..144)
            .filter(|i| pacer.admit(start + Duration::from_secs_f64(f64::from(*i) / 144.), 60))
            .count();
        assert_eq!(count, 60);
        let resumed = start + Duration::from_secs(3);
        assert!(pacer.admit(resumed, 60));
        assert!(!pacer.admit(resumed, 60));
        assert!(pacer.admit(resumed, 30));
        assert!(pacer.admit(resumed, 0));
    }
}
