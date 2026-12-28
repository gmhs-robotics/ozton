//! One GPU owner for all Hub windows. Never wait for a GPU fence on GPUI's thread.
use std::{
    sync::mpsc::{self, Receiver, Sender, TryRecvError},
    thread,
    time::Instant,
};

use super::{
    lod,
    picking::Picking,
    presentation::Image,
    stats::{FrameCadence, FrameStats},
    take_scene_pass,
    wgpu_pass::{Frame, SceneRenderer},
    ACTIVE_PASS,
};

type Output = Result<(Image, FrameStats, Picking), crate::HubError>;
enum Job {
    Draw(Box<Frame>, Sender<Output>),
    Release(u64),
}
#[derive(Default)]
pub(crate) struct Scenes {
    pub panorama: Option<std::sync::Arc<ozton_graphics::Panorama>>,
    sender: Option<Sender<Job>>,
    #[cfg(any(target_os = "linux", target_os = "freebsd"))]
    device: Option<wgpu::Device>,
}

#[derive(Default)]
pub(crate) struct Viewport {
    pending: Option<Receiver<Output>>,
    pub image: Option<Image>,
    pub picking: Option<Picking>,
    pub stats: Option<FrameStats>,
    pub cadence: FrameCadence,
    pub error: Option<String>,
}

impl Scenes {
    pub fn release(&self, id: u64) {
        if let Some(sender) = &self.sender {
            let _ = sender.send(Job::Release(id));
        }
    }

    fn start(&mut self) -> Result<&Sender<Job>, crate::HubError> {
        #[cfg(any(target_os = "linux", target_os = "freebsd"))]
        let shared = {
            let handles = gpui_renderer_wgpu::shared_texture::shared_device()
                .ok_or("No GPUI graphics device")?;
            if self.device.as_ref() != Some(&handles.0) {
                self.sender = None;
                self.device = Some(handles.0.clone());
            }
            handles
        };
        if self.sender.is_none() {
            let (tx, rx) = mpsc::channel::<Job>();
            thread::Builder::new()
                .name("ozton-scenes".into())
                .spawn(move || {
                    #[cfg(any(target_os = "linux", target_os = "freebsd"))]
                    let mut renderer: Result<Gpu, crate::HubError> =
                        Ok(Gpu::new(shared.0, shared.1));
                    #[cfg(not(any(target_os = "linux", target_os = "freebsd")))]
                    let mut renderer = pollster::block_on(Gpu::open());
                    for job in rx {
                        match job {
                            Job::Draw(frame, reply) => {
                                let result = match &mut renderer {
                                    Ok(gpu) => gpu.render(*frame),
                                    Err(message) => Err(message.to_string().into()),
                                };
                                let _ = reply.send(result);
                            }
                            Job::Release(id) => {
                                if let Ok(gpu) = &mut renderer {
                                    gpu.renderer.release_target(id);
                                }
                            }
                        }
                    }
                })?;
            self.sender = Some(tx);
        }
        self.sender.as_ref().ok_or("GPU unavailable".into())
    }
}

impl Viewport {
    pub fn pending(&self) -> bool {
        self.pending.is_some()
    }
    pub fn poll(&mut self, cx: &mut gpui::App) -> bool {
        let Some(rx) = &self.pending else {
            return false;
        };
        let result = match rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return false,
            Err(TryRecvError::Disconnected) => Err("Scene worker stopped".into()),
        };
        self.pending = None;
        match result {
            Ok((image, stats, picking)) => {
                self.picking = Some(picking);
                if let Some(previous) = self.image.replace(image) {
                    if self.image.as_ref().map(|next| next.key.id) != Some(previous.key.id) {
                        cx.drop_image(previous.key, None);
                    }
                }
                self.stats = Some(stats);
                self.cadence.record(Instant::now());
            }
            Err(e) => self.error = Some(e.to_string()),
        }
        true
    }

    // Allow only one outstanding frame per viewport.
    pub fn submit(
        &mut self,
        scenes: &mut Scenes,
        id: u64,
        size: [u32; 2],
        scale_factor: f32,
        bg: gpui::Rgba,
        record: impl FnOnce(),
    ) {
        if self.pending.is_some() || self.error.is_some() || size.iter().any(|&v| v < 2) {
            return;
        }
        ACTIVE_PASS.with(|cell| *cell.borrow_mut() = None);
        record();
        let Some(pass) = take_scene_pass() else {
            return;
        };
        let frame = Frame {
            target_key: id,
            panorama: scenes.panorama.clone(),
            output: size,
            size,
            scale_factor: scale_factor.max(1.0),
            pass,
            bg: [bg.r.into(), bg.g.into(), bg.b.into(), 1.],
        };
        let (tx, rx) = mpsc::channel();
        match scenes.start().and_then(|s| {
            s.send(Job::Draw(Box::new(frame), tx))
                .map_err(|e| crate::HubError::from(e.to_string()))
        }) {
            Ok(()) => self.pending = Some(rx),
            Err(e) => self.error = Some(e.to_string()),
        }
    }
}

struct Gpu {
    device: wgpu::Device,
    queue: wgpu::Queue,
    renderer: SceneRenderer,
}
impl Gpu {
    #[cfg(not(any(target_os = "linux", target_os = "freebsd")))]
    async fn open() -> Result<Self, crate::HubError> {
        let adapter = wgpu::Instance::default()
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..Default::default()
            })
            .await?;
        let mut desc = wgpu::DeviceDescriptor::default();
        ozton_graphics::trace::enable(&adapter, &mut desc);
        let (device, queue) = match adapter.request_device(&desc).await {
            Err(_) if !desc.required_features.is_empty() => {
                adapter
                    .request_device(&wgpu::DeviceDescriptor::default())
                    .await?
            }
            result => result?,
        };
        Ok(Self::new(device, queue))
    }
    fn new(device: wgpu::Device, queue: wgpu::Queue) -> Self {
        let renderer = SceneRenderer::new(&device, &queue);
        Self {
            device,
            queue,
            renderer,
        }
    }
    fn render(&mut self, mut frame: Frame) -> Output {
        let start = Instant::now();
        let max = self.device.limits().max_texture_dimension_2d;
        let factor = (max as f32 / *frame.size.iter().max().unwrap() as f32).min(1.);
        frame.size = frame
            .size
            .map(|v| ((v as f32 * factor).round() as u32).max(1));
        frame.output = frame.size;
        let scale = frame.pass.effects.scaling.ratio();
        frame.size = frame
            .output
            .map(|v| ((v as f32 * scale).round() as u32).max(1));
        frame.scale_factor *= factor * scale;
        let [w, h] = frame.size;
        let unavailable = frame.pass.effects.high_quality
            && !self
                .device
                .features()
                .contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY);
        if unavailable {
            frame.pass.effects.use_raster();
        }
        lod::select(&mut frame.pass, emath::vec2(w as f32, h as f32));
        let (image, mut draws) = frame.draw(&self.device, &self.queue, &mut self.renderer)?;
        if unavailable {
            draws.fallback = Some("GPU ray queries unavailable");
        }
        let picking = Picking::from_pass(frame.pass);
        let stats = FrameStats {
            size: frame.size,
            worker_time: start.elapsed(),
            draws,
        };
        Ok((image, stats, picking))
    }
}
