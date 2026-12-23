//! One GPU owner for all Hub windows. Never wait for a GPU fence on GPUI's thread.
use std::{
    sync::{
        mpsc::{self, Receiver, Sender, TryRecvError},
        Arc,
    },
    thread,
};

use gpui::RenderImage;

use super::{
    lod, take_scene_pass,
    wgpu_pass::{Frame, SceneRenderer},
    ACTIVE_PASS,
};

type Output = Result<(Arc<RenderImage>, (usize, usize)), String>;
enum Job {
    Draw(Box<Frame>, Sender<Output>),
    Release(u64),
}
#[derive(Default)]
pub(crate) struct Scenes {
    sender: Option<Sender<Job>>,
}

#[derive(Default)]
pub(crate) struct Viewport {
    pending: Option<Receiver<Output>>,
    pub image: Option<Arc<RenderImage>>,
    pub stats: (usize, usize),
    pub error: Option<String>,
}

impl Scenes {
    pub fn release(&self, id: u64) {
        if let Some(sender) = &self.sender {
            let _ = sender.send(Job::Release(id));
        }
    }

    fn start(&mut self) -> Result<&Sender<Job>, String> {
        if self.sender.is_none() {
            let (tx, rx) = mpsc::channel::<Job>();
            thread::Builder::new()
                .name("ozton-scenes".into())
                .spawn(move || {
                    let mut renderer = pollster::block_on(Gpu::open());
                    for job in rx {
                        match job {
                            Job::Draw(frame, reply) => {
                                let result = match &mut renderer {
                                    Ok(gpu) => gpu.render(*frame),
                                    Err(message) => Err(message.clone()),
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
                })
                .map_err(|e| e.to_string())?;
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
            Err(TryRecvError::Disconnected) => Err("Scene worker stopped".to_string()),
        };
        self.pending = None;
        match result {
            Ok((image, stats)) => {
                if let Some(previous) = self.image.replace(image) {
                    cx.drop_image(previous, None);
                }
                self.stats = stats;
            }
            Err(e) => self.error = Some(e),
        }
        true
    }

    // Allow only one outstanding frame per viewport.
    pub fn submit(
        &mut self,
        scenes: &mut Scenes,
        id: u64,
        size: [u32; 2],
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
            size,
            pass,
            bg: [bg.r.into(), bg.g.into(), bg.b.into(), 1.],
        };
        let (tx, rx) = mpsc::channel();
        match scenes.start().and_then(|s| {
            s.send(Job::Draw(Box::new(frame), tx))
                .map_err(|e| e.to_string())
        }) {
            Ok(()) => self.pending = Some(rx),
            Err(e) => self.error = Some(e),
        }
    }
}

struct Gpu {
    device: wgpu::Device,
    queue: wgpu::Queue,
    renderer: SceneRenderer,
}
impl Gpu {
    async fn open() -> Result<Self, String> {
        let adapter = wgpu::Instance::default()
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..Default::default()
            })
            .await
            .ok_or("No compatible WebGPU adapter")?;
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor::default(), None)
            .await
            .map_err(|e| e.to_string())?;
        let renderer = SceneRenderer::new(&device, &queue);
        Ok(Self {
            device,
            queue,
            renderer,
        })
    }
    fn render(&mut self, mut frame: Frame) -> Output {
        let max = self.device.limits().max_texture_dimension_2d;
        let factor = (max as f32 / *frame.size.iter().max().unwrap() as f32).min(1.);
        frame.size = frame
            .size
            .map(|v| ((v as f32 * factor).round() as u32).max(1));
        let [w, h] = frame.size;
        let stats = lod::select(&mut frame.pass, emath::vec2(w as f32, h as f32));
        let bgra = frame.draw(&self.device, &self.queue, &mut self.renderer)?;
        let image = RenderImage::new(smallvec::smallvec![image::Frame::new(bgra)]);
        Ok((Arc::new(image), stats))
    }
}
