//! A bounded companion request uses the desktop scene worker and its GPU mesh cache.
use super::*;
use crate::render3d::{picking::Picking, ScenePass};

#[derive(Clone)]
pub(crate) struct Remote {
    sender: Sender<Job>,
    #[cfg(any(target_os = "linux", target_os = "freebsd"))]
    queue: wgpu::Queue,
}

impl Scenes {
    pub(crate) fn remote(&mut self) -> Option<Remote> {
        Some(Remote {
            sender: self.start().ok()?.clone(),
            #[cfg(any(target_os = "linux", target_os = "freebsd"))]
            queue: gpui_renderer_wgpu::shared_texture::shared_device()?.1,
        })
    }
}

impl Remote {
    pub(crate) fn pick(size: u32, point: glam::Vec2) -> Option<glam::Vec3> {
        let mut pass = take_scene_pass()?;
        let scale = pass.effects.scaling.ratio();
        lod::select(&mut pass, emath::Vec2::splat((size as f32 * scale).round()));
        Picking::from_pass(pass).surface_at(point)
    }

    pub(crate) fn jpeg(&self, size: u32) -> Result<Vec<u8>, crate::HubError> {
        let pass: ScenePass = take_scene_pass().ok_or("Missing robot scene")?;
        let frame = Frame {
            // One companion render at a time. Keep a single reusable render target.
            target_key: u64::MAX - 3,
            output: [size; 2],
            size: [size; 2],
            scale_factor: 1.,
            pass,
            bg: [0.07, 0.08, 0.09, 1.],
        };
        let (tx, rx) = mpsc::channel();
        self.sender
            .send(Job::Draw(Box::new(frame), tx))
            .map_err(|_| "Scene worker stopped")?;
        let (image, _, _) = rx.recv()??;
        #[cfg(any(target_os = "linux", target_os = "freebsd"))]
        let pixels = image.read(&self.queue)?;
        #[cfg(any(target_os = "linux", target_os = "freebsd"))]
        let bytes = pixels.as_raw();
        #[cfg(not(any(target_os = "linux", target_os = "freebsd")))]
        let bytes = image.key.as_bytes(0).ok_or("Missing scene pixels")?;
        let rgb: Vec<_> = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .flat_map(|p| [p[2], p[1], p[0]])
            .collect();
        let mut jpeg = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 90)
            .encode(&rgb, size, size, image::ExtendedColorType::Rgb8)
            .map_err(|e| e.to_string())?;
        Ok(jpeg)
    }

    #[cfg(test)]
    pub(crate) fn headless() -> Result<Self, crate::HubError> {
        let mut gpu = pollster::block_on(Gpu::open())?;
        #[cfg(any(target_os = "linux", target_os = "freebsd"))]
        let queue = gpu.queue.clone();
        let (sender, jobs) = mpsc::channel();
        thread::spawn(move || {
            while let Ok(Job::Draw(frame, reply)) = jobs.recv() {
                let _ = reply.send(gpu.render(*frame));
            }
        });
        Ok(Self {
            sender,
            #[cfg(any(target_os = "linux", target_os = "freebsd"))]
            queue,
        })
    }
}
