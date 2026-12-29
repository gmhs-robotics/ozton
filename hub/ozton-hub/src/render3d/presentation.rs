//! The GPUI wgpu backend samples the resolved target on the same queue.
//! Other window backends need a mapped buffer until they support texture import.
use std::sync::Arc;

use gpui::{prelude::*, RenderImage};

#[derive(Clone)]
pub(crate) struct Image {
    pub key: Arc<RenderImage>,
    #[cfg(any(target_os = "linux", target_os = "freebsd"))]
    source: (wgpu::Device, wgpu::Texture),
}

#[cfg(any(target_os = "linux", target_os = "freebsd"))]
pub(super) type Target = Image;

#[cfg(any(target_os = "linux", target_os = "freebsd"))]
impl Image {
    pub(super) fn new(device: &wgpu::Device, texture: wgpu::Texture) -> Self {
        // Only the identity is used. The atlas takes dimensions from the texture.
        let key = RenderImage::new(smallvec::smallvec![image::Frame::new(
            image::RgbaImage::new(1, 1)
        )]);
        Self {
            key: Arc::new(key),
            source: (device.clone(), texture),
        }
    }
    pub(super) fn present(
        &self,
        _: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: wgpu::CommandEncoder,
    ) -> Result<Self, crate::HubError> {
        queue.submit([encoder.finish()]);
        Ok(self.clone())
    }
    pub fn current(&self) -> bool {
        gpui_renderer_wgpu::shared_texture::shared_device()
            .is_some_and(|(device, _)| device == self.source.0)
    }
    pub fn element(&self) -> impl IntoElement {
        let image = self.clone();
        gpui::canvas(
            |_, _, _| (),
            move |bounds, _, window, _| {
                if let Err(error) = gpui_renderer_wgpu::shared_texture::paint_texture(
                    window,
                    bounds,
                    image.key,
                    &image.source.0,
                    &image.source.1,
                ) {
                    eprintln!("Failed to paint the 3D viewport: {error}");
                }
            },
        )
        .size_full()
    }
}

#[cfg(not(any(target_os = "linux", target_os = "freebsd")))]
impl Image {
    pub fn current(&self) -> bool {
        true
    }
    pub fn element(&self) -> impl IntoElement {
        gpui::img(self.key.clone()).size_full()
    }
}

#[cfg(not(any(target_os = "linux", target_os = "freebsd")))]
pub(super) type Target = Readback;

pub(super) struct Readback {
    resolve_tex: wgpu::Texture,
    staging: wgpu::Buffer,
    stride: u32,
}

impl Readback {
    pub(super) fn new(device: &wgpu::Device, resolve_tex: wgpu::Texture) -> Self {
        let (width, height) = (resolve_tex.width(), resolve_tex.height());
        let stride = (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
        let staging = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("GPUI scene readback"),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            size: u64::from(stride) * u64::from(height),
            mapped_at_creation: false,
        });

        Self {
            resolve_tex,
            staging,
            stride,
        }
    }
    #[cfg(not(any(target_os = "linux", target_os = "freebsd")))]
    pub(super) fn present(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: wgpu::CommandEncoder,
    ) -> Result<Image, crate::HubError> {
        let bgra = self.read(device, queue, encoder)?;
        Ok(Image {
            key: Arc::new(RenderImage::new(smallvec::smallvec![image::Frame::new(
                bgra
            )])),
        })
    }

    fn read(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        mut encoder: wgpu::CommandEncoder,
    ) -> Result<image::RgbaImage, crate::HubError> {
        let (width, height) = (self.resolve_tex.width(), self.resolve_tex.height());
        encoder.copy_texture_to_buffer(
            self.resolve_tex.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &self.staging,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(self.stride),
                    rows_per_image: None,
                },
            },
            self.resolve_tex.size(),
        );
        queue.submit([encoder.finish()]);
        let slice = self.staging.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |result| {
            let _ = tx.send(result);
        });
        device.poll(wgpu::PollType::wait_indefinitely())?;
        rx.recv()??;
        let mut bytes = Vec::with_capacity(width as usize * height as usize * 4);
        for row in slice.get_mapped_range()?.chunks_exact(self.stride as usize) {
            bytes.extend_from_slice(&row[..width as usize * 4]);
        }
        self.staging.unmap();
        image::RgbaImage::from_raw(width, height, bytes).ok_or_else(|| "Invalid frame size".into())
    }
}

#[cfg(any(target_os = "linux", target_os = "freebsd"))]
impl Image {
    pub(super) fn read(&self, queue: &wgpu::Queue) -> Result<image::RgbaImage, crate::HubError> {
        let (device, texture) = &self.source;
        Readback::new(device, texture.clone()).read(
            device,
            queue,
            device.create_command_encoder(&Default::default()),
        )
    }
}
