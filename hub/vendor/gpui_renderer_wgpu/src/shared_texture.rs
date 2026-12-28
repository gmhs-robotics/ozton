//! Ozton extension to GPUI 0.3.0. A window paints a GPU-resident image
//! through the usual sprite path, preserving clipping, ordering and opacity.
use std::{
    cell::RefCell,
    sync::{Arc, Weak},
};

use gpui::{Bounds, Pixels, RenderImage, Window};

use crate::WgpuContext;

type Handles = (Weak<wgpu::Device>, Weak<wgpu::Queue>);
thread_local! {
    // GPUI Linux shares one context across windows on the event thread.
    static CONTEXT: RefCell<Option<Handles>> = const { RefCell::new(None) };
    static PAINT: RefCell<Option<(wgpu::Device, wgpu::Texture)>> = const { RefCell::new(None) };
}

pub(crate) fn observe(context: &WgpuContext) {
    CONTEXT.replace(Some((
        Arc::downgrade(&context.device),
        Arc::downgrade(&context.queue),
    )));
}

/// Obtain the current GPUI device on the UI thread, including after recovery.
pub fn shared_device() -> Option<(wgpu::Device, wgpu::Queue)> {
    CONTEXT.with_borrow(|handles| {
        let (device, queue) = handles.as_ref()?;
        Some((
            device.upgrade()?.as_ref().clone(),
            queue.upgrade()?.as_ref().clone(),
        ))
    })
}

/// Use a unique, stable image key per texture. GPUI synchronously looks up
/// the tile while painting. On a cache miss the atlas takes a texture handle
/// instead of uploading the placeholder pixels. No global image registry.
pub fn paint_texture(
    window: &mut Window,
    bounds: Bounds<Pixels>,
    key: Arc<RenderImage>,
    device: &wgpu::Device,
    texture: &wgpu::Texture,
) -> anyhow::Result<()> {
    struct Clear;
    impl Drop for Clear {
        fn drop(&mut self) {
            PAINT.replace(None);
        }
    }
    let _clear = Clear;
    PAINT.replace(Some((device.clone(), texture.clone())));
    window.paint_image(bounds, bounds, Default::default(), key, 0, false)
}

pub(crate) fn take(device: &wgpu::Device) -> anyhow::Result<Option<wgpu::Texture>> {
    let Some((owner, texture)) = PAINT.take() else {
        return Ok(None);
    };
    anyhow::ensure!(&owner == device, "GPUI graphics device changed");
    Ok(Some(texture))
}

// Window surfaces belong to the GPUI event thread. Apply the preference
// before the next acquisition, including after a device or window rebuild.
thread_local! {
    static PRESENT: std::cell::Cell<Option<wgpu::PresentMode>> = const { std::cell::Cell::new(None) };
}

pub fn set_present_mode(mode: wgpu::PresentMode) {
    PRESENT.set(Some(mode));
}

pub(crate) fn present_mode() -> Option<wgpu::PresentMode> {
    PRESENT.get()
}

/// Optional shared-device extensions, installed before application startup.
/// Keep the standard descriptor as a fallback for driver creation failures.
pub struct DeviceOptions {
    pub configure: fn(&wgpu::Adapter, &mut wgpu::DeviceDescriptor<'_>),
    pub prefer_discrete: bool,
}

pub static DEVICE_OPTIONS: std::sync::OnceLock<DeviceOptions> = std::sync::OnceLock::new();
