use ozton_scene::texture::{LAYERS, PREVIEW_SIZE};
use wgpu::util::DeviceExt;

pub(super) fn surfaces(device: &wgpu::Device, queue: &wgpu::Queue) -> wgpu::TextureView {
    let size = PREVIEW_SIZE as u32;
    device
        .create_texture_with_data(
            queue,
            &wgpu::TextureDescriptor {
                label: Some("Ozton material tiles"),
                size: wgpu::Extent3d {
                    width: size,
                    height: size,
                    depth_or_array_layers: LAYERS.len() as u32,
                },
                mip_level_count: size.ilog2() + 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8Unorm,
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
                texture_binding_view_dimension: None,
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            ozton_scene::PREVIEW_ATLAS,
        )
        .create_view(&Default::default())
}

pub(super) fn wear(device: &wgpu::Device, queue: &wgpu::Queue) -> wgpu::TextureView {
    let size = ozton_scene::texture::WEAR_SIZE as u32;
    device
        .create_texture_with_data(
            queue,
            &wgpu::TextureDescriptor {
                label: Some("Field tyre wear"),
                size: wgpu::Extent3d {
                    width: size,
                    height: size,
                    depth_or_array_layers: 1,
                },
                mip_level_count: size.ilog2() + 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::R8Unorm,
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
                texture_binding_view_dimension: None,
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            ozton_scene::FIELD_WEAR,
        )
        .create_view(&Default::default())
}
