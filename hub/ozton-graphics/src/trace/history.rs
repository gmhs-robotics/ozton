use super::*;

pub struct History {
    pub(super) scene: scene::Scene,
    pub(super) previous: Option<(u64, Uniforms)>,
    pub(super) samples: u32,
    pub(super) images: [TextureView; 2],
    pub(super) guide: TextureView,
    pub(super) depth: TextureView,
}

impl History {
    /// One per viewport. Recreate on resize or environment texture change.
    pub fn new(device: &Device, [width, height]: [u32; 2]) -> Self {
        let image = |format| {
            device
                .create_texture(&TextureDescriptor {
                    label: Some("Path history"),
                    size: Extent3d {
                        width,
                        height,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: TextureDimension::D2,
                    format,
                    usage: TextureUsages::TEXTURE_BINDING | TextureUsages::RENDER_ATTACHMENT,
                    view_formats: &[],
                    texture_binding_view_dimension: None,
                })
                .create_view(&Default::default())
        };
        Self {
            scene: Default::default(),
            previous: None,
            samples: 0,
            images: std::array::from_fn(|_| image(TextureFormat::Rgba16Float)),
            guide: image(TextureFormat::Rgba8Unorm),
            depth: image(TextureFormat::Depth32Float),
        }
    }
}
