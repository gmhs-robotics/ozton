//! Linear radiance, with filtered levels for progressively rougher surfaces.
use std::{fs::File, io::BufReader, path::Path};

use image::{codecs::hdr::HdrDecoder, DynamicImage, ImageDecoder};

pub struct Panorama {
    size: [u32; 2],
    levels: Vec<Vec<u16>>,
}

impl Panorama {
    /// Decode on a background thread. Bound allocation before reading pixels.
    pub fn open(path: &Path) -> Result<Self, String> {
        let reader = BufReader::new(File::open(path).map_err(|e| e.to_string())?);
        Self::decode(reader)
    }

    fn decode(reader: impl std::io::Read) -> Result<Self, String> {
        let decoder = HdrDecoder::new(reader).map_err(|e| e.to_string())?;
        let (w, h) = decoder.dimensions();
        if !(2..=4096).contains(&w) || w != h.saturating_mul(2) {
            return Err("Choose a 2:1 Radiance panorama up to 4096 × 2048.".into());
        }
        let mut pixels = DynamicImage::from_decoder(decoder)
            .map_err(|e| e.to_string())?
            .into_rgb32f();
        // imageops clamps filtered RGB to [0,1], including for floating-point
        // pixels. Normalize by the upload format's range, never by display white.
        let range = half::f16::MAX.to_f32();
        for value in pixels.as_mut() {
            *value = value.min(range) / range;
        }
        let mut levels = Vec::new();
        loop {
            let mut data = Vec::with_capacity(pixels.len() / 3 * 4);
            for rgb in pixels.pixels() {
                data.extend(rgb.0.map(|v| half::f16::from_f32(v * range).to_bits()));
                data.push(half::f16::ONE.to_bits());
            }
            levels.push(data);
            let (width, height) = pixels.dimensions();
            if height == 1 {
                break;
            }
            // Filter linear radiance before tone mapping so small highlights
            // continue to contribute to rough surfaces.
            pixels = image::imageops::resize(
                &pixels,
                width / 2,
                height / 2,
                image::imageops::FilterType::Triangle,
            );
        }
        Ok(Self {
            size: [w, h],
            levels,
        })
    }

    pub fn upload(&self, device: &wgpu::Device, queue: &wgpu::Queue) -> wgpu::TextureView {
        let first = (0..self.levels.len())
            .find(|i| self.size[0] >> i <= device.limits().max_texture_dimension_2d)
            .unwrap_or(self.levels.len() - 1);
        let [width, height] = self.size.map(|v| v >> first);
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("Environment radiance"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: (self.levels.len() - first) as u32,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        for (i, data) in self.levels[first..].iter().enumerate() {
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    mip_level: i as u32,
                    ..texture.as_image_copy()
                },
                bytemuck::cast_slice(data),
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some((width >> i) * 8),
                    rows_per_image: None,
                },
                wgpu::Extent3d {
                    width: width >> i,
                    height: height >> i,
                    depth_or_array_layers: 1,
                },
            );
        }
        texture.create_view(&Default::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode_linear_highlights_and_reject_non_panoramas() -> Result<(), String> {
        let mut data = b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 3 +X 6\n".to_vec();
        data.extend([128u8, 64, 32, 130].repeat(18));
        let map = Panorama::decode(&data[..])?;
        assert_eq!(map.size, [6, 3]);
        assert_eq!(map.levels.len(), 2);
        for level in map.levels {
            assert_eq!(half::f16::from_bits(level[0]).to_f32(), 2.);
        }
        assert!(
            Panorama::decode(&b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 4096 +X 8192\n"[..])
                .is_err()
        );
        assert!(
            Panorama::decode(&b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 512 +X 512\n"[..])
                .is_err()
        );
        Ok(())
    }
}
