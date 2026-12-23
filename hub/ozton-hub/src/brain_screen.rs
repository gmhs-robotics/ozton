//! Simulator LCD at the shared timeline cursor.
use std::{cell::RefCell, sync::Arc};

use ozton_sim_core::protocol::{DISPLAY_HEIGHT, DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH, ScreenPlane};

use crate::{log::Session, render3d::*, scene, sim_events};

pub(crate) const MAX_PIXEL_SCALE: u32 = 6;

struct ScaledCache {
    revision: u64,
    factor: u32,
    image: Arc<gpui::RenderImage>,
}

#[derive(Default)]
pub struct BrainScreen {
    chunks: Vec<Vec<u8>>,
    raw: Option<(u16, u16, Vec<u8>)>,
    revision: u64,
    panel: Option<Arc<gpui::RenderImage>>,
    scaled: RefCell<Option<ScaledCache>>,
    stale: RefCell<Vec<Arc<gpui::RenderImage>>>,
    surface: Option<Texture2D>,
    visible: bool,
    frame_height: u16,
}

impl BrainScreen {
    pub fn update(&mut self, session: &Session, t: f64) {
        self.visible = false;
        let Some(chunks) = sim_events::display_chunks_at(session, t) else {
            return;
        };
        if chunks != self.chunks {
            let Some((width, height, rgba)) =
                sim_events::decode_display_chunks(chunks.iter().copied())
            else {
                return;
            };
            if width != DISPLAY_WIDTH || !matches!(height, DISPLAY_HEIGHT | DISPLAY_LCD_HEIGHT) {
                return;
            }
            self.frame_height = height;
            self.revision = self.revision.wrapping_add(1);

            let bgra = rgba_to_bgra(&rgba);
            if let Some(old) =
                self.panel
                    .replace(bgra_image(width.into(), height.into(), bgra.clone()))
            {
                self.stale.borrow_mut().push(old);
            }
            self.raw = Some((width, height, bgra));
            if let Some(cache) = self.scaled.borrow_mut().take() {
                self.stale.borrow_mut().push(cache.image);
            }
            if let Some(surface) = &self.surface {
                surface.update_from_bytes(width.into(), height.into(), &rgba);
            } else {
                self.surface = Some(Texture2D::from_rgba8(width, height, &rgba));
            }
            self.chunks = chunks.into_iter().map(<[u8]>::to_vec).collect();
        }
        self.visible = true;
    }

    /// Release superseded GPUI images from the texture atlas.
    pub fn drain_stale(&self) -> Vec<Arc<gpui::RenderImage>> {
        std::mem::take(&mut *self.stale.borrow_mut())
    }

    pub fn has_frame(&self) -> bool {
        self.visible && self.panel.is_some()
    }

    pub fn frame_height(&self) -> Option<u16> {
        self.visible.then_some(self.frame_height).filter(|&h| h > 0)
    }

    /// Returns the Brain image upscaled directly by exact integer `factor` (each source pixel
    /// becomes a uniform `factor × factor` block of identical pixels, with no blending) along
    /// with `(frame_height, pixel_width, pixel_height)`.
    pub fn frame_scaled(&self, factor: u32) -> Option<(Arc<gpui::RenderImage>, u16, u32, u32)> {
        if !self.visible {
            return None;
        }
        let (src_w, src_h, ref bgra) = *self.raw.as_ref()?;
        let factor = factor.clamp(1, MAX_PIXEL_SCALE);
        let sw = u32::from(src_w);
        let sh = u32::from(src_h);
        if factor == 1 {
            return self
                .panel
                .clone()
                .map(|img| (img, self.frame_height, sw, sh));
        }
        let pw = sw * factor;
        let ph = sh * factor;
        if let Some(cache) = self.scaled.borrow().as_ref() {
            if cache.revision == self.revision && cache.factor == factor {
                return Some((cache.image.clone(), self.frame_height, pw, ph));
            }
        }
        let upscaled = integer_upscale_bgra(bgra, sw, sh, factor);
        let image = bgra_image(pw, ph, upscaled);
        if let Some(old) = self.scaled.borrow_mut().replace(ScaledCache {
            revision: self.revision,
            factor,
            image: image.clone(),
        }) {
            self.stale.borrow_mut().push(old.image);
        }
        Some((image, self.frame_height, pw, ph))
    }

    pub fn map_touch(uv: emath::Pos2, frame_height: u16) -> Option<(i16, i16)> {
        let pixel =
            |v: f32, extent: u16| (v * f32::from(extent)).clamp(0.0, f32::from(extent - 1)) as i16;
        let y = pixel(uv.y, frame_height) - (frame_height - DISPLAY_HEIGHT) as i16;
        (y >= 0).then(|| (pixel(uv.x, DISPLAY_WIDTH), y))
    }

    pub fn draw(&self, plane: ScreenPlane) {
        let Some(texture) = self.surface.as_ref().filter(|_| self.visible) else {
            return;
        };
        let to_scene = |[x, y, z]: [f32; 3]| scene::ground(x, y, z);
        let center = to_scene(plane.center);
        let right = to_scene(plane.right);
        let down = to_scene(plane.down);
        let vertices = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| {
            Vertex::new2(
                center + (u - 0.5) * right + (v - 0.5) * down,
                vec2(u, v),
                WHITE,
            )
        });
        draw_mesh(&Mesh {
            vertices: vertices.to_vec(),
            indices: vec![0, 2, 1, 0, 3, 2],
            texture: Some(texture.clone()),
        });
    }
}

fn rgba_to_bgra(rgba: &[u8]) -> Vec<u8> {
    let mut bytes = rgba.to_vec();
    for px in bytes.as_chunks_mut::<4>().0 {
        px.swap(0, 2);
    }
    bytes
}

fn integer_upscale_bgra(src: &[u8], sw: u32, sh: u32, factor: u32) -> Vec<u8> {
    debug_assert!(factor >= 2);
    let sw_usize = sw as usize;
    let sh_usize = sh as usize;
    let k = factor as usize;
    let src_stride = sw_usize * 4;
    let dst_stride = src_stride * k;
    let mut out = vec![0u8; dst_stride * sh_usize * k];
    for sy in 0..sh_usize {
        let src_row = &src[sy * src_stride..(sy + 1) * src_stride];
        let base_y = sy * k;
        let first_dst_off = base_y * dst_stride;
        let first_dst_row = &mut out[first_dst_off..first_dst_off + dst_stride];
        for (src_px, dst_block) in src_row
            .as_chunks::<4>()
            .0
            .iter()
            .zip(first_dst_row.chunks_exact_mut(k * 4))
        {
            for dst_px in dst_block.as_chunks_mut::<4>().0 {
                dst_px.copy_from_slice(src_px);
            }
        }
        for copy in 1..k {
            let dst_off = (base_y + copy) * dst_stride;
            out.copy_within(first_dst_off..first_dst_off + dst_stride, dst_off);
        }
    }
    out
}

fn bgra_image(w: u32, h: u32, bgra: Vec<u8>) -> Arc<gpui::RenderImage> {
    let image = image::RgbaImage::from_raw(w, h, bgra).expect("BGRA buffer matches dimensions");
    Arc::new(gpui::RenderImage::new(smallvec::smallvec![
        image::Frame::new(image)
    ]))
}

pub(crate) fn pixels(w: u32, h: u32, rgba: &[u8]) -> Option<Arc<gpui::RenderImage>> {
    let bgra = rgba_to_bgra(rgba);
    let image = image::RgbaImage::from_raw(w, h, bgra)?;
    Some(Arc::new(gpui::RenderImage::new(smallvec::smallvec![
        image::Frame::new(image)
    ])))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integer_upscale_replicates_uniform_pixel_blocks() {
        // 2×2 BGRA: red, blue / green, white
        let src = [
            0, 0, 255, 255, 255, 0, 0, 255, // row 0
            0, 255, 0, 255, 255, 255, 255, 255, // row 1
        ];
        let out = integer_upscale_bgra(&src, 2, 2, 3);
        assert_eq!(out.len(), 6 * 6 * 4);
        let px = |x: usize, y: usize| {
            let i = (y * 6 + x) * 4;
            [out[i], out[i + 1], out[i + 2], out[i + 3]]
        };
        for y in 0..3 {
            for x in 0..3 {
                assert_eq!(px(x, y), [0, 0, 255, 255]);
                assert_eq!(px(x + 3, y), [255, 0, 0, 255]);
                assert_eq!(px(x, y + 3), [0, 255, 0, 255]);
                assert_eq!(px(x + 3, y + 3), [255, 255, 255, 255]);
            }
        }
    }
}
