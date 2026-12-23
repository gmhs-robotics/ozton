//! Simulator LCD at the shared timeline cursor.
use ozton_sim_core::protocol::{ScreenPlane, DISPLAY_HEIGHT, DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH};

use crate::{log::Session, render3d::*, scene, sim_events, Form};

#[derive(Default)]
pub struct BrainScreen {
    chunks: Vec<Vec<u8>>,
    panel: Option<std::sync::Arc<gpui::RenderImage>>,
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

            self.panel = pixels(width.into(), height.into(), &rgba);
            if let Some(surface) = &self.surface {
                surface.update_from_bytes(width.into(), height.into(), &rgba);
            } else {
                self.surface = Some(Texture2D::from_rgba8(width, height, &rgba));
            }
            self.chunks = chunks.into_iter().map(<[u8]>::to_vec).collect();
        }
        self.visible = true;
    }

    pub fn frame(&self) -> Option<(std::sync::Arc<gpui::RenderImage>, u16)> {
        self.panel
            .as_ref()
            .filter(|_| self.visible)
            .map(|img| (img.clone(), self.frame_height))
    }

    pub fn panel(&self, ui: &mut Form, interactive: bool) -> Option<(i16, i16)> {
        let panel = self.panel.as_ref().filter(|_| self.visible)?;
        ui.strong("V5 Brain");
        let uv = ui.image(
            panel.clone(),
            f32::from(DISPLAY_WIDTH) / f32::from(self.frame_height),
            interactive,
        )?;
        let pixel =
            |v: f32, extent: u16| (v * f32::from(extent)).clamp(0.0, f32::from(extent - 1)) as i16;
        let y = pixel(uv.y, self.frame_height) - (self.frame_height - DISPLAY_HEIGHT) as i16;
        (y >= 0).then(|| (pixel(uv.x, DISPLAY_WIDTH), y))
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

pub(crate) fn pixels(w: u32, h: u32, rgba: &[u8]) -> Option<std::sync::Arc<gpui::RenderImage>> {
    let mut bytes = rgba.to_vec();
    for px in bytes.as_chunks_mut::<4>().0 {
        px.swap(0, 2);
    }
    let image = image::RgbaImage::from_raw(w, h, bytes)?;
    Some(std::sync::Arc::new(gpui::RenderImage::new(
        smallvec::smallvec![image::Frame::new(image)],
    )))
}
