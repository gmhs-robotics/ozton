//! Simulator LCD at the shared timeline cursor.
use egui_macroquad::egui as eg;
use macroquad::prelude::*;
use ozton_sim_core::protocol::{ScreenPlane, DISPLAY_HEIGHT, DISPLAY_WIDTH};

use crate::{log::Session, scene, sim_events};

#[derive(Default)]
pub struct BrainScreen {
    chunks: Vec<String>,
    panel: Option<eg::TextureHandle>,
    surface: Option<Texture2D>,
    visible: bool,
}

impl BrainScreen {
    pub fn update(&mut self, ctx: &eg::Context, session: &Session, t: f64) {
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
            if (width, height) != (DISPLAY_WIDTH, DISPLAY_HEIGHT) {
                return;
            }
            let image =
                eg::ColorImage::from_rgba_unmultiplied([width.into(), height.into()], &rgba);
            if let Some(panel) = &mut self.panel {
                panel.set(image, eg::TextureOptions::LINEAR);
            } else {
                self.panel = Some(ctx.load_texture("V5 Brain", image, eg::TextureOptions::LINEAR));
            }
            if let Some(surface) = &self.surface {
                surface.update_from_bytes(width.into(), height.into(), &rgba);
            } else {
                self.surface = Some(Texture2D::from_rgba8(width, height, &rgba));
            }
            self.chunks = chunks.into_iter().map(str::to_owned).collect();
        }
        self.visible = true;
    }

    pub fn panel(&self, ui: &mut eg::Ui, interactive: bool) -> Option<(i16, i16)> {
        let panel = self.panel.as_ref().filter(|_| self.visible)?;
        ui.strong("V5 Brain screen");
        let width = ui.available_width().min(f32::from(DISPLAY_WIDTH));
        let size = eg::vec2(
            width,
            width * f32::from(DISPLAY_HEIGHT) / f32::from(DISPLAY_WIDTH),
        );
        let mut image = eg::Image::new((panel.id(), size));
        if interactive {
            image = image.sense(eg::Sense::click());
        }
        let response = ui.add(image);
        if !response.clicked() {
            return None;
        }
        let uv = (response.interact_pointer_pos()? - response.rect.min) / response.rect.size();
        let pixel =
            |v: f32, extent: u16| (v * f32::from(extent)).clamp(0.0, f32::from(extent - 1)) as i16;
        Some((pixel(uv.x, DISPLAY_WIDTH), pixel(uv.y, DISPLAY_HEIGHT)))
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
