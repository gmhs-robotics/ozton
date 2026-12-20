use std::time::Instant;

use egui_macroquad::egui as eg;

use crate::companion::{Camera, STALE_AFTER};

pub(crate) struct CameraView {
    pub publisher: String,
    texture: Option<(Instant, eg::TextureHandle)>,
}

impl CameraView {
    pub fn new(publisher: String) -> Self {
        Self {
            publisher,
            texture: None,
        }
    }

    pub fn draw(&mut self, ui: &mut eg::Ui, rect: eg::Rect, camera: &Camera) {
        let Some(frame) = camera.frame.as_ref() else {
            self.texture = None;
            ui.painter().text(
                rect.center(),
                eg::Align2::CENTER_CENTER,
                "Waiting for camera frames",
                eg::FontId::proportional(15.0),
                ui.visuals().text_color(),
            );
            return;
        };
        let data = &frame.value;
        if self
            .texture
            .as_ref()
            .is_none_or(|(received, _)| *received != frame.received)
        {
            let image =
                eg::ColorImage::from_rgba_unmultiplied([data.width, data.height], &data.rgba);
            match &mut self.texture {
                Some((received, texture)) => {
                    texture.set(image, eg::TextureOptions::LINEAR);
                    *received = frame.received;
                }
                None => {
                    self.texture = Some((
                        frame.received,
                        ui.ctx()
                            .load_texture(&self.publisher, image, eg::TextureOptions::LINEAR),
                    ))
                }
            }
        }
        if let Some((_, texture)) = &self.texture {
            let native = eg::vec2(data.width as f32, data.height as f32);
            let scale = (rect.width() / native.x).min(rect.height() / native.y);
            ui.painter().image(
                texture.id(),
                eg::Rect::from_center_size(rect.center(), native * scale),
                eg::Rect::from_min_max(eg::Pos2::ZERO, eg::pos2(1.0, 1.0)),
                eg::Color32::WHITE,
            );
        }
        if frame.received.elapsed() >= STALE_AFTER {
            ui.painter().text(
                rect.left_top() + eg::vec2(8.0, 8.0),
                eg::Align2::LEFT_TOP,
                "Stale camera frame",
                eg::FontId::proportional(14.0),
                eg::Color32::YELLOW,
            );
        }
    }

    pub fn inspector(&self, ui: &mut eg::Ui, camera: &Camera) {
        ui.heading("External pose");
        if let Some(pose) = &camera.pose {
            ui.label(format!("Right {:.3} m", pose.value.x_m));
            ui.label(format!("Forward {:.3} m", pose.value.y_m));
            ui.label(format!("Heading {:.3} rad", pose.value.heading_rad));
            if pose.received.elapsed() >= STALE_AFTER {
                ui.label("Stale pose");
            }
        } else {
            ui.label("Waiting for an aligned pose");
        }
        ui.label("Read-only comparison · clocks are unsynchronized");
    }
}
