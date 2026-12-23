use eg::{vec2, Color32, Stroke, Vec2};

use super::{eg, Replay};

#[derive(Clone, Copy)]
enum Tool {
    Pan,
    Zoom,
    Detail,
    Reflection,
}
fn tool(ui: &mut eg::Ui, kind: Tool, active: bool) -> eg::Response {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(27.), eg::Sense::click_and_drag());
    let center = rect.center();
    let p = ui.painter();
    if response.hovered() || active || response.dragged() {
        p.rect_filled(
            rect.shrink(1.),
            4.,
            if active {
                Color32::from_rgb(45, 108, 177)
            } else {
                Color32::from_gray(74)
            },
        );
    }
    let ink = Color32::from_gray(228);
    let stroke = Stroke::new(1.45_f32, ink);
    let text = match kind {
        Tool::Pan => {
            for d in [Vec2::X, -Vec2::X, Vec2::Y, -Vec2::Y] {
                let end = center + d * 8.;
                p.line_segment([center, end], stroke);
                for sign in [-1., 1.] {
                    p.line_segment([end, end - d * 2.8 + sign * d.rot90() * 2.8], stroke);
                }
            }
            "Drag to pan"
        }
        Tool::Zoom => {
            let c = center - Vec2::splat(2.);
            p.circle_stroke(c, 5.8, stroke);
            p.line_segment(
                [c + Vec2::splat(4.), c + Vec2::splat(9.)],
                Stroke::new(2.0_f32, ink),
            );
            for d in [Vec2::X, Vec2::Y] {
                p.line_segment([c - d * 2.6, c + d * 2.6], stroke);
            }
            "Drag up to zoom in"
        }
        Tool::Detail => {
            p.circle_stroke(center, 8., stroke);
            for y in -1..=1 {
                for x in -1..=1 {
                    p.circle_filled(center + vec2(x as f32, y as f32) * 3.6, 1.1, ink);
                }
            }
            "Surface detail"
        }
        Tool::Reflection => {
            p.circle_stroke(center, 8., stroke);
            for y in -6..=6 {
                let t = y as f32;
                let x = (46. - t * t).sqrt();
                if t < 0. || t > 4. {
                    p.line_segment(
                        [center + vec2(-x, t), center + vec2(x, t)],
                        Stroke::new(1.2_f32, ink),
                    );
                }
            }
            "Studio reflections"
        }
    };
    response.on_hover_text(text)
}

impl Replay {
    pub(super) fn toolbar(&mut self, ui: &mut eg::Ui, viewport: eg::Rect) -> bool {
        let mut moved = false;
        let full = viewport.width() >= 290.;
        ui.spacing_mut().item_spacing.y = 1.;
        let frame = eg::Frame::new()
            .fill(Color32::from_rgba_unmultiplied(29, 32, 38, 242))
            .stroke(Stroke::new(1.0_f32, Color32::from_white_alpha(38)))
            .corner_radius(6.)
            .inner_margin(2);
        frame.show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 1.;
                ui.menu_button("⏷", |ui| self.viewport_settings(ui))
                    .response
                    .on_hover_text("Viewport settings");
                if tool(ui, Tool::Detail, self.effects.detail).clicked() {
                    self.effects.detail ^= true;
                }
                if tool(ui, Tool::Reflection, self.effects.reflections).clicked() {
                    self.effects.reflections ^= true;
                }
                if full {
                    ui.separator();
                    let pan = tool(ui, Tool::Pan, false);
                    if pan.dragged() {
                        let delta = pan.drag_delta();
                        let (right, up) = self.axes();
                        self.pan += (-right * delta.x + up * delta.y) * self.pan_scale(viewport);
                        moved = true;
                    }
                    let zoom = tool(ui, Tool::Zoom, false);
                    if zoom.dragged() {
                        let factor = (zoom.drag_delta().y * 0.01).exp();
                        self.distance = (self.distance * factor).clamp(0.5, 30.);
                        moved = true;
                    }
                }
            });
        });
        if moved {
            self.user_adjusted = true;
            ui.ctx().request_repaint();
        }
        moved
    }

    fn viewport_settings(&mut self, ui: &mut eg::Ui) {
        ui.strong("Viewport");
        ui.checkbox(&mut self.effects.detail, "Surface detail")
            .on_hover_text("Grain, molded plastic and foam relief");
        ui.checkbox(&mut self.effects.reflections, "Studio reflections")
            .on_hover_text("Soft studio lights reflected by the material");
        ui.separator();
        ui.checkbox(&mut self.effects.full_cad, "Full CAD geometry")
            .on_hover_text("Keep original triangles at every distance. May reduce frame rate.");
    }
}
