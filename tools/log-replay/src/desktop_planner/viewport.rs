//! Keep the top-down CAD camera and route coordinates on the same projection.
use eg::{Pos2, Rect, Vec2};
use egui_macroquad::egui as eg;
use macroquad::prelude as mq;
use ozton_hub::{planner::Point, project::Config};

use crate::{models::Assets, scene};

const FIELD_MARGIN: f32 = 22.0;
const MAX_ZOOM: f32 = 8.0;

pub(super) struct View {
    zoom: f32,
    pan: Vec2,
    projection: Option<Projection>,
    touch: scene::TouchTracker,
}

impl Default for View {
    fn default() -> Self {
        Self {
            zoom: 1.0,
            pan: Vec2::ZERO,
            projection: None,
            touch: scene::TouchTracker::default(),
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Projection {
    rect: Rect,
    pub origin: Pos2,
    pub scale: f32,
}

impl Projection {
    pub fn position(self, point: Point) -> Pos2 {
        self.origin + eg::vec2(point.x as f32, -point.y as f32) * self.scale
    }

    pub fn point(self, cursor: Pos2) -> Point {
        let offset = (cursor - self.origin) / self.scale;
        Point::new(f64::from(offset.x), f64::from(-offset.y))
    }
}

impl View {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(
        &mut self,
        ui: &eg::Ui,
        response: &eg::Response,
        rect: Rect,
        field_size: Vec2,
    ) -> Projection {
        let inner = (rect.size() - Vec2::splat(2.0 * FIELD_MARGIN)).max(Vec2::splat(1.0));
        // Native touchscreen two-finger pinch-to-zoom and pan.
        let touch = self.touch.sample(rect);
        if touch.active_count >= 2 {
            self.pan += touch.pan_delta;
            if (touch.zoom_ratio - 1.0).abs() > 1e-4 {
                let zoom = (self.zoom * touch.zoom_ratio).clamp(1.0, MAX_ZOOM);
                if let Some(center) = touch.center {
                    self.pan += (center - rect.center() - self.pan) * (1.0 - zoom / self.zoom);
                }
                self.zoom = zoom;
            }
        }
        let (pointer, wheel, smooth_scroll, shift, pinch, movement, egui_touch) =
            ui.input(|input| {
                (
                    input.pointer.hover_pos(),
                    input.raw_scroll_delta.y,
                    input.smooth_scroll_delta,
                    input.modifiers.shift,
                    input.zoom_delta(),
                    input.pointer.delta(),
                    input.multi_touch(),
                )
            });
        if response.dragged_by(eg::PointerButton::Middle)
            || response.dragged_by(eg::PointerButton::Secondary)
        {
            self.pan += movement;
        }
        if response.hovered() {
            if let Some(mt) = egui_touch {
                self.pan += mt.translation_delta;
                if (mt.zoom_delta - 1.0).abs() > 1e-4 {
                    let zoom = (self.zoom * mt.zoom_delta).clamp(1.0, MAX_ZOOM);
                    self.pan +=
                        (mt.center_pos - rect.center() - self.pan) * (1.0 - zoom / self.zoom);
                    self.zoom = zoom;
                }
            }
            if (pinch - 1.0).abs() > 1e-4 {
                let zoom = (self.zoom * pinch).clamp(1.0, MAX_ZOOM);
                if let Some(pointer) = pointer {
                    self.pan += (pointer - rect.center() - self.pan) * (1.0 - zoom / self.zoom);
                }
                self.zoom = zoom;
            } else if (shift && smooth_scroll != Vec2::ZERO) || smooth_scroll.x.abs() > 0.5 {
                self.pan += smooth_scroll;
            } else if let Some(pointer) = pointer.filter(|_| wheel != 0.0) {
                let zoom = (self.zoom * scene::wheel_zoom(wheel)).clamp(1.0, MAX_ZOOM);
                self.pan += (pointer - rect.center() - self.pan) * (1.0 - zoom / self.zoom);
                self.zoom = zoom;
            }
        }
        let fit = (inner.x / field_size.x).min(inner.y / field_size.y);
        let scale = fit * self.zoom;
        self.pan = constrain_pan(self.pan, field_size * scale, inner);
        let projection = Projection {
            rect,
            origin: rect.center() + self.pan,
            scale,
        };
        self.projection = Some(projection);
        projection
    }

    pub fn render(&self, cfg: &Config, assets: Option<&Assets>) {
        let Some(view) = self.projection else { return };
        let rect = view.rect;
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        if let Some(assets) = assets {
            let center = view.point(rect.center());
            let target = scene::ground(center.x as f32, center.y as f32, 0.0);
            mq::set_camera(&mq::Camera3D {
                position: target + mq::vec3(0.0, 10.0, 0.0),
                target,
                up: mq::vec3(0.0, 0.0, -1.0),
                projection: mq::Projection::Orthographics,
                fovy: rect.height() / view.scale,
                z_near: 0.05,
                z_far: 80.0,
                aspect: Some(rect.aspect_ratio()),
                viewport: Some(scene::viewport(rect)),
                ..Default::default()
            });
            scene::draw_field(cfg, assets, scene::FieldLayout::Empty);
            mq::set_default_camera();
        }
    }
}

fn constrain_pan(pan: Vec2, projected_field: Vec2, viewport: Vec2) -> Vec2 {
    let limits = ((projected_field - viewport) * 0.5).max(Vec2::ZERO);
    pan.clamp(-limits, limits)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panning_stops_at_the_field_edges_and_fit_recenters() {
        let viewport = eg::vec2(500.0, 390.0);
        let drag = eg::vec2(-9_000.0, 9_000.0);
        assert_eq!(
            constrain_pan(drag, eg::vec2(700.0, 600.0), viewport),
            eg::vec2(-100.0, 105.0)
        );
        assert_eq!(
            constrain_pan(drag, eg::vec2(430.0, 600.0), viewport),
            eg::vec2(0.0, 105.0)
        );
        assert_eq!(
            constrain_pan(drag, eg::vec2(390.0, 390.0), viewport),
            Vec2::ZERO
        );
    }
}
