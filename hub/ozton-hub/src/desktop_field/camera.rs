mod projection;

use std::{sync::Arc, time::Instant};

use eframe::egui as eg;

use self::projection::OpticalCamera;
use crate::{
    companion::{Camera, Frame, Sample, STALE_AFTER},
    desktop_geometry::Geometry,
    desktop_replay::Replay,
};

pub(crate) struct CameraView {
    pub publisher: String,
    texture: Option<(Instant, eg::TextureHandle)>,
    compare: bool,
    following: bool,
    optics: Option<OpticalCamera>,
}

impl CameraView {
    pub fn new(publisher: String) -> Self {
        Self {
            publisher,
            texture: None,
            compare: true,
            following: true,
            optics: None,
        }
    }

    pub fn controls(&mut self, ui: &mut eg::Ui) {
        ui.toggle_value(&mut self.compare, "Show video")
            .on_hover_text("Show the optional phone preview alongside the field");
    }

    pub fn detach(&mut self) {
        self.following = false;
        self.optics = None;
    }

    pub fn toggle_follow(&mut self, replay: &mut Replay) {
        replay.reset_camera();
        self.following = !self.is_following_view();
        self.optics = None;
    }

    pub fn follow_label(&self) -> &'static str {
        if self.is_following_view() {
            "Field overview"
        } else {
            "Follow phone"
        }
    }

    fn is_following_view(&self) -> bool {
        self.following && self.optics.is_some()
    }

    pub fn viewports(
        &mut self,
        ui: &mut eg::Ui,
        rect: eg::Rect,
        camera: &Camera,
        replay: &mut Replay,
    ) -> (eg::Rect, bool) {
        let (optics, aligned_frame) = if self.following {
            projection::live_view(camera)
        } else {
            (None, None)
        };
        self.optics = optics;
        let mut model_area = rect;
        let mut focused = false;
        let frame = aligned_frame.or_else(|| {
            camera
                .frame
                .as_ref()
                .filter(|frame| frame.received.elapsed() < STALE_AFTER)
        });
        if let Some(frame) =
            frame.filter(|_| self.compare && rect.width().min(rect.height()) >= 16.0)
        {
            let native = eg::vec2(frame.value.width as f32, frame.value.height as f32);
            let [video, model] = split(rect, native);
            model_area = model;
            self.draw_video(ui, video, frame);
            if self.following && aligned_frame.is_none() {
                ui.painter().text(
                    video.left_top() + eg::vec2(8.0, 8.0),
                    eg::Align2::LEFT_TOP,
                    "Video has no matching field fix",
                    eg::FontId::proportional(13.0),
                    eg::Color32::YELLOW,
                );
            }
            focused = ui
                .interact(video, ui.id().with("video"), eg::Sense::click())
                .clicked();
        } else {
            self.texture = None;
        }

        let field = if let Some(optics) = &self.optics {
            replay.orbit_from_camera(optics.position(), optics.forward());
            fit(model_area, eg::vec2(optics.aspect(), 1.0))
        } else {
            if self.following {
                replay.reset_camera();
            }
            model_area
        };
        let hit = ui.interact(
            field,
            ui.id().with("camera-field"),
            eg::Sense::click_and_drag(),
        );
        if replay.camera_input(ui, &hit, field) || hit.drag_started() {
            self.following = false;
            self.optics = None;
            return (model_area, true);
        }
        (field, focused || hit.clicked())
    }

    pub fn render(&self, rect: eg::Rect, camera: &Camera, replay: &Replay, geometry: &Geometry) {
        let reference = camera
            .current_reference()
            .map(|reference| [reference.x_m, reference.y_m, reference.heading_rad]);
        replay.render_live(
            rect,
            &geometry.cfg,
            geometry.assets.as_deref(),
            geometry.robot(),
            reference,
            crate::scene::FieldLayout::Match,
            self.optics
                .as_ref()
                .map(|optics| optics as &dyn crate::render3d::Camera),
        );
    }

    fn draw_video(&mut self, ui: &eg::Ui, rect: eg::Rect, frame: &Sample<Arc<Frame>>) {
        ui.painter().rect_filled(rect, 0.0, eg::Color32::BLACK);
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
            ui.painter().image(
                texture.id(),
                fit(rect, eg::vec2(data.width as f32, data.height as f32)),
                eg::Rect::from_min_max(eg::Pos2::ZERO, eg::pos2(1.0, 1.0)),
                eg::Color32::WHITE,
            );
        }
    }

    pub fn inspector(&self, ui: &mut eg::Ui, camera: &Camera) {
        ui.heading("Camera pose");
        if let Some(pose) = &camera.pose {
            ui.label(format!("Right {:.3} m", pose.value.x_m));
            ui.label(format!("Forward {:.3} m", pose.value.y_m));
            ui.label(format!("Heading {:.3} rad", pose.value.heading_rad));
            if pose.received.elapsed() >= STALE_AFTER {
                ui.label("Stale pose");
            }
            if let Some(map) = &pose.value.field_map {
                ui.label(format!("{} · revision {}", map.id, map.revision));
            }
        } else {
            ui.label("Waiting for a field pose");
        }
        ui.collapsing("Robot tag pose", |ui| {
            if let Some(sample) = camera.current_reference() {
                ui.label(format!(
                    "Tag {} · {:.3} m right · {:.3} m forward",
                    sample.tag_id, sample.x_m, sample.y_m
                ));
                ui.label(format!(
                    "{:.1}° · quality {:.0}% · {:.2} px RMS",
                    sample.heading_rad.to_degrees(),
                    sample.confidence * 100.0,
                    sample.reprojection_rmse_px
                ));
            } else {
                ui.label(
                    "Set up the robot tag on the phone and scan it with the GPS strips in view.",
                );
            }
            if camera.recording_path().is_some() {
                ui.weak("Open Review capture, then choose Layout → Compare poses in Field.");
            }
        });
    }
}

fn fit(rect: eg::Rect, native: eg::Vec2) -> eg::Rect {
    let aspect = native.x / native.y;
    let size = if rect.width() <= rect.height() * aspect {
        eg::vec2(rect.width(), rect.width() / aspect)
    } else {
        eg::vec2(rect.height() * aspect, rect.height())
    };
    eg::Rect::from_center_size(rect.center(), size)
}

fn split(rect: eg::Rect, native: eg::Vec2) -> [eg::Rect; 2] {
    let center = rect.center();
    let half_gap = 3.0;
    if rect.width() * native.y >= rect.height() * native.x {
        [
            eg::Rect::from_min_max(rect.min, eg::pos2(center.x - half_gap, rect.bottom())),
            eg::Rect::from_min_max(eg::pos2(center.x + half_gap, rect.top()), rect.max),
        ]
    } else {
        [
            eg::Rect::from_min_max(rect.min, eg::pos2(rect.right(), center.y - half_gap)),
            eg::Rect::from_min_max(eg::pos2(rect.left(), center.y + half_gap), rect.max),
        ]
    }
}
