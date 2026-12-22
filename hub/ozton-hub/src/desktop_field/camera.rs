mod projection;

use std::{sync::Arc, time::Instant};

use eframe::egui as eg;

use self::projection::OpticalCamera;
use crate::{
    companion::{Camera, Frame, Sample, STALE_AFTER},
    desktop_geometry::Geometry,
    desktop_replay::Replay,
    render3d::set_camera,
    scene,
};

pub(crate) struct CameraView {
    pub publisher: String,
    texture: Option<(Instant, eg::TextureHandle)>,
    compare: bool,
    following: bool,
}

impl CameraView {
    pub fn new(publisher: String) -> Self {
        Self {
            publisher,
            texture: None,
            compare: true,
            following: true,
        }
    }

    pub fn controls(&mut self, ui: &mut eg::Ui, replay: &mut Replay) {
        ui.toggle_value(&mut self.compare, "Compare field")
            .on_hover_text("Show the field next to video when the phone sends a calibrated view");
        if self.compare && !self.following && ui.button("Reset view").clicked() {
            replay.reset_camera();
            self.following = true;
        }
    }

    pub fn viewports(
        &mut self,
        ui: &mut eg::Ui,
        rect: eg::Rect,
        camera: &Camera,
        replay: &mut Replay,
    ) -> (Option<eg::Rect>, bool) {
        let alignment = camera.alignment.as_deref().filter(|sample| {
            self.compare && (!self.following || (!sample.is_stale() && !fix_lost(camera, sample)))
        });
        let frame = if self.following {
            alignment
                .map(|sample| &sample.value.frame)
                .or(camera.frame.as_ref())
        } else {
            camera.frame.as_ref()
        };
        if frame.is_none() && camera.pose.is_some() {
            let hit = ui.interact(
                rect,
                ui.id().with("camera-field"),
                eg::Sense::click_and_drag(),
            );
            replay.camera_input(ui, &hit, rect);
            return (Some(rect), hit.clicked() || hit.drag_started());
        }
        let mut focused = false;
        let mut field = None;
        let mut video = rect;
        if let (Some(alignment), Some(frame)) = (alignment, frame) {
            let native = eg::vec2(frame.value.width as f32, frame.value.height as f32);
            let view_area = eg::Rect::from_min_max(rect.min + eg::vec2(0.0, 24.0), rect.max);
            if view_area.width() >= 16.0 && view_area.height() >= 16.0 {
                let [video_area, model_area] = split(view_area, native);
                video = video_area;
                let rect = fit(model_area, native);
                let hit = ui.interact(
                    rect,
                    ui.id().with("camera-field"),
                    eg::Sense::click_and_drag(),
                );
                if self.following {
                    replay.orbit_from_camera(
                        OpticalCamera::eye(&alignment.value),
                        OpticalCamera::forward(&alignment.value),
                    );
                }
                if replay.camera_input(ui, &hit, rect) {
                    self.following = false;
                }
                focused = hit.clicked() || hit.drag_started();
                field = Some(rect);
                let title = if !self.following {
                    "Manual view"
                } else if camera.frame.as_ref().is_some_and(|latest| {
                    latest.value.sequence != alignment.value.frame.value.sequence
                }) {
                    "Last aligned frame"
                } else {
                    "Following camera"
                };
                ui.painter().text(
                    eg::pos2(model_area.center().x, view_area.top() - 12.0),
                    eg::Align2::CENTER_CENTER,
                    title,
                    eg::FontId::proportional(13.0),
                    ui.visuals().text_color(),
                );
            }
        }
        self.draw_video(ui, video, frame);
        if self.compare && alignment.is_none() && frame.is_some() {
            let live = frame.is_some_and(|sample| sample.received.elapsed() < STALE_AFTER);
            if live {
                ui.painter().text(
                    video.left_top() + eg::vec2(8.0, 8.0),
                    eg::Align2::LEFT_TOP,
                    "No fix for current frame",
                    eg::FontId::proportional(14.0),
                    eg::Color32::YELLOW,
                );
            }
        }
        let hit = ui.interact(video, ui.id().with("video"), eg::Sense::click());
        (field, focused || hit.clicked())
    }

    pub fn render(&self, rect: eg::Rect, camera: &Camera, replay: &Replay, geometry: &Geometry) {
        if let Some(alignment) = camera
            .alignment
            .as_ref()
            .filter(|sample| self.following && !sample.is_stale() && !fix_lost(camera, sample))
        {
            if let Some(assets) = geometry.assets.as_deref() {
                let camera = OpticalCamera::new(&alignment.value);
                set_camera(&camera);
                scene::draw_field(&geometry.cfg, assets, scene::FieldLayout::Match);
            }
        } else {
            let reference = camera
                .current_reference()
                .map(|reference| [reference.x_m, reference.y_m, reference.heading_rad]);
            replay.render_live(
                rect,
                &geometry.cfg,
                geometry.assets.as_deref(),
                geometry.robot(),
                reference,
                scene::FieldLayout::Match,
            );
        }
    }

    fn draw_video(&mut self, ui: &eg::Ui, rect: eg::Rect, frame: Option<&Sample<Arc<Frame>>>) {
        ui.painter().rect_filled(rect, 0.0, eg::Color32::BLACK);
        let Some(frame) = frame else {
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
            ui.painter().image(
                texture.id(),
                fit(rect, eg::vec2(data.width as f32, data.height as f32)),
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
        ui.heading("Camera pose");
        if let Some(pose) = &camera.pose {
            ui.label(format!("Right {:.3} m", pose.value.x_m));
            ui.label(format!("Forward {:.3} m", pose.value.y_m));
            ui.label(format!("Heading {:.3} rad", pose.value.heading_rad));
            if pose.received.elapsed() >= STALE_AFTER {
                ui.label("Stale pose");
            }
            if let Some(map) = pose
                .value
                .projection
                .as_ref()
                .and_then(|p| p.field_map.as_ref())
            {
                ui.label(format!("{} · revision {}", map.id, map.revision));
            }
        } else {
            ui.label("Waiting for a field pose");
        }
        ui.collapsing("Tripod robot reference", |ui| {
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
                ui.label("Lock a tripod and observe the chassis tag on the phone.");
            }
            if camera.recording_path().is_some() {
                ui.weak("Open Review capture, then choose Layout → Compare poses in Field.");
            }
        });
    }
}

fn fix_lost(camera: &Camera, alignment: &Sample<crate::companion::AlignedFrame>) -> bool {
    camera.frame.as_ref().is_some_and(|latest| {
        latest.value.sequence > alignment.value.frame.value.sequence.saturating_add(1)
    })
}

fn fit(rect: eg::Rect, native: eg::Vec2) -> eg::Rect {
    let scale = (rect.width() / native.x).min(rect.height() / native.y);
    eg::Rect::from_center_size(rect.center(), native * scale)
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::companion::{AlignedFrame, Pose, Projection};

    fn sample_frame(sequence: u64) -> Sample<Arc<Frame>> {
        Sample {
            received: Instant::now(),
            value: Arc::new(Frame {
                sequence,
                width: 1280,
                height: 720,
                rgba: Vec::new(),
            }),
        }
    }

    fn aligned_at(sequence: u64) -> Sample<AlignedFrame> {
        let projection = Projection {
            field_map: Some(crate::field_map::field_map().identity.clone()),
            frame_sequence: sequence,
            height_m: 0.9,
            forward: [0.0, 1.0, 0.0],
            up: [0.0, 0.0, 1.0],
            fx: 0.7,
            fy: 1.2,
            cx: 0.5,
            cy: 0.5,
        };
        Sample {
            received: Instant::now(),
            value: AlignedFrame {
                frame: sample_frame(sequence),
                pose: Pose {
                    capture_time_unix_us: None,
                    field_map: None,
                    robot_reference: None,
                    sequence,
                    x_m: 0.0,
                    y_m: 0.0,
                    heading_rad: 0.0,
                    projection: Some(projection.clone()),
                },
                projection,
            },
        }
    }

    #[test]
    fn fix_lost_triggers_after_unmatched_frames_and_clears_on_reacquisition() {
        let mut camera = Camera::default();
        let aligned = aligned_at(2);
        camera.frame = Some(sample_frame(2));
        assert!(!fix_lost(&camera, &aligned));
        // One frame ahead (in-flight pose upload) does not drop alignment immediately.
        camera.frame = Some(sample_frame(3));
        assert!(!fix_lost(&camera, &aligned));
        // Second consecutive unmatched frame signals loss of fix immediately.
        camera.frame = Some(sample_frame(4));
        assert!(fix_lost(&camera, &aligned));
        // Reacquisition at sequence 5 clears fix_lost.
        let reacquired = aligned_at(5);
        camera.frame = Some(sample_frame(5));
        assert!(!fix_lost(&camera, &reacquired));
    }
}
