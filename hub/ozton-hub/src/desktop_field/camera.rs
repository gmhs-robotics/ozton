mod capture;
mod projection;
use std::{sync::Arc, time::Instant};

pub(super) use capture::Capture;

use self::projection::OpticalCamera;
use crate::{
    companion::{Camera, STALE_AFTER},
    desktop_geometry::Geometry,
    desktop_replay::Replay,
    Form,
};

pub(crate) struct CameraView {
    pub publisher: String,
    pub(super) capture: Capture,
    texture: Option<(Instant, Arc<gpui::RenderImage>)>,
    compare: bool,
    following: bool,
    optics: Option<OpticalCamera>,
}

impl CameraView {
    pub fn new(publisher: String) -> Self {
        Self {
            publisher,
            capture: Capture::Setup,
            texture: None,
            compare: true,
            following: true,
            optics: None,
        }
    }

    pub fn saving(&self) -> bool {
        matches!(self.capture, Capture::Saving(_))
    }

    pub fn controls(&mut self, ui: &mut Form) {
        ui.toggle(&mut self.compare, "Show video");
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

    pub(crate) fn sync(
        &mut self,
        camera: &Camera,
        replay: &mut Replay,
    ) -> Option<Arc<gpui::RenderImage>> {
        let (optics, aligned_frame) = if self.following {
            projection::live_view(camera)
        } else {
            (None, None)
        };
        self.optics = optics;
        let frame = aligned_frame.or_else(|| {
            camera
                .frame
                .as_ref()
                .filter(|frame| frame.received.elapsed() < STALE_AFTER)
        });

        if let Some(optics) = &self.optics {
            replay.orbit_from_camera(optics.position(), optics.forward());
        }
        let frame = frame.filter(|_| self.compare)?;
        if self
            .texture
            .as_ref()
            .is_none_or(|(when, _)| *when != frame.received)
        {
            let data = &frame.value;
            let image =
                crate::brain_screen::pixels(data.width as u32, data.height as u32, &data.rgba)?;
            self.texture = Some((frame.received, image));
        }
        self.texture.as_ref().map(|(_, image)| image.clone())
    }
    pub fn aspect(&self) -> Option<f32> {
        self.optics.as_ref().map(|v| v.aspect())
    }
    pub fn render(&self, rect: emath::Rect, camera: &Camera, replay: &Replay, geometry: &Geometry) {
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

    pub fn inspector(&self, ui: &mut Form, camera: &Camera) {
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
