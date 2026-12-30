mod capture;
mod projection;
use std::{sync::Arc, time::Instant};

pub(super) use capture::Capture;

use self::projection::OpticalCamera;
use crate::{
    companion::{fusion::FusedRobotPose, Camera, STALE_AFTER},
    geometry::Geometry,
    replay::Replay,
    Form,
};

pub(crate) struct CameraView {
    motion: Box<std::cell::RefCell<ozton_scene::reconstruction::LivePose>>,
    pub(super) path: Option<std::path::PathBuf>,
    pub raw_preview: bool,
    pub publisher: String,
    pub publishers: Vec<String>,
    pub(super) capture: Capture,
    pub(super) fused_pose: Option<FusedRobotPose>,
    texture: Option<(Instant, Arc<gpui::RenderImage>)>,
    compare: bool,
    following: bool,
    optics: Option<OpticalCamera>,
}

impl CameraView {
    pub fn new(publisher: String) -> Self {
        Self {
            publisher,
            path: None,
            raw_preview: false,
            publishers: Vec::new(),
            motion: Default::default(),
            capture: Capture::Setup,
            fused_pose: None,
            texture: None,
            compare: true,
            following: true,
            optics: None,
        }
    }

    pub fn combined(publishers: Vec<String>) -> Self {
        let publishers = crate::companion::fusion::normalize_selection(&publishers);
        let label = format!("Combined ({} iPhones)", publishers.len());
        Self {
            publisher: label,
            publishers,
            path: None,
            raw_preview: true,
            motion: Default::default(),
            capture: Capture::Setup,
            fused_pose: None,
            texture: None,
            compare: false,
            following: false,
            optics: None,
        }
    }

    pub fn is_combined(&self) -> bool {
        !self.publishers.is_empty()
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
        let reference = if self.is_combined() {
            self.fused_pose
                .as_ref()
                .map(|fused| [fused.x_m, fused.y_m, fused.heading_rad])
        } else {
            camera
                .current_reference()
                .map(|reference| [reference.x_m, reference.y_m, reference.heading_rad])
        };
        let motion = geometry
            .robot()
            .zip(reference)
            .and_then(|(robot, [x, y, h])| {
                let lock = camera
                    .current_reference()
                    .map(|r| (r.lock_id.as_str(), r.tag_id));
                robot
                    .reconstruction
                    .observe_pose(
                        &mut self.motion.borrow_mut(),
                        ozton_scene::poses::Pose { x, y, h },
                        lock,
                    )
                    .inspect_err(|err| robot.report_motion_error(err))
                    .ok()
            });
        replay.render_live(
            rect,
            &geometry.cfg,
            geometry.assets.as_deref(),
            geometry.robot(),
            reference,
            motion.as_ref(),
            replay.field_layout(None),
            self.optics
                .as_ref()
                .map(|optics| optics as &dyn crate::render3d::Camera),
        );
    }

    pub fn inspector(&self, ui: &mut Form, camera: &Camera) {
        if self.is_combined() {
            ui.heading("Combined multi-iPhone array");
            ui.label(format!("Selected: {}", self.publishers.join(", ")));
            if let Some(fused) = &self.fused_pose {
                ui.label(format!(
                    "{}/{} cameras locked ({})",
                    fused.contributors.len(),
                    fused.total_selected,
                    fused.contributors.join(", ")
                ));
                ui.label(format!(
                    "Right {:.3} m · Forward {:.3} m · Heading {:.1}°",
                    fused.x_m,
                    fused.y_m,
                    fused.heading_rad.to_degrees()
                ));
                ui.label(format!(
                    "Quality {:.0}% · {:.2} px RMS",
                    fused.confidence * 100.0,
                    fused.reprojection_rmse_px
                ));
            } else {
                ui.label("Waiting for fresh AprilTag robot lock from the selected iPhones.");
            }
            return;
        }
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
