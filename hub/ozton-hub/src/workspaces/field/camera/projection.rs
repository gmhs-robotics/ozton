//! Off-axis perspective using the calibrated field pose and upright camera intrinsics.
use std::sync::Arc;

#[cfg(test)]
use crate::companion::AlignedFrame;
use crate::{
    companion::{Camera as Phone, Frame, Pose, Projection, Sample, STALE_AFTER},
    render3d::*,
    scene,
};

#[cfg(test)]
mod fixture;
#[cfg(test)]
mod tests;

pub(super) struct OpticalCamera {
    matrix: Mat4,
    eye: Vec3,
    forward: Vec3,
    aspect: f32,
}

impl OpticalCamera {
    fn new(pose: &Pose, p: &Projection, aspect: f32) -> Self {
        let eye = scene::ground(pose.x_m, pose.y_m, p.height_m);
        let [x, y, z] = p.forward;
        let forward = scene::ground(x, y, z).normalize();
        let [x, y, z] = p.up;
        let view = Mat4::look_to_rh(eye, forward, scene::ground(x, y, z).normalize());
        Self {
            matrix: pinhole(p) * view,
            eye,
            forward,
            aspect,
        }
    }

    pub fn position(&self) -> Vec3 {
        self.eye
    }

    pub fn forward(&self) -> Vec3 {
        self.forward
    }

    pub fn aspect(&self) -> f32 {
        self.aspect
    }
}

pub(super) fn live_view(camera: &Phone) -> (Option<OpticalCamera>, Option<&Sample<Arc<Frame>>>) {
    let latest_pose = camera
        .pose
        .as_ref()
        .filter(|sample| sample.received.elapsed() < STALE_AFTER);
    // A new pose-only sample takes priority over a JPEG left behind by preview mode.
    if let Some((pose, optics, aspect)) = latest_pose.and_then(|sample| {
        let optics = sample.value.viewpoint.as_ref()?;
        Some((&sample.value, optics, optics.image_aspect_ratio?))
    }) {
        return (Some(OpticalCamera::new(pose, optics, aspect)), None);
    }
    if let Some(aligned) = camera.alignment.as_ref().filter(|sample| {
        !sample.is_stale()
            && camera.frame.as_ref().is_some_and(|latest| {
                latest.value.sequence <= sample.value.frame.value.sequence.saturating_add(1)
            })
    }) {
        let aligned = &aligned.value;
        let frame = &aligned.frame;
        let aspect = frame.value.width as f32 / frame.value.height as f32;
        return (
            Some(OpticalCamera::new(
                &aligned.pose,
                &aligned.projection,
                aspect,
            )),
            Some(frame),
        );
    }
    (None, None)
}

fn pinhole(p: &Projection) -> Mat4 {
    let (near, far) = (0.02, 35.0);
    // Image coordinates start at the top left. GL NDC is centered and Y points up.
    Mat4::from_cols(
        vec4(2.0 * p.fx, 0.0, 0.0, 0.0),
        vec4(0.0, 2.0 * p.fy, 0.0, 0.0),
        vec4(
            1.0 - 2.0 * p.cx,
            2.0 * p.cy - 1.0,
            -(far + near) / (far - near),
            -1.0,
        ),
        vec4(0.0, 0.0, -2.0 * near * far / (far - near), 0.0),
    )
}

impl Camera for OpticalCamera {
    fn matrix(&self) -> Mat4 {
        self.matrix
    }

    fn eye(&self) -> Vec3 {
        self.eye
    }
}

#[cfg(test)]
fn view_projection(frame: &AlignedFrame) -> Mat4 {
    OpticalCamera::new(&frame.pose, &frame.projection, 1.0).matrix()
}
