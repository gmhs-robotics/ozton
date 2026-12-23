use super::*;

/// Convert fractional wheel points to a cursor-centered zoom.
pub fn wheel_zoom(scroll: f32) -> f32 {
    (scroll * 0.35).clamp(-0.55, 0.55).exp()
}

static CAMERA_SCALE: std::sync::Mutex<(Vec3, Option<f32>)> =
    std::sync::Mutex::new((Vec3::ZERO, None));

pub fn set_camera_scale(position: Vec3, ortho_distance: Option<f32>) {
    *CAMERA_SCALE.lock().unwrap() = (position, ortho_distance);
}

pub(super) fn screen_radius(point: Vec3, scale: f32, min_r: f32, max_r: f32) -> f32 {
    let (cam_pos, ortho) = *CAMERA_SCALE.lock().unwrap();
    let dist = ortho.unwrap_or_else(|| cam_pos.distance(point));
    (dist * scale).clamp(min_r, max_r)
}
