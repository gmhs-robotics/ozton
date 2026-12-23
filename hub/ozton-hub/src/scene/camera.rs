/// Convert fractional wheel points to a cursor-centered zoom.
pub fn wheel_zoom(scroll: f32) -> f32 {
    (scroll * 0.35).clamp(-0.55, 0.55).exp()
}

pub fn set_camera_scale(_position: crate::render3d::Vec3, _ortho_distance: Option<f32>) {}
