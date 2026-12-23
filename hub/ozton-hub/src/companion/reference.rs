use serde::Deserialize;

#[derive(Clone, Debug, Deserialize, PartialEq)]
pub(crate) struct RobotReference {
    pub lock_id: String,
    pub tag_id: u16,
    pub capture_unix_us: u64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub confidence: f32,
    pub reprojection_rmse_px: f32,
    #[serde(skip)]
    pub uncertainty: ozton_log::PoseUncertainty,
}

impl RobotReference {
    pub(super) fn valid(&self) -> bool {
        self.lock_id.len() == 36
            && self.lock_id.bytes().enumerate().all(|(index, byte)| {
                if [8, 13, 18, 23].contains(&index) {
                    byte == b'-'
                } else {
                    byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte)
                }
            })
            && (200..=255).contains(&self.tag_id)
            && (1..=(1_u64 << 53)).contains(&self.capture_unix_us)
            && self.x_m.is_finite()
            && self.y_m.is_finite()
            && (-std::f32::consts::PI..=std::f32::consts::PI).contains(&self.heading_rad)
            && (0.0..=1.0).contains(&self.confidence)
            && self.reprojection_rmse_px.is_finite()
            && self.reprojection_rmse_px >= 0.0
    }
}
