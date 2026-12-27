use serde::{Deserialize, Serialize};

/// Surveyed tag36h11 mounted flat on the robot for external pose observation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotTag {
    pub id: u32,
    /// Side length of the outer black square.
    pub size_m: f64,
    /// Tag plane height above the field floor.
    pub height_m: f64,
    /// Tag center measured from the robot tracking origin.
    pub right_m: f64,
    pub forward_m: f64,
    /// Angle of the tag's canonical top from forward, positive left.
    pub top_yaw_rad: f64,
}

impl RobotTag {
    pub fn validate(&self) -> Result<(), crate::AnalysisError> {
        if !(200..=255).contains(&self.id) {
            return Err("Robot tag36h11 ID must be between 200 and 255".into());
        }
        if ![
            self.size_m,
            self.height_m,
            self.right_m,
            self.forward_m,
            self.top_yaw_rad,
        ]
        .into_iter()
        .all(|value| (value as f32).is_finite())
            || self.size_m as f32 <= 0.0
            || self.height_m as f32 <= 0.0
        {
            return Err(
                "Robot tag requires finite measurements and positive size and height".into(),
            );
        }
        Ok(())
    }
}
