use serde::{Deserialize, Serialize};

/// Surveyed tag36h11 mounted rigidly on the robot for external pose observation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotTag {
    pub id: u32,
    /// Side length of the outer black square.
    pub size_m: f64,
    /// Tag center height above the field floor.
    pub height_m: f64,
    /// Tag center measured from the robot tracking origin.
    pub right_m: f64,
    pub forward_m: f64,
    /// Top yaw for a top mount. For a side mount, rotates the outward normal
    /// from rearward, counterclockwise viewed from above.
    pub top_yaw_rad: f64,
    /// Vertical print with its canonical top pointing up.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub side_mount: bool,
}

impl RobotTag {
    /// Unit vectors in robot right, forward, up coordinates.
    pub fn axes(&self) -> ([f64; 3], [f64; 3]) {
        let (sin, cos) = self.top_yaw_rad.sin_cos();
        let top = if self.side_mount {
            [0., 0., 1.]
        } else {
            [-sin, cos, 0.]
        };
        ([cos, sin, 0.], top)
    }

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
