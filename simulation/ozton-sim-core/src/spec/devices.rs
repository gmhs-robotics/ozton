use super::*;

/// VEX V5 Smart Motor (11W Red/Green/Blue or 5.5W EXP) directly assigned to an explicit revolute joint.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MotorSpec {
    pub id: String,
    pub name: String,
    pub port: u8,
    pub gearset: MotorGearset,
    /// Physical CAD revolute mate polarity override (from the robot model).
    #[serde(default)]
    pub reversed: bool,
    /// Initial V5 SDK / `robot.yaml` software reverse flag (overridden at runtime by firmware).
    #[serde(default)]
    pub firmware_reversed: bool,
    /// Explicit revolute joint ID driven by this motor (auto-detected from direct revolute mate or overridden in Hub).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_id: Option<String>,
}

/// Supported active sensor kinds (clean architectural slots for current & upcoming CAD components).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SensorKind {
    Radio,
    Imu,
    /// Raycast-based VL53L1X Distance sensor; stores laser emission frame for Hub click-to-assign.
    Distance,
    /// V5 Rotation sensor attached directly to an explicit revolute joint (may share a shaft with a motor).
    Rotation {
        joint_id: String,
        #[serde(default = "default_revs_per_rad")]
        revs_per_rad: f64,
    },
}

fn default_revs_per_rad() -> f64 {
    1.0 / core::f64::consts::TAU
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SensorSpec {
    pub id: String,
    pub name: String,
    /// 1-based V5 Smart Port (`1..=21`), wired in Hub / `robot.yaml` (never CAD wires).
    pub port: u8,
    #[serde(default = "default_chassis_id")]
    pub body_id: String,
    /// Mount / laser emission origin `[right, forward, up]` in `body_id` frame (m).
    #[serde(default)]
    pub mount_m: [f64; 3],
    /// Mount orientation `[roll, pitch, yaw]` (rad, yaw 0 = +Y forward, +CCW).
    #[serde(default)]
    pub mount_rpy_rad: [f64; 3],
    #[serde(default)]
    pub reversed: bool,
    pub kind: SensorKind,
}

fn default_chassis_id() -> String {
    "chassis".into()
}

/// An installed device can reference a physical CAD occurrence.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct BrainDeviceSpec {
    pub body_id: Option<String>,
    pub occurrence: Vec<String>,
    pub screen: Option<BrainScreenSpec>,
}

impl BrainDeviceSpec {
    pub fn screen(&self) -> Option<&BrainScreenSpec> {
        self.screen.as_ref()
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct BatteryDeviceSpec {
    pub body_id: Option<String>,
    pub occurrence: Vec<String>,
    pub model: BatteryModelSpec,
}

impl BatteryDeviceSpec {
    pub fn model(&self) -> BatteryModelSpec {
        self.model
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BrainScreenSpec {
    #[serde(default = "default_chassis_id")]
    pub body_id: String,
    pub center_m: [f64; 3],
    pub right_axis: [f64; 3],
    pub down_axis: [f64; 3],
    pub normal_axis: [f64; 3],
    pub width_m: f64,
    pub height_m: f64,
}
