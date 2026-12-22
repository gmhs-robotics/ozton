//! User-editable manual overrides persisted cleanly alongside immutable Onshape CAD truth
//! in `cad/robot.ozcad/overrides.json` and preserved across Onshape re-imports.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use super::{BrainScreenSpec, DrivetrainOrigin, PhysicsParams, StartPoseSpec, WheelSurfaceKind};
use crate::{battery::BatteryModelSpec, motor::MotorGearset, vex_specs::MassMode};

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct MotorOverride {
    /// Manual override of the auto-detected revolute joint ID (`Some(Some(id))` = assign,
    /// `Some(None)` = explicitly detach, `None` = keep auto-detected assignment).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_id: Option<Option<String>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gearset: Option<MotorGearset>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reversed: Option<bool>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct GearRelationOverride {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ratio_b_per_a: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reverse_direction: Option<bool>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub disabled: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct WheelFrictionOverride {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<WheelSurfaceKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mu_long: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mu_lat: Option<f64>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct SensorOverride {
    /// Manual override for a Rotation sensor's revolute joint assignment.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_id: Option<Option<String>>,
    /// Manual override for a Distance/IMU mount position relative to Onshape origin `(0, 0, 0)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position_onshape_m: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rpy_onshape_rad: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reversed: Option<bool>,
}

const fn is_false(v: &bool) -> bool {
    !*v
}

const fn default_true() -> bool {
    true
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct CadOverrides {
    #[serde(
        default,
        skip_serializing_if = "crate::components::ComponentProfiles::is_empty"
    )]
    pub components: crate::components::ComponentProfiles,
    /// Separate drivetrain origin override relative to Onshape origin `(0, 0, 0)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drivetrain_origin: Option<DrivetrainOrigin>,
    /// Manual overrides for auto-detected motor -> revolute mate assignments, gearsets, and direction.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub motor_assignments: BTreeMap<String, MotorOverride>,
    /// Manual overrides for imported Onshape gear relations.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub gear_relations: BTreeMap<String, GearRelationOverride>,
    /// Manual overrides for wheel surface kind (`Omni`/`Traction`) and roller friction coefficients.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub wheel_friction: BTreeMap<String, WheelFrictionOverride>,
    /// Manual overrides for future sensors (Distance laser origin, Rotation revolute joint, IMU).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub sensor_overrides: BTreeMap<String, SensorOverride>,
    /// Brain port wiring: CAD component ID -> `robot.yaml` device name (never CAD wires).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub device_bindings: BTreeMap<String, String>,
    /// Enable an additional V5 Brain when the Onshape CAD does not yet contain one.
    #[serde(default)]
    #[serde(alias = "mock_brain")]
    pub include_brain: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[serde(alias = "mock_brain_screen")]
    pub brain_screen: Option<BrainScreenSpec>,
    /// Enable an additional V5 Battery when the Onshape CAD does not yet contain one.
    #[serde(default)]
    #[serde(alias = "mock_battery")]
    pub include_battery: bool,
    /// When an additional Brain or Battery is active, include their real VEX physical mass (`0.380 kg` / `0.415 kg`).
    #[serde(default = "default_true")]
    #[serde(alias = "include_mock_component_mass")]
    pub include_device_mass: bool,
    /// Mass calculation strategy: hybrid real VEX + material + custom Onshape (default), or Onshape total.
    #[serde(default)]
    pub mass_mode: MassMode,
    #[serde(default)]
    pub battery_model: BatteryModelSpec,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physics: Option<PhysicsParams>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub start_poses: BTreeMap<String, StartPoseSpec>,
}

impl Default for CadOverrides {
    fn default() -> Self {
        Self {
            components: Default::default(),
            drivetrain_origin: None,
            motor_assignments: BTreeMap::new(),
            gear_relations: BTreeMap::new(),
            wheel_friction: BTreeMap::new(),
            sensor_overrides: BTreeMap::new(),
            device_bindings: BTreeMap::new(),
            include_brain: false,
            brain_screen: None,
            include_battery: false,
            include_device_mass: true,
            mass_mode: MassMode::VexAndOnshapeHybrid,
            battery_model: BatteryModelSpec::default(),
            physics: None,
            start_poses: BTreeMap::new(),
        }
    }
}
