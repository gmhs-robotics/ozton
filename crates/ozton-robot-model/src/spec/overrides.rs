//! Authored physics and mechanical configuration in the robot model.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use super::{BrainScreenSpec, DrivetrainOrigin, PhysicsParams, StartPoseSpec, WheelSurfaceKind};
use crate::{battery::BatteryModelSpec, vex_specs::MassMode};

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct MotorOverride {
    /// Manual override of the auto-detected revolute joint ID (`Some(Some(id))` = assign,
    /// `Some(None)` = explicitly detach, `None` = keep auto-detected assignment).
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "read_joint_override"
    )]
    pub joint_id: Option<Option<String>>,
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
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct SensorOverride {
    /// Manual override for a Rotation sensor's revolute joint assignment.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "read_joint_override"
    )]
    pub joint_id: Option<Option<String>>,
    /// Manual override for a Distance/IMU mount position relative to Onshape origin `(0, 0, 0)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position_onshape_m: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rpy_onshape_rad: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reversed: Option<bool>,
}

fn read_joint_override<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<Option<String>>, D::Error> {
    Option::deserialize(deserializer).map(Some)
}

const fn is_false(v: &bool) -> bool {
    !*v
}

const fn default_true() -> bool {
    true
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadPartAssignment {
    pub occurrence: Vec<String>,
    /// Stable catalog key. Classification only, independent of simulation bindings.
    pub product: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadContactOverride {
    pub occurrence: Vec<String>,
    pub material: crate::ContactMaterial,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct CadOverrides {
    #[serde(
        default,
        skip_serializing_if = "crate::components::ComponentProfiles::is_empty"
    )]
    pub components: crate::components::ComponentProfiles,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub contact_materials: Vec<CadContactOverride>,
    /// Exact occurrence paths excluded from physical contact, retaining mass and visuals.
    #[serde(skip_serializing_if = "BTreeSet::is_empty")]
    pub disabled_collisions: BTreeSet<Vec<String>>,
    /// Explicitly retain contacts even when shielded by the rest of the body.
    #[serde(skip_serializing_if = "BTreeSet::is_empty")]
    pub enabled_collisions: BTreeSet<Vec<String>>,
    #[serde(skip_serializing_if = "is_false")]
    pub skip_shielded_fasteners: bool,
    /// CAD occurrences explicitly identified as custom parts in the Robot inspector.
    #[serde(skip_serializing_if = "BTreeSet::is_empty")]
    pub custom_parts: BTreeSet<Vec<String>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drive_wheels: Option<BTreeSet<Vec<String>>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub part_assignments: Vec<CadPartAssignment>,

    /// Separate drivetrain origin override relative to Onshape origin `(0, 0, 0)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drivetrain_origin: Option<DrivetrainOrigin>,
    /// Manual overrides for auto-detected motor to revolute mate assignments and direction.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub motor_assignments: BTreeMap<String, MotorOverride>,
    /// Manual overrides for imported Onshape gear relations.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub gear_relations: BTreeMap<String, GearRelationOverride>,
    /// Manual overrides for wheel surface kind (`Omni`/`Traction`) and its inferred tread material.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub wheel_friction: BTreeMap<String, WheelFrictionOverride>,
    /// Manual overrides for future sensors (Distance laser origin, Rotation revolute joint, IMU).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub sensor_overrides: BTreeMap<String, SensorOverride>,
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
    /// When an additional Brain or Battery is active, include their real VEX physical mass (`0.380 kg` / `0.350 kg`).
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
    /// Contact tuning follows the compiled bodies. Older full overrides retain measured inertia.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub derive_mass: bool,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub start_poses: BTreeMap<String, StartPoseSpec>,
}

impl Default for CadOverrides {
    fn default() -> Self {
        Self {
            components: Default::default(),
            contact_materials: Vec::new(),
            disabled_collisions: BTreeSet::new(),
            enabled_collisions: BTreeSet::new(),
            skip_shielded_fasteners: false,
            custom_parts: BTreeSet::new(),
            part_assignments: Vec::new(),
            drive_wheels: None,
            drivetrain_origin: None,
            motor_assignments: BTreeMap::new(),
            gear_relations: BTreeMap::new(),
            wheel_friction: BTreeMap::new(),
            sensor_overrides: BTreeMap::new(),
            include_brain: false,
            brain_screen: None,
            include_battery: false,
            include_device_mass: true,
            mass_mode: MassMode::VexAndOnshapeHybrid,
            battery_model: BatteryModelSpec::default(),
            physics: None,
            derive_mass: false,
            start_poses: BTreeMap::new(),
        }
    }
}
