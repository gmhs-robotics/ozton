//! Explicit CAD-backed robot specification (`SimRobotSpec`) and coordinate frames.
//!
//! Coordinates inside a compiled [`SimRobotSpec`] live in the robot's **drivetrain origin** frame
//! (`[right, forward, up]`), while the canonical Onshape bundle (`cad/robot.ozcad/`) preserves
//! all imported CAD positions strictly relative to the **Onshape assembly origin `(0, 0, 0)`**.

mod bundle;
mod collider_fit;
mod connector_tags;
mod fasteners;
mod occurrence;
mod overrides;
pub(crate) mod parts;
mod shielding;
pub use occurrence::{onshape_occurrence, resolve_node_occurrence};
pub mod shafts;
mod starting;
mod validation;

use std::collections::BTreeMap;

pub use bundle::{
    Attachment, BUNDLE_DIR, BUNDLE_MANIFEST_FILE, BUNDLE_MESHES_FILE, BUNDLE_SCHEMA_VERSION,
    BundleManifest, CadBatterySpec, CadBodySpec, CadBrainSpec, CadCompiler, CadConstraints,
    CadGearMeta, CadGearRelation, CadGroup, CadHardware, CadMotorSpec, CadRevoluteJoint,
    CadSensorKind, CadSensorSpec, CadWheelSpec, GearSeries, GroupMember, HardwareComponent,
    OnshapeSource, RobotCadBundle, RotationalDofChain, RotationalDofMember,
    load_project_description, project_description_path,
};
pub use collider_fit::fit_custom_mesh_colliders;
pub use connector_tags::{AutoConnectReport, OztonConnectorKind, OztonConnectorTag};
pub use fasteners::fastener_profile;
pub use overrides::{
    CadContactOverride, CadOverrides, CadPartAssignment, GearRelationOverride, MotorOverride,
    SensorOverride, WheelFrictionOverride,
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::{
    battery::BatteryModelSpec,
    components::mechanical::wheels::{self, omni},
    motor::MotorGearset,
};

pub const INCH_M: f64 = 0.0254;
pub const LBS_TO_KG: f64 = 0.453_592_37;
pub const SIM_SPEC_SCHEMA_VERSION: u32 = 3;

#[derive(Debug, Error)]
pub enum SpecError {
    #[error(transparent)]
    Model(#[from] crate::ModelError),
    #[error(transparent)]
    Game(#[from] ozton_game::simulation::GameError),
    #[error("failed to access robot CAD at {path}: {source}")]
    Io {
        path: std::path::PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse JSON: {0}")]
    Json(#[from] serde_json::Error),
    #[error("failed to load robot description: {0}")]
    Robot(#[from] ozton_robot::DescriptionError),
    #[error("invalid robot specification: {0}")]
    Validation(String),
}

fn default_one() -> f64 {
    1.0
}

mod geometry;
pub(crate) use geometry::identity_quat;
pub use geometry::{DrivetrainOrigin, FootprintSpec, quat_from_z_to, quat_mul};
mod physics;
mod quality;
pub use physics::PhysicsParams;
pub use quality::{PhysicsDetail, PhysicsQuality, PhysicsResolution, SimFidelity};
mod mechanics;
pub use mechanics::{
    BodySpec, ColliderShape, ColliderSpec, ColliderSurface, ConnectionKind, JointKind, JointSpec,
    MechanicalConnectionSpec, WheelSurfaceKind,
};
mod devices;
pub use devices::{
    BatteryDeviceSpec, BrainDeviceSpec, BrainScreenSpec, MotorSpec, SensorKind, SensorSpec,
};
mod wheel;
pub use wheel::add_wheel_assembly;
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SpecSource {
    #[default]
    Custom,
    Onshape {
        url: String,
        document_id: String,
        wvm_type: String,
        wvm_id: String,
        microversion: String,
        element_id: String,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct OnshapeAssemblyId {
    pub document_id: String,
    pub element_id: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadConnector {
    pub id: String,
    pub name: String,
    pub owner: String,
    pub body_id: String,
    pub position_body_m: [f64; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadModelSpec {
    /// Recovered from the GLB when compiling the bundle.
    #[serde(skip)]
    pub chain_runs: Vec<crate::components::mechanical::chain::Run>,
    /// Path relative to project root (canonically `cad/robot.ozcad/meshes.glb`).
    pub glb_path: std::path::PathBuf,
    #[serde(default = "default_one")]
    pub metres_per_unit: f64,
    /// Transform mapping Onshape assembly origin `(0, 0, 0)` into drivetrain origin coordinates.
    #[serde(default)]
    pub translation_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub rotation_xyzw: [f64; 4],
    /// Maps each Rapier body ID to the exact Onshape occurrence paths rigidly belonging to it.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub body_occurrences: BTreeMap<String, Vec<Vec<String>>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_assembly: Option<OnshapeAssemblyId>,
    /// Maps each bindable CAD component ID to its native Onshape occurrence path.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub component_occurrences: BTreeMap<String, Vec<String>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub connectors: Vec<CadConnector>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct StartPoseSpec {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub field_id: Option<String>,
    #[serde(default)]
    pub startup_touches: Vec<(f64, i16, i16)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub preload: Option<PreloadSpec>,
}

/// A loose game piece at the robot's initial pose, in right/forward/up coordinates.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PreloadSpec {
    pub item: String,
    pub center_m: [f64; 3],
    pub quat_xyzw: [f64; 4],
}

/// Complete runnable simulation robot specification compiled from a canonical `cad/robot.ozcad/` bundle.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SimRobotSpec {
    #[serde(
        default,
        skip_serializing_if = "crate::components::ComponentProfiles::is_empty"
    )]
    pub components: crate::components::ComponentProfiles,
    #[serde(default = "default_schema_version")]
    pub schema_version: u32,
    pub name: String,
    #[serde(default)]
    pub source: SpecSource,
    /// Separate drivetrain origin relative to Onshape assembly origin `(0, 0, 0)`.
    #[serde(default)]
    pub drivetrain_origin: DrivetrainOrigin,
    #[serde(default)]
    pub footprint: FootprintSpec,
    #[serde(default)]
    pub physics: PhysicsParams,
    /// Mandatory Cortex/V5 Brain.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub brain: Option<BrainDeviceSpec>,
    /// Mandatory V5 Battery.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery: Option<BatteryDeviceSpec>,
    #[serde(default)]
    pub bodies: Vec<BodySpec>,
    #[serde(default)]
    pub joints: Vec<JointSpec>,
    #[serde(default)]
    pub motors: Vec<MotorSpec>,
    #[serde(default)]
    pub connections: Vec<MechanicalConnectionSpec>,
    #[serde(default)]
    pub sensors: Vec<SensorSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad: Option<CadModelSpec>,
    #[serde(default)]
    pub start_poses: BTreeMap<String, StartPoseSpec>,
}

const fn default_schema_version() -> u32 {
    SIM_SPEC_SCHEMA_VERSION
}

impl SimRobotSpec {
    pub fn brain_screen(&self) -> Option<&BrainScreenSpec> {
        self.brain.as_ref().and_then(BrainDeviceSpec::screen)
    }

    pub fn battery_model(&self) -> BatteryModelSpec {
        self.battery
            .as_ref()
            .map(BatteryDeviceSpec::model)
            .unwrap_or_default()
    }

    /// Discover and compile the project's robot model.
    pub fn discover(project_root: &std::path::Path) -> Result<Self, SpecError> {
        RobotCadBundle::load_from_project(project_root)?.compile_for_project(project_root)
    }
}
