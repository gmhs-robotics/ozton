//! Canonical Robot CAD bundle (`cad/robot.ozcad/`) storing both meshes and explicit constraints
//! in Onshape assembly coordinates `(0, 0, 0)`, plus persisted user overrides.

use std::{collections::BTreeMap, path::PathBuf};

use serde::{Deserialize, Serialize};

use super::{
    BrainScreenSpec, CadOverrides, ColliderSpec, DrivetrainOrigin, SpecError, WheelSurfaceKind,
};
use crate::{motor::MotorGearset, vex_specs::MassBreakdown};

pub const BUNDLE_DIR: &str = "cad/robot.ozcad";
pub use ozton_robot::ozcad::{
    OZCAD_MODEL_FILE as BUNDLE_MANIFEST_FILE, OZCAD_SCHEMA_VERSION as BUNDLE_SCHEMA_VERSION,
};
pub const BUNDLE_MESHES_FILE: &str = "meshes.glb";

mod bodies;
mod calibration;
mod compile;
mod devices;
mod geometry;
mod hardware;
mod joints;
mod migration;
mod storage;
mod surveyed;
mod validation;

pub use hardware::{Attachment, CadGroup, CadHardware, GroupMember, HardwareComponent};
pub use storage::{load_project_description, project_description_path};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct OnshapeSource {
    pub url: String,
    pub document_id: String,
    pub wvm_type: String,
    pub wvm_id: String,
    pub microversion: String,
    pub element_id: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct BundleManifest {
    pub schema_version: u32,
    pub name: String,
    pub onshape: OnshapeSource,
    pub meshes_file: String,
    pub meshes_sha256: String,
    pub meshes_bytes: u64,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum GearSeries {
    HighStrength,
    HighStrengthV2,
    LowStrength,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadBodySpec {
    pub id: String,
    pub name: String,
    pub is_chassis: bool,
    pub mass_kg: f64,
    pub com_local_m: [f64; 3],
    pub inertia_diag_kg_m2: [f64; 3],
    /// Initial pose relative to Onshape assembly origin `(0, 0, 0)`.
    pub initial_pos_onshape_m: [f64; 3],
    pub initial_quat_onshape_xyzw: [f64; 4],
    pub colliders: Vec<ColliderSpec>,
    /// Exact Onshape occurrence paths belonging to this rigid body.
    pub occurrences: Vec<Vec<String>>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadRevoluteJoint {
    pub id: String,
    pub name: String,
    pub onshape_feature_id: String,
    pub parent_body: String,
    pub child_body: String,
    /// Pivot point in Onshape assembly origin `(0, 0, 0)` coordinates.
    pub anchor_onshape_m: [f64; 3],
    /// Unit revolute axis in Onshape assembly coordinates.
    pub axis_onshape: [f64; 3],
    pub parent_anchor_m: [f64; 3],
    pub child_anchor_m: [f64; 3],
    pub axis_in_parent: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits_rad: Option<[f64; 2]>,
    pub damping: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadGearRelation {
    pub id: String,
    pub name: String,
    pub onshape_feature_id: String,
    pub joint_a: String,
    pub joint_b: String,
    pub ratio_b_per_a: f64,
    pub reverse_direction: bool,
    pub efficiency: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct RotationalDofMember {
    pub joint_id: String,
    /// Velocity ratio `omega_joint / omega_root`.
    pub ratio_to_root: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct RotationalDofChain {
    pub id: String,
    pub root_joint_id: String,
    pub members: Vec<RotationalDofMember>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadMotorSpec {
    pub id: String,
    pub name: String,
    pub occurrence: Vec<String>,
    /// Motor position relative to Onshape assembly origin `(0, 0, 0)`.
    pub position_onshape_m: [f64; 3],
    pub axis_onshape: [f64; 3],
    pub default_gearset: MotorGearset,
    pub is_5_5w: bool,
    /// Auto-detected ONLY when a part is directly mated to this motor via an explicit Revolute mate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_revolute_joint_id: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadWheelSpec {
    /// Imported assembly occurrence for a wheel made of multiple CAD meshes.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assembly_occurrence: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flex_shore_a: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rubber_volume_m3: Option<f64>,
    pub body_id: String,
    pub name: String,
    pub occurrence: Vec<String>,
    /// Wheel axle center relative to Onshape assembly origin `(0, 0, 0)`.
    pub center_onshape_m: [f64; 3],
    pub spin_axis_onshape: [f64; 3],
    pub radius_m: f64,
    pub width_m: f64,
    pub default_kind: WheelSurfaceKind,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadGearMeta {
    pub body_id: String,
    pub name: String,
    pub occurrence: Vec<String>,
    pub series: GearSeries,
    pub teeth: u16,
    pub center_onshape_m: [f64; 3],
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CadSensorKind {
    Radio,
    Imu,
    Distance,
    Rotation,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadSensorSpec {
    pub id: String,
    pub name: String,
    pub kind: CadSensorKind,
    pub body_id: String,
    pub occurrence: Vec<String>,
    /// Sensor / laser emission position relative to Onshape origin `(0, 0, 0)`.
    pub position_onshape_m: [f64; 3],
    pub rpy_onshape_rad: [f64; 3],
    /// Auto-detected via direct revolute mate for Rotation sensors (may share a shaft with a motor).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_revolute_joint_id: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadBrainSpec {
    pub body_id: String,
    pub name: String,
    pub occurrence: Vec<String>,
    pub position_onshape_m: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub screen: Option<BrainScreenSpec>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadBatterySpec {
    pub body_id: String,
    pub name: String,
    pub occurrence: Vec<String>,
    pub position_onshape_m: [f64; 3],
}

/// Complete CAD-derived mechanical constraint graph stored relative to Onshape origin `(0, 0, 0)`.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadConstraints {
    pub onshape_origin_m: [f64; 3],
    pub cad_to_z_up_quat_xyzw: [f64; 4],
    pub wheel_contact_z_onshape_m: f64,
    pub default_drivetrain_origin: DrivetrainOrigin,
    pub total_mass_kg: f64,
    #[serde(default)]
    pub mass_breakdown: MassBreakdown,
    pub com_onshape_m: [f64; 3],
    pub inertia_diag_kg_m2: [f64; 3],
    pub cad_bounds_min_onshape_m: [f64; 3],
    pub cad_bounds_max_onshape_m: [f64; 3],
    pub bodies: Vec<CadBodySpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub connectors: Vec<super::CadConnector>,
    pub joints: Vec<CadRevoluteJoint>,
    pub gear_relations: Vec<CadGearRelation>,
    pub rotational_dofs: Vec<RotationalDofChain>,
    pub motors: Vec<CadMotorSpec>,
    pub wheels: Vec<CadWheelSpec>,
    pub gears: Vec<CadGearMeta>,
    pub sensors: Vec<CadSensorSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_brain: Option<CadBrainSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_battery: Option<CadBatterySpec>,
}

/// Loaded robot model and its directory of assets.
#[derive(Clone, Debug, PartialEq)]
pub struct RobotCadBundle {
    pub manifest: BundleManifest,
    pub constraints: CadConstraints,
    pub overrides: CadOverrides,
    pub hardware: CadHardware,
    pub groups: BTreeMap<String, CadGroup>,
    pub bundle_dir: PathBuf,
}

impl RobotCadBundle {
    pub fn meshes_path(&self) -> PathBuf {
        self.bundle_dir.join(&self.manifest.meshes_file)
    }

    pub fn drive_wheels(&self) -> impl Iterator<Item = &CadWheelSpec> {
        self.constraints.wheels.iter().filter(|w| {
            self.overrides.drive_wheels.as_ref().map_or_else(
                || {
                    w.center_onshape_m[2] - w.radius_m
                        <= self.constraints.wheel_contact_z_onshape_m + 0.001
                },
                |paths| paths.contains(&w.occurrence),
            )
        })
    }

    pub fn wheel_origin(&self) -> DrivetrainOrigin {
        let fallback = self.constraints.default_drivetrain_origin;
        if self.overrides.drive_wheels.is_none() {
            return fallback;
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 2];
        for w in self.drive_wheels() {
            for i in 0..2 {
                lo[i] = lo[i].min(w.center_onshape_m[i]);
                hi[i] = hi[i].max(w.center_onshape_m[i]);
            }
            lo[2] = lo[2].min(w.center_onshape_m[2] - w.radius_m);
        }
        if !lo[2].is_finite() {
            return fallback;
        }
        DrivetrainOrigin {
            position_in_onshape_m: [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, lo[2]],
            ..fallback
        }
    }

    pub fn effective_drivetrain_origin(&self) -> DrivetrainOrigin {
        self.overrides
            .drivetrain_origin
            .unwrap_or_else(|| self.wheel_origin())
    }
}
