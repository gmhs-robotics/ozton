//! Explicit CAD-backed robot specification (`SimRobotSpec`) and coordinate frames.
//!
//! Coordinates inside a compiled [`SimRobotSpec`] live in the robot's **drivetrain origin** frame
//! (`[right, forward, up]`), while the canonical Onshape bundle (`cad/robot.ozcad/`) preserves
//! all imported CAD positions strictly relative to the **Onshape assembly origin `(0, 0, 0)`**.

mod bundle;
mod collider_fit;
mod overrides;
mod project_devices;
mod validation;

use std::collections::BTreeMap;

pub use bundle::{
    BUNDLE_CONSTRAINTS_FILE, BUNDLE_DIR, BUNDLE_MANIFEST_FILE, BUNDLE_MESHES_FILE,
    BUNDLE_OVERRIDES_FILE, BUNDLE_SCHEMA_VERSION, BundleManifest, CadBatterySpec, CadBodySpec,
    CadBrainSpec, CadConstraints, CadGearMeta, CadGearRelation, CadMotorSpec, CadRevoluteJoint,
    CadSensorKind, CadSensorSpec, CadWheelSpec, GearSeries, OnshapeSource, RobotCadBundle,
    RotationalDofChain, RotationalDofMember,
};
pub use collider_fit::fit_custom_mesh_colliders;
pub use overrides::{
    CadOverrides, GearRelationOverride, MotorOverride, SensorOverride, WheelFrictionOverride,
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::{battery::BatteryModelSpec, motor::MotorGearset};

pub const INCH_M: f64 = 0.0254;
pub const LBS_TO_KG: f64 = 0.453_592_37;
pub const SIM_SPEC_SCHEMA_VERSION: u32 = 3;

#[derive(Debug, Error)]
pub enum SpecError {
    #[error("failed to access robot CAD at {path}: {source}")]
    Io {
        path: std::path::PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse JSON: {0}")]
    Json(#[from] serde_json::Error),
    #[error("failed to load robot.yaml: {0}")]
    Robot(#[from] ozton_robot::DescriptionError),
    #[error("invalid robot specification: {0}")]
    Validation(String),
}

/// Separate drivetrain/localization origin expressed relative to the Onshape assembly origin `(0, 0, 0)`.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct DrivetrainOrigin {
    /// Drivetrain origin position `[x, y, z]` (m) relative to Onshape origin `(0, 0, 0)`.
    pub position_in_onshape_m: [f64; 3],
    /// Yaw angle (rad, CCW around +Z) of the drivetrain +Y forward axis relative to Onshape +Y.
    pub yaw_in_onshape_rad: f64,
    /// True when the user explicitly overrode the auto-computed wheel-center origin.
    pub manual_override: bool,
}

impl DrivetrainOrigin {
    /// Map a point from Onshape assembly origin `(0, 0, 0)` into drivetrain origin coordinates.
    pub fn point_to_drivetrain(self, p_onshape: [f64; 3]) -> [f64; 3] {
        let dx = p_onshape[0] - self.position_in_onshape_m[0];
        let dy = p_onshape[1] - self.position_in_onshape_m[1];
        let dz = p_onshape[2] - self.position_in_onshape_m[2];
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [c * dx + s * dy, -s * dx + c * dy, dz]
    }

    /// Map a point from drivetrain origin coordinates back to Onshape origin `(0, 0, 0)`.
    pub fn point_to_onshape(self, p_drive: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [
            self.position_in_onshape_m[0] + c * p_drive[0] - s * p_drive[1],
            self.position_in_onshape_m[1] + s * p_drive[0] + c * p_drive[1],
            self.position_in_onshape_m[2] + p_drive[2],
        ]
    }

    /// Rotate a direction vector from Onshape coordinates into drivetrain coordinates.
    pub fn vector_to_drivetrain(self, v_onshape: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [
            c * v_onshape[0] + s * v_onshape[1],
            -s * v_onshape[0] + c * v_onshape[1],
            v_onshape[2],
        ]
    }

    /// Quaternion rotating from Onshape frame to drivetrain frame (`Rz(-yaw)`).
    pub fn rotation_to_drivetrain_xyzw(self) -> [f64; 4] {
        let half = -0.5 * self.yaw_in_onshape_rad;
        [0.0, 0.0, half.sin(), half.cos()]
    }

    /// Rotate a quaternion from Onshape coordinates into drivetrain coordinates.
    pub fn quat_to_drivetrain(self, q_onshape: [f64; 4]) -> [f64; 4] {
        quat_mul(self.rotation_to_drivetrain_xyzw(), q_onshape)
    }

    /// Rigid transform `(translation_m, rotation_xyzw)` mapping Onshape points into drivetrain frame:
    /// `p_drive = R(rotation) * p_onshape + translation`.
    pub fn onshape_to_drivetrain_transform(self) -> ([f64; 3], [f64; 4]) {
        let rot = self.rotation_to_drivetrain_xyzw();
        let neg_origin = self.vector_to_drivetrain([
            -self.position_in_onshape_m[0],
            -self.position_in_onshape_m[1],
            -self.position_in_onshape_m[2],
        ]);
        (neg_origin, rot)
    }
}

pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let q = [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ];
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
        .sqrt()
        .max(1e-12);
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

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

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct FootprintSpec {
    pub left_m: f64,
    pub right_m: f64,
    pub rear_m: f64,
    pub front_m: f64,
    pub height_m: f64,
    /// Tracking origin offset `[right, forward, up]` relative to drivetrain origin.
    pub tracking_origin_m: [f64; 3],
}

impl Default for FootprintSpec {
    fn default() -> Self {
        Self {
            left_m: 7.5 * INCH_M,
            right_m: 7.5 * INCH_M,
            rear_m: 7.5 * INCH_M,
            front_m: 7.5 * INCH_M,
            height_m: 0.25,
            tracking_origin_m: [0.0; 3],
        }
    }
}

impl FootprintSpec {
    pub fn tracking_bounds_m(&self) -> (f64, f64, f64, f64) {
        (
            -self.left_m - self.tracking_origin_m[0],
            self.right_m - self.tracking_origin_m[0],
            -self.rear_m - self.tracking_origin_m[1],
            self.front_m - self.tracking_origin_m[1],
        )
    }

    pub fn width_m(&self) -> f64 {
        self.left_m + self.right_m
    }

    pub fn length_m(&self) -> f64 {
        self.rear_m + self.front_m
    }
}

/// Toggleable physical limitations for trading simulation fidelity against speed or
/// isolating control algorithms from hardware degradation (e.g., disabling thermal
/// simulation during short autonomous runs).
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct SimFidelity {
    /// Model V5 motor Joule heating, convective cooling, and 55/60/65/70°C thermal throttling.
    pub thermal_simulation: bool,
    /// Model V5 4S LiFePO4 voltage sag, depletion, self-heating, and undervoltage cutoff.
    pub battery_simulation: bool,
    /// Model Stribeck tire/omniwheel longitudinal slip & traction dropoff.
    pub wheel_slip: bool,
    /// Inject configured Gaussian noise into IMU and distance sensors.
    pub sensor_noise: bool,
    /// Enforce V5 motor current limits.
    pub motor_current_limit: bool,
    /// Model rolling resistance, aerodynamic/carpet viscous drag, and bearing stiction.
    pub drag_and_stiction: bool,
}

impl Default for SimFidelity {
    fn default() -> Self {
        Self::realistic()
    }
}

impl SimFidelity {
    pub const fn realistic() -> Self {
        Self {
            thermal_simulation: true,
            battery_simulation: true,
            wheel_slip: true,
            sensor_noise: true,
            motor_current_limit: true,
            drag_and_stiction: true,
        }
    }

    pub const fn fast_auton() -> Self {
        Self {
            thermal_simulation: false,
            battery_simulation: false,
            wheel_slip: true,
            sensor_noise: true,
            motor_current_limit: true,
            drag_and_stiction: true,
        }
    }
}

/// Calibratable physical & omniwheel roller contact parameters for a simulated VEX drivetrain.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PhysicsParams {
    pub mass_kg: f64,
    /// Center of mass offset `[right, forward, up]` in drivetrain origin frame (m).
    pub com_offset_m: [f64; 3],
    /// Principal moments of inertia `[ixx, iyy, izz]` about CoM (kg*m^2).
    pub inertia_diag_kg_m2: [f64; 3],
    /// Peak longitudinal tire/omni traction coefficient on EVA foam tiles.
    pub mu_long_peak: f64,
    /// Kinetic longitudinal sliding friction coefficient.
    pub mu_long_slide: f64,
    /// Lateral friction coefficient along free-spinning omniwheel rollers on EVA foam tiles.
    pub mu_lat_omni: f64,
    /// Lateral viscous bearing damping along omniwheel rollers (N / (m/s) per wheel).
    pub roller_viscous_drag: f64,
    /// Lateral friction coefficient for high-grip traction wheels.
    pub mu_lat_traction: f64,
    /// Rolling resistance coefficient at wheel/foam contacts (`F_rr = c_rr * F_n`).
    pub rolling_resistance_coeff: f64,
    /// Linear aerodynamic / carpet viscous damping on chassis (N / (m/s)).
    pub viscous_lin_drag: f64,
    /// Angular contact-patch viscous yaw damping (N*m / (rad/s)).
    pub viscous_yaw_drag: f64,
    /// Contact-patch foam indentation scrub torque lever arm (m).
    pub contact_scrub_radius_m: f64,
    /// Global mechanical gear transmission efficiency scale `(0, 1]`.
    pub transmission_efficiency: f64,
    /// Bearing/gear-train Coulomb stiction torque (N*m).
    pub bearing_stiction_nm: f64,
    /// Reflected gear/shaft inertia floor per coupled train (kg*m^2).
    pub shaft_inertia_kg_m2: f64,
    /// Global motor torque calibration multiplier.
    pub motor_torque_scale: f64,
    /// Global motor free-speed calibration multiplier.
    pub motor_speed_scale: f64,
    /// Rigid-body structural collision restitution.
    pub restitution: f64,
    /// IMU gyro Gaussian noise standard deviation (deg/s). 0 = deterministic.
    pub imu_gyro_noise_dps: f64,
    /// Distance sensor Gaussian noise standard deviation (m). 0 = deterministic.
    pub distance_noise_m: f64,
    /// Toggleable physical limitations (thermal, battery sag, slip, noise, current limits, drag).
    #[serde(default)]
    pub fidelity: SimFidelity,
}

impl Default for PhysicsParams {
    fn default() -> Self {
        Self {
            mass_kg: 12.0 * LBS_TO_KG,
            com_offset_m: [0.0, 0.0, 0.06],
            inertia_diag_kg_m2: [0.08, 0.10, 0.14],
            mu_long_peak: 0.98,
            mu_long_slide: 0.84,
            mu_lat_omni: 0.07,
            roller_viscous_drag: 0.15,
            mu_lat_traction: 0.90,
            rolling_resistance_coeff: 0.035,
            viscous_lin_drag: 0.25,
            viscous_yaw_drag: 0.12,
            contact_scrub_radius_m: 0.0025,
            transmission_efficiency: 0.90,
            bearing_stiction_nm: 0.008,
            shaft_inertia_kg_m2: 0.0010,
            motor_torque_scale: 1.0,
            motor_speed_scale: 1.0,
            restitution: 0.10,
            imu_gyro_noise_dps: 0.0,
            distance_noise_m: 0.0,
            fidelity: SimFidelity::default(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum ColliderShape {
    Box {
        half_extents_m: [f64; 3],
    },
    /// Cylinder whose local symmetry axis is Z (height along Z, circular radius in XY).
    Cylinder {
        half_height_m: f64,
        radius_m: f64,
    },
    Sphere {
        radius_m: f64,
    },
    ConvexPoints {
        points_m: Vec<[f64; 3]>,
    },
}

/// Wheel tread / roller contact model on a wheel collider.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum WheelSurfaceKind {
    /// Omni-directional wheel: high longitudinal traction, low lateral roller rolling resistance.
    #[default]
    Omni,
    /// Solid rubber traction wheel: high longitudinal and lateral grip.
    Traction,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "surface", rename_all = "snake_case")]
pub enum ColliderSurface {
    #[default]
    Standard,
    /// Anisotropic wheel/omniwheel roller contact surface solved on Rapier manifolds.
    AnisotropicWheel {
        kind: WheelSurfaceKind,
        /// Unit spin axle in the parent rigid body's local frame.
        spin_axis_local: [f64; 3],
        radius_m: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mu_long: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mu_lat: Option<f64>,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ColliderSpec {
    pub local_pos_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub local_quat_xyzw: [f64; 4],
    pub shape: ColliderShape,
    #[serde(default = "default_friction")]
    pub friction: f64,
    #[serde(default = "default_restitution")]
    pub restitution: f64,
    #[serde(default)]
    pub is_sensor: bool,
    #[serde(default)]
    pub surface: ColliderSurface,
}

pub(crate) fn identity_quat() -> [f64; 4] {
    [0.0, 0.0, 0.0, 1.0]
}
fn default_friction() -> f64 {
    0.35
}
fn default_restitution() -> f64 {
    0.10
}
fn default_one() -> f64 {
    1.0
}
fn default_body_inertia() -> [f64; 3] {
    [0.005, 0.005, 0.005]
}
fn default_connection_efficiency() -> f64 {
    0.92
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BodySpec {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub is_chassis: bool,
    pub mass_kg: f64,
    #[serde(default)]
    pub com_local_m: [f64; 3],
    #[serde(default = "default_body_inertia")]
    pub inertia_diag_kg_m2: [f64; 3],
    /// Initial pose relative to the drivetrain origin `[right, forward, up]`.
    #[serde(default)]
    pub initial_pos_local_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub initial_quat_xyzw: [f64; 4],
    #[serde(default)]
    pub colliders: Vec<ColliderSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_node: Option<String>,
}

/// Explicit Onshape mate joint kinds active in the current drivetrain model.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum JointKind {
    Revolute {
        axis: [f64; 3],
        limits_rad: Option<[f64; 2]>,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct JointSpec {
    pub id: String,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_feature_id: Option<String>,
    pub parent_body: String,
    pub child_body: String,
    pub kind: JointKind,
    pub parent_anchor_m: [f64; 3],
    pub child_anchor_m: [f64; 3],
    #[serde(default)]
    pub damping: f64,
    #[serde(default)]
    pub stiffness: f64,
    #[serde(default)]
    pub home_position: f64,
}

/// VEX V5 Smart Motor (11W Red/Green/Blue or 5.5W EXP) directly assigned to an explicit revolute joint.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MotorSpec {
    pub id: String,
    pub name: String,
    pub port: u8,
    pub gearset: MotorGearset,
    /// Physical CAD revolute mate polarity override (from `overrides.json`).
    #[serde(default)]
    pub reversed: bool,
    /// Initial V5 SDK / `robot.yaml` software reverse flag (overridden at runtime by firmware).
    #[serde(default)]
    pub firmware_reversed: bool,
    /// Explicit revolute joint ID driven by this motor (auto-detected from direct revolute mate or overridden in Hub).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_id: Option<String>,
}

/// Explicit mechanical relation between two revolute joints (derived strictly from Onshape mate relations).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ConnectionKind {
    /// Explicit Onshape `GEAR` mate relation:
    /// `omega_b = (if reverse_direction { +1 } else { -1 }) * ratio_b_per_a * omega_a`.
    GearRelation {
        ratio_b_per_a: f64,
        #[serde(default)]
        reverse_direction: bool,
    },
    /// Reserved architectural slot for future chain/sprocket loops with optional link slack modeling.
    Chain {
        ratio_b_per_a: f64,
        #[serde(default)]
        slack_rad: f64,
    },
}

impl ConnectionKind {
    /// Signed kinematic velocity ratio `omega_b / omega_a` for rigid couplings.
    pub fn signed_ratio_b_per_a(&self) -> Option<f64> {
        match *self {
            Self::GearRelation {
                ratio_b_per_a,
                reverse_direction,
            } => (ratio_b_per_a.is_finite() && ratio_b_per_a.abs() > 1e-9).then(|| {
                let sign = if reverse_direction { 1.0 } else { -1.0 };
                sign * ratio_b_per_a
            }),
            Self::Chain { ratio_b_per_a, .. } => {
                (ratio_b_per_a.is_finite() && ratio_b_per_a.abs() > 1e-9).then_some(ratio_b_per_a)
            }
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MechanicalConnectionSpec {
    pub id: String,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_feature_id: Option<String>,
    pub joint_a: String,
    pub joint_b: String,
    pub kind: ConnectionKind,
    #[serde(default = "default_connection_efficiency")]
    pub efficiency: f64,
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

/// Mandatory V5 Brain / Cortex device (real CAD part or virtual/mock Brain for Brain UI).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "source", rename_all = "snake_case")]
pub enum BrainDeviceSpec {
    Cad {
        body_id: String,
        occurrence: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        screen: Option<BrainScreenSpec>,
    },
    Mock {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        screen: Option<BrainScreenSpec>,
    },
}

impl BrainDeviceSpec {
    pub fn screen(&self) -> Option<&BrainScreenSpec> {
        match self {
            Self::Cad { screen, .. } | Self::Mock { screen } => screen.as_ref(),
        }
    }

    pub fn is_mock(&self) -> bool {
        matches!(self, Self::Mock { .. })
    }
}

/// Mandatory V5 Battery device (real CAD part or virtual/mock Battery with real LiFePO4 physics).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "source", rename_all = "snake_case")]
pub enum BatteryDeviceSpec {
    Cad {
        body_id: String,
        occurrence: Vec<String>,
        #[serde(default)]
        model: BatteryModelSpec,
    },
    Mock {
        #[serde(default)]
        model: BatteryModelSpec,
    },
}

impl BatteryDeviceSpec {
    pub fn model(&self) -> BatteryModelSpec {
        match *self {
            Self::Cad { model, .. } | Self::Mock { model } => model,
        }
    }

    pub fn is_mock(&self) -> bool {
        matches!(self, Self::Mock { .. })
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

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct OnshapeAssemblyId {
    pub document_id: String,
    pub element_id: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadModelSpec {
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
}

/// Complete runnable simulation robot specification compiled from a canonical `cad/robot.ozcad/` bundle.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SimRobotSpec {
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
    /// Mandatory Cortex/V5 Brain (from CAD or Mock).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub brain: Option<BrainDeviceSpec>,
    /// Mandatory V5 Battery (from CAD or Mock, backed by real LiFePO4 discharge physics).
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
    /// Brain-port wiring: CAD component ID -> `robot.yaml` device key (never CAD wires).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub device_bindings: BTreeMap<String, String>,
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

    /// Discover and compile the project's canonical Onshape CAD bundle (`cad/robot.ozcad/`),
    /// resolving saved Brain port bindings against `robot.yaml` when present.
    pub fn discover(project_root: &std::path::Path) -> Result<Self, SpecError> {
        let bundle = RobotCadBundle::load_from_project(project_root)?;
        let robot_path = ozton_robot::source_path(project_root);
        let robot = robot_path
            .is_file()
            .then(|| ozton_robot::Robot::read(&robot_path))
            .transpose()?;
        bundle.compile(robot.as_ref())
    }
}

/// Helper to construct a wheel rigid body + explicit revolute joint for physics tests.
#[allow(clippy::too_many_arguments)]
pub fn add_wheel_assembly(
    bodies: &mut Vec<BodySpec>,
    joints: &mut Vec<JointSpec>,
    id: &str,
    name: &str,
    parent_body: &str,
    anchor_in_parent_m: [f64; 3],
    spin_axis_parent: [f64; 3],
    radius_m: f64,
    width_m: f64,
    mass_kg: f64,
    surface: ColliderSurface,
) -> String {
    let body_id = format!("{id}_body");
    let joint_id = format!("{id}_joint");
    let ax_len =
        (spin_axis_parent[0].powi(2) + spin_axis_parent[1].powi(2) + spin_axis_parent[2].powi(2))
            .sqrt()
            .max(1e-9);
    let ax = [
        spin_axis_parent[0] / ax_len,
        spin_axis_parent[1] / ax_len,
        spin_axis_parent[2] / ax_len,
    ];
    let cyl_quat = quat_from_z_to(ax);
    let i_ax = (0.5 * mass_kg * radius_m * radius_m).max(0.0005);
    let i_tr =
        (0.25 * mass_kg * radius_m * radius_m + mass_kg * width_m * width_m / 12.0).max(0.0004);
    let inertia_diag = [
        i_ax * ax[0].abs() + i_tr * (1.0 - ax[0].abs()),
        i_ax * ax[1].abs() + i_tr * (1.0 - ax[1].abs()),
        i_ax * ax[2].abs() + i_tr * (1.0 - ax[2].abs()),
    ];
    let is_aniso = matches!(surface, ColliderSurface::AnisotropicWheel { .. });
    bodies.push(BodySpec {
        id: body_id.clone(),
        name: name.into(),
        is_chassis: false,
        mass_kg,
        com_local_m: [0.0; 3],
        inertia_diag_kg_m2: inertia_diag,
        initial_pos_local_m: anchor_in_parent_m,
        initial_quat_xyzw: identity_quat(),
        colliders: vec![ColliderSpec {
            local_pos_m: [0.0; 3],
            local_quat_xyzw: cyl_quat,
            shape: ColliderShape::Cylinder {
                half_height_m: (width_m * 0.5).max(0.004),
                radius_m: radius_m.max(0.008),
            },
            friction: if is_aniso { 0.0 } else { 1.1 },
            restitution: 0.05,
            is_sensor: false,
            surface,
        }],
        mesh_node: Some(body_id.clone()),
    });
    joints.push(JointSpec {
        id: joint_id.clone(),
        name: format!("{name} axle"),
        onshape_feature_id: None,
        parent_body: parent_body.into(),
        child_body: body_id,
        kind: JointKind::Revolute {
            axis: ax,
            limits_rad: None,
        },
        parent_anchor_m: anchor_in_parent_m,
        child_anchor_m: [0.0; 3],
        damping: 0.0008,
        stiffness: 0.0,
        home_position: 0.0,
    });
    joint_id
}

/// Quaternion rotating local +Z `[0, 0, 1]` onto unit vector `target`.
pub fn quat_from_z_to(target: [f64; 3]) -> [f64; 4] {
    let dot = target[2].clamp(-1.0, 1.0);
    if dot > 0.999_999 {
        return identity_quat();
    }
    if dot < -0.999_999 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let cx = -target[1];
    let cy = target[0];
    let w = 1.0 + dot;
    let n = (cx * cx + cy * cy + w * w).sqrt().max(1e-12);
    [cx / n, cy / n, 0.0, w / n]
}
