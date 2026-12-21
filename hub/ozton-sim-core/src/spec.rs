//! General-purpose component-based VEX V5 robot assembly & physics specification (`SimRobotSpec`).
//!
//! Robots are described strictly as mechanical components and connections—rigid bodies,
//! contact surfaces (including component-level anisotropic wheels), kinematic joints,
//! rotating shafts, motors, mechanical transmissions (gears, sprockets/chains, racks,
//! cables), pneumatic cylinders, and sensors—without subsystem-specific classifications.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::motor::MotorGearset;

mod project_devices;

pub const INCH_M: f64 = 0.0254;
pub const LBS_TO_KG: f64 = 0.453_592_37;
pub const SIM_SPEC_SCHEMA_VERSION: u32 = 2;

#[derive(Debug, Error)]
pub enum SpecError {
    #[error("failed to access simulation spec at {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse JSON simulation spec: {0}")]
    Json(#[from] serde_json::Error),
    #[error("failed to parse YAML simulation spec: {0}")]
    Yaml(#[from] serde_yaml_ng::Error),
    #[error("failed to load robot.yaml: {0}")]
    Robot(#[from] ozton_robot::DescriptionError),
    #[error("invalid simulation spec: {0}")]
    Validation(String),
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SpecSource {
    #[default]
    Synthesized,
    Onshape {
        document_id: String,
        wvm_type: String,
        wvm_id: String,
        element_id: String,
    },
    Placeholder {
        template: String,
    },
    Custom,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct FootprintSpec {
    pub left_m: f64,
    pub right_m: f64,
    pub rear_m: f64,
    pub front_m: f64,
    pub height_m: f64,
    /// Tracking origin offset `[right, forward, up]` relative to chassis geometric origin.
    pub tracking_origin_m: [f64; 3],
}

impl Default for FootprintSpec {
    fn default() -> Self {
        Self {
            left_m: 7.5 * INCH_M,
            right_m: 7.5 * INCH_M,
            rear_m: 7.5 * INCH_M,
            front_m: 7.5 * INCH_M,
            height_m: 0.34,
            tracking_origin_m: [0.0; 3],
        }
    }
}

impl FootprintSpec {
    /// Bounds in tracking-origin frame: `(min_right, max_right, min_fwd, max_fwd)`.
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

/// Calibratable physical & material parameters for a simulated VEX robot.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PhysicsParams {
    pub mass_kg: f64,
    /// Center of mass offset `[right, forward, up]` in chassis frame (m).
    pub com_offset_m: [f64; 3],
    /// Principal moments of inertia `[ixx, iyy, izz]` about CoM (kg*m^2).
    pub inertia_diag_kg_m2: [f64; 3],
    /// Peak longitudinal rubber/omni traction coefficient on VEX EVA foam tiles.
    pub mu_long_peak: f64,
    /// Kinetic longitudinal slide coefficient.
    pub mu_long_slide: f64,
    /// Lateral friction coefficient for omni wheel rollers on EVA foam tiles.
    pub mu_lat_omni: f64,
    /// Lateral friction coefficient for high-grip traction wheels.
    pub mu_lat_traction: f64,
    /// Dimensionless rolling resistance coefficient at wheel/foam contacts (`F_rr = c_rr * F_n`).
    pub rolling_resistance_coeff: f64,
    /// Linear air / foam viscous damping applied at floor contacts (N / (m/s)).
    pub viscous_lin_drag: f64,
    /// Angular contact-patch viscous damping (N*m / (rad/s)).
    pub viscous_yaw_drag: f64,
    /// Contact-patch foam indentation scrub torque per wheel contact (N*m / N of normal force).
    pub contact_scrub_radius_m: f64,
    /// Global mechanical transmission efficiency scale `(0, 1]`.
    pub transmission_efficiency: f64,
    /// Default shaft/bearing breakaway stiction torque (N*m).
    pub bearing_stiction_nm: f64,
    /// Default reflected shaft/gearbox rotational inertia per mechanical shaft (kg*m^2).
    pub shaft_inertia_kg_m2: f64,
    /// Global motor torque calibration multiplier.
    pub motor_torque_scale: f64,
    /// Global motor free-speed calibration multiplier.
    pub motor_speed_scale: f64,
    /// Rigid-body structural collision restitution.
    pub restitution: f64,
    /// Nominal loaded battery open-circuit voltage (V).
    pub battery_nominal_v: f64,
    /// Effective battery internal resistance (Ohm).
    pub battery_internal_r_ohm: f64,
    /// IMU gyro Gaussian noise standard deviation (deg/s). 0 = clean deterministic.
    pub imu_gyro_noise_dps: f64,
    /// Distance sensor Gaussian noise standard deviation (m). 0 = clean deterministic.
    pub distance_noise_m: f64,
}

impl Default for PhysicsParams {
    fn default() -> Self {
        Self {
            mass_kg: 14.0 * LBS_TO_KG,
            com_offset_m: [0.0, 0.025, 0.145],
            inertia_diag_kg_m2: [0.22, 0.24, 0.34],
            mu_long_peak: 0.98,
            mu_long_slide: 0.84,
            mu_lat_omni: 0.34,
            mu_lat_traction: 0.88,
            rolling_resistance_coeff: 0.055,
            viscous_lin_drag: 0.8,
            viscous_yaw_drag: 0.28,
            contact_scrub_radius_m: 0.004,
            transmission_efficiency: 0.86,
            bearing_stiction_nm: 0.015,
            shaft_inertia_kg_m2: 0.0018,
            motor_torque_scale: 1.0,
            motor_speed_scale: 1.0,
            restitution: 0.12,
            battery_nominal_v: 12.84,
            battery_internal_r_ohm: 0.065,
            imu_gyro_noise_dps: 0.0,
            distance_noise_m: 0.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum ColliderShape {
    Box { half_extents_m: [f64; 3] },
    /// Cylinder whose local symmetry axis is Z (height along Z, circular radius in XY).
    Cylinder { half_height_m: f64, radius_m: f64 },
    CapsuleY { half_height_m: f64, radius_m: f64 },
    Sphere { radius_m: f64 },
    ConvexPoints { points_m: Vec<[f64; 3]> },
}

/// Component-specific physical contact surface model on a rigid-body collider.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum WheelSurfaceKind {
    #[default]
    Omni,
    Traction,
    Mecanum {
        /// Angle of the free-spinning roller axis relative to the wheel's rolling tangent (rad).
        roller_angle_rad: f64,
    },
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "surface", rename_all = "snake_case")]
pub enum ColliderSurface {
    /// Standard isotropic Rapier contact friction/restitution.
    #[default]
    Standard,
    /// Component-level anisotropic wheel/roller contact surface solved directly on Rapier manifolds.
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

fn identity_quat() -> [f64; 4] {
    [0.0, 0.0, 0.0, 1.0]
}
fn default_friction() -> f64 {
    0.35
}
fn default_restitution() -> f64 {
    0.12
}
fn default_one() -> f64 {
    1.0
}
fn default_true() -> bool {
    true
}
fn default_body_inertia() -> [f64; 3] {
    [0.01, 0.01, 0.01]
}
fn default_shaft_inertia() -> f64 {
    0.0008
}
fn default_shaft_damping() -> f64 {
    0.0015
}
fn default_shaft_stiction() -> f64 {
    0.008
}
fn default_connection_efficiency() -> f64 {
    0.92
}
fn default_cable_stiffness() -> f64 {
    4000.0
}
fn default_cable_damping() -> f64 {
    40.0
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
    /// Initial pose relative to robot tracking origin `[right, forward, up]`.
    #[serde(default)]
    pub initial_pos_local_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub initial_quat_xyzw: [f64; 4],
    #[serde(default)]
    pub colliders: Vec<ColliderSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_node: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum JointKind {
    Fixed,
    Revolute {
        axis: [f64; 3],
        limits_rad: Option<[f64; 2]>,
    },
    Prismatic {
        axis: [f64; 3],
        limits_m: Option<[f64; 2]>,
    },
    Cylindrical {
        axis: [f64; 3],
        linear_limits_m: Option<[f64; 2]>,
        angular_limits_rad: Option<[f64; 2]>,
    },
    Spherical,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct JointSpec {
    pub id: String,
    pub name: String,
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

/// Any 1-DOF mechanical element in the transmission network (either a free shaft or a Rapier joint).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[serde(tag = "node", rename_all = "snake_case")]
pub enum MechanicalNode {
    Shaft { id: String },
    Joint { id: String },
}

/// A free 1-DOF rotating shaft/axle (e.g., motor pinion shaft, idler shaft, or standalone axle).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ShaftSpec {
    pub id: String,
    pub name: String,
    #[serde(default = "default_shaft_inertia")]
    pub inertia_kg_m2: f64,
    #[serde(default = "default_shaft_damping")]
    pub damping_nm_s_per_rad: f64,
    #[serde(default = "default_shaft_stiction")]
    pub stiction_nm: f64,
}

/// A VEX V5 Smart Motor mechanically coupled to a shaft or joint.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MotorSpec {
    pub id: String,
    pub name: String,
    pub port: u8,
    pub gearset: MotorGearset,
    #[serde(default)]
    pub reversed: bool,
    pub node: MechanicalNode,
}

/// General-purpose mechanical transmission coupling between any two `MechanicalNode`s.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ConnectionKind {
    /// Rigid 1:1 coaxial shaft/hub coupling (`v_b = v_a`).
    Coaxial,
    /// External spur gear mesh (`omega_b / omega_a = -(teeth_a / teeth_b)`).
    GearMesh { teeth_a: u16, teeth_b: u16 },
    /// Chain & sprockets or timing belt (`omega_b / omega_a = +(teeth_a / teeth_b)`).
    ChainSprocket { teeth_a: u16, teeth_b: u16 },
    /// Rotational pinion (`a`, rad) driving linear rack (`b`, m): `v_b = pitch_radius_m * omega_a`.
    RackAndPinion { pitch_radius_m: f64 },
    /// Cable, winch spool, or cascade rigging between `a` and `b`:
    /// `v_b = ratio_b_per_a * v_a`; when `tension_only` is true, pulls only when taut (`q_b < ratio * q_a`).
    Cable {
        ratio_b_per_a: f64,
        #[serde(default)]
        tension_only: bool,
        #[serde(default = "default_cable_stiffness")]
        stiffness: f64,
        #[serde(default = "default_cable_damping")]
        damping: f64,
    },
    /// Generic signed kinematic ratio (`v_b / v_a = ratio_b_per_a`), e.g., from an Onshape mate relation.
    Ratio { ratio_b_per_a: f64 },
}

impl ConnectionKind {
    /// Signed kinematic velocity ratio `v_b / v_a` for rigid connections.
    pub fn rigid_ratio_b_per_a(&self) -> Option<f64> {
        match *self {
            Self::Coaxial => Some(1.0),
            Self::GearMesh { teeth_a, teeth_b } => {
                (teeth_a > 0 && teeth_b > 0).then(|| -(f64::from(teeth_a) / f64::from(teeth_b)))
            }
            Self::ChainSprocket { teeth_a, teeth_b } => {
                (teeth_a > 0 && teeth_b > 0).then(|| f64::from(teeth_a) / f64::from(teeth_b))
            }
            Self::RackAndPinion { pitch_radius_m } => {
                (pitch_radius_m.is_finite() && pitch_radius_m.abs() > 1e-9).then_some(pitch_radius_m)
            }
            Self::Cable {
                ratio_b_per_a,
                tension_only: false,
                ..
            } => (ratio_b_per_a.is_finite() && ratio_b_per_a.abs() > 1e-9).then_some(ratio_b_per_a),
            Self::Cable {
                tension_only: true, ..
            } => None,
            Self::Ratio { ratio_b_per_a } => {
                (ratio_b_per_a.is_finite() && ratio_b_per_a.abs() > 1e-9).then_some(ratio_b_per_a)
            }
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MechanicalConnectionSpec {
    pub id: String,
    pub name: String,
    pub node_a: MechanicalNode,
    pub node_b: MechanicalNode,
    pub kind: ConnectionKind,
    #[serde(default = "default_connection_efficiency")]
    pub efficiency: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct PneumaticCylinderSpec {
    pub id: String,
    pub name: String,
    /// 1-based ADI port (`1..=8` maps to `A..=H`).
    pub adi_port: u8,
    #[serde(default = "default_true")]
    pub double_acting: bool,
    /// Piston bore diameter in metres (VEX standard ~0.010 m).
    #[serde(default = "default_bore_m")]
    pub bore_m: f64,
    /// Stroke length in metres (25 mm / 50 mm / 75 mm VEX cylinders).
    #[serde(default = "default_stroke_m")]
    pub stroke_m: f64,
    /// Optional prismatic or revolute joint actuated by this cylinder.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint_id: Option<String>,
    /// Solenoid + tubing actuation delay in seconds.
    #[serde(default = "default_pneumatic_delay")]
    pub actuation_delay_s: f64,
    /// Free-air volume consumed per stroke in litres (at regulated pressure).
    #[serde(default = "default_air_per_stroke_l")]
    pub air_per_stroke_l: f64,
}

fn default_bore_m() -> f64 {
    0.010
}
fn default_stroke_m() -> f64 {
    0.050
}
fn default_pneumatic_delay() -> f64 {
    0.030
}
fn default_air_per_stroke_l() -> f64 {
    0.018
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PneumaticSystemSpec {
    /// Total VEX air reservoir volume in litres (1 VEX tank ≈ 0.165 L, 2 tanks ≈ 0.33 L).
    pub tank_volume_l: f64,
    /// Starting pre-charged reservoir gauge pressure (PSI, VEX max 100 PSI).
    pub initial_pressure_psi: f64,
    /// Regulated working pressure (PSI, typically 60 PSI).
    pub regulated_pressure_psi: f64,
    pub cylinders: Vec<PneumaticCylinderSpec>,
}

impl Default for PneumaticSystemSpec {
    fn default() -> Self {
        Self {
            tank_volume_l: 0.33,
            initial_pressure_psi: 100.0,
            regulated_pressure_psi: 60.0,
            cylinders: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "target", rename_all = "snake_case")]
pub enum RotationTarget {
    /// Reads any mechanical node (`Shaft` or `Joint`) directly (`revs_per_unit`: `1/TAU` for rad).
    Node {
        node: MechanicalNode,
        revs_per_unit: f64,
    },
    /// Coupled directly to a motor port's shaft (`ratio` sensor revs per motor rev).
    MotorPort { motor_port: u8, ratio: f64 },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SensorKind {
    Radio,
    Imu,
    Distance,
    Rotation {
        target: RotationTarget,
    },
    Optical,
    Gps,
    Vision,
    AdiDigitalIn,
    AdiDigitalOut,
    AdiAnalogIn,
    AdiBumper,
    AdiLimit {
        joint_id: Option<String>,
        /// Closes toward the nearer stop (above threshold if unbounded).
        trigger_position: f64,
    },
    AdiUltrasonic,
    AdiPotentiometer {
        joint_id: Option<String>,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SensorSpec {
    pub id: String,
    pub name: String,
    /// 1-based Smart Port (`1..=21`), or `0` for built-in Brain ADI ports.
    pub port: u8,
    /// Optional 1-based ADI port (`1..=8` = A..=H) when `port == 0` or on an ADI expander.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub adi_port: Option<u8>,
    #[serde(default = "default_chassis_id")]
    pub body_id: String,
    /// Mount position `[right, forward, up]` in parent body frame (m).
    #[serde(default)]
    pub mount_m: [f64; 3],
    /// Mount orientation `[roll, pitch, yaw]` (rad, yaw 0 = forward, +CCW).
    #[serde(default)]
    pub mount_rpy_rad: [f64; 3],
    #[serde(default)]
    pub reversed: bool,
    pub kind: SensorKind,
}

fn default_chassis_id() -> String {
    "chassis".into()
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BrainScreenSpec {
    #[serde(default = "default_chassis_id")]
    pub body_id: String,
    /// Center of the active LCD glass surface in `body_id` local frame (m).
    pub center_m: [f64; 3],
    /// Unit vector along screen `+X` (left -> right across the 480 px width).
    pub right_axis: [f64; 3],
    /// Unit vector along screen `+Y` (top -> bottom across the 240 px height).
    pub down_axis: [f64; 3],
    /// Outward surface normal pointing out of the LCD glass.
    pub normal_axis: [f64; 3],
    /// Active LCD width along `right_axis` (m; V5 Brain ~0.095 m).
    pub width_m: f64,
    /// Active LCD height along `down_axis` (m; V5 Brain ~0.048 m).
    pub height_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct OnshapeAssemblyId {
    pub document_id: String,
    pub element_id: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct CadModelSpec {
    #[serde(default, skip_serializing_if = "is_empty_path")]
    pub glb_path: PathBuf,
    #[serde(default = "default_one")]
    pub metres_per_unit: f64,
    #[serde(default)]
    pub translation_m: [f64; 3],
    #[serde(default = "identity_quat")]
    pub rotation_xyzw: [f64; 4],
    /// Maps each Rapier body ID to the full Onshape occurrence paths welded to it.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub body_occurrences: BTreeMap<String, Vec<Vec<String>>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onshape_assembly: Option<OnshapeAssemblyId>,
    /// Maps each bindable component ID to its native Onshape instance path.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub component_occurrences: BTreeMap<String, Vec<String>>,
}

fn is_empty_path(path: &Path) -> bool {
    path.as_os_str().is_empty()
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct StartPoseSpec {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub field_id: Option<String>,
    /// Optional Brain screen tap sequence `(at_ms, x, y)` to select this route on startup.
    #[serde(default)]
    pub startup_touches: Vec<(f64, i16, i16)>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SimRobotSpec {
    #[serde(default = "default_schema_version")]
    pub schema_version: u32,
    pub name: String,
    #[serde(default)]
    pub source: SpecSource,
    #[serde(default)]
    pub footprint: FootprintSpec,
    #[serde(default)]
    pub physics: PhysicsParams,
    #[serde(default)]
    pub bodies: Vec<BodySpec>,
    #[serde(default)]
    pub joints: Vec<JointSpec>,
    #[serde(default)]
    pub shafts: Vec<ShaftSpec>,
    #[serde(default)]
    pub motors: Vec<MotorSpec>,
    #[serde(default)]
    pub connections: Vec<MechanicalConnectionSpec>,
    #[serde(default)]
    pub pneumatics: PneumaticSystemSpec,
    #[serde(default)]
    pub sensors: Vec<SensorSpec>,
    /// CAD component ID to stable device name in the project's `robot.yaml`.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub device_bindings: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad: Option<CadModelSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub brain_screen: Option<BrainScreenSpec>,
    #[serde(default)]
    pub start_poses: BTreeMap<String, StartPoseSpec>,
}

const fn default_schema_version() -> u32 {
    SIM_SPEC_SCHEMA_VERSION
}

/// Helper to build a wheel/roller rigid body + revolute joint on a parent body.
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
    let ax_len = (spin_axis_parent[0].powi(2)
        + spin_axis_parent[1].powi(2)
        + spin_axis_parent[2].powi(2))
    .sqrt()
    .max(1e-9);
    let ax = [
        spin_axis_parent[0] / ax_len,
        spin_axis_parent[1] / ax_len,
        spin_axis_parent[2] / ax_len,
    ];
    // Align cylinder local Z axis with `spin_axis_parent` so collider sits along wheel axle.
    let cyl_quat = quat_from_z_to(ax);
    // Physical wheel inertia (cylinder of mass m, radius r): I_axial = 0.5*m*r^2;
    // keep a clean floor for joint solver conditioning.
    let i_ax = (0.5 * mass_kg * radius_m * radius_m).max(0.0005);
    let i_tr = (0.25 * mass_kg * radius_m * radius_m + mass_kg * width_m * width_m / 12.0).max(0.0004);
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
        com_local_m: [0.0, 0.0, 0.0],
        inertia_diag_kg_m2: inertia_diag,
        initial_pos_local_m: anchor_in_parent_m,
        initial_quat_xyzw: identity_quat(),
        colliders: vec![ColliderSpec {
            local_pos_m: [0.0, 0.0, 0.0],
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
        parent_body: parent_body.into(),
        child_body: body_id,
        kind: JointKind::Revolute {
            axis: ax,
            limits_rad: None,
        },
        parent_anchor_m: anchor_in_parent_m,
        child_anchor_m: [0.0, 0.0, 0.0],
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
    // cross([0,0,1], target) = [-target[1], target[0], 0]
    let cx = -target[1];
    let cy = target[0];
    let cz = 0.0;
    let w = 1.0 + dot;
    let n = (cx * cx + cy * cy + cz * cz + w * w).sqrt().max(1e-12);
    [cx / n, cy / n, cz / n, w / n]
}

impl SimRobotSpec {
    pub fn read(path: &Path) -> Result<Self, SpecError> {
        let text = fs::read_to_string(path).map_err(|source| SpecError::Io {
            path: path.to_path_buf(),
            source,
        })?;
        let is_yaml = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("yaml") || e.eq_ignore_ascii_case("yml"));
        let spec: Self = if is_yaml {
            serde_yaml_ng::from_str(&text)?
        } else {
            serde_json::from_str(&text)?
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn write_json(&self, path: &Path) -> Result<(), SpecError> {
        self.validate()?;
        let data = serde_json::to_vec_pretty(self)?;
        let directory = path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let io = |source| SpecError::Io {
            path: path.to_path_buf(),
            source,
        };
        let mut file = tempfile::NamedTempFile::new_in(directory).map_err(io)?;
        file.write_all(&data).map_err(io)?;
        file.as_file().sync_all().map_err(io)?;
        file.persist(path).map_err(|error| io(error.error))?;
        Ok(())
    }

    pub fn validate(&self) -> Result<(), SpecError> {
        if self.schema_version != SIM_SPEC_SCHEMA_VERSION {
            return Err(SpecError::Validation(format!(
                "unsupported schema_version {} (expected {SIM_SPEC_SCHEMA_VERSION})",
                self.schema_version
            )));
        }
        if self.name.trim().is_empty() {
            return Err(SpecError::Validation("robot name must not be empty".into()));
        }
        if !self.physics.mass_kg.is_finite() || self.physics.mass_kg <= 0.0 {
            return Err(SpecError::Validation(
                "physics.mass_kg must be positive".into(),
            ));
        }

        if let Some(screen) = &self.brain_screen {
            let dot =
                |a: [f64; 3], b: [f64; 3]| a.into_iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
            let [rx, ry, rz] = screen.right_axis;
            let [dx, dy, dz] = screen.down_axis;
            let opposite_normal = [ry * dz - rz * dy, rz * dx - rx * dz, rx * dy - ry * dx];
            if !self.bodies.iter().any(|body| body.id == screen.body_id)
                || !screen.center_m.into_iter().all(f64::is_finite)
                || ![screen.width_m, screen.height_m]
                    .into_iter()
                    .all(|v| v.is_finite() && v > 0.0)
                || ![screen.right_axis, screen.down_axis, screen.normal_axis]
                    .into_iter()
                    .all(|axis| (dot(axis, axis) - 1.0).abs() < 1e-3)
                || (dot(opposite_normal, screen.normal_axis) + 1.0).abs() >= 1e-3
            {
                return Err(SpecError::Validation(
                    "invalid Brain screen body, dimensions, or frame".into(),
                ));
            }
        }

        let shaft_ids: BTreeSet<&str> = self.shafts.iter().map(|s| s.id.as_str()).collect();
        let joint_ids: BTreeSet<&str> = self.joints.iter().map(|j| j.id.as_str()).collect();
        let node_exists = |n: &MechanicalNode| match n {
            MechanicalNode::Shaft { id } => shaft_ids.contains(id.as_str()),
            MechanicalNode::Joint { id } => joint_ids.contains(id.as_str()),
        };

        let mut assigned = [false; 21];
        for m in &self.motors {
            if !(1..=21).contains(&m.port) {
                return Err(SpecError::Validation(format!(
                    "motor '{}' references invalid smart port {}",
                    m.id, m.port
                )));
            }
            if std::mem::replace(&mut assigned[usize::from(m.port - 1)], true) {
                return Err(SpecError::Validation(format!(
                    "multiple motors assigned to port {}",
                    m.port
                )));
            }
            if !node_exists(&m.node) {
                return Err(SpecError::Validation(format!(
                    "motor '{}' references missing mechanical node {:?}",
                    m.id, m.node
                )));
            }
        }

        for c in &self.connections {
            if !node_exists(&c.node_a) || !node_exists(&c.node_b) {
                return Err(SpecError::Validation(format!(
                    "connection '{}' references missing mechanical node",
                    c.id
                )));
            }
            if !c.efficiency.is_finite() || c.efficiency <= 0.0 || c.efficiency > 1.0 {
                return Err(SpecError::Validation(format!(
                    "connection '{}' has invalid efficiency {}",
                    c.id, c.efficiency
                )));
            }
            match c.kind {
                ConnectionKind::GearMesh { teeth_a, teeth_b }
                | ConnectionKind::ChainSprocket { teeth_a, teeth_b }
                    if teeth_a == 0 || teeth_b == 0 =>
                {
                    return Err(SpecError::Validation(format!(
                        "connection '{}' must have positive tooth counts",
                        c.id
                    )));
                }
                ConnectionKind::RackAndPinion { pitch_radius_m }
                    if !pitch_radius_m.is_finite() || pitch_radius_m.abs() < 1e-9 =>
                {
                    return Err(SpecError::Validation(format!(
                        "connection '{}' has invalid pitch_radius_m",
                        c.id
                    )));
                }
                ConnectionKind::Cable { ratio_b_per_a, .. }
                | ConnectionKind::Ratio { ratio_b_per_a }
                    if !ratio_b_per_a.is_finite() || ratio_b_per_a.abs() < 1e-9 =>
                {
                    return Err(SpecError::Validation(format!(
                        "connection '{}' has invalid ratio",
                        c.id
                    )));
                }
                _ => {}
            }
        }

        Ok(())
    }

    /// Auto-discover a CAD-imported simulation spec for a project directory:
    /// 1. Explicit `OZTON_SIM_ROBOT_SPEC` env path (JSON or YAML)
    /// 2. `<root>/sim_robot.json`, `<root>/sim_robot.yaml`, or `<root>/sim_robot.yml`
    ///
    /// The simulator exclusively supports CAD-imported robot assemblies (no `robot.yaml`
    /// subsystem synthesis fallback).
    pub fn discover(project_root: &Path) -> Result<Self, SpecError> {
        let spec = Self::discover_cad(project_root)?;
        if spec.device_bindings.is_empty() {
            return Ok(spec);
        }
        let path = ozton_robot::source_path(project_root);
        spec.with_project_devices(&ozton_robot::Robot::read(&path)?)
    }

    /// Read the CAD assembly with its saved physics and bindings for editing.
    pub fn discover_cad(project_root: &Path) -> Result<Self, SpecError> {
        if let Ok(env_path) = std::env::var("OZTON_SIM_ROBOT_SPEC") {
            let p = PathBuf::from(env_path);
            if p.is_file() {
                return Self::read(&p);
            }
        }
        for name in ["sim_robot.json", "sim_robot.yaml", "sim_robot.yml"] {
            let candidate = project_root.join(name);
            if candidate.is_file() {
                return Self::read(&candidate);
            }
        }
        Err(SpecError::Validation(format!(
            "no CAD robot spec (sim_robot.json / sim_robot.yaml) found in {}; import an Onshape CAD assembly first",
            project_root.display()
        )))
    }
}
