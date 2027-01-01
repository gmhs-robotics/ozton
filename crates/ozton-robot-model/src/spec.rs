//! Explicit CAD-backed robot specification (`SimRobotSpec`) and coordinate frames.
//!
//! Coordinates inside a compiled [`SimRobotSpec`] live in the robot's **drivetrain origin** frame
//! (`[right, forward, up]`), while the canonical Onshape bundle (`robot.ozton`) preserves
//! all imported CAD positions strictly relative to the **Onshape assembly origin `(0, 0, 0)`**.

mod bundle;
mod collider_fit;
mod connector_tags;
mod fasteners;
mod overrides;
pub(crate) mod parts {
    //! Bind part-local meshes to their rigid bodies once per CAD compilation.
    use std::collections::{HashMap, HashSet};

    use glam::{Mat4, Quat, Vec3};

    use super::{CadModelSpec, resolve_node_occurrence};

    pub(crate) struct Part<'a> {
        pub path: Vec<String>,
        pub body: &'a str,
        pub world: Mat4,
        pub mesh: gltf::Mesh<'a>,
        pub label: &'a str,
    }

    pub(crate) fn pose(p: [f64; 3], q: [f64; 4]) -> Mat4 {
        Mat4::from_rotation_translation(
            Quat::from_array(q.map(|x| x as f32)),
            Vec3::from_array(p.map(|x| x as f32)),
        )
    }

    pub(crate) fn parts<'a>(cad: &'a CadModelSpec, doc: &'a gltf::Gltf) -> Vec<Part<'a>> {
        let Some(scene) = doc.default_scene().or_else(|| doc.scenes().next()) else {
            return vec![];
        };
        let bodies: HashMap<_, _> = cad
            .body_occurrences
            .iter()
            .flat_map(|(id, paths)| paths.iter().map(move |path| (path, id.as_str())))
            .collect();
        let base = pose(cad.translation_m, cad.rotation_xyzw);
        let mut stack: Vec<_> = scene.nodes().map(|n| (n, base, vec![])).collect();
        let mut visited = HashSet::new();
        let mut parts = Vec::new();
        while let Some((node, parent, mut path)) = stack.pop() {
            if !visited.insert(node.index()) {
                return vec![];
            }
            if let Some(ids) = resolve_node_occurrence(&node, !path.is_empty()) {
                path = ids;
            }
            let world = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
            stack.extend(node.children().map(|n| (n, world, path.clone())));
            let Some(mesh) = node.mesh() else { continue };
            let Some(&body) = bodies.get(&path) else {
                continue;
            };
            let label = mesh.name().or(node.name()).unwrap_or_default();
            parts.push(Part {
                path,
                body,
                world,
                mesh,
                label,
            });
        }
        parts
    }
}
mod shielding;
pub mod shafts {
    pub use ozton_robot::shafts::{Member, ShaftGraph, signed_ratio};

    impl crate::SimRobotSpec {
        pub fn transmission(&self) -> ShaftGraph {
            let mut graph = ShaftGraph::new(self.joints.len());
            for coupling in &self.couplings {
                if coupling.half_gap_rad == 0. && coupling.tension_radius_m.is_none() {
                    graph.connect(
                        coupling.joint_a,
                        coupling.joint_b,
                        coupling.ratio,
                        coupling.efficiency,
                    );
                }
            }
            graph
        }
    }
}
mod starting;
mod validation;

use std::collections::BTreeMap;

pub use bundle::{
    Attachment, BUNDLE_SCHEMA_VERSION, BundleManifest, CadBatterySpec, CadBodySpec, CadBrainSpec,
    CadCompiler, CadConstraints, CadGearMeta, CadGearRelation, CadHardware, CadMotorSpec,
    CadRevoluteJoint, CadSensorKind, CadSensorSpec, CadWheelSpec, GearSeries, HardwareComponent,
    OnshapeSource, ROBOT_FILE, RobotCadBundle, RotationalDofChain, RotationalDofMember, SETUP_FILE,
    load_project_description, project_description_path,
};
pub use collider_fit::fit_custom_mesh_colliders;
pub use connector_tags::{AutoConnectReport, OztonConnectorKind, OztonConnectorTag};
pub use fasteners::fastener_profile;
pub use overrides::{
    CadContactOverride, CadOverrides, CadPartAssignment, ChassisMassOverride, GearRelationOverride,
    MotorOverride, SensorOverride, WheelFrictionOverride,
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::{battery::BatteryModelSpec, motor::MotorGearset};

pub const INCH_M: f64 = 0.0254;
pub const LBS_TO_KG: f64 = 0.453_592_37;
pub const SIM_SPEC_SCHEMA_VERSION: u32 = 4;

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

mod physics {
    use super::*;
    use crate::engineering::chassis;

    /// Chassis mass properties and simulation fidelity.
    #[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
    #[serde(default)]
    pub struct PhysicsParams {
        pub mass_kg: f64,
        /// Center of mass offset `[right, forward, up]` in drivetrain origin frame (m).
        pub com_offset_m: [f64; 3],
        /// Principal moments of inertia `[ixx, iyy, izz]` about CoM (kg*m^2).
        pub inertia_diag_kg_m2: [f64; 3],
        /// Toggleable physical limitations (thermal, battery sag, slip, noise, current limits, drag).
        #[serde(default)]
        pub fidelity: SimFidelity,
    }

    impl Default for PhysicsParams {
        fn default() -> Self {
            Self {
                mass_kg: chassis::MASS_KG,
                com_offset_m: chassis::COM_OFFSET_M,
                inertia_diag_kg_m2: chassis::INERTIA_DIAG_KG_M2,
                fidelity: SimFidelity::default(),
            }
        }
    }
}
mod quality;
pub use physics::PhysicsParams;
pub use quality::{PhysicsDetail, PhysicsQuality, PhysicsResolution, SimFidelity};
mod mechanics;
pub use mechanics::{
    BodySpec, ColliderShape, ColliderSpec, ColliderSurface, JointKind, JointSpec, ShaftCoupling,
    WheelSurfaceKind,
};
mod wheel {
    use super::*;
    use crate::engineering::cad;

    /// Construct a wheel rigid body and its revolute joint.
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
        let cyl_quat = quat_from_z_to(ax);
        let i_ax = (0.5 * mass_kg * radius_m * radius_m).max(0.0005);
        let i_tr =
            (0.25 * mass_kg * radius_m * radius_m + mass_kg * width_m * width_m / 12.0).max(0.0004);
        let inertia_diag = [
            i_ax * ax[0].abs() + i_tr * (1.0 - ax[0].abs()),
            i_ax * ax[1].abs() + i_tr * (1.0 - ax[1].abs()),
            i_ax * ax[2].abs() + i_tr * (1.0 - ax[2].abs()),
        ];
        let material = matches!(surface, ColliderSurface::Standard)
            .then_some(crate::engineering::surfaces::TRACTION);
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
                material,
                restitution: cad::WHEEL_RESTITUTION,
                is_sensor: false,
                surface,
                occurrence: Vec::new(),
                optically_clear: false,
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
            damping: cad::DAMPING,
            stiffness: 0.0,
            home_position: 0.0,
        });
        joint_id
    }
}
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
    /// Path relative to project root (canonically `robot.ozton`).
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

/// Complete runnable simulation robot specification compiled from a canonical `robot.ozton` bundle.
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
    pub couplings: Vec<ShaftCoupling>,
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

/// Raw `PTC_onshape_metadata.id` array attached to a glTF node.
pub fn onshape_occurrence(node: &gltf::Node<'_>) -> Option<Vec<String>> {
    let path: Vec<_> = node
        .extension_value("PTC_onshape_metadata")?
        .get("id")?
        .as_array()?
        .iter()
        .map(|id| id.as_str().map(str::to_owned))
        .collect::<Option<_>>()?;
    (!path.is_empty()).then_some(path)
}

/// Canonical Onshape occurrence path update rule shared by `ozton-onshape-import` and `ozton-hub`:
/// returns `Some(path)` only when `node` defines a new assembly occurrence path rather than a
/// Part Studio leaf body ID (`["JFD"]`) beneath an already-resolved occurrence container.
pub fn resolve_node_occurrence(node: &gltf::Node<'_>, has_parent_occ: bool) -> Option<Vec<String>> {
    let ids = onshape_occurrence(node)?;
    if node.mesh().is_some() && has_parent_occ {
        return None;
    }
    Some(ids)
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
        self.frame().point(p_onshape)
    }

    fn frame(self) -> ozton_robot::assembly::Frame {
        ozton_robot::assembly::Frame {
            position_in_onshape_m: self.position_in_onshape_m,
            yaw_in_onshape_rad: self.yaw_in_onshape_rad,
        }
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
    (glam::DQuat::from_array(a) * glam::DQuat::from_array(b))
        .normalize()
        .to_array()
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
            left_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            right_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            rear_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            front_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            height_m: crate::engineering::chassis::FOOTPRINT_HEIGHT_M,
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

/// Quaternion rotating local +Z `[0, 0, 1]` onto unit vector `target`.
pub fn quat_from_z_to(target: [f64; 3]) -> [f64; 4] {
    glam::DQuat::from_rotation_arc(
        glam::DVec3::Z,
        glam::DVec3::from(target).normalize_or(glam::DVec3::Z),
    )
    .to_array()
}

pub(crate) fn identity_quat() -> [f64; 4] {
    [0.0, 0.0, 0.0, 1.0]
}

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
    /// Initial V5 SDK software reverse flag (overridden at runtime by firmware).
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
    /// 1-based V5 Smart Port (`1..=21`), wired in Hub (never CAD wires).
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
