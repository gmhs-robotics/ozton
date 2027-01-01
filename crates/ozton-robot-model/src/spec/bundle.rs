//! Canonical Robot CAD bundle (`robot.ozton`) storing both meshes and explicit constraints
//! in Onshape assembly coordinates `(0, 0, 0)`, plus persisted user overrides.

use std::path::PathBuf;

pub use ozton_robot::assembly::{ROBOT_FILE, ROBOT_VERSION as BUNDLE_SCHEMA_VERSION};
use serde::{Deserialize, Serialize};

use super::{
    BrainScreenSpec, CadOverrides, ColliderSpec, DrivetrainOrigin, SpecError, WheelSurfaceKind,
};
use crate::{
    motor::MotorGearset,
    spec::{JointKind, JointSpec},
    vex_specs::MassBreakdown,
};

mod bodies;
mod calibration {
    use std::path::Path;

    use ozton_robot::calibration::Calibration;

    use super::{RobotCadBundle, SpecError};
    use crate::SimRobotSpec;

    impl RobotCadBundle {
        /// Overlay measured values on the compiled spec only. CAD stays editable and
        /// a newly loaded profile cannot accumulate multipliers from earlier runs.
        pub fn compile_for_project(&self, _root: &Path) -> Result<SimRobotSpec, SpecError> {
            let mut spec = self.compile()?;
            if let Some(profile) = &self.calibration {
                profile.check_hardware(&self.description())?;
                spec.apply_calibration(profile)?;
            }
            Ok(spec)
        }
    }

    impl SimRobotSpec {
        pub fn apply_calibration(&mut self, calibration: &Calibration) -> Result<(), SpecError> {
            calibration.validate()?;
            for (id, &damping) in &calibration.joint_damping_nm_s_rad {
                let joint = self.joints.iter_mut().find(|joint| joint.id == *id)
                    .ok_or_else(|| SpecError::Validation(format!("Calibration refers to missing joint {id}. Clear or refit the project calibration.")))?;
                joint.damping = damping;
                self.components
                    .joint_damping_nm_s_rad
                    .insert(id.clone(), damping);
            }
            self.apply_fits(calibration);
            self.validate()
        }
    }
}
mod compile;
pub use compile::CadCompiler;
mod devices;
mod drivetrain {
    use super::RobotCadBundle;

    impl RobotCadBundle {
        /// Preview the exact firmware projection of this revision without saving or
        /// serializing mesh, mass, collider or display data.
        pub fn differential_hardware(
            &self,
            profile: ozton_robot::calibration::Calibration,
        ) -> Result<ozton_robot::assembly::DifferentialHardware, ozton_robot::DescriptionError>
        {
            ozton_robot::assembly::DifferentialHardware::preview(self.firmware_document(), profile)
        }

        pub fn firmware_hardware(
            &self,
            profile: ozton_robot::calibration::Calibration,
        ) -> Result<ozton_robot::assembly::FirmwareHardware, ozton_robot::DescriptionError>
        {
            ozton_robot::assembly::FirmwareHardware::preview(self.firmware_document(), profile)
        }

        fn firmware_document(&self) -> serde_json::Value {
            let cad = &self.constraints;
            let settings = &self.overrides;
            serde_json::json!({
                "schema_version": self.manifest.schema_version,
                "name": self.manifest.name,
                "hardware": self.hardware,
                "constraints": {
                    "default_drivetrain_origin": cad.default_drivetrain_origin,
                    "cad_bounds_min_onshape_m": cad.cad_bounds_min_onshape_m,
                    "cad_bounds_max_onshape_m": cad.cad_bounds_max_onshape_m,
                    "wheel_contact_z_onshape_m": cad.wheel_contact_z_onshape_m,
                    "wheels": cad.wheels,
                    "joints": cad.joints,
                    "motors": cad.motors,
                    "sensors": cad.sensors,
                    "gear_relations": cad.gear_relations,
                },
                "configuration": {
                    "drive_wheels": settings.drive_wheels,
                    "drivetrain_origin": settings.drivetrain_origin,
                    "motor_assignments": settings.motor_assignments,
                    "sensor_overrides": settings.sensor_overrides,
                    "gear_relations": settings.gear_relations,
                    "components": {"chains": settings.components.chains},
                }
            })
        }
    }

    #[cfg(test)]
    mod tests {
        use std::{fs, path::Path};

        use ozton_robot::assembly::{FirmwareHardware, ROBOT_FILE};

        use super::*;

        #[test]
        fn hub_edits_round_trip_to_firmware() {
            let sample = Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/drivetrain-28002a/robot.ozton");
            let mut bundle = RobotCadBundle::load_file(&sample, None).unwrap();

            let default = bundle.differential_hardware(Default::default()).unwrap();
            assert_eq!(default.sensors[0].port(), 10);
            assert!(default.motor_balance);
            let imu = bundle
                .hardware
                .components
                .iter()
                .find(|(_, c)| c.smart_port == Some(10))
                .unwrap()
                .0
                .clone();
            let setup = bundle.hardware.drivetrain.as_mut().unwrap();
            setup.motor_balance = false;
            setup.tracking.clear();
            let preview = bundle.differential_hardware(Default::default()).unwrap();
            assert!(preview.sensors.is_empty());

            let root = tempfile::tempdir().unwrap();
            let mesh = bundle.meshes_path();
            bundle.document_path = root.path().join(ROBOT_FILE);
            fs::copy(mesh, bundle.meshes_path()).unwrap();
            bundle.save().unwrap();
            let loaded = RobotCadBundle::load_file(&bundle.document_path, None).unwrap();
            assert_eq!(loaded.hardware.drivetrain, bundle.hardware.drivetrain);
            let file = bundle.document_path;
            let FirmwareHardware::Differential(actual) =
                FirmwareHardware::read(root.path(), &file).unwrap()
            else {
                panic!("required drive missing")
            };
            assert!(!actual.motor_balance);
            assert_eq!(actual.left, preview.left);
            assert_eq!(actual.right, preview.right);
            assert_eq!(actual.sensors, preview.sensors);
            assert_eq!(actual.track_width_m, preview.track_width_m);
            assert_eq!(actual.wheel_diameter_m, preview.wheel_diameter_m);
            assert!(actual.robot.devices.contains_key(&imu));
        }
    }
}
mod geometry {
    use super::{DrivetrainOrigin, RobotCadBundle};
    use crate::spec::{CadModelSpec, FootprintSpec, OnshapeAssemblyId, quat_mul};

    impl RobotCadBundle {
        pub(super) fn compile_geometry(
            &self,
            origin: DrivetrainOrigin,
            chassis_id: &str,
        ) -> CadModelSpec {
            let (trans_m, rot_xyzw) = origin.onshape_to_drivetrain_transform();
            let total_rot_xyzw = quat_mul(rot_xyzw, self.constraints.cad_to_z_up_quat_xyzw);

            let body_occurrences = self
                .constraints
                .bodies
                .iter()
                .map(|b| (b.id.clone(), b.occurrences.clone()))
                .collect();
            // Keep unassigned devices in the mesh bindings so they remain selectable in the editor.
            let component_occurrences = self
                .constraints
                .motors
                .iter()
                .map(|m| (m.id.clone(), m.occurrence.clone()))
                .chain(
                    self.constraints
                        .sensors
                        .iter()
                        .map(|s| (s.id.clone(), s.occurrence.clone())),
                )
                .collect();
            let glb_path = self.meshes_path();
            let connectors = self
                .constraints
                .connectors
                .iter()
                .cloned()
                .map(|mut connector| {
                    if connector.body_id == chassis_id {
                        connector.position_body_m =
                            origin.point_to_drivetrain(connector.position_body_m);
                    }
                    connector
                })
                .collect();
            CadModelSpec {
                chain_runs: Vec::new(),
                glb_path,
                metres_per_unit: 1.0,
                translation_m: trans_m,
                rotation_xyzw: total_rot_xyzw,
                body_occurrences,
                onshape_assembly: Some(OnshapeAssemblyId {
                    document_id: self.manifest.onshape.document_id.clone(),
                    element_id: self.manifest.onshape.element_id.clone(),
                }),
                component_occurrences,
                connectors,
            }
        }

        /// Bounds follow the active drivetrain frame. Only the surveyed tracking offset is editable.
        pub fn cad_geometry(&self) -> ozton_robot::Geometry {
            self.effective_drivetrain_origin().frame().geometry(
                self.constraints.cad_bounds_min_onshape_m,
                self.constraints.cad_bounds_max_onshape_m,
                self.hardware
                    .geometry
                    .map_or([ozton_robot::Length::ZERO; 3], |g| g.tracking_origin),
            )
        }

        pub(super) fn cad_footprint(&self) -> FootprintSpec {
            let g = self.cad_geometry();
            FootprintSpec {
                left_m: g.left.metres(),
                right_m: g.right.metres(),
                front_m: g.front.metres(),
                rear_m: g.rear.metres(),
                height_m: g.height.expect("CAD bounds include height").metres(),
                tracking_origin_m: [0.; 3],
            }
        }
    }
}
mod hardware;
mod storage;
mod surveyed {
    use ozton_robot::{DeviceKind, Length};

    use super::{
        super::{MotorSpec, SensorKind, SensorSpec},
        Attachment, RobotCadBundle,
    };
    use crate::motor::MotorGearset;

    impl RobotCadBundle {
        pub(super) fn add_surveyed_devices(
            &self,
            tracking_origin: [Length; 3],
            motors: &mut Vec<MotorSpec>,
            sensors: &mut Vec<SensorSpec>,
        ) {
            for (id, part) in &self.hardware.components {
                let Attachment::Surveyed { body, joint } = &part.attachment else {
                    continue;
                };
                let Some(device) = part.device() else {
                    continue;
                };
                let name = device.display_label(id);
                if device.kind == DeviceKind::Motor {
                    motors.push(MotorSpec {
                        id: id.clone(),
                        name,
                        port: device.port,
                        gearset: device
                            .gearset
                            .map(MotorGearset::from_robot_kind)
                            .unwrap_or_default(),
                        reversed: false,
                        firmware_reversed: device.reversed,
                        joint_id: joint.clone(),
                    });
                    continue;
                }
                let kind = match device.kind {
                    DeviceKind::Radio => SensorKind::Radio,
                    DeviceKind::Inertial => SensorKind::Imu,
                    DeviceKind::Distance => SensorKind::Distance,
                    DeviceKind::Rotation => SensorKind::Rotation {
                        joint_id: joint.clone().unwrap_or_default(),
                        revs_per_rad: 1.0 / core::f64::consts::TAU,
                    },
                    DeviceKind::Motor => unreachable!(),
                };
                let origin = if Some(body.as_str()) == self.constraints.chassis_id() {
                    tracking_origin
                } else {
                    [Length::ZERO; 3]
                };
                let (mount_m, mount_rpy_rad) = device.mount.map_or(([0.0; 3], [0.0; 3]), |mount| {
                    (mount.rebased_xyz(origin), [0.0, 0.0, mount.yaw.radians()])
                });
                sensors.push(SensorSpec {
                    id: id.clone(),
                    name,
                    port: device.port,
                    body_id: body.clone(),
                    mount_m,
                    mount_rpy_rad,
                    reversed: device.reversed,
                    kind,
                });
            }
        }
    }
}
mod validation {
    use ozton_robot::DeviceKind;

    use super::{Attachment, RobotCadBundle, SpecError};

    impl RobotCadBundle {
        pub fn validate_hardware(&self) -> Result<(), SpecError> {
            self.firmware_hardware(Default::default())?;
            for (id, part) in &self.hardware.components {
                let error =
                    |message: &str| SpecError::Validation(format!("component '{id}': {message}"));
                let recognized = self.constraints.component_kind(id);
                match &part.attachment {
                    Attachment::Cad if recognized != Some(part.kind) => {
                        return Err(error(
                            "CAD occurrence is missing or has a different device kind",
                        ));
                    }
                    Attachment::Cad => {}
                    _ if recognized.is_some() => {
                        return Err(error(
                            "ID belongs to a CAD occurrence; use a CAD attachment",
                        ));
                    }
                    Attachment::Surveyed { body, joint } => {
                        if !self
                            .constraints
                            .bodies
                            .iter()
                            .any(|candidate| candidate.id == *body)
                        {
                            return Err(error(
                                "surveyed attachment references a missing rigid body",
                            ));
                        }
                        let needs_joint =
                            matches!(part.kind, DeviceKind::Motor | DeviceKind::Rotation);
                        match joint {
                            Some(joint)
                                if needs_joint
                                    && self.constraints.joints.iter().any(|candidate| {
                                        candidate.id == *joint
                                            && (candidate.parent_body == *body
                                                || candidate.child_body == *body)
                                    }) => {}
                            None if !needs_joint => {}
                            _ => {
                                return Err(error(
                                    "surveyed attachment must specify a joint on its body for a motor or rotation sensor only",
                                ));
                            }
                        }
                    }
                    Attachment::Unmodeled => {}
                }
            }
            Ok(())
        }
    }
}

pub use hardware::{Attachment, CadHardware, HardwareComponent};
pub use storage::{SETUP_FILE, load_project_description, project_description_path};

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
    pub rollers: Option<crate::components::wheel::omni::Rollers>,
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
    pub document_path: PathBuf,
    pub calibration: Option<ozton_robot::calibration::Calibration>,
    pub robot_tags: Vec<serde_json::Value>,
}

impl RobotCadBundle {
    pub fn meshes_path(&self) -> PathBuf {
        self.document_path.clone()
    }

    pub fn drive_wheels(&self) -> impl Iterator<Item = &CadWheelSpec> {
        self.constraints.wheels.iter().filter(|w| {
            self.overrides
                .drive_wheels
                .as_ref()
                .is_some_and(|paths| paths.contains(&w.occurrence))
        })
    }

    pub fn wheel_origin(&self) -> DrivetrainOrigin {
        let fallback = self.constraints.default_drivetrain_origin;
        if self.overrides.drive_wheels.is_none() {
            return fallback;
        }
        let center = ozton_robot::assembly::wheel_center(
            self.drive_wheels()
                .map(|w| (w.center_onshape_m, w.radius_m)),
        );
        DrivetrainOrigin {
            position_in_onshape_m: center.unwrap_or(fallback.position_in_onshape_m),
            ..fallback
        }
    }

    pub fn effective_drivetrain_origin(&self) -> DrivetrainOrigin {
        self.overrides
            .drivetrain_origin
            .unwrap_or_else(|| self.wheel_origin())
    }
}

impl RobotCadBundle {
    fn compile_joints(&self, origin: DrivetrainOrigin, chassis_id: &str) -> Vec<JointSpec> {
        self.constraints
            .joints
            .iter()
            .map(|j| {
                let (parent_anchor_m, axis) = if j.parent_body == chassis_id {
                    (
                        origin.point_to_drivetrain(j.parent_anchor_m),
                        origin.vector_to_drivetrain(j.axis_in_parent),
                    )
                } else {
                    (j.parent_anchor_m, j.axis_in_parent)
                };
                JointSpec {
                    id: j.id.clone(),
                    name: j.name.clone(),
                    onshape_feature_id: Some(j.onshape_feature_id.clone()),
                    parent_body: j.parent_body.clone(),
                    child_body: j.child_body.clone(),
                    kind: JointKind::Revolute {
                        axis,
                        limits_rad: j.limits_rad,
                    },
                    parent_anchor_m,
                    child_anchor_m: j.child_anchor_m,
                    damping: self
                        .overrides
                        .components
                        .joint_damping_nm_s_rad
                        .get(&j.id)
                        .copied()
                        .unwrap_or(j.damping),
                    stiffness: 0.0,
                    home_position: 0.0,
                }
            })
            .collect()
    }
}

impl RobotCadBundle {
    /// Keep a device's configuration and field while replacing its CAD occurrence.
    /// The operator must choose the replacement in the port picker after import.
    pub fn detach_for_reimport(&mut self, id: &str) {
        if !self
            .hardware
            .wiring
            .as_ref()
            .is_some_and(|w| w.devices.contains_key(id))
            || !self
                .hardware
                .components
                .get(id)
                .is_some_and(|part| part.attachment == Attachment::Cad)
        {
            return;
        }
        let mut new_id = format!("unbound:{id}");
        while self.hardware.components.contains_key(&new_id) {
            new_id.insert_str(0, "unbound:");
        }
        self.move_component(id, &new_id, Attachment::Unmodeled);
    }

    fn move_component(&mut self, old: &str, new: &str, attachment: Attachment) {
        let Some(mut part) = self.hardware.components.remove(old) else {
            return;
        };
        if let Some(wiring) = &mut self.hardware.wiring {
            wiring.remap(old, new);
        }
        if let Some(drive) = &mut self.hardware.drivetrain {
            drive.remap(old, new);
        }
        part.attachment = attachment;
        self.hardware.components.insert(new.into(), part);
    }

    /// CAD port tags cannot select a replacement for a named device.
    pub fn can_wire_cad_port(&self, id: &str, port: u8) -> bool {
        self.can_assign_cad_port(id, port)
            && !self.hardware.wiring.as_ref().is_some_and(|w| {
                w.devices.keys().any(|key| {
                    key != id
                        && self
                            .hardware
                            .components
                            .get(key)
                            .is_some_and(|p| p.smart_port == Some(port))
                })
            })
    }

    pub fn can_assign_cad_port(&self, id: &str, port: u8) -> bool {
        (1..=21).contains(&port)
            && !self.hardware.wiring.as_ref().is_some_and(|w| {
                w.accessories
                    .values()
                    .any(|d| d.kind.smart_port() == Some(port))
            })
            && self.hardware.components.iter().all(|(other, part)| {
                other == id
                    || part.smart_port != Some(port)
                    || (part.attachment == Attachment::Unmodeled
                        && Some(part.kind) == self.constraints.component_kind(id)
                        && !self
                            .hardware
                            .wiring
                            .as_ref()
                            .is_some_and(|w| w.devices.contains_key(id)))
            })
    }

    /// Wire a recognized component. An existing matching unmodeled port becomes this occurrence.
    pub fn wire_cad_component(&mut self, id: &str, port: Option<u8>) {
        let Some(kind) = self.constraints.component_kind(id) else {
            return;
        };
        if let Some(port) = port {
            if !self.can_assign_cad_port(id, port) {
                return;
            }
            let prior_id = self
                .hardware
                .components
                .iter()
                .find(|(other, part)| other.as_str() != id && part.smart_port == Some(port))
                .map(|(id, _)| id.clone());
            if let Some(prior_id) = prior_id {
                self.move_component(&prior_id, id, Attachment::Cad);
                return;
            }
        }
        if port.is_none() && !self.hardware.components.contains_key(id) {
            return;
        }
        let gearset = self
            .constraints
            .motors
            .iter()
            .find(|motor| motor.id == id)
            .map(|motor| motor.default_gearset.robot_kind());
        let part = self
            .hardware
            .components
            .entry(id.into())
            .or_insert_with(|| HardwareComponent::unwired_cad(kind, gearset));
        if port.is_some() {
            part.gearset = part.gearset.or(gearset);
        }
        part.smart_port = port;
    }
}
