//! Canonical Robot CAD bundle (`cad/robot.ozcad/`) storing both meshes and explicit constraints
//! in Onshape assembly coordinates `(0, 0, 0)`, plus persisted user overrides.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

use ozton_robot::Robot;
use serde::{Deserialize, Serialize};

use super::{
    BatteryDeviceSpec, BodySpec, BrainDeviceSpec, BrainScreenSpec, CadModelSpec, CadOverrides,
    ColliderSpec, ColliderSurface, ConnectionKind, DrivetrainOrigin, FootprintSpec, JointKind,
    JointSpec, MechanicalConnectionSpec, MotorSpec, OnshapeAssemblyId, PhysicsParams,
    SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorSpec, SimRobotSpec, SpecError, SpecSource,
    WheelSurfaceKind, identity_quat,
};
use crate::{
    motor::MotorGearset,
    vex_specs::{MassBreakdown, MassMode, VEX_BATTERY_MASS_KG, VEX_BRAIN_MASS_KG},
};

pub const BUNDLE_DIR: &str = "cad/robot.ozcad";
pub const BUNDLE_SCHEMA_VERSION: u32 = 1;
pub const BUNDLE_MANIFEST_FILE: &str = "bundle.json";
pub const BUNDLE_MESHES_FILE: &str = "meshes.glb";
pub const BUNDLE_CONSTRAINTS_FILE: &str = "constraints.json";
pub const BUNDLE_OVERRIDES_FILE: &str = "overrides.json";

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

/// Loaded canonical `cad/robot.ozcad/` bundle (manifest + constraints + user overrides + mesh path).
#[derive(Clone, Debug, PartialEq)]
pub struct RobotCadBundle {
    pub manifest: BundleManifest,
    pub constraints: CadConstraints,
    pub overrides: CadOverrides,
    pub bundle_dir: PathBuf,
}

impl RobotCadBundle {
    pub fn bundle_dir_for_project(project_root: &Path) -> PathBuf {
        project_root.join(BUNDLE_DIR)
    }

    pub fn load_from_project(project_root: &Path) -> Result<Self, SpecError> {
        if let Ok(env_path) = std::env::var("OZTON_SIM_ROBOT_BUNDLE") {
            let p = PathBuf::from(env_path);
            if p.is_dir() {
                return Self::load_from_dir(&p);
            }
        }
        Self::load_from_dir(&Self::bundle_dir_for_project(project_root))
    }

    pub fn load_from_dir(bundle_dir: &Path) -> Result<Self, SpecError> {
        let manifest_path = bundle_dir.join(BUNDLE_MANIFEST_FILE);
        if !manifest_path.is_file() {
            return Err(SpecError::Validation(format!(
                "no Robot CAD bundle found at {}; import an Onshape URL first",
                bundle_dir.display()
            )));
        }
        let manifest: BundleManifest = read_json(&manifest_path)?;
        if manifest.schema_version != BUNDLE_SCHEMA_VERSION {
            return Err(SpecError::Validation(format!(
                "unsupported bundle schema_version {} (expected {BUNDLE_SCHEMA_VERSION})",
                manifest.schema_version
            )));
        }
        let meshes_path = bundle_dir.join(&manifest.meshes_file);
        let mesh_meta = fs::metadata(&meshes_path).map_err(|source| SpecError::Io {
            path: meshes_path.clone(),
            source,
        })?;
        if mesh_meta.len() != manifest.meshes_bytes {
            return Err(SpecError::Validation(format!(
                "bundle mesh size mismatch at {} (expected {} bytes, got {})",
                meshes_path.display(),
                manifest.meshes_bytes,
                mesh_meta.len()
            )));
        }
        let mut magic = [0u8; 4];
        {
            use std::io::Read;
            let mut file = fs::File::open(&meshes_path).map_err(|source| SpecError::Io {
                path: meshes_path.clone(),
                source,
            })?;
            file.read_exact(&mut magic)
                .map_err(|source| SpecError::Io {
                    path: meshes_path.clone(),
                    source,
                })?;
        }
        if &magic != b"glTF" {
            return Err(SpecError::Validation(format!(
                "bundle mesh at {} is not a valid binary glTF (.glb)",
                meshes_path.display()
            )));
        }
        if manifest.meshes_sha256.len() != 64
            || !manifest
                .meshes_sha256
                .bytes()
                .all(|b| b.is_ascii_hexdigit())
        {
            return Err(SpecError::Validation(
                "bundle manifest has an invalid meshes_sha256 digest".into(),
            ));
        }

        let constraints: CadConstraints = read_json(&bundle_dir.join(BUNDLE_CONSTRAINTS_FILE))?;
        let overrides_path = bundle_dir.join(BUNDLE_OVERRIDES_FILE);
        let overrides = match fs::read_to_string(&overrides_path) {
            Ok(text) => serde_json::from_str(&text)?,
            Err(error) if error.kind() == ErrorKind::NotFound => CadOverrides::default(),
            Err(source) => {
                return Err(SpecError::Io {
                    path: overrides_path,
                    source,
                });
            }
        };

        Ok(Self {
            manifest,
            constraints,
            overrides,
            bundle_dir: bundle_dir.to_path_buf(),
        })
    }

    pub fn meshes_path(&self) -> PathBuf {
        self.bundle_dir.join(&self.manifest.meshes_file)
    }

    pub fn effective_drivetrain_origin(&self) -> DrivetrainOrigin {
        self.overrides
            .drivetrain_origin
            .unwrap_or(self.constraints.default_drivetrain_origin)
    }

    /// Persist only `overrides.json` atomically without touching immutable meshes or constraints.
    pub fn save_overrides(&self) -> Result<(), SpecError> {
        self.overrides
            .battery_model
            .validate()
            .map_err(SpecError::Validation)?;
        write_json_atomic(
            &self.bundle_dir.join(BUNDLE_OVERRIDES_FILE),
            &self.overrides,
        )
    }

    /// Compile immutable CAD constraints + manual overrides + optional `robot.yaml` into a
    /// validated, drivetrain-origin-framed [`SimRobotSpec`] ready for Rapier simulation and Hub.
    pub fn compile(&self, robot: Option<&Robot>) -> Result<SimRobotSpec, SpecError> {
        let origin = self.effective_drivetrain_origin();
        let (trans_m, rot_xyzw) = origin.onshape_to_drivetrain_transform();
        let total_rot_xyzw = super::quat_mul(rot_xyzw, self.constraints.cad_to_z_up_quat_xyzw);

        let mass_scale = match self.overrides.mass_mode {
            MassMode::VexAndOnshapeHybrid => 1.0,
            MassMode::OnshapeReported => self
                .constraints
                .mass_breakdown
                .onshape_reported_kg
                .filter(|&m| m > 0.05 && self.constraints.total_mass_kg > 0.05)
                .map_or(1.0, |reported| reported / self.constraints.total_mass_kg),
        };
        let additional_mass_kg = if self.overrides.include_device_mass {
            let brain_m =
                if self.constraints.detected_brain.is_none() && self.overrides.include_brain {
                    VEX_BRAIN_MASS_KG
                } else {
                    0.0
                };
            let bat_m =
                if self.constraints.detected_battery.is_none() && self.overrides.include_battery {
                    VEX_BATTERY_MASS_KG
                } else {
                    0.0
                };
            brain_m + bat_m
        } else {
            0.0
        };

        let mut bodies = Vec::with_capacity(self.constraints.bodies.len());
        let mut body_occurrences = BTreeMap::new();
        for cb in &self.constraints.bodies {
            let mut colliders = cb.colliders.clone();
            if let Some(wf) = self.overrides.wheel_friction.get(&cb.id) {
                for col in &mut colliders {
                    if let ColliderSurface::AnisotropicWheel {
                        kind,
                        mu_long,
                        mu_lat,
                        ..
                    } = &mut col.surface
                    {
                        if let Some(k) = wf.kind {
                            *kind = k;
                        }
                        if let Some(ml) = wf.mu_long {
                            *mu_long = Some(ml);
                        }
                        if let Some(mlat) = wf.mu_lat {
                            *mu_lat = Some(mlat);
                        }
                    }
                }
            }
            let (init_pos, init_quat) = if cb.is_chassis {
                // Chassis rigid body frame IS the drivetrain origin; shift chassis colliders & CoM
                // from Onshape origin `(0, 0, 0)` into drivetrain origin coordinates.
                for col in &mut colliders {
                    col.local_pos_m = origin.point_to_drivetrain(col.local_pos_m);
                    col.local_quat_xyzw = origin.quat_to_drivetrain(col.local_quat_xyzw);
                    if let ColliderSurface::AnisotropicWheel {
                        spin_axis_local, ..
                    } = &mut col.surface
                    {
                        *spin_axis_local = origin.vector_to_drivetrain(*spin_axis_local);
                    }
                }
                ([0.0; 3], identity_quat())
            } else {
                (
                    origin.point_to_drivetrain(cb.initial_pos_onshape_m),
                    origin.quat_to_drivetrain(cb.initial_quat_onshape_xyzw),
                )
            };
            let com_local_m = if cb.is_chassis {
                origin.point_to_drivetrain(cb.com_local_m)
            } else {
                cb.com_local_m
            };
            let base_mass = (cb.mass_kg * mass_scale).max(0.01);
            let final_mass = if cb.is_chassis {
                base_mass + additional_mass_kg
            } else {
                base_mass
            };
            let inertia_factor = final_mass / cb.mass_kg.max(1e-6);
            let inertia_diag_kg_m2 = cb
                .inertia_diag_kg_m2
                .map(|i| (i * inertia_factor).max(1e-5));
            body_occurrences.insert(cb.id.clone(), cb.occurrences.clone());
            bodies.push(BodySpec {
                id: cb.id.clone(),
                name: cb.name.clone(),
                is_chassis: cb.is_chassis,
                mass_kg: final_mass,
                com_local_m,
                inertia_diag_kg_m2,
                initial_pos_local_m: init_pos,
                initial_quat_xyzw: init_quat,
                colliders,
                mesh_node: None,
            });
        }

        let chassis_id = bodies
            .iter()
            .find(|b| b.is_chassis)
            .map(|b| b.id.as_str())
            .unwrap_or("chassis");

        let joints: Vec<JointSpec> = self
            .constraints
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
                    damping: j.damping,
                    stiffness: 0.0,
                    home_position: 0.0,
                }
            })
            .collect();

        let mut connections = Vec::new();
        for rel in &self.constraints.gear_relations {
            let ov = self.overrides.gear_relations.get(&rel.id);
            if ov.is_some_and(|o| o.disabled) {
                continue;
            }
            let ratio_b_per_a = ov
                .and_then(|o| o.ratio_b_per_a)
                .unwrap_or(rel.ratio_b_per_a);
            let reverse_direction = ov
                .and_then(|o| o.reverse_direction)
                .unwrap_or(rel.reverse_direction);
            connections.push(MechanicalConnectionSpec {
                id: rel.id.clone(),
                name: rel.name.clone(),
                onshape_feature_id: Some(rel.onshape_feature_id.clone()),
                joint_a: rel.joint_a.clone(),
                joint_b: rel.joint_b.clone(),
                kind: self.overrides.components.chains.get(&rel.id).map_or(
                    ConnectionKind::GearRelation {
                        ratio_b_per_a,
                        reverse_direction,
                    },
                    |chain| chain.connect(ratio_b_per_a),
                ),
                efficiency: rel.efficiency,
            });
        }

        let mut free_ports: BTreeSet<u8> = (1..=21).collect();
        if let Some(robot) = robot {
            for dev in robot.devices.values() {
                free_ports.remove(&dev.port);
            }
        }
        let mut component_occurrences = BTreeMap::new();
        let mut motors = Vec::with_capacity(self.constraints.motors.len());
        for m in &self.constraints.motors {
            component_occurrences.insert(m.id.clone(), m.occurrence.clone());
            let ov = self.overrides.motor_assignments.get(&m.id);
            let joint_id = match ov.and_then(|o| o.joint_id.as_ref()) {
                Some(explicit) => explicit.clone(),
                None => m.auto_revolute_joint_id.clone(),
            };
            let gearset = ov.and_then(|o| o.gearset).unwrap_or(m.default_gearset);
            let reversed = ov.and_then(|o| o.reversed).unwrap_or(false);
            let port = free_ports.pop_first().ok_or_else(|| {
                SpecError::Validation(format!(
                    "no free V5 Smart Port available for motor '{}'",
                    m.name
                ))
            })?;
            motors.push(MotorSpec {
                id: m.id.clone(),
                name: m.name.clone(),
                port,
                gearset,
                reversed,
                firmware_reversed: false,
                joint_id,
            });
        }

        let mut sensors = Vec::with_capacity(self.constraints.sensors.len());
        for s in &self.constraints.sensors {
            component_occurrences.insert(s.id.clone(), s.occurrence.clone());
            let ov = self.overrides.sensor_overrides.get(&s.id);
            let pos_onshape = ov
                .and_then(|o| o.position_onshape_m)
                .unwrap_or(s.position_onshape_m);
            let mut rpy = ov
                .and_then(|o| o.rpy_onshape_rad)
                .unwrap_or(s.rpy_onshape_rad);
            let mount_m = if s.body_id == chassis_id {
                rpy[2] -= origin.yaw_in_onshape_rad;
                origin.point_to_drivetrain(pos_onshape)
            } else {
                pos_onshape
            };
            let port = free_ports.pop_first().ok_or_else(|| {
                SpecError::Validation(format!(
                    "no free V5 Smart Port available for sensor '{}'",
                    s.name
                ))
            })?;
            let kind = match s.kind {
                CadSensorKind::Radio => SensorKind::Radio,
                CadSensorKind::Imu => SensorKind::Imu,
                CadSensorKind::Distance => SensorKind::Distance,
                CadSensorKind::Rotation => {
                    let jid = match ov.and_then(|o| o.joint_id.as_ref()) {
                        Some(Some(id)) => id.clone(),
                        Some(None) => String::new(),
                        None => s.auto_revolute_joint_id.clone().unwrap_or_default(),
                    };
                    SensorKind::Rotation {
                        joint_id: jid,
                        revs_per_rad: 1.0 / core::f64::consts::TAU,
                    }
                }
            };
            sensors.push(SensorSpec {
                id: s.id.clone(),
                name: s.name.clone(),
                port,
                body_id: s.body_id.clone(),
                mount_m,
                mount_rpy_rad: rpy,
                reversed: ov.and_then(|o| o.reversed).unwrap_or(false),
                kind,
            });
        }

        // Compute robot footprint relative to drivetrain origin from CAD bounds.
        let bmin = self.constraints.cad_bounds_min_onshape_m;
        let bmax = self.constraints.cad_bounds_max_onshape_m;
        let mut fmin = [f64::INFINITY; 3];
        let mut fmax = [f64::NEG_INFINITY; 3];
        for sx in [bmin[0], bmax[0]] {
            for sy in [bmin[1], bmax[1]] {
                for sz in [bmin[2], bmax[2]] {
                    let p = origin.point_to_drivetrain([sx, sy, sz]);
                    for k in 0..3 {
                        fmin[k] = fmin[k].min(p[k]);
                        fmax[k] = fmax[k].max(p[k]);
                    }
                }
            }
        }
        let footprint = FootprintSpec {
            left_m: (-fmin[0]).max(0.05),
            right_m: fmax[0].max(0.05),
            rear_m: (-fmin[1]).max(0.05),
            front_m: fmax[1].max(0.05),
            height_m: fmax[2].max(0.08),
            tracking_origin_m: [0.0; 3],
        };

        let compiled_total_mass_kg: f64 = bodies.iter().map(|b| b.mass_kg).sum();
        let inertia_scale = compiled_total_mass_kg / self.constraints.total_mass_kg.max(1e-6);
        let mut physics = self.overrides.physics.unwrap_or_else(|| PhysicsParams {
            mass_kg: compiled_total_mass_kg,
            com_offset_m: origin.point_to_drivetrain(self.constraints.com_onshape_m),
            inertia_diag_kg_m2: self
                .constraints
                .inertia_diag_kg_m2
                .map(|i| (i * inertia_scale).max(1e-4)),
            ..PhysicsParams::default()
        });
        if self.overrides.physics.is_none() {
            physics.com_offset_m = origin.point_to_drivetrain(self.constraints.com_onshape_m);
        }

        let brain = if let Some(cad_brain) = &self.constraints.detected_brain {
            let screen = cad_brain.screen.clone().map(|mut s| {
                if s.body_id == chassis_id {
                    s.center_m = origin.point_to_drivetrain(s.center_m);
                    s.right_axis = origin.vector_to_drivetrain(s.right_axis);
                    s.down_axis = origin.vector_to_drivetrain(s.down_axis);
                    s.normal_axis = origin.vector_to_drivetrain(s.normal_axis);
                }
                s
            });
            Some(BrainDeviceSpec {
                body_id: Some(cad_brain.body_id.clone()),
                occurrence: cad_brain.occurrence.clone(),
                screen,
            })
        } else if self.overrides.include_brain {
            Some(BrainDeviceSpec {
                screen: self.overrides.brain_screen.clone(),
                ..Default::default()
            })
        } else {
            None
        };

        let battery = if let Some(cad_bat) = &self.constraints.detected_battery {
            Some(BatteryDeviceSpec {
                body_id: Some(cad_bat.body_id.clone()),
                occurrence: cad_bat.occurrence.clone(),
                model: self.overrides.battery_model,
            })
        } else if self.overrides.include_battery {
            Some(BatteryDeviceSpec {
                model: self.overrides.battery_model,
                ..Default::default()
            })
        } else {
            None
        };

        let glb_path = Path::new(BUNDLE_DIR).join(&self.manifest.meshes_file);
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
        let mut spec = SimRobotSpec {
            components: self.overrides.components.clone(),
            schema_version: SIM_SPEC_SCHEMA_VERSION,
            name: self.manifest.name.clone(),
            source: SpecSource::Onshape {
                url: self.manifest.onshape.url.clone(),
                document_id: self.manifest.onshape.document_id.clone(),
                wvm_type: self.manifest.onshape.wvm_type.clone(),
                wvm_id: self.manifest.onshape.wvm_id.clone(),
                microversion: self.manifest.onshape.microversion.clone(),
                element_id: self.manifest.onshape.element_id.clone(),
            },
            drivetrain_origin: origin,
            footprint,
            physics,
            brain,
            battery,
            bodies,
            joints,
            motors,
            connections,
            sensors,
            device_bindings: self.overrides.device_bindings.clone(),
            cad: Some(CadModelSpec {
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
            }),
            start_poses: self.overrides.start_poses.clone(),
        };

        crate::components::gear::Gear::install(&mut spec, &self.constraints.gears)
            .map_err(SpecError::Validation)?;
        let resolved = match robot {
            Some(robot) => spec.with_project_devices(robot)?,
            None => spec,
        };
        resolved.validate()?;
        Ok(resolved)
    }
}

pub fn read_json<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T, SpecError> {
    let text = fs::read_to_string(path).map_err(|source| SpecError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    Ok(serde_json::from_str(&text)?)
}

pub fn write_json_atomic<T: Serialize>(path: &Path, value: &T) -> Result<(), SpecError> {
    let data = serde_json::to_vec_pretty(value)?;
    let dir = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(dir).map_err(|source| SpecError::Io {
        path: dir.to_path_buf(),
        source,
    })?;
    let io = |source| SpecError::Io {
        path: path.to_path_buf(),
        source,
    };
    let mut tmp = tempfile::NamedTempFile::new_in(dir).map_err(io)?;
    tmp.write_all(&data).map_err(io)?;
    tmp.as_file().sync_all().map_err(io)?;
    tmp.persist(path).map_err(|err| io(err.error))?;
    Ok(())
}
