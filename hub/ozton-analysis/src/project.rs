//! Versioned, portable robot project and survey. SI units unless specified.
mod cad_joints;
use std::{
    collections::BTreeMap,
    fs, io,
    path::{Path, PathBuf},
};

pub use cad_joints::{CadJoint, CadJointMotion};
use ozton_robot::DeviceKind;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub width_m: f32,
    pub length_m: f32,
    pub robot_width_m: f32,
    pub robot_length_m: f32,
    pub robot_height_m: f32,
    pub robot_center_right_m: f32,
    pub robot_center_forward_m: f32,
    pub clockwise_heading: bool,
    pub override_goals: bool,
    pub sensors: BTreeMap<String, Mount>,
    pub obstacles: Vec<Obstacle>,
    pub asset_dir: Option<String>,
    pub initial_objects: bool,
    pub range_max_age_s: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Mount {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub port: Option<u8>,
    pub right_m: f32,
    pub forward_m: f32,
    pub bearing_deg: f32,
    pub height_m: f32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Obstacle {
    pub x_m: f32,
    pub y_m: f32,
    pub width_m: f32,
    pub length_m: f32,
    pub height_m: f32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            width_m: 3.5664,
            length_m: 3.5664,
            robot_width_m: 0.38,
            robot_length_m: 0.38,
            robot_height_m: 0.35,
            robot_center_right_m: 0.0,
            robot_center_forward_m: 0.0,
            clockwise_heading: false,
            override_goals: true,
            sensors: BTreeMap::new(),
            obstacles: Vec::new(),
            asset_dir: None,
            initial_objects: true,
            range_max_age_s: 0.5,
        }
    }
}

impl Config {
    pub fn validate(&self) -> Result<(), String> {
        if ![
            self.width_m,
            self.length_m,
            self.robot_width_m,
            self.robot_length_m,
            self.robot_height_m,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err("Scene dimensions must be positive and finite".into());
        }
        if ![self.robot_center_right_m, self.robot_center_forward_m]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err("Non-finite chassis reference offset".into());
        }
        if !self.range_max_age_s.is_finite() || self.range_max_age_s <= 0.0 {
            return Err("Range age must be positive".into());
        }
        for (index, m) in &self.sensors {
            if index.parse::<u32>().is_err()
                || ![m.right_m, m.forward_m, m.bearing_deg, m.height_m]
                    .iter()
                    .all(|v| v.is_finite())
                || m.height_m < 0.0
            {
                return Err(format!("Invalid sensor mount {index}"));
            }
        }
        for o in &self.obstacles {
            if ![o.x_m, o.y_m, o.width_m, o.length_m, o.height_m]
                .iter()
                .all(|v| v.is_finite())
                || [o.width_m, o.length_m, o.height_m]
                    .iter()
                    .any(|v| *v <= 0.0)
            {
                return Err("Invalid obstacle dimensions".into());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Drive {
    pub left_motor_ports: Vec<u8>,
    pub right_motor_ports: Vec<u8>,
    pub wheel_diameter_m: Option<f64>,
    pub track_width_m: Option<f64>,
    pub wheel_per_motor_rev: Option<f64>,
    pub wheel_per_motor_rev_by_port: BTreeMap<u8, f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Cad {
    pub path: PathBuf,
    pub metres_per_unit: f64,
    pub translation_right_forward_up_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
    #[serde(default)]
    pub joints: BTreeMap<String, CadJoint>,
}

impl Cad {
    pub fn validate(&self) -> Result<(), String> {
        let scale = self.metres_per_unit as f32;
        let rotation_norm_squared = self
            .rotation_xyzw
            .iter()
            .map(|v| (*v as f32).powi(2))
            .sum::<f32>();
        if !scale.is_finite()
            || scale <= 0.0
            || !rotation_norm_squared.is_finite()
            || rotation_norm_squared <= 1e-12
            || !self
                .translation_right_forward_up_m
                .iter()
                .all(|v| (*v as f32).is_finite())
        {
            return Err("Invalid CAD transform".into());
        }
        cad_joints::validate(&self.joints)
    }
}

/// Surveyed tag36h11 mounted flat on the robot for external pose observation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotTag {
    pub id: u32,
    /// Side length of the outer black square.
    pub size_m: f64,
    /// Tag plane height above the field floor.
    pub height_m: f64,
    /// Tag center measured from the robot tracking origin.
    pub right_m: f64,
    pub forward_m: f64,
    /// Angle of the tag's canonical top from forward, positive left.
    pub top_yaw_rad: f64,
}

impl RobotTag {
    pub fn validate(&self) -> Result<(), String> {
        if !(200..=255).contains(&self.id) {
            return Err("Robot tag36h11 ID must be between 200 and 255".into());
        }
        if ![
            self.size_m,
            self.height_m,
            self.right_m,
            self.forward_m,
            self.top_yaw_rad,
        ]
        .into_iter()
        .all(|value| (value as f32).is_finite())
            || self.size_m as f32 <= 0.0
            || self.height_m as f32 <= 0.0
        {
            return Err(
                "Robot tag requires finite measurements and positive size and height".into(),
            );
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Project {
    pub schema_version: u32,
    pub name: String,
    pub scene: Config,
    #[serde(default)]
    pub geometry_measured: bool,
    #[serde(default)]
    pub drive: Drive,
    #[serde(default)]
    pub ports: BTreeMap<u8, String>,
    #[serde(default)]
    pub controllers: BTreeMap<String, Value>,
    #[serde(default)]
    pub tracking: BTreeMap<String, Value>,
    #[serde(default)]
    pub mechanisms: BTreeMap<String, Value>,
    #[serde(default)]
    pub cad: Option<Cad>,
    /// Firmware replay bindings for the active simulation assembly.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub simulation_replay_joints: BTreeMap<String, CadJoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot_tag: Option<RobotTag>,
}

impl Project {
    pub fn new(name: String) -> Self {
        let scene = Config {
            ..Config::default()
        };
        Self {
            schema_version: 1,
            name,
            scene,
            geometry_measured: false,
            drive: Drive::default(),
            ports: BTreeMap::new(),
            controllers: BTreeMap::new(),
            tracking: BTreeMap::new(),
            mechanisms: BTreeMap::new(),
            cad: None,
            simulation_replay_joints: BTreeMap::new(),
            robot_tag: None,
        }
    }

    pub fn validate(&self) -> Result<Vec<String>, String> {
        if self.schema_version != 1 || self.name.trim().is_empty() {
            return Err("Expected project schema_version=1 and nonempty name".into());
        }
        self.scene.validate()?;
        if let Some(tag) = self.robot_tag {
            tag.validate()?;
        }
        let mut warnings = Vec::new();
        if !self.geometry_measured {
            warnings.push(
                "Chassis geometry is not marked measured; default dimensions are illustrative."
                    .into(),
            );
        }
        let mut seen = std::collections::BTreeSet::new();
        for &port in self
            .drive
            .left_motor_ports
            .iter()
            .chain(&self.drive.right_motor_ports)
        {
            if !(1..=21).contains(&port) || !seen.insert(port) {
                return Err(format!("Invalid or duplicate drive motor port {port}"));
            }
        }
        for &port in self.ports.keys() {
            if !(1..=21).contains(&port) {
                return Err(format!("Invalid smart port {port}"));
            }
        }
        for (name, value) in [
            ("wheel_diameter_m", self.drive.wheel_diameter_m),
            ("track_width_m", self.drive.track_width_m),
            ("wheel_per_motor_rev", self.drive.wheel_per_motor_rev),
        ] {
            if let Some(v) = value {
                if !v.is_finite() || v <= 0.0 {
                    return Err(format!("Invalid {name}"));
                }
            }
        }
        for (&port, &ratio) in &self.drive.wheel_per_motor_rev_by_port {
            if !seen.contains(&port) || !ratio.is_finite() || ratio <= 0.0 {
                return Err(format!("Invalid per-motor gear ratio at port {port}"));
            }
        }
        if let Some(cad) = &self.cad {
            cad.validate()?;
        }
        cad_joints::validate_simulation(&self.simulation_replay_joints)?;
        Ok(warnings)
    }
}

/// A Rust application directory is the project; metadata is optional.
pub fn manifest_for(path: &Path) -> PathBuf {
    if path.is_dir() || path.file_name().is_some_and(|n| n == "Cargo.toml") {
        let root = if path.is_dir() {
            path
        } else {
            path.parent().unwrap_or(Path::new("."))
        };
        root.join("ozton.json")
    } else {
        path.to_owned()
    }
}

/// Converts the lean `robot.yaml` physical description into viewer geometry and mounts.
pub fn apply_description(p: &mut Project, r: &ozton_robot::Robot) -> Result<(), String> {
    r.validate().map_err(|e| e.to_string())?;
    let [w, l] = r.geometry.size();
    let [x, y] = r.geometry.center();
    p.name.clone_from(&r.name);
    p.scene.robot_width_m = w as f32;
    p.scene.robot_length_m = l as f32;
    p.scene.robot_center_right_m = x as f32;
    p.scene.robot_center_forward_m = y as f32;
    if let Some(height) = r.geometry.height {
        p.scene.robot_height_m = height.metres() as f32;
    }
    p.geometry_measured = r.geometry.height.is_some();
    p.scene.clockwise_heading = false;
    p.scene.sensors.clear();
    p.ports.clear();

    let mut range_idx = 0usize;
    for (name, dev) in &r.devices {
        p.ports.insert(dev.port, dev.display_label(name));
        if dev.kind == DeviceKind::Distance {
            if let Some(mount) = dev.mount {
                let [rx, fy, uz] = mount.rebased_xyz(r.geometry.tracking_origin);
                p.scene.sensors.insert(
                    range_idx.to_string(),
                    Mount {
                        port: Some(dev.port),
                        right_m: rx as f32,
                        forward_m: fy as f32,
                        height_m: uz as f32,
                        bearing_deg: mount.yaw.degrees() as f32,
                    },
                );
                range_idx += 1;
            }
        }
    }
    p.scene.validate()?;
    Ok(())
}

/// Only IDE/display metadata is persisted when `robot.yaml` owns hardware.
pub fn metadata_value(p: &Project, path: &Path) -> Result<Value, String> {
    let mut value = serde_json::to_value(p).map_err(|e| e.to_string())?;
    let root = path.parent().unwrap_or(Path::new("."));
    if ozton_robot::source_path(root).is_file() {
        if let Some(root_obj) = value.as_object_mut() {
            for key in ["drive", "ports", "geometry_measured"] {
                root_obj.remove(key);
            }
            if let Some(scene) = root_obj.get_mut("scene").and_then(Value::as_object_mut) {
                for key in [
                    "robot_width_m",
                    "robot_length_m",
                    "robot_height_m",
                    "robot_center_right_m",
                    "robot_center_forward_m",
                    "sensors",
                    "clockwise_heading",
                ] {
                    scene.remove(key);
                }
            }
        }
    }
    Ok(value)
}

pub fn load(path: &Path) -> Result<Project, String> {
    let path = manifest_for(path);
    let root = path.parent().unwrap_or(Path::new("."));
    let mut p: Project = if !path.exists() && path.file_name().is_some_and(|n| n == "ozton.json") {
        Project::new(crate::deploy::discover(root)?.package)
    } else {
        serde_json::from_reader(fs::File::open(&path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?
    };
    let description = ozton_robot::source_path(root);
    if description.is_file() {
        let robot = ozton_robot::Robot::read(&description).map_err(|e| e.to_string())?;
        apply_description(&mut p, &robot)?;
    }
    p.validate()?;
    Ok(p)
}

pub fn read_scene(path: &Path) -> Result<Config, String> {
    if path.is_dir()
        || path
            .file_name()
            .is_some_and(|v| v == "robot.yaml" || v == "ozton.json")
    {
        let root = if path.is_dir() {
            path
        } else {
            path.parent().unwrap_or(Path::new("."))
        };
        if ozton_robot::source_path(root).is_file() {
            return Ok(load(root)?.scene);
        }
    }
    let data: Value = serde_json::from_reader(fs::File::open(path).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let mut scene = if data.get("schema_version").is_some() {
        let p: Project = serde_json::from_value(data).map_err(|e| e.to_string())?;
        p.validate()?;
        p.scene
    } else {
        serde_json::from_value(data).map_err(|e| e.to_string())?
    };
    scene.validate()?;
    if let Some(dir) = &mut scene.asset_dir {
        let p = Path::new(dir.as_str());
        if p.is_relative() {
            *dir = path
                .parent()
                .unwrap_or(Path::new("."))
                .join(p)
                .to_string_lossy()
                .into_owned();
        }
    }
    Ok(scene)
}

pub fn init(root: &Path, name: String) -> Result<Value, String> {
    crate::deploy::discover(root)?;
    let p = Project::new(name);
    p.validate()?;
    fs::create_dir_all(root.join("runs")).map_err(|e| e.to_string())?;
    fs::create_dir_all(root.join("cad")).map_err(|e| e.to_string())?;
    let path = manifest_for(root);
    if path.exists() {
        return Err("Project metadata already exists".into());
    }
    let file = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&path)
        .map_err(|e| e.to_string())?;
    serde_json::to_writer_pretty(file, &p).map_err(|e| e.to_string())?;
    Ok(json!({"project": path, "warnings": p.validate()?}))
}

pub fn runs(root: &Path) -> Result<Value, String> {
    load(root)?;
    let mut files = Vec::new();
    if !root.join("runs").exists() {
        return Ok(json!({"runs": files}));
    }
    for entry in fs::read_dir(root.join("runs")).map_err(|e| e.to_string())? {
        let e = entry.map_err(|e| e.to_string())?;
        let p = e.path();
        if e.file_type().map_err(|e| e.to_string())?.is_file()
            && p.extension()
                .and_then(|v| v.to_str())
                .is_some_and(|v| v.eq_ignore_ascii_case("log"))
        {
            files.push(json!({"path": p, "bytes": e.metadata().map_err(|e| e.to_string())?.len()}));
        }
    }
    files.sort_by(|a, b| a["path"].as_str().cmp(&b["path"].as_str()));
    Ok(json!({"runs": files}))
}

pub fn import(root: &Path, input: &Path) -> Result<Value, String> {
    load(root)?;
    if !input
        .extension()
        .and_then(|v| v.to_str())
        .is_some_and(|v| v.eq_ignore_ascii_case("log"))
    {
        return Err("Expected a .log file".into());
    }
    let sessions = crate::log::read(input).map_err(|e| e.to_string())?;
    if !sessions.iter().any(|s| {
        s.rows.iter().any(|r| {
            r.kind == "SESSION"
                || r.kind == "BUILD"
                || r.kind == "LOCALIZATION_POSE"
                || r.kind == "MOTOR"
                || r.kind == "EVENT"
        })
    }) {
        return Err("No recognized robot records".into());
    }
    let name = input.file_name().ok_or("Missing filename")?;
    fs::create_dir_all(root.join("runs")).map_err(|e| e.to_string())?;
    let destination = root.join("runs").join(name);
    let mut src = fs::File::open(input).map_err(|e| e.to_string())?;
    let mut dst = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&destination)
        .map_err(|e| e.to_string())?;
    let bytes = match io::copy(&mut src, &mut dst) {
        Ok(n) => n,
        Err(e) => {
            drop(dst);
            let _ = fs::remove_file(&destination);
            return Err(e.to_string());
        }
    };
    Ok(json!({"path": destination, "bytes": bytes, "sessions": sessions.len()}))
}
