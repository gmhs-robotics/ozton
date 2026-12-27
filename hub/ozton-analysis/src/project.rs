//! Versioned, portable robot project and survey. SI units unless specified.
mod cad;
mod cad_joints;
mod description;
pub mod github;
mod recordings;
mod scene;
pub mod sdk;
mod starter;
mod storage;
mod tag;

use std::collections::BTreeMap;

pub use cad::Cad;
pub use cad_joints::{CadJoint, CadJointMotion};
pub use description::apply_description;
pub use recordings::{import, runs};
pub use scene::{Config, Mount, Obstacle};
pub use sdk::installed_sdk;
use serde::{Deserialize, Serialize};
use serde_json::Value;
pub use starter::EMPTY_CAD_PATH;
pub use storage::{init, init_drivetrain, load, manifest_for, metadata_value, read_scene};
pub use tag::RobotTag;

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

/// Deployment choices saved with the robot project by the desktop Hub.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct FirmwareSettings {
    pub slot: Option<u8>,
    pub logging: Option<bool>,
    pub cold_upload: Option<bool>,
    pub features: Vec<String>,
}

impl FirmwareSettings {
    fn is_default(&self) -> bool {
        self == &Self::default()
    }
}

// Resolve the field after both the game and older display settings have been read.
impl<'de> Deserialize<'de> for Project {
    fn deserialize<D: serde::Deserializer<'de>>(data: D) -> Result<Self, D::Error> {
        let mut p = Self::deserialize(data)?;
        p.scene.set_game(p.game);
        Ok(p)
    }
}
impl Serialize for Project {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        Self::serialize(self, serializer)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(remote = "Self")]
pub struct Project {
    #[serde(default)]
    pub game: ozton_sim_core::games::ProjectGame,
    pub schema_version: u32,
    pub name: String,
    #[serde(default, skip_serializing_if = "FirmwareSettings::is_default")]
    pub firmware: FirmwareSettings,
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
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub robot_tags: Vec<RobotTag>,
}

impl Project {
    pub fn new(name: String) -> Self {
        let scene = Config {
            ..Config::default()
        };
        Self {
            game: Default::default(),
            schema_version: 1,
            name,
            firmware: FirmwareSettings::default(),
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
            robot_tags: Vec::new(),
        }
    }

    /// Returns all configured robot-mounted AprilTags, preferring `robot_tags`
    /// while remaining backwards-compatible with single-tag `robot_tag`.
    pub fn all_robot_tags(&self) -> Vec<RobotTag> {
        if !self.robot_tags.is_empty() {
            self.robot_tags.clone()
        } else if let Some(tag) = self.robot_tag {
            vec![tag]
        } else {
            Vec::new()
        }
    }

    /// Replaces the project's robot-mounted AprilTags, keeping `robot_tag` synced to the first tag.
    pub fn set_robot_tags(&mut self, tags: Vec<RobotTag>) {
        self.robot_tag = tags.first().copied();
        if tags.len() > 1 {
            self.robot_tags = tags;
        } else {
            self.robot_tags.clear();
        }
    }

    pub fn validate(&self) -> Result<Vec<String>, crate::AnalysisError> {
        if self.schema_version != 1 || self.name.trim().is_empty() {
            return Err("Expected project schema_version=1 and nonempty name".into());
        }
        if self
            .firmware
            .slot
            .is_some_and(|slot| !(1..=8).contains(&slot))
        {
            return Err("Project firmware slot must be 1–8".into());
        }
        self.scene.validate()?;
        let mut seen_tags = std::collections::BTreeSet::new();
        for tag in self.all_robot_tags() {
            tag.validate()?;
            if !seen_tags.insert(tag.id) {
                return Err(format!("Duplicate robot AprilTag ID {}", tag.id).into());
            }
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
                return Err(format!("Invalid or duplicate drive motor port {port}").into());
            }
        }
        for &port in self.ports.keys() {
            if !(1..=21).contains(&port) {
                return Err(format!("Invalid smart port {port}").into());
            }
        }
        for (name, value) in [
            ("wheel_diameter_m", self.drive.wheel_diameter_m),
            ("track_width_m", self.drive.track_width_m),
            ("wheel_per_motor_rev", self.drive.wheel_per_motor_rev),
        ] {
            if let Some(v) = value {
                if !v.is_finite() || v <= 0.0 {
                    return Err(format!("Invalid {name}").into());
                }
            }
        }
        for (&port, &ratio) in &self.drive.wheel_per_motor_rev_by_port {
            if !seen.contains(&port) || !ratio.is_finite() || ratio <= 0.0 {
                return Err(format!("Invalid per-motor gear ratio at port {port}").into());
            }
        }
        if let Some(cad) = &self.cad {
            cad.validate()?;
        }
        cad_joints::validate_simulation(&self.simulation_replay_joints)?;
        Ok(warnings)
    }
}

#[test]
fn project_game_owns_the_field_even_for_older_projects() {
    let project = Project::new("Test".into());
    let mut data = serde_json::to_value(&project).unwrap();
    assert_eq!(data["game"], project.game.id());
    data.as_object_mut().unwrap().remove("game");
    data["scene"]["width_m"] = 9.0.into();
    data["scene"]["initial_objects"] = false.into();
    let loaded: Project = serde_json::from_value(data.clone()).unwrap();
    assert_eq!(loaded.scene.width_m, project.scene.width_m);
    assert!(loaded.scene.initial_objects);
    data["game"] = "other".into();
    assert!(serde_json::from_value::<Project>(data).is_err());
}
