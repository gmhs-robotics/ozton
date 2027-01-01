//! Versioned, portable robot project and survey. SI units unless specified.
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

pub use cad_joints::{CadJoint, CadJointMotion};
pub use description::apply_description;
pub use recordings::{
    import, list_runs, project_revision, run_files, run_revision, simulation_directory, RunQuery,
};
pub use scene::{Config, Mount, Obstacle};
pub use sdk::installed_sdk;
use serde::{Deserialize, Serialize};
pub use storage::{init, load, load_cad, manifest_for, read_scene, runs_dir, save_manifest};
pub use tag::RobotTag;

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

#[derive(Clone, Debug, Serialize)]
pub struct Project {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration: Option<ozton_robot::calibration::Calibration>,
    #[serde(default)]
    pub game: ozton_simulator::games::ProjectGame,
    pub schema_version: u32,
    pub name: String,
    #[serde(default, skip_serializing_if = "FirmwareSettings::is_default")]
    pub firmware: FirmwareSettings,
    pub scene: Config,
    #[serde(default)]
    pub geometry_measured: bool,
    /// Firmware replay bindings for the active simulation assembly.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub simulation_replay_joints: BTreeMap<String, CadJoint>,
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
            calibration: None,
            geometry_measured: false,
            simulation_replay_joints: BTreeMap::new(),
            robot_tags: Vec::new(),
        }
    }

    pub fn all_robot_tags(&self) -> Vec<RobotTag> {
        self.robot_tags.clone()
    }

    pub fn set_robot_tags(&mut self, tags: Vec<RobotTag>) {
        self.robot_tags = tags;
    }

    pub fn validate(&self) -> Result<Vec<String>, crate::AnalysisError> {
        if let Some(calibration) = &self.calibration {
            calibration.validate()?;
        }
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
        cad_joints::validate_simulation(&self.simulation_replay_joints)?;
        Ok(warnings)
    }
}
