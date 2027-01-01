use std::{
    collections::BTreeMap,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use ozton_robot::{
    Robot,
    calibration::Calibration,
    document::{self, ProjectPaths},
};
use serde::{Deserialize, Serialize};

use super::{
    BundleManifest, CadConstraints, CadGroup, CadHardware, CadOverrides, RobotCadBundle, SpecError,
};
use crate::{SimFidelity, StartPoseSpec};

#[derive(Serialize, Deserialize)]
struct Document {
    #[serde(flatten)]
    manifest: BundleManifest,
    constraints: CadConstraints,
    configuration: CadOverrides,
    hardware: CadHardware,
    #[serde(default)]
    groups: BTreeMap<String, CadGroup>,
    #[serde(default)]
    calibration: Option<Calibration>,
    #[serde(default)]
    robot_tags: Vec<serde_json::Value>,
}

#[derive(Default, Serialize, Deserialize, PartialEq)]
#[serde(default, deny_unknown_fields)]
struct Setup {
    start_poses: BTreeMap<String, StartPoseSpec>,
    fidelity: SimFidelity,
}

pub const SETUP_FILE: &str = "tests/simulation/setup.json";

fn publish(path: &Path, bytes: &[u8]) -> Result<(), SpecError> {
    let io = |source| SpecError::Io {
        path: path.to_owned(),
        source,
    };
    let parent = path.parent().unwrap_or(Path::new("."));
    fs::create_dir_all(parent).map_err(io)?;
    let mut file = tempfile::NamedTempFile::new_in(parent).map_err(io)?;
    file.write_all(bytes).map_err(io)?;
    file.as_file().sync_all().map_err(io)?;
    file.persist(path).map_err(|e| io(e.error))?;
    Ok(())
}

impl RobotCadBundle {
    pub fn path_for_project(root: &Path) -> PathBuf {
        ProjectPaths::read(root)
            .unwrap_or_default()
            .robot_path(root)
    }

    pub fn load_from_project(root: &Path) -> Result<Self, SpecError> {
        let path = ProjectPaths::read(root)?.robot_path(root);
        Self::load_file(&path, Some(root))
    }

    pub fn load_file(path: &Path, root: Option<&Path>) -> Result<Self, SpecError> {
        let doc: Document = serde_json::from_value(document::read(path)?)?;
        let mut bundle = Self {
            manifest: doc.manifest,
            constraints: doc.constraints,
            overrides: doc.configuration,
            hardware: doc.hardware,
            groups: doc.groups,
            calibration: doc.calibration,
            robot_tags: doc.robot_tags,
            document_path: path.into(),
        };
        bundle.validate_hardware()?;
        if let Some(profile) = &bundle.calibration {
            profile.check_hardware(&bundle.description())?;
        }
        if let Some(root) = root {
            let setup = root.join(SETUP_FILE);
            match fs::read(&setup) {
                Ok(bytes) => {
                    let setup: Setup = serde_json::from_slice(&bytes)?;
                    let game = ozton_game::simulation::games::ProjectGame::read(root)?;
                    for (name, pose) in &setup.start_poses {
                        game.resolve(name, None, pose.field_id.as_deref())?;
                    }
                    bundle.overrides.start_poses = setup.start_poses;
                    bundle.overrides.fidelity = setup.fidelity;
                }
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                Err(source) => {
                    return Err(SpecError::Io {
                        path: setup,
                        source,
                    });
                }
            }
        }
        Ok(bundle)
    }

    pub fn save_setup(&self, root: &Path) -> Result<(), SpecError> {
        let setup = Setup {
            start_poses: self.overrides.start_poses.clone(),
            fidelity: self.overrides.fidelity,
        };
        let path = root.join(SETUP_FILE);
        if setup != Setup::default() || path.is_file() {
            publish(&path, &serde_json::to_vec_pretty(&setup)?)?;
        }
        Ok(())
    }

    pub fn save(&self) -> Result<(), SpecError> {
        let path = &self.document_path;
        let source = fs::read(path).map_err(|source| SpecError::Io {
            path: path.clone(),
            source,
        })?;
        self.save_with_geometry(&source)
    }

    pub fn save_with_geometry(&self, source: &[u8]) -> Result<(), SpecError> {
        self.validate_hardware()?;
        self.overrides.battery_model.validate()?;
        let doc = Document {
            manifest: self.manifest.clone(),
            constraints: self.constraints.clone(),
            configuration: self.overrides.clone(),
            hardware: self.hardware.clone(),
            groups: self.groups.clone(),
            calibration: self.calibration.clone(),
            robot_tags: self.robot_tags.clone(),
        };
        let path = &self.document_path;
        let bytes = document::encode(source, serde_json::to_value(doc)?).map_err(|source| {
            SpecError::Io {
                path: path.clone(),
                source,
            }
        })?;
        if bytes != source {
            publish(path, &bytes)?;
        }
        Ok(())
    }
}

pub fn project_description_path(root: &Path) -> PathBuf {
    RobotCadBundle::path_for_project(root)
}

pub fn load_project_description(root: &Path) -> Result<Robot, SpecError> {
    Ok(RobotCadBundle::load_from_project(root)?.description())
}
