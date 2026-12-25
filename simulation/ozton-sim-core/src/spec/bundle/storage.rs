use std::{
    collections::BTreeMap,
    fs,
    io::{Read, Write},
    path::{Component, Path, PathBuf},
};

use ozton_robot::Robot;
use serde::{Deserialize, Serialize};

use super::{
    BUNDLE_DIR, BUNDLE_MANIFEST_FILE, BUNDLE_SCHEMA_VERSION, BundleManifest, CadConstraints,
    CadGroup, CadHardware, CadOverrides, RobotCadBundle, SpecError,
};

#[derive(Serialize, Deserialize)]
struct Document {
    #[serde(flatten)]
    manifest: BundleManifest,
    constraints: CadConstraints,
    configuration: CadOverrides,
    hardware: CadHardware,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    groups: BTreeMap<String, CadGroup>,
}

impl RobotCadBundle {
    pub fn bundle_dir_for_project(project_root: &Path) -> PathBuf {
        project_root.join(BUNDLE_DIR)
    }

    pub fn load_from_project(project_root: &Path) -> Result<Self, SpecError> {
        let directory = std::env::var_os("OZTON_SIM_ROBOT_BUNDLE")
            .map(PathBuf::from)
            .filter(|path| path.is_dir())
            .unwrap_or_else(|| Self::bundle_dir_for_project(project_root));
        Self::load_from_dir(&directory, Some(project_root))
    }

    pub fn load_from_dir(
        bundle_dir: &Path,
        project_root: Option<&Path>,
    ) -> Result<Self, SpecError> {
        let manifest_path = bundle_dir.join(BUNDLE_MANIFEST_FILE);
        let io = |source| SpecError::Io {
            path: manifest_path.clone(),
            source,
        };
        let bytes = fs::read(&manifest_path).map_err(io)?;
        #[derive(Deserialize)]
        struct Version {
            schema_version: u32,
        }
        let bundle = match serde_json::from_slice::<Version>(&bytes)?.schema_version {
            version if version == BUNDLE_SCHEMA_VERSION => {
                let doc: Document = serde_json::from_slice(&bytes)?;
                Self {
                    manifest: doc.manifest,
                    constraints: doc.constraints,
                    overrides: doc.configuration,
                    hardware: doc.hardware,
                    groups: doc.groups,
                    bundle_dir: bundle_dir.to_owned(),
                }
            }
            1 => Self::migrate_v1(bundle_dir, project_root, serde_json::from_slice(&bytes)?)?,
            version => {
                return Err(SpecError::Validation(format!(
                    "unsupported bundle schema_version {version}; expected {BUNDLE_SCHEMA_VERSION}"
                )));
            }
        };
        bundle.validate_mesh()?;
        bundle.validate_hardware()?;
        if let Some(root) = project_root {
            let game = crate::games::ProjectGame::read(root).map_err(SpecError::Validation)?;
            for (route, pose) in &bundle.overrides.start_poses {
                game.resolve(route, None, pose.field_id.as_deref())
                    .map_err(|e| SpecError::Validation(format!("Start pose {route:?}: {e}")))?;
            }
        }
        Ok(bundle)
    }

    fn validate_mesh(&self) -> Result<(), SpecError> {
        let manifest = &self.manifest;
        let mut filename = Path::new(&manifest.meshes_file).components();
        if !matches!(filename.next(), Some(Component::Normal(name)) if name == manifest.meshes_file.as_str())
            || filename.next().is_some()
            || !manifest.meshes_file.ends_with(".glb")
        {
            return Err(SpecError::Validation(
                "bundle mesh must be a .glb filename within the bundle".into(),
            ));
        }
        if manifest.meshes_sha256.len() != 64
            || !manifest
                .meshes_sha256
                .bytes()
                .all(|b| b.is_ascii_hexdigit())
        {
            return Err(SpecError::Validation(
                "bundle has an invalid meshes_sha256 digest".into(),
            ));
        }
        let path = self.meshes_path();
        let io = |source| SpecError::Io {
            path: path.clone(),
            source,
        };
        let mut file = fs::File::open(&path).map_err(io)?;
        let size = file.metadata().map_err(io)?.len();
        let mut magic = [0; 4];
        file.read_exact(&mut magic).map_err(io)?;
        if size != manifest.meshes_bytes || &magic != b"glTF" {
            return Err(SpecError::Validation(format!(
                "invalid GLB header or size at {}",
                path.display()
            )));
        }
        Ok(())
    }

    /// Publish the model atomically. Both geometry and hardware refer to this same revision.
    pub fn save(&self) -> Result<(), SpecError> {
        self.validate_hardware()?;
        self.validate_mesh()?;
        self.overrides
            .battery_model
            .validate()
            .map_err(SpecError::Validation)?;
        let mut manifest = self.manifest.clone();
        manifest.schema_version = BUNDLE_SCHEMA_VERSION;
        let document = Document {
            manifest,
            constraints: self.constraints.clone(),
            configuration: self.overrides.clone(),
            hardware: self.hardware.clone(),
            groups: self.groups.clone(),
        };
        let path = self.bundle_dir.join(BUNDLE_MANIFEST_FILE);
        let io = |source| SpecError::Io {
            path: path.clone(),
            source,
        };
        let mut tmp = tempfile::NamedTempFile::new_in(&self.bundle_dir).map_err(io)?;
        serde_json::to_writer_pretty(&mut tmp, &document)?;
        tmp.write_all(b"\n").map_err(io)?;
        tmp.as_file().sync_all().map_err(io)?;
        tmp.persist(&path).map_err(|err| io(err.error))?;
        Ok(())
    }
}

/// Canonical on-disk description path. YAML remains available for projects without CAD.
pub fn project_description_path(root: &Path) -> PathBuf {
    let model = RobotCadBundle::bundle_dir_for_project(root).join(BUNDLE_MANIFEST_FILE);
    if model.exists() {
        model
    } else {
        ozton_robot::source_path(root)
    }
}

pub fn load_project_description(root: &Path) -> Result<Robot, SpecError> {
    let path = project_description_path(root);
    if path
        .file_name()
        .is_some_and(|name| name == BUNDLE_MANIFEST_FILE)
    {
        let directory = RobotCadBundle::bundle_dir_for_project(root);
        Ok(RobotCadBundle::load_from_dir(&directory, Some(root))?.description())
    } else {
        Ok(Robot::read(&path)?)
    }
}
