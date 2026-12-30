//! Freeze only the project inputs used by the SDK. Never copy project code,
//! live recordings, credentials or the SD directory into a worker.
use std::fs;

use ozton_simulator::{RobotCadBundle, games::ProjectGame};

use super::*;

pub(super) struct Snapshot {
    dir: tempfile::TempDir,
    pub hashes: BTreeMap<PathBuf, String>,
    pub game: ProjectGame,
    pub spec: SimRobotSpec,
}

impl Snapshot {
    pub fn capture(root: &Path) -> Result<Self, RunError> {
        let dir = tempfile::tempdir()?;
        let metadata = root.join("ozton.json");
        let mut config = json!({});
        if metadata.try_exists()? {
            let doc: Value = serde_json::from_slice(&fs::read(metadata)?)?;
            for key in ["game", "calibration"] {
                if let Some(v) = doc.get(key) {
                    config[key] = v.clone();
                }
            }
        }
        fs::write(dir.path().join("ozton.json"), serde_json::to_vec(&config)?)?;
        let game = ProjectGame::read(dir.path())?;
        let mut bundle =
            RobotCadBundle::load_from_project(root).map_err(|e| RunError::Sim(e.to_string()))?;
        let original_mesh = bundle.meshes_path();
        bundle.bundle_dir = RobotCadBundle::bundle_dir_for_project(dir.path());
        fs::create_dir_all(&bundle.bundle_dir)?;
        fs::copy(original_mesh, bundle.meshes_path())?;
        let mesh_hash = binary::digest(&bundle.meshes_path())?;
        if !mesh_hash.eq_ignore_ascii_case(&bundle.manifest.meshes_sha256) {
            return Err(RunError::Sim(
                "CAD mesh changed or does not match its bundle".into(),
            ));
        }
        // Serialize migrated legacy hardware as a current bundle, so workers
        // never need the project's original YAML or sidecar files.
        bundle.save().map_err(|e| RunError::Sim(e.to_string()))?;
        let spec = RobotCadBundle::load_from_dir(&bundle.bundle_dir, Some(dir.path()))
            .and_then(|b| b.compile_for_project(dir.path()))
            .map_err(|e| RunError::Sim(e.to_string()))?;
        let mut hashes = BTreeMap::new();
        for path in [
            dir.path().join("ozton.json"),
            bundle
                .bundle_dir
                .join(ozton_simulator::spec::BUNDLE_MANIFEST_FILE),
            bundle.meshes_path(),
        ] {
            let key = path
                .strip_prefix(dir.path())
                .map_err(|e| RunError::Sim(e.to_string()))?
                .to_owned();
            hashes.insert(key, binary::digest(&path)?);
        }
        Ok(Self {
            dir,
            hashes,
            game,
            spec,
        })
    }

    pub fn freeze_script(&mut self, source: &Path) -> Result<String, RunError> {
        let target = self.root().join("controller.json");
        fs::copy(source, &target)?;
        self.hashes
            .insert("controller.json".into(), binary::digest(&target)?);
        Ok(target.to_string_lossy().into_owned())
    }

    pub fn root(&self) -> &Path {
        self.dir.path()
    }

    pub fn verify(&self, binary: &Binary) -> Result<(), RunError> {
        binary.verify()?;
        for (path, expected) in &self.hashes {
            if binary::digest(&self.root().join(path))? != *expected {
                return Err(RunError::Sim(format!(
                    "Simulation input changed: {}",
                    path.display()
                )));
            }
        }
        Ok(())
    }
}
