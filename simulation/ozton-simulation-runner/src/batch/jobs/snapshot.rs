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
        let game = ProjectGame::read(root)?;
        let bundle =
            RobotCadBundle::load_from_project(root).map_err(|e| RunError::Sim(e.to_string()))?;
        let mut hashes = BTreeMap::new();
        let robot = PathBuf::from("robot.ozton");
        let manifest = PathBuf::from("Cargo.toml");
        let setup = PathBuf::from(ozton_simulator::spec::SETUP_FILE);
        fs::write(
            dir.path().join(&manifest),
            format!(
                "[package]\nname='snapshot'\n[package.metadata.ozton]\ngame='{}'\n",
                game.id()
            ),
        )?;
        fs::copy(&bundle.document_path, dir.path().join(&robot))?;
        bundle
            .save_setup(dir.path())
            .map_err(|e| RunError::Sim(e.to_string()))?;
        for path in [manifest, robot, setup] {
            let file = dir.path().join(&path);
            if file.try_exists()? {
                hashes.insert(path, binary::digest(&file)?);
            }
        }
        let spec = RobotCadBundle::load_from_project(dir.path())
            .and_then(|bundle| bundle.compile_for_project(dir.path()))
            .map_err(|error| RunError::Sim(error.to_string()))?;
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
