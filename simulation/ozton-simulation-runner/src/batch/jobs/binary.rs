use super::*;

// Avoid concurrent Cargo invocations building and replacing the same executable
// between artifact discovery and pinning. Cargo still owns its target lock.
static BUILD: Mutex<()> = Mutex::new(());

pub struct Binary {
    _dir: tempfile::TempDir,
    model_inputs: Vec<(PathBuf, Option<String>)>,
    pub revision: String,
    pub sha256: String,
    pub path: PathBuf,
    pub features: crate::HostFeatures,
}

pub fn build(
    root: &Path,
    cancel: &CancellationToken,
    log: impl FnMut(&str),
) -> Result<Binary, RunError> {
    let _guard = loop {
        check(cancel)?;
        match BUILD.try_lock() {
            Ok(guard) => break guard,
            Err(std::sync::TryLockError::WouldBlock) => {
                std::thread::sleep(Duration::from_millis(25))
            }
            Err(_) => return Err(RunError::Sim("Simulation builder unavailable".into())),
        }
    };
    let before = model_inputs(&root.canonicalize()?)?;
    let (binary, features) = crate::build_host_with_features(root, Some(cancel.clone()), log)?;
    check(cancel)?;
    let pinned = pin(root, binary, features, cancel)?;
    if before != pinned.model_inputs {
        return Err(RunError::Sim(
            "Robot configuration changed during the build. Rebuild before launching.".into(),
        ));
    }
    Ok(pinned)
}

pub(super) fn pin(
    root: &Path,
    binary: PathBuf,
    features: crate::HostFeatures,
    cancel: &CancellationToken,
) -> Result<Binary, RunError> {
    let root = root.canonicalize()?;
    let dir = tempfile::Builder::new()
        .prefix("job-")
        .tempdir_in(root.join(".ozton/sim-target"))?;
    let pinned = dir.path().join(
        binary
            .file_name()
            .ok_or_else(|| RunError::Sim("Missing binary name".into()))?,
    );
    // A hard link would allow in-place writes to mutate a running job.
    std::fs::copy(&binary, &pinned)?;
    let sha256 = digest(&pinned)?;
    check(cancel)?;
    Ok(Binary {
        revision: ozton_analysis::project::project_revision(&root),
        model_inputs: model_inputs(&root)?,
        sha256,
        _dir: dir,
        path: pinned,
        features,
    })
}

pub(super) fn digest(path: &Path) -> Result<String, RunError> {
    use sha2::{Digest, Sha256};
    let mut file = std::fs::File::open(path)?;
    let mut hash = Sha256::new();
    let mut buffer = [0; 65536];
    loop {
        let n = file.read(&mut buffer)?;
        if n == 0 {
            break;
        }
        hash.update(&buffer[..n]);
    }
    Ok(hex::encode(hash.finalize()))
}

// Firmware build scripts and simulator startup must see the same hardware
// and calibration. Check these files only until the snapshot is complete.
fn model_inputs(root: &Path) -> Result<Vec<(PathBuf, Option<String>)>, RunError> {
    [
        ozton_simulator::project_description_path(root),
        root.join("Cargo.toml"),
        root.join(ozton_simulator::spec::SETUP_FILE),
    ]
    .into_iter()
    .map(|path| {
        let hash = path.try_exists()?.then(|| digest(&path)).transpose()?;
        Ok((path, hash))
    })
    .collect()
}

impl Binary {
    pub fn verify_project(&self, root: &Path) -> Result<(), RunError> {
        if self.model_inputs != model_inputs(&root.canonicalize()?)? {
            return Err(RunError::Sim(
                "Robot configuration changed after compilation. Rebuild before launching.".into(),
            ));
        }
        Ok(())
    }
    pub fn verify(&self) -> Result<(), RunError> {
        if digest(&self.path)? != self.sha256 {
            return Err(RunError::Sim(
                "Simulation executable changed after compilation".into(),
            ));
        }
        Ok(())
    }
}
