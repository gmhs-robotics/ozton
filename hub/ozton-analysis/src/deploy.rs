//! Host deployment using native `ozton-v5`. Upload always consumes a staged BIN, never invokes a build.
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
    time::{SystemTime, UNIX_EPOCH},
};

pub use ozton_v5::CancellationToken;
use ozton_v5::{AfterUpload, ProgramIcon, UploadEvent, UploadOptions, UploadStrategy, V5Metadata};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

mod tools;
pub use tools::{cargo_command, host_command};
mod discovery;
pub use discovery::{discover, Firmware};
mod process;
use process::run;
pub use process::{cargo_progress, query_cargo, run as run_streaming, CARGO_MISSING};
mod build;
mod toolchain;
pub use build::{build, build_cancellable, build_with_features};
pub(crate) use toolchain::firmware_command;
mod artifacts;
pub use artifacts::{artifacts, clean_artifacts, delete_artifact, verify, Artifact};
use artifacts::{directory, make_build_id};
mod upload;
pub use upload::{
    erase_slot, erase_slot_on, run_slot, run_slot_on, stop_slot, stop_slot_on, upload,
    upload_to_with_events, upload_with_after, upload_with_events,
};
fn git(root: &Path, args: &[&str]) -> Option<String> {
    let o = host_command("git")
        .current_dir(root)
        .args(args)
        .output()
        .ok()?;
    o.status
        .success()
        .then(|| String::from_utf8_lossy(&o.stdout).trim().to_owned())
}

fn revision(root: &Path) -> (Option<String>, Option<bool>) {
    (
        git(root, &["rev-parse", "HEAD"]),
        git(root, &["status", "--porcelain", "--untracked-files=normal"]).map(|v| !v.is_empty()),
    )
}

fn hash(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

fn cache(root: &Path) -> PathBuf {
    root.join(".ozton").join("builds")
}

pub(crate) fn build_lock(root: &Path) -> Result<fs::File, crate::AnalysisError> {
    lock(&root.join(".ozton/build.lock"))
}

fn lock(path: &Path) -> Result<fs::File, crate::AnalysisError> {
    if let Some(p) = path.parent() {
        fs::create_dir_all(p)?;
    }
    let f = fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(path)?;
    f.try_lock()
        .map_err(|e| format!("Another operation may be running: {e}"))?;
    Ok(f)
}

fn upload_lock() -> Result<fs::File, crate::AnalysisError> {
    let base =
        crate::paths::user_settings_dir().ok_or("No user config directory for upload lock")?;
    lock(&base.join("upload.lock"))
}

#[cfg(test)]
mod tests {
    #[test]
    fn build_lock_is_exclusive_and_released_on_drop() -> Result<(), Box<dyn std::error::Error>> {
        const ROOT: &str = "OZTON_TEST_BUILD_LOCK";
        if let Some(root) = std::env::var_os(ROOT) {
            let acquired = super::build_lock(std::path::Path::new(&root)).is_ok();
            assert_eq!(acquired, std::env::var_os("OZTON_TEST_LOCK_FREE").is_some());
            return Ok(());
        }
        let root = tempfile::tempdir()?;
        let mut probe = std::process::Command::new(std::env::current_exe()?);
        probe
            .args([
                "--exact",
                "deploy::tests::build_lock_is_exclusive_and_released_on_drop",
            ])
            .env(ROOT, root.path())
            .env_remove("OZTON_TEST_LOCK_FREE");
        let first = super::build_lock(root.path())?;
        assert!(probe.status()?.success());
        drop(first);
        assert!(probe.env("OZTON_TEST_LOCK_FREE", "1").status()?.success());
        Ok(())
    }
}
