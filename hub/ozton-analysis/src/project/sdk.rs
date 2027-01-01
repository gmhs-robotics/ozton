//! Resolve the distribution relative to the running executable, even after relocation.
use std::path::{Path, PathBuf};

pub fn installed_sdk() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let root = exe.parent()?.parent()?.join("share/ozton-hub/sdk");
    root.join("Cargo.toml").is_file().then_some(root)
}

pub(super) fn checkout() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}
