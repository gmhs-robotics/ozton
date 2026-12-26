//! Keep a managed project's firmware build reproducible after an SDK upgrade.
use std::io::Write;

use super::*;
use crate::deploy;

pub(super) fn install(root: &Path, source: &Path) -> io::Result<()> {
    let root = root.canonicalize()?;
    let _guard = deploy::build_lock(&root).map_err(io::Error::other)?;
    let vendor = root.join("vendor");
    let manifest = root.join("Cargo.toml");
    let original = fs::read_to_string(&manifest)?;
    let mut doc = original
        .parse::<toml_edit::DocumentMut>()
        .map_err(io::Error::other)?;
    let current = inspect(&doc)
        .filter(|p| p.can_update)
        .ok_or_else(|| io::Error::other("No compatible update for this dependency"))?;
    if !vendor.symlink_metadata()?.is_dir() {
        return Err(io::Error::other("Expected a local vendor folder"));
    }
    let destination = vendor.join(format!("ozton-{VERSION}"));
    let staging = tempfile::tempdir_in(&vendor)?;
    let next = staging.path().join("sdk");
    copy_bundle(source, &next)?;
    doc["dependencies"]["ozton"]["path"] = toml_edit::value(managed_path(VERSION));
    let mut changes = vec![Edit::new(manifest, original, doc.to_string())?];
    let toolchain = root.join("rust-toolchain.toml");
    let previous = fs::read_to_string(current.directory(&root).join("rust-toolchain.toml"))?;
    let bundled = fs::read_to_string(next.join("rust-toolchain.toml"))?;
    if previous.lines().ne(bundled.lines()) {
        let local = fs::read_to_string(&toolchain)?;
        if local.lines().eq(previous.lines()) {
            changes.push(Edit::new(toolchain, local, bundled)?);
        } else if local.lines().ne(bundled.lines()) {
            return Err(io::Error::other(
                "Custom rust-toolchain.toml. Match it to the new SDK before updating.",
            ));
        }
    }

    if destination.try_exists()? {
        return Err(io::Error::other("The new SDK folder already exists"));
    }
    fs::rename(&next, &destination)?;
    let mut applied = 0;
    let result = (|| {
        for change in &changes {
            change.replace(&change.before, &change.after)?;
            applied += 1;
        }
        refresh_lock(&root, staging.path(), &changes)
    })();
    if let Err(error) = result {
        // Never overwrite a concurrent edit or remove the SDK it might reference.
        for change in changes[..applied].iter().rev() {
            change.replace(&change.after, &change.before)?;
        }
        fs::rename(destination, next)?;
        return Err(error);
    }
    Ok(())
}

fn refresh_lock(root: &Path, staging: &Path, changes: &[Edit]) -> io::Result<()> {
    let lock = root.join("Cargo.lock");
    if !lock.try_exists()? {
        // The first firmware build generates this file for new projects.
        return Ok(());
    }
    // Resolve against the real project so relative dependencies still work.
    // Seed Cargo with the old lock to retain compatible versions. Only publish
    // the result once resolution succeeds and the inputs are still current.
    let original = fs::read_to_string(&lock)?;
    let candidate = staging.join("Cargo.lock");
    fs::write(&candidate, &original)?;
    let (mut cargo, _) = deploy::firmware_command(root).map_err(io::Error::other)?;
    cargo.env("CARGO_RESOLVER_LOCKFILE_PATH", &candidate).args([
        "tree",
        "--depth",
        "0",
        "--target",
        "thumbv7a-vex-v5",
    ]);
    deploy::query_cargo(cargo, None, |_| {}).map_err(io::Error::other)?;
    for change in changes {
        change.check(&change.after)?;
    }
    let updated = fs::read_to_string(candidate)?;
    if original == updated {
        return Ok(());
    }
    let edit = Edit::new(lock, original, updated)?;
    edit.replace(&edit.before, &edit.after)
}

struct Edit {
    path: PathBuf,
    before: String,
    after: String,
}

impl Edit {
    fn new(path: PathBuf, before: String, after: String) -> io::Result<Self> {
        if !path.symlink_metadata()?.is_file() {
            return Err(io::Error::other(format!(
                "Expected a regular file at {}",
                path.display()
            )));
        }
        Ok(Self {
            path,
            before,
            after,
        })
    }

    fn check(&self, expected: &str) -> io::Result<()> {
        if fs::read_to_string(&self.path)? != expected {
            return Err(io::Error::other(format!(
                "{} changed during the SDK update",
                self.path.display()
            )));
        }
        Ok(())
    }

    fn replace(&self, expected: &str, replacement: &str) -> io::Result<()> {
        let mut output = tempfile::NamedTempFile::new_in(self.path.parent().unwrap())?;
        output
            .as_file()
            .set_permissions(self.path.metadata()?.permissions())?;
        output.write_all(replacement.as_bytes())?;
        output.as_file().sync_all()?;
        self.check(expected)?;
        output.persist(&self.path)?;
        Ok(())
    }
}
