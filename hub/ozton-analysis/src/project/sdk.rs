//! Resolve the distribution relative to the running executable, even after relocation.
use std::{
    fs, io,
    path::{Path, PathBuf},
};

pub fn installed_sdk() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let root = exe.parent()?.parent()?.join("share/ozton-hub/sdk");
    root.join("Cargo.toml").is_file().then_some(root)
}

pub(super) fn checkout() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

pub(super) fn firmware() -> Result<(String, Option<PathBuf>), String> {
    let override_path = std::env::var_os("OZTON_FIRMWARE_PATH");
    let bundle = override_path.is_none().then(installed_sdk).flatten();
    let path = if let Some(sdk) = &bundle {
        if !sdk.join("robot/ozton/Cargo.toml").is_file() {
            return Err("The installed robot SDK is incomplete. Reinstall Ozton Hub.".into());
        }
        PathBuf::from(managed_path(VERSION))
    } else {
        let path = override_path.map_or_else(|| checkout().join("robot/ozton"), PathBuf::from);
        if !path.join("Cargo.toml").is_file() {
            return Err("Cannot find the robot SDK. Reinstall Hub or set OZTON_FIRMWARE_PATH to robot/ozton.".into());
        }
        std::path::absolute(path).map_err(|e| e.to_string())?
    };
    let path = path
        .to_str()
        .ok_or("The robot SDK path must be valid UTF-8")?;
    Ok((
        format!("{{ path = {} }}", toml::Value::String(path.into())),
        bundle,
    ))
}

// Pin the firmware and simulator together. An installed project can move to another
// machine or survive a Hub upgrade without rewriting its manifest or fetching a tag.
pub(super) fn copy_bundle(source: &Path, destination: &Path) -> io::Result<()> {
    fs::create_dir(destination)?;
    for entry in fs::read_dir(source)? {
        let entry = entry?;
        let kind = entry.file_type()?;
        let name = entry.file_name();
        if name == "drivetrain-28002a" || name == "target" {
            continue;
        }
        let output = destination.join(name);
        if kind.is_dir() {
            copy_bundle(&entry.path(), &output)?;
        } else if kind.is_file() {
            fs::copy(entry.path(), output)?;
        } else {
            return Err(io::Error::other("Unexpected link or device in robot SDK"));
        }
    }
    Ok(())
}

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

fn managed_path(version: &str) -> String {
    format!("vendor/ozton-{version}/robot/ozton")
}

#[derive(Clone)]
pub struct Package {
    pub version: semver::Version,
    pub can_update: bool,
}

fn inspect(manifest: &toml_edit::DocumentMut) -> Option<Package> {
    let dependency = manifest.get("dependencies")?.get("ozton")?;
    let path = dependency.get("path")?.as_str()?;
    let version = semver::Version::parse(
        path.strip_prefix("vendor/ozton-")?
            .strip_suffix("/robot/ozton")?,
    )
    .ok()?;
    let bundled = semver::Version::parse(VERSION).ok()?;
    let can_update = bundled.major == version.major && bundled > version && bundled.pre.is_empty();
    Some(Package {
        version,
        can_update,
    })
}

pub fn package(root: &Path) -> Option<Package> {
    let mut package = inspect(
        &fs::read_to_string(root.join("Cargo.toml"))
            .ok()?
            .parse()
            .ok()?,
    )?;
    package.can_update &= installed_sdk().is_some();
    Some(package)
}

/// Upgrade only a Hub-managed path dependency. Preserve the previous package
/// and all user-declared features, comments and other dependencies.
pub fn update(root: &Path) -> Result<(), String> {
    let sdk = installed_sdk().ok_or("Install a packaged Hub release to update the project SDK")?;
    install(root, &sdk).map_err(|e| format!("Could not update the robot SDK: {e}"))
}

fn install(root: &Path, source: &Path) -> io::Result<()> {
    use std::io::Write;
    let path = root.join("Cargo.toml");
    let original = fs::read_to_string(&path)?;
    let mut doc = original
        .parse::<toml_edit::DocumentMut>()
        .map_err(io::Error::other)?;
    if !inspect(&doc).is_some_and(|p| p.can_update) {
        return Err(io::Error::other("No compatible update for this dependency"));
    }
    let vendor = root.join("vendor");
    if !vendor.symlink_metadata()?.is_dir() || !path.symlink_metadata()?.is_file() {
        return Err(io::Error::other(
            "Expected a local vendor folder and manifest",
        ));
    }
    let destination = vendor.join(format!("ozton-{VERSION}"));
    let staging = tempfile::tempdir_in(&vendor)?;
    let next = staging.path().join("sdk");
    copy_bundle(source, &next)?;
    doc["dependencies"]["ozton"]["path"] = toml_edit::value(managed_path(VERSION));
    let mut output = tempfile::NamedTempFile::new_in(root)?;
    output
        .as_file()
        .set_permissions(path.metadata()?.permissions())?;
    output.write_all(doc.to_string().as_bytes())?;
    output.as_file().sync_all()?;
    if destination.try_exists()? || fs::read_to_string(&path)? != original {
        return Err(io::Error::other(
            "The destination already exists or the manifest changed",
        ));
    }
    fs::rename(&next, &destination)?;
    if let Err(error) = output.persist(path) {
        fs::rename(destination, next)?;
        return Err(error.error);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upgrade_retains_user_dependencies_and_previous_sdk_and_rejects_custom_paths() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        let mut version = semver::Version::parse(VERSION).unwrap();
        if !version.pre.is_empty() {
            // Release candidates must never propose themselves as stable upgrades.
            assert!(
                !inspect(
                    &"[dependencies]\nozton = {path = 'vendor/ozton-1.0.0-alpha/robot/ozton'}"
                        .parse()
                        .unwrap()
                )
                .unwrap()
                .can_update
            );
            return;
        }
        version.pre = semver::Prerelease::new("rc.1").unwrap();
        let old = managed_path(&version.to_string());
        let previous = root.join(&old);
        fs::create_dir_all(&previous).unwrap();
        fs::write(previous.join("Cargo.toml"), "old").unwrap();
        let bundle = root.join("bundle");
        fs::create_dir_all(bundle.join("robot/ozton")).unwrap();
        fs::write(bundle.join("robot/ozton/Cargo.toml"), "new").unwrap();
        let path = root.join("Cargo.toml");
        let manifest = |path: &str| {
            format!("[dependencies]\nozton = {{ path = \"{path}\", features = [\"logging\"] }} # keep\nother = \"2\"\n")
        };
        fs::write(&path, manifest("../ozton")).unwrap();
        assert!(install(root, &bundle).is_err());
        assert_eq!(fs::read_to_string(&path).unwrap(), manifest("../ozton"));
        fs::write(&path, manifest(&old)).unwrap();
        install(root, &bundle).unwrap();
        assert_eq!(
            fs::read_to_string(&path).unwrap(),
            manifest(&managed_path(VERSION))
        );
        assert_eq!(
            fs::read_to_string(root.join(managed_path(VERSION)).join("Cargo.toml")).unwrap(),
            "new"
        );
        assert_eq!(
            fs::read_to_string(previous.join("Cargo.toml")).unwrap(),
            "old"
        );
        assert!(install(root, &bundle).is_err());
    }
}
