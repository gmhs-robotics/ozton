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

pub(super) fn firmware() -> Result<(String, Option<PathBuf>), crate::AnalysisError> {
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
        std::path::absolute(path)?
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

impl Package {
    pub(crate) fn directory(&self, root: &Path) -> PathBuf {
        root.join("vendor").join(format!("ozton-{}", self.version))
    }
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
pub fn update(root: &Path) -> Result<(), crate::AnalysisError> {
    let sdk = installed_sdk().ok_or("Install a packaged Hub release to update the project SDK")?;
    Ok(upgrade::install(root, &sdk).map_err(|e| format!("Could not update the robot SDK: {e}"))?)
}

mod upgrade;

#[cfg(test)]
mod tests;
