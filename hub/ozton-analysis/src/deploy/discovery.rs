use std::collections::BTreeSet;

use cargo_metadata::{DependencyKind, Metadata};

use super::*;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Firmware {
    pub package: String,
    pub binary: String,
    pub name: String,
    pub description: String,
    pub slot: u8,
    pub icon: String,
    pub differential: bool,
    pub compress: bool,
    pub logging_available: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub features: Vec<String>,
}

pub(super) fn sdk_paths(manifest: &toml::Table) -> impl Iterator<Item = (&str, &str)> {
    manifest
        .get("dependencies")
        .and_then(toml::Value::as_table)
        .into_iter()
        .flatten()
        .filter_map(|(key, dep)| {
            let package = dep
                .get("package")
                .and_then(toml::Value::as_str)
                .unwrap_or(key);
            if package != "ozton"
                || dep.get("optional").and_then(toml::Value::as_bool) == Some(true)
            {
                return None;
            }
            Some((key.as_str(), dep.get("path")?.as_str()?))
        })
}

pub fn discover(root: &Path) -> Result<Firmware, crate::AnalysisError> {
    discover_cancellable(root, None)
}

pub fn discover_cancellable(
    root: &Path,
    cancel: Option<&CancellationToken>,
) -> Result<Firmware, crate::AnalysisError> {
    let root = root.canonicalize()?;
    let manifest = root.join("Cargo.toml").canonicalize()?;
    let mut firmware = read_firmware(&root)?;
    let (mut locate, _) = firmware_command(&root)?;
    locate.args(["locate-project", "--workspace", "--message-format", "plain"]);
    let workspace = query_cargo(locate, cancel, |_| {})?;
    let lockfile = Path::new(workspace.trim()).with_file_name("Cargo.lock");
    // Seed Cargo with the project's pins while keeping discovery read-only.
    let temporary = tempfile::tempdir()?;
    let candidate = temporary.path().join("Cargo.lock");
    match fs::read(&lockfile) {
        Ok(contents) => fs::write(&candidate, contents)?,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }
    let (mut cargo, _) = firmware_command(&root)?;
    cargo.env("CARGO_RESOLVER_LOCKFILE_PATH", candidate).args([
        "metadata",
        "--format-version=1",
        "--no-default-features",
        "--filter-platform",
        ozton_v5::build::V5_TARGET_TRIPLE,
    ]);
    let metadata: Metadata = serde_json::from_str(&query_cargo(cargo, cancel, |_| {})?)?;
    let package = metadata
        .packages
        .iter()
        .find(|package| package.manifest_path.as_std_path() == manifest)
        .ok_or("Cargo metadata did not include the firmware package")?;
    let resolved = metadata
        .resolve
        .as_ref()
        .and_then(|resolve| resolve.nodes.iter().find(|node| node.id == package.id))
        .ok_or("Cargo metadata did not resolve the firmware package")?;
    let mut channels = BTreeSet::new();
    for dependency in &package.dependencies {
        if dependency.name != "ozton"
            || dependency.kind != DependencyKind::Normal
            || dependency.optional
        {
            continue;
        }
        let alias = dependency.rename.as_deref().unwrap_or(&dependency.name);
        let crate_name = alias.replace('-', "_");
        for edge in &resolved.deps {
            if edge.name != crate_name
                || !edge
                    .dep_kinds
                    .iter()
                    .any(|kind| kind.kind == DependencyKind::Normal)
            {
                continue;
            }
            if let Some(sdk) = metadata
                .packages
                .iter()
                .find(|sdk| sdk.id == edge.pkg && sdk.name.as_str() == "ozton")
            {
                channels.extend(
                    sdk.features
                        .keys()
                        .filter(|name| name.starts_with("log-"))
                        .map(|name| format!("{alias}/{name}")),
                );
            }
        }
    }
    firmware.features.extend(channels);
    Ok(firmware)
}

pub fn read_firmware(root: &Path) -> Result<Firmware, crate::AnalysisError> {
    let raw = fs::read_to_string(root.join("Cargo.toml"))?;
    let t: toml::Table = toml::from_str(&raw)?;
    let p = t
        .get("package")
        .ok_or("Select the actual Rust application folder, not a virtual workspace")?;
    let package = p
        .get("name")
        .and_then(|v| v.as_str())
        .ok_or("Cargo package name must be explicit")?
        .to_owned();
    let get = |k: &str| {
        p.get("metadata")
            .and_then(|v| v.get("v5"))
            .and_then(|v| v.get(k))
    };
    let slot = get("slot").and_then(|v| v.as_integer()).unwrap_or(1);
    if !(1..=8).contains(&slot) {
        return Err("Cargo V5 slot must be 1–8".into());
    }
    let bins = t.get("bin").and_then(|v| v.as_array());
    let binary = p
        .get("default-run")
        .and_then(|v| v.as_str())
        .or_else(|| {
            bins.filter(|b| b.len() == 1)
                .and_then(|b| b[0].get("name"))
                .and_then(|v| v.as_str())
        })
        .unwrap_or(&package)
        .to_owned();
    let features: Vec<String> = t
        .get("features")
        .and_then(toml::Value::as_table)
        .into_iter()
        .flat_map(|features| features.keys().cloned())
        .collect();
    Ok(Firmware {
        binary,
        name: package.clone(),
        package,
        description: p
            .get("description")
            .and_then(|v| v.as_str())
            .unwrap_or("Built with Ozton")
            .into(),
        slot: slot as u8,
        icon: get("icon")
            .and_then(|v| v.as_str())
            .unwrap_or("robot")
            .into(),
        differential: get("upload-strategy").and_then(|v| v.as_str()) == Some("differential"),
        compress: get("compress").and_then(|v| v.as_bool()).unwrap_or(true),
        logging_available: features.iter().any(|feature| feature == "logging"),
        features,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v5_slot_validation_precedes_staging() -> Result<(), crate::AnalysisError> {
        let dir = tempfile::tempdir()?;
        let path = dir.path().join("Cargo.toml");
        for slot in [0, 1, 8, 9] {
            fs::write(&path, format!("[package]\nname = 'test'\n[package.metadata.v5]\nslot = {slot}\nupload-strategy = 'monolith'"))?;
            let result = read_firmware(dir.path());
            if (1..=8).contains(&slot) {
                let firmware = result?;
                assert_eq!(firmware.slot, slot);
                assert!(!firmware.differential);
            } else {
                assert!(result.is_err());
            }
        }
        fs::write(path, "[package")?;
        assert!(read_firmware(dir.path()).is_err());
        Ok(())
    }

    #[test]
    fn discovers_only_positive_channels_from_the_robot_sdk() -> Result<(), crate::AnalysisError> {
        let dir = tempfile::tempdir()?;
        let root = dir.path();
        fs::create_dir_all(root.join("sdk/src"))?;
        fs::create_dir(root.join("src"))?;
        fs::write(root.join("sdk/src/lib.rs"), "")?;
        fs::write(root.join("src/main.rs"), "fn main() {}")?;
        fs::write(
            root.join("sdk/Cargo.toml"),
            r#"
            [package]
            name = "ozton"
            version = "0.0.0"
            [features]
            override = []
            logging = []
            log-mcl-particles = []
            log-robot-pose = []
        "#,
        )?;
        fs::write(
            root.join("Cargo.toml"),
            r#"
            [package]
            name = "example"
            version = "0.0.0"
            [features]
            core = []
            [dependencies]
            bot = { package = "ozton", path = "sdk" }
        "#,
        )?;
        let firmware = discover(root)?;
        assert_eq!(
            firmware.features,
            ["core", "bot/log-mcl-particles", "bot/log-robot-pose"]
        );
        assert!(!firmware.logging_available);
        Ok(())
    }

    #[test]
    fn discovers_channels_from_an_inherited_git_sdk() -> Result<(), crate::AnalysisError> {
        let directory = tempfile::tempdir()?;
        let sdk = directory.path().join("sdk");
        let workspace = directory.path().join("workspace");
        let root = workspace.join("robot");
        fs::create_dir_all(sdk.join("src"))?;
        fs::create_dir_all(root.join("src"))?;
        fs::write(sdk.join("src/lib.rs"), "")?;
        fs::write(root.join("src/main.rs"), "fn main() {}")?;
        fs::write(
            sdk.join("Cargo.toml"),
            "[package]\nname = 'ozton'\nversion = '0.0.0'\n[features]\nlog-git = []\n",
        )?;
        let git = |args: &[&str]| -> Result<(), crate::AnalysisError> {
            assert!(host_command("git")
                .current_dir(&sdk)
                .args([
                    "-c",
                    "user.name=Test",
                    "-c",
                    "user.email=test@example.com",
                    "-c",
                    "commit.gpgsign=false",
                ])
                .args(args)
                .status()?
                .success());
            Ok(())
        };
        git(&["init", "-q"])?;
        git(&["add", "."])?;
        git(&["commit", "-qm", "SDK"])?;
        let path = sdk.to_string_lossy().replace('\\', "/");
        let url = format!("file:///{}", path.trim_start_matches('/'));
        fs::write(
            workspace.join("Cargo.toml"),
            format!(
                "[workspace]\nmembers = ['robot']\nresolver = '2'\n[workspace.dependencies]\nsdk-alias = {{ package = 'ozton', git = '{url}' }}\n"
            ),
        )?;
        fs::write(
            root.join("Cargo.toml"),
            "[package]\nname = 'robot'\nversion = '0.0.0'\n[dependencies]\nsdk-alias.workspace = true\n",
        )?;
        assert_eq!(discover(&root)?.features, ["sdk-alias/log-git"]);
        let lockfile = workspace.join("Cargo.lock");
        assert!(!lockfile.exists());

        let (mut cargo, _) = firmware_command(&root)?;
        assert!(cargo.arg("generate-lockfile").output()?.status.success());
        let original_lock = fs::read(&lockfile)?;
        fs::write(
            sdk.join("Cargo.toml"),
            "[package]\nname = 'ozton'\nversion = '0.0.0'\n[features]\nlog-new = []\n",
        )?;
        git(&["commit", "-qam", "New channels"])?;
        assert_eq!(discover(&root)?.features, ["sdk-alias/log-git"]);
        assert_eq!(fs::read(&lockfile)?, original_lock);
        Ok(())
    }
}
