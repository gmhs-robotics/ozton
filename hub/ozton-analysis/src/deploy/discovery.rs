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
    let mut features: Vec<String> = t
        .get("features")
        .and_then(toml::Value::as_table)
        .into_iter()
        .flat_map(|features| features.keys().cloned())
        .collect();
    // Use the selected SDK's own feature list, including vendored and renamed
    // dependencies. Do not run Cargo or access the network to populate a menu.
    for (key, path) in sdk_paths(&t) {
        let Some(sdk) = fs::read_to_string(root.join(path).join("Cargo.toml"))
            .ok()
            .and_then(|s| toml::from_str::<toml::Table>(&s).ok())
        else {
            continue;
        };
        if let Some(channels) = sdk.get("features").and_then(toml::Value::as_table) {
            features.extend(
                channels
                    .keys()
                    .filter(|name| name.starts_with("log-"))
                    .map(|name| format!("{key}/{name}")),
            );
        }
    }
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
        differential: get("upload-strategy").and_then(|v| v.as_str()) != Some("monolith"),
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
            let result = discover(dir.path());
            if (1..=8).contains(&slot) {
                let firmware = result?;
                assert_eq!(firmware.slot, slot);
                assert!(!firmware.differential);
            } else {
                assert!(result.is_err());
            }
        }
        fs::write(path, "[package")?;
        assert!(discover(dir.path()).is_err());
        Ok(())
    }

    #[test]
    fn discovers_only_positive_channels_from_the_robot_sdk() -> Result<(), crate::AnalysisError> {
        let dir = tempfile::tempdir()?;
        let root = dir.path();
        fs::create_dir(root.join("sdk"))?;
        fs::write(
            root.join("sdk/Cargo.toml"),
            r#"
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
            [features]
            core = []
            [dependencies]
            bot = { package = "ozton", path = "sdk" }
            unused = { package = "ozton", path = "sdk", optional = true }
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
}
