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

pub fn discover(root: &Path) -> Result<Firmware, crate::AnalysisError> {
    let raw = fs::read_to_string(root.join("Cargo.toml"))?;
    let t: toml::Value = toml::from_str(&raw)?;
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
        differential: get("upload-strategy").and_then(|v| v.as_str()) != Some("monolith"),
        compress: get("compress").and_then(|v| v.as_bool()).unwrap_or(true),
        logging_available: features.iter().any(|feature| feature == "logging"),
        features,
    })
}
