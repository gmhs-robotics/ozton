use super::*;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Artifact {
    pub schema_version: u32,
    pub id: String,
    pub created_unix_ms: u64,
    pub firmware: Firmware,
    pub logging: bool,
    pub sha256: String,
    pub bytes: u64,
    pub source_revision: Option<String>,
    pub source_dirty: Option<bool>,
    pub ozton_revision: Option<String>,
    pub ozton_dirty: Option<bool>,
}

pub(super) fn directory(root: &Path, id: &str) -> Result<PathBuf, String> {
    if id.is_empty() || !id.bytes().all(|v| v.is_ascii_hexdigit() || v == b'-') {
        return Err("Invalid artifact ID".into());
    }
    Ok(cache(root).join(id))
}

pub fn artifacts(root: &Path) -> Result<Vec<Artifact>, String> {
    let mut items = vec![];
    if !cache(root).exists() {
        return Ok(items);
    }
    for e in fs::read_dir(cache(root)).map_err(|e| e.to_string())? {
        let e = e.map_err(|e| e.to_string())?;
        if let Ok(file) = fs::File::open(e.path().join("artifact.json")) {
            if let Ok(a) = serde_json::from_reader::<_, Artifact>(file) {
                if a.schema_version == 1 && e.file_name().to_str() == Some(a.id.as_str()) {
                    items.push(a);
                }
            }
        }
    }
    items.sort_by_key(|a| std::cmp::Reverse(a.created_unix_ms));
    Ok(items)
}

pub fn delete_artifact(root: &Path, id: &str) -> Result<(), String> {
    let dir = directory(root, id)?;
    if !dir.exists() {
        return Err(format!("Staged build not found: {id}"));
    }
    fs::remove_dir_all(&dir).map_err(|e| format!("Could not remove build {id}: {e}"))
}

pub fn clean_artifacts(root: &Path) -> Result<usize, String> {
    let items = artifacts(root)?;
    let mut removed = 0;
    for item in items {
        let dir = directory(root, &item.id)?;
        if dir.exists() {
            fs::remove_dir_all(&dir)
                .map_err(|e| format!("Could not remove build {}: {e}", item.id))?;
            removed += 1;
        }
    }
    Ok(removed)
}

pub fn verify(root: &Path, id: &str) -> Result<Artifact, String> {
    let dir = directory(root, id)?;
    let a: Artifact = serde_json::from_reader(
        fs::File::open(dir.join("artifact.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    if a.schema_version != 1 || a.id != id {
        return Err("Artifact metadata mismatch".into());
    }
    let data = fs::read(dir.join("firmware.bin")).map_err(|e| e.to_string())?;
    if a.bytes != data.len() as u64 || data.is_empty() || hash(&data) != a.sha256 {
        return Err("Staged binary checksum mismatch; rebuild explicitly".into());
    }
    Ok(a)
}
