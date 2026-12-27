use super::*;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Artifact {
    pub schema_version: u32,
    pub id: String,
    pub created_unix_ms: u64,
    pub firmware: Firmware,
    pub logging: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub enabled_features: Vec<String>,
    pub sha256: String,
    pub bytes: u64,
    pub source_revision: Option<String>,
    pub source_dirty: Option<bool>,
    pub ozton_revision: Option<String>,
    pub ozton_dirty: Option<bool>,
}

pub(super) fn directory(root: &Path, id: &str) -> Result<PathBuf, crate::AnalysisError> {
    if id.is_empty()
        || id.starts_with('-')
        || !id
            .bytes()
            .all(|v| v.is_ascii_alphanumeric() || v == b'-' || v == b'_')
    {
        return Err("Invalid artifact ID".into());
    }
    Ok(cache(root).join(id))
}

/// Converts Unix epoch milliseconds to compact UTC `YYYYMMDD-HHMMSS`.
pub(super) fn format_utc_stamp(unix_ms: u64) -> String {
    let total_secs = unix_ms / 1000;
    let days = (total_secs / 86_400) as i64;
    let sod = total_secs % 86_400;
    let hour = sod / 3600;
    let min = (sod % 3600) / 60;
    let sec = sod % 60;

    // Howard Hinnant's civil-from-days algorithm (UTC, Gregorian).
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + i64::from(m <= 2);

    format!("{year:04}{m:02}{d:02}-{hour:02}{min:02}{sec:02}")
}

/// Generates a readable, sortable, collision-safe build artifact ID.
pub(super) fn make_build_id(
    created_unix_ms: u64,
    logging: bool,
    source_revision: Option<&str>,
    sha256: &str,
) -> String {
    let stamp = format_utc_stamp(created_unix_ms);
    let profile = if logging { "log" } else { "comp" };
    let rev = source_revision
        .map(|s| s.get(..7).unwrap_or(s))
        .filter(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_alphanumeric()))
        .unwrap_or("nogit");
    let short_sha = sha256.get(..8).unwrap_or(sha256);
    format!("{stamp}-{profile}-{rev}-{short_sha}")
}

pub fn artifacts(root: &Path) -> Result<Vec<Artifact>, crate::AnalysisError> {
    let mut items = vec![];
    if !cache(root).exists() {
        return Ok(items);
    }
    for e in fs::read_dir(cache(root))? {
        let e = e?;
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

pub fn delete_artifact(root: &Path, id: &str) -> Result<(), crate::AnalysisError> {
    let dir = directory(root, id)?;
    if !dir.exists() {
        return Err(format!("Staged build not found: {id}").into());
    }
    Ok(fs::remove_dir_all(&dir).map_err(|e| format!("Could not remove build {id}: {e}"))?)
}

pub fn clean_artifacts(root: &Path) -> Result<usize, crate::AnalysisError> {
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

pub fn verify(root: &Path, id: &str) -> Result<Artifact, crate::AnalysisError> {
    let dir = directory(root, id)?;
    let a: Artifact = serde_json::from_reader(fs::File::open(dir.join("artifact.json"))?)?;
    if a.schema_version != 1 || a.id != id {
        return Err("Artifact metadata mismatch".into());
    }
    let data = fs::read(dir.join("firmware.bin"))?;
    if a.bytes != data.len() as u64 || data.is_empty() || hash(&data) != a.sha256 {
        return Err("Staged binary checksum mismatch; rebuild explicitly".into());
    }
    Ok(a)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn build_id_is_readable_and_directory_accepts_legacy_and_new() {
        assert_eq!(format_utc_stamp(0), "19700101-000000");
        assert_eq!(format_utc_stamp(1_709_208_000_000), "20240229-120000");
        let id = make_build_id(
            1_709_208_000_000,
            true,
            Some("e53ffbec8ab8efe0"),
            "abcdef0123456789",
        );
        assert_eq!(id, "20240229-120000-log-e53ffbe-abcdef01");

        let root = Path::new("/tmp/project");
        assert!(directory(root, &id).is_ok());
        assert!(directory(root, "1798022194717-e53ffbec8ab8efe0").is_ok());
        assert!(directory(root, "../escape").is_err());
        assert!(directory(root, "-flag").is_err());
        assert!(directory(root, "").is_err());
    }
}
