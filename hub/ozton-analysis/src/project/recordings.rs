use std::{fs, io, path::Path};

use serde_json::{json, Value};

use super::load;

pub fn runs(root: &Path) -> Result<Value, crate::AnalysisError> {
    list_runs(root, false, 0, None)
}

pub fn list_runs(
    root: &Path,
    include_batches: bool,
    offset: usize,
    limit: Option<usize>,
) -> Result<Value, crate::AnalysisError> {
    load(root)?;
    if limit.is_some_and(|n| !(1..=1000).contains(&n)) {
        return Err("Run list limit must be 1..1000".into());
    }
    let mut files = Vec::new();
    let base = root.join("runs");
    if base.try_exists()? {
        collect(&base, include_batches, &mut files)?;
    }
    files.sort_by(|a, b| {
        b["modified_unix_ms"]
            .as_u64()
            .cmp(&a["modified_unix_ms"].as_u64())
            .then_with(|| a["path"].as_str().cmp(&b["path"].as_str()))
    });
    let total = files.len();
    let page: Vec<_> = files
        .into_iter()
        .skip(offset)
        .take(limit.unwrap_or(total))
        .collect();
    let next = offset.saturating_add(page.len());
    Ok(json!({"runs":page,"total":total,"next_offset":(next < total).then_some(next)}))
}

fn collect(dir: &Path, include_batches: bool, files: &mut Vec<Value>) -> io::Result<()> {
    for entry in fs::read_dir(dir)? {
        let e = entry?;
        let p = e.path();
        let kind = e.file_type()?;
        let name = e.file_name();
        let name = name.to_string_lossy();
        if include_batches && kind.is_dir() && name.starts_with("batch-") {
            collect(&p, false, files)?;
        } else if kind.is_file()
            && p.extension()
                .and_then(|v| v.to_str())
                .is_some_and(|v| v.eq_ignore_ascii_case("log"))
        {
            let metadata = e.metadata()?;
            let modified = metadata
                .modified()
                .ok()
                .and_then(|time| time.duration_since(std::time::UNIX_EPOCH).ok())
                .map(|d| d.as_millis());
            let hint = if dir
                .file_name()
                .is_some_and(|s| s.to_string_lossy().starts_with("batch-"))
            {
                "simulation"
            } else {
                match name.split('-').next() {
                    Some("usb") => "usb",
                    Some("camera") => "camera",
                    Some("field") if name.starts_with("field-camera-") => "camera",
                    Some("field") if name.starts_with("field-usb-") => "usb",
                    Some("field") if name.starts_with("field-simulation-") => "simulation",
                    Some("mixed" | "field") => "mixed",
                    Some("sim") => "simulation",
                    _ => "unknown",
                }
            };
            files.push(json!({"path": p, "bytes": metadata.len(), "modified_unix_ms":modified, "source_hint":hint}));
        }
    }
    Ok(())
}

#[test]
fn batch_logs_are_opt_in() -> io::Result<()> {
    let temp = tempfile::tempdir()?;
    let dir = temp.path();
    fs::create_dir(dir.join("batch-42"))?;
    fs::write(dir.join("batch-42/0-248.log"), [])?;
    fs::write(dir.join("usb-123.log"), [])?;
    fs::write(dir.join("other.txt"), [])?;
    let mut files = Vec::new();
    collect(dir, false, &mut files)?;
    assert_eq!(files.len(), 1);
    assert_eq!(files[0]["source_hint"], "usb");
    files.clear();
    collect(dir, true, &mut files)?;
    assert_eq!(files.len(), 2);
    assert!(files.iter().any(|file| file["source_hint"] == "simulation"));
    Ok(())
}

pub fn import(root: &Path, input: &Path) -> Result<Value, crate::AnalysisError> {
    load(root)?;
    if !input
        .extension()
        .and_then(|v| v.to_str())
        .is_some_and(|v| v.eq_ignore_ascii_case("log"))
    {
        return Err("Expected a .log file".into());
    }
    let sessions = crate::log::read(input)?;
    if sessions.iter().all(|session| session.rows.is_empty()) {
        return Err("No valid OZLOG telemetry records".into());
    }
    let name = input.file_name().ok_or("Missing filename")?;
    fs::create_dir_all(root.join("runs"))?;
    let destination = root.join("runs").join(name);
    let mut src = fs::File::open(input)?;
    let mut dst = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&destination)?;
    let bytes = match io::copy(&mut src, &mut dst) {
        Ok(n) => n,
        Err(e) => {
            drop(dst);
            let _ = fs::remove_file(&destination);
            return Err(e.into());
        }
    };
    Ok(json!({"path": destination, "bytes": bytes, "sessions": sessions.len()}))
}
