use std::{fs, io, path::Path};

use serde_json::{json, Value};

use super::load;

pub fn runs(root: &Path) -> Result<Value, crate::AnalysisError> {
    load(root)?;
    let mut files = Vec::new();
    if !root.join("runs").exists() {
        return Ok(json!({"runs": files}));
    }
    for entry in fs::read_dir(root.join("runs"))? {
        let e = entry?;
        let p = e.path();
        if e.file_type()?.is_file()
            && p.extension()
                .and_then(|v| v.to_str())
                .is_some_and(|v| v.eq_ignore_ascii_case("log"))
        {
            files.push(json!({"path": p, "bytes": e.metadata()?.len()}));
        }
    }
    files.sort_by(|a, b| a["path"].as_str().cmp(&b["path"].as_str()));
    Ok(json!({"runs": files}))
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
