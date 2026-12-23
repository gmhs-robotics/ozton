use std::{fs, io, path::Path};

use serde_json::{json, Value};

use super::load;

pub fn runs(root: &Path) -> Result<Value, String> {
    load(root)?;
    let mut files = Vec::new();
    if !root.join("runs").exists() {
        return Ok(json!({"runs": files}));
    }
    for entry in fs::read_dir(root.join("runs")).map_err(|e| e.to_string())? {
        let e = entry.map_err(|e| e.to_string())?;
        let p = e.path();
        if e.file_type().map_err(|e| e.to_string())?.is_file()
            && p.extension()
                .and_then(|v| v.to_str())
                .is_some_and(|v| v.eq_ignore_ascii_case("log"))
        {
            files.push(json!({"path": p, "bytes": e.metadata().map_err(|e| e.to_string())?.len()}));
        }
    }
    files.sort_by(|a, b| a["path"].as_str().cmp(&b["path"].as_str()));
    Ok(json!({"runs": files}))
}

pub fn import(root: &Path, input: &Path) -> Result<Value, String> {
    load(root)?;
    if !input
        .extension()
        .and_then(|v| v.to_str())
        .is_some_and(|v| v.eq_ignore_ascii_case("log"))
    {
        return Err("Expected a .log file".into());
    }
    let sessions = crate::log::read(input).map_err(|e| e.to_string())?;
    if sessions.iter().all(|session| session.rows.is_empty()) {
        return Err("No valid OZLOG telemetry records".into());
    }
    let name = input.file_name().ok_or("Missing filename")?;
    fs::create_dir_all(root.join("runs")).map_err(|e| e.to_string())?;
    let destination = root.join("runs").join(name);
    let mut src = fs::File::open(input).map_err(|e| e.to_string())?;
    let mut dst = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&destination)
        .map_err(|e| e.to_string())?;
    let bytes = match io::copy(&mut src, &mut dst) {
        Ok(n) => n,
        Err(e) => {
            drop(dst);
            let _ = fs::remove_file(&destination);
            return Err(e.to_string());
        }
    };
    Ok(json!({"path": destination, "bytes": bytes, "sessions": sessions.len()}))
}
