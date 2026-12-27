//! Black-box release check. Only the installed CLI and its bundled SDK may be used.
use std::{fs, path::Path, process::Command};

use serde_json::{Value, json};

use crate::error::{Error, Result};

const PROJECT: &str = "Student Robot";

pub fn verify(cli: &Path, folder: &Path) -> Result<()> {
    let cli = std::path::absolute(cli)?;
    let folder = std::path::absolute(folder)?;
    let run = |args: &[&str]| -> Result<Value> {
        let output = Command::new(&cli)
            .args(args)
            .current_dir(&folder)
            .env_remove("OZTON_FIRMWARE_PATH")
            .env_remove("OZTON_SIM_SDK_PATH")
            .env_remove("CARGO_TARGET_DIR")
            .env("OZTON_RUNTIME_DIR", folder.join("runtime"))
            .output()
            .map_err(|source| Error::Operation {
                action: format!("running {cli:?} {args:?}"),
                source,
            })?;
        if !(output.status.success()) {
            return Err(Error::Check(format!(
                "{args:?} failed: {} {}",
                String::from_utf8_lossy(&output.stderr),
                String::from_utf8_lossy(&output.stdout)
            )));
        }
        let mut data: Value =
            serde_json::from_slice(&output.stdout).map_err(|source| Error::Response {
                command: format!("{args:?}"),
                source,
            })?;
        Ok(data
            .get_mut("result")
            .ok_or(Error::Missing("missing CLI result"))?
            .take())
    };

    let created = run(&["init", "New project", "Starter", "drivetrain"])?;
    fs::rename(folder.join("New project"), folder.join(PROJECT))?;
    let loaded = run(&["validate", PROJECT])?;
    if !(created["warnings"] == loaded["warnings"]
        && loaded["project"]["geometry_measured"] == true
        && loaded["project"]["name"] == "Starter")
    {
        return Err(Error::Check(format!(
            "starter changed after relocation: {loaded}"
        )));
    }

    // The first-run guide starts with driving. No firmware build may prepare the lockfile.
    let result = run(&["sim-run", PROJECT, "Drivetrain Test", "empty", "6.2", "42"])?;
    if !(result["completed"] == true && result["failed_criteria"] == json!([])) {
        return Err(Error::Check(format!("starter route failed: {result}")));
    }
    let log = result["log_path"]
        .as_str()
        .ok_or(Error::Missing("missing recording path"))?;
    let inspection = run(&["inspect", log])?;
    let [session] = inspection["sessions"]
        .as_array()
        .ok_or(Error::Missing("missing sessions"))?
        .as_slice()
    else {
        return Err(Error::Check("expected one recorded session".into()));
    };
    let first = run(&["query", log, "0", "ROBOT_POSE", "0", "0", "0", "1"])?;
    if !(first["items"][0]["timestamp_us"] == 0) {
        return Err(Error::Check("replay has no starting pose at zero".into()));
    }
    let counts = session["record_counts"]
        .as_object()
        .ok_or(Error::Missing("missing record counts"))?;
    let integrity = session["recording_integrity"]
        .as_object()
        .ok_or(Error::Missing("missing integrity"))?;
    if !(session["errors"] == 0
        && session["recording_loss"] == json!({})
        && integrity.values().all(|count| count == 0)
        && ["MOTOR", "ROBOT_POSE", "IMU"].iter().all(|kind| {
            counts
                .get(*kind)
                .and_then(Value::as_u64)
                .is_some_and(|n| n > 0)
        })
        && !counts.keys().any(|kind| kind.starts_with("SIM_")))
    {
        return Err(Error::Check(format!(
            "incomplete or source-specific recording: {session}"
        )));
    }

    run(&["unpack", log, "original.log"])?;
    run(&["compact", "original.log", "archive.log"])?;
    run(&["unpack", "archive.log", "restored.log"])?;
    let raw = fs::read(folder.join("original.log"))?;
    if !(raw.starts_with(b"OZLOG\x05\xfb") && raw == fs::read(folder.join("restored.log"))?) {
        return Err(Error::Check("lossless storage changed OZLOG bytes".into()));
    }
    if !(run(&["inspect", "archive.log"])?["sessions"] == inspection["sessions"]) {
        return Err(Error::Check("replay changed after repacking".into()));
    }
    println!("Verified {} records", session["decoded_rows"]);

    let staged = run(&["build", PROJECT, "competition"])?;
    let id = staged["id"]
        .as_str()
        .ok_or(Error::Missing("missing build ID"))?;
    if !(staged["logging"] == false && staged["firmware"]["slot"] == 1) {
        return Err(Error::Check("wrong competition firmware settings".into()));
    }
    if !(run(&["builds", PROJECT])?
        .as_array()
        .ok_or(Error::Missing("missing builds"))?
        .contains(&staged))
    {
        return Err(Error::Check("staged build disappeared".into()));
    }
    if !(run(&["verify-build", PROJECT, id])? == staged) {
        return Err(Error::Check("staged firmware changed".into()));
    }
    let lock = folder.join(PROJECT).join("Cargo.lock");
    let pinned = fs::read(&lock)?;
    let logged = run(&["build", PROJECT, "logging"])?;
    if !(logged["logging"] == true && logged["id"] != id) {
        return Err(Error::Check(
            "logging build replaced competition firmware".into(),
        ));
    }
    if !(fs::read(lock)? == pinned && run(&["verify-build", PROJECT, id])? == staged) {
        return Err(Error::Check(
            "rebuilding changed the lockfile or a prior artifact".into(),
        ));
    }
    println!("Verified {} bytes of competition firmware", staged["bytes"]);
    Ok(())
}
