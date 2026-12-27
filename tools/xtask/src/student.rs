//! Exercise the installed Ozton MCP frontend and verify the shared firmware pipeline.
use std::{fs, path::Path, process::Command};

use ozton_analysis::{deploy, log};
use serde_json::{Value, json};

use crate::error::{Error, Result};

const PROJECT: &str = "Student Robot";

pub fn verify(binary: &Path, folder: &Path, init_only: bool) -> Result<()> {
    let folder = std::path::absolute(folder)?;
    let mut command = Command::new(std::path::absolute(binary)?);
    command
        .args([
            "--mcp",
            "--mcp-standalone",
            "true",
            "--mcp-read-only",
            "false",
        ])
        .current_dir(&folder)
        .env_remove("OZTON_FIRMWARE_PATH")
        .env_remove("OZTON_SIM_SDK_PATH")
        .env_remove("CARGO_TARGET_DIR")
        .env("OZTON_RUNTIME_DIR", folder.join("runtime"));
    let host = crate::mcp::TestHost::start(&mut command)?;
    let mut client = host.connect()?;
    let mut run = |name: &str, arguments: Value| -> Result<Value> {
        Ok(client.call(name, arguments)?["result"].take())
    };
    let created = run(
        "init",
        json!({"directory":"New project","name":"Starter","template":"drivetrain"}),
    )?;
    fs::rename(folder.join("New project"), folder.join(PROJECT))?;
    let loaded = run("validate", json!({"robot_json":PROJECT}))?;
    if !(created["warnings"] == loaded["warnings"]
        && loaded["project"]["geometry_measured"] == true
        && loaded["project"]["name"] == "Starter")
    {
        return Err(Error::Check(format!(
            "starter changed after relocation: {loaded}"
        )));
    }

    if init_only {
        return Ok(());
    }
    // The first-run guide starts with driving. No firmware build may prepare the lockfile.
    let result = run(
        "sim_run",
        json!({"directory":PROJECT,"route":"Drivetrain Test","field":"empty","duration_s":6.2,"seed":42}),
    )?;
    if !(result["completed"] == true && result["failed_criteria"] == json!([])) {
        return Err(Error::Check(format!("starter route failed: {result}")));
    }
    let log = result["log_path"]
        .as_str()
        .ok_or(Error::Missing("missing recording path"))?;
    let inspection = run("inspect", json!({"log":log}))?;
    let [session] = inspection["sessions"]
        .as_array()
        .ok_or(Error::Missing("missing sessions"))?
        .as_slice()
    else {
        return Err(Error::Check("expected one recorded session".into()));
    };
    let first = run(
        "query",
        json!({"log":log,"session":0,"kind":"ROBOT_POSE","start_s":0,"end_s":0,"offset":0,"limit":1}),
    )?;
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

    log::convert(Path::new(log), &folder.join("original.log"), false)?;
    log::convert(
        &folder.join("original.log"),
        &folder.join("archive.log"),
        true,
    )?;
    log::convert(
        &folder.join("archive.log"),
        &folder.join("restored.log"),
        false,
    )?;
    let raw = fs::read(folder.join("original.log"))?;
    if !(raw.starts_with(b"OZLOG\x05\xfb") && raw == fs::read(folder.join("restored.log"))?) {
        return Err(Error::Check("lossless storage changed OZLOG bytes".into()));
    }
    if !(run("inspect", json!({"log":"archive.log"}))?["sessions"] == inspection["sessions"]) {
        return Err(Error::Check("replay changed after repacking".into()));
    }
    println!("Verified {} records", session["decoded_rows"]);

    let build = |logging| -> Result<Value> {
        let artifact = deploy::build(&folder.join(PROJECT), logging, |msg| eprintln!("{msg}"))
            .map_err(|e| Error::Check(e.to_string()))?;
        Ok(json!(artifact))
    };
    let staged = build(false)?;
    let id = staged["id"]
        .as_str()
        .ok_or(Error::Missing("missing build ID"))?;
    if !(staged["logging"] == false && staged["firmware"]["slot"] == 1) {
        return Err(Error::Check("wrong competition firmware settings".into()));
    }
    if !(run("builds", json!({"directory":PROJECT}))?
        .as_array()
        .ok_or(Error::Missing("missing builds"))?
        .contains(&staged))
    {
        return Err(Error::Check("staged build disappeared".into()));
    }
    if !(run("verify_build", json!({"directory":PROJECT,"id":id}))? == staged) {
        return Err(Error::Check("staged firmware changed".into()));
    }
    let lock = folder.join(PROJECT).join("Cargo.lock");
    let pinned = fs::read(&lock)?;
    let logged = build(true)?;
    if !(logged["logging"] == true && logged["id"] != id) {
        return Err(Error::Check(
            "logging build replaced competition firmware".into(),
        ));
    }
    if !(fs::read(lock)? == pinned
        && run("verify_build", json!({"directory":PROJECT,"id":id}))? == staged)
    {
        return Err(Error::Check(
            "rebuilding changed the lockfile or a prior artifact".into(),
        ));
    }
    println!("Verified {} bytes of competition firmware", staged["bytes"]);
    Ok(())
}
