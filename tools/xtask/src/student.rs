//! Black-box release check. Only the installed CLI and its bundled SDK may be used.
use std::{fs, path::Path, process::Command};

use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};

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
            .with_context(|| format!("running {cli:?} {args:?}"))?;
        ensure!(
            output.status.success(),
            "{args:?} failed: {} {}",
            String::from_utf8_lossy(&output.stderr),
            String::from_utf8_lossy(&output.stdout)
        );
        let mut data: Value = serde_json::from_slice(&output.stdout)
            .with_context(|| format!("invalid response to {args:?}"))?;
        Ok(data.get_mut("result").context("missing CLI result")?.take())
    };

    let created = run(&["init", "New project", "Starter", "drivetrain"])?;
    fs::rename(folder.join("New project"), folder.join(PROJECT))?;
    let loaded = run(&["validate", PROJECT])?;
    ensure!(
        created["warnings"] == loaded["warnings"]
            && loaded["project"]["geometry_measured"] == true
            && loaded["project"]["name"] == "Starter",
        "starter changed after relocation: {loaded}"
    );

    // The first-run guide starts with driving. No firmware build may prepare the lockfile.
    let result = run(&["sim-run", PROJECT, "Drivetrain Test", "empty", "6.2", "42"])?;
    ensure!(
        result["completed"] == true && result["failed_criteria"] == json!([]),
        "starter route failed: {result}"
    );
    let log = result["log_path"]
        .as_str()
        .context("missing recording path")?;
    let inspection = run(&["inspect", log])?;
    let [session] = inspection["sessions"]
        .as_array()
        .context("missing sessions")?
        .as_slice()
    else {
        anyhow::bail!("expected one recorded session");
    };
    let first = run(&["query", log, "0", "ROBOT_POSE", "0", "0", "0", "1"])?;
    ensure!(
        first["items"][0]["timestamp_us"] == 0,
        "replay has no starting pose at zero"
    );
    let counts = session["record_counts"]
        .as_object()
        .context("missing record counts")?;
    let integrity = session["recording_integrity"]
        .as_object()
        .context("missing integrity")?;
    ensure!(
        session["errors"] == 0
            && session["recording_loss"] == json!({})
            && integrity.values().all(|count| count == 0)
            && ["MOTOR", "ROBOT_POSE", "IMU"].iter().all(|kind| counts
                .get(*kind)
                .and_then(Value::as_u64)
                .is_some_and(|n| n > 0))
            && !counts.keys().any(|kind| kind.starts_with("SIM_")),
        "incomplete or source-specific recording: {session}"
    );

    run(&["unpack", log, "original.log"])?;
    run(&["compact", "original.log", "archive.log"])?;
    run(&["unpack", "archive.log", "restored.log"])?;
    let raw = fs::read(folder.join("original.log"))?;
    ensure!(
        raw.starts_with(b"OZLOG\x05\xfb") && raw == fs::read(folder.join("restored.log"))?,
        "lossless storage changed OZLOG bytes"
    );
    ensure!(
        run(&["inspect", "archive.log"])?["sessions"] == inspection["sessions"],
        "replay changed after repacking"
    );
    println!("Verified {} records", session["decoded_rows"]);

    let staged = run(&["build", PROJECT, "competition"])?;
    let id = staged["id"].as_str().context("missing build ID")?;
    ensure!(
        staged["logging"] == false && staged["firmware"]["slot"] == 1,
        "wrong competition firmware settings"
    );
    ensure!(
        run(&["builds", PROJECT])?
            .as_array()
            .context("missing builds")?
            .contains(&staged),
        "staged build disappeared"
    );
    ensure!(
        run(&["verify-build", PROJECT, id])? == staged,
        "staged firmware changed"
    );
    let lock = folder.join(PROJECT).join("Cargo.lock");
    let pinned = fs::read(&lock)?;
    let logged = run(&["build", PROJECT, "logging"])?;
    ensure!(
        logged["logging"] == true && logged["id"] != id,
        "logging build replaced competition firmware"
    );
    ensure!(
        fs::read(lock)? == pinned && run(&["verify-build", PROJECT, id])? == staged,
        "rebuilding changed the lockfile or a prior artifact"
    );
    println!("Verified {} bytes of competition firmware", staged["bytes"]);
    Ok(())
}
