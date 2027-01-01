//! Host deployment using native `ozton-v5`. Upload always consumes a staged BIN, never invokes a build.
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
    time::{SystemTime, UNIX_EPOCH},
};

pub use ozton_v5::CancellationToken;
use ozton_v5::{AfterUpload, ProgramIcon, UploadEvent, UploadOptions, UploadStrategy, V5Metadata};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

mod tools {
    //! Steam and desktop launchers can omit user-installed tools from PATH.
    //! Keep the invoking environment first (in particular an active Nix shell).
    use std::{env, path::PathBuf, process::Command};

    pub fn host_command(name: &str) -> Command {
        let binary = format!("{name}{}", env::consts::EXE_SUFFIX);
        let mut dirs: Vec<_> = env::split_paths(&env::var_os("PATH").unwrap_or_default())
            .filter(|dir| dir.is_absolute())
            .collect();
        if let Some(home) = env::home_dir() {
            #[cfg(unix)]
            dirs.extend([
                home.join(".nix-profile/bin"),
                home.join(".local/state/nix/profile/bin"),
                PathBuf::from("/nix/var/nix/profiles/default/bin"),
                home.join(".local/bin"),
            ]);
            dirs.push(
                env::var_os("CARGO_HOME")
                    .map_or_else(|| home.join(".cargo"), PathBuf::from)
                    .join("bin"),
            );
        }
        dirs.retain(|p| p.is_absolute());
        let mut command = Command::new(
            dirs.iter()
                .map(|p| p.join(&binary))
                .find(|p| p.is_file())
                .unwrap_or_else(|| PathBuf::from(name)),
        );
        if let Ok(path) = env::join_paths(dirs) {
            command.env("PATH", path);
        }
        command
    }

    pub fn cargo_command() -> Command {
        host_command("cargo")
    }

    pub(super) fn rustup() -> Command {
        host_command("rustup")
    }
}
pub use tools::{cargo_command, host_command};
mod discovery;
pub use discovery::{discover, discover_cancellable, read_firmware, Firmware};
mod process {
    use super::*;

    /// Actual counts printed by Cargo's progress renderer.
    pub fn cargo_progress(line: &str) -> Option<(u32, u32)> {
        let (_, tail) = line.split_once("Building [")?;
        let (_, tail) = tail.split_once(']')?;
        let counts = tail.split_whitespace().next()?.trim_end_matches(':');
        let (done, total) = counts.split_once('/')?;
        let done = done.parse().ok()?;
        let total = total.parse().ok()?;
        (total > 0 && done <= total).then_some((done, total))
    }

    pub const CARGO_MISSING: &str =
        "Cannot find Cargo. Install Rust from https://rustup.rs and reopen Hub.";

    pub fn run(
        cmd: Command,
        cancel: Option<&CancellationToken>,
        on_line: impl FnMut(bool, &str),
    ) -> Result<bool, crate::AnalysisError> {
        let tool = PathBuf::from(cmd.get_program());
        Ok(crate::io_runtime()?
            .block_on(ozton_v5::process::run(cmd.into(), cancel, on_line))
            .map(|status| status.success())
            .map_err(|error| match error {
                ozton_v5::V5Error::Cancelled => "Operation cancelled".into(),
                ozton_v5::V5Error::Io(e)
                    if e.kind() == std::io::ErrorKind::NotFound
                        && tool.file_stem().is_some_and(|stem| stem == "cargo") =>
                {
                    CARGO_MISSING.into()
                }
                e => format!("Could not run {}: {e}", tool.display()),
            })?)
    }

    /// Even "cargo --version" may start a toolchain download on a fresh machine.
    /// Stream rustup diagnostics and keep cancellation active while reading the result.
    pub fn query_cargo(
        command: Command,
        cancel: Option<&CancellationToken>,
        mut log: impl FnMut(&str),
    ) -> Result<String, crate::AnalysisError> {
        let mut result = String::new();
        let mut diagnostic = String::new();
        let success = run(command, cancel, |err, line| {
            if err {
                log(line);
                diagnostic.clear();
                diagnostic.push_str(line);
            } else {
                result.push_str(line);
            }
        })?;
        if success && !result.is_empty() {
            Ok(result)
        } else if !diagnostic.is_empty() {
            Err(diagnostic.into())
        } else {
            Err("Cargo did not return a result".into())
        }
    }
}
use process::run;
pub use process::{cargo_progress, query_cargo, run as run_streaming, CARGO_MISSING};
mod build;
mod toolchain;
pub use build::{
    build, build_cancellable, build_commit, build_with_features, history, BuildRevisions,
};
pub(crate) use toolchain::firmware_command;
fn git(root: &Path, args: &[&str]) -> Option<String> {
    let o = host_command("git")
        .current_dir(root)
        .args(args)
        .output()
        .ok()?;
    o.status
        .success()
        .then(|| String::from_utf8_lossy(&o.stdout).trim().to_owned())
}

pub(crate) fn revision(root: &Path) -> (Option<String>, Option<bool>) {
    (
        git(root, &["rev-parse", "HEAD"]),
        git(root, &["status", "--porcelain", "--untracked-files=normal"]).map(|v| !v.is_empty()),
    )
}

fn hash(bytes: &[u8]) -> String {
    hex::encode(Sha256::digest(bytes))
}

fn cache(root: &Path) -> PathBuf {
    root.join(".ozton").join("builds")
}

pub(crate) fn build_lock(root: &Path) -> Result<fs::File, crate::AnalysisError> {
    lock(&root.join(".ozton/build.lock"))
}

fn lock(path: &Path) -> Result<fs::File, crate::AnalysisError> {
    if let Some(p) = path.parent() {
        fs::create_dir_all(p)?;
    }
    let f = fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(path)?;
    f.try_lock()
        .map_err(|e| format!("Another operation may be running: {e}"))?;
    Ok(f)
}

fn upload_lock() -> Result<fs::File, crate::AnalysisError> {
    let base =
        crate::paths::user_settings_dir().ok_or("No user config directory for upload lock")?;
    lock(&base.join("upload.lock"))
}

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
    #[serde(default)]
    pub robot_sha256: Option<String>,
    pub source_revision: Option<String>,
    pub source_dirty: Option<bool>,
    pub ozton_revision: Option<String>,
    pub ozton_dirty: Option<bool>,
}

fn directory(root: &Path, id: &str) -> Result<PathBuf, crate::AnalysisError> {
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
fn format_utc_stamp(unix_ms: u64) -> String {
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
fn make_build_id(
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

pub fn upload(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, crate::AnalysisError> {
    upload_with_after(root, id, slot, cold, "none", log)
}

pub fn upload_with_after(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, crate::AnalysisError> {
    upload_with_events(root, id, slot, cold, after, None, |_| {}, log)
}

#[allow(clippy::too_many_arguments)]
pub fn upload_with_events(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    cancel: Option<CancellationToken>,
    on_event: impl FnMut(UploadEvent) + Send,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, crate::AnalysisError> {
    upload_to_with_events(root, id, slot, cold, after, None, cancel, on_event, log)
}

#[allow(clippy::too_many_arguments)]
pub fn upload_to_with_events(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    port: Option<&str>,
    cancel: Option<CancellationToken>,
    mut on_event: impl FnMut(UploadEvent) + Send,
    mut log: impl FnMut(&str) + Send,
) -> Result<Artifact, crate::AnalysisError> {
    if !(1..=8).contains(&slot) {
        return Err("Slot must be 1–8".into());
    }
    let after_action = match after {
        "none" => AfterUpload::None,
        "run" => AfterUpload::Run,
        "screen" => AfterUpload::ShowScreen,
        _ => return Err("Invalid after-upload action".into()),
    };
    let root = root.canonicalize()?;
    let _guard = upload_lock()?;
    let a = verify(&root, id)?;
    let artifact_dir = directory(&root, id)?;
    let transfer_dir = root.join(".ozton/transfer");
    fs::create_dir_all(&transfer_dir)?;
    let bytes = fs::read(artifact_dir.join("firmware.bin"))?;
    if hash(&bytes) != a.sha256 {
        return Err("Firmware changed after verification".into());
    }
    let transfer_bin = transfer_dir.join("firmware.bin");
    fs::write(&transfer_bin, &bytes)?;

    let meta = V5Metadata {
        slot,
        name: a.firmware.name.clone(),
        description: a.firmware.description.clone(),
        icon: ProgramIcon::from_slug(&a.firmware.icon),
        program_type: "Rust".to_owned(),
        compress: a.firmware.compress,
        upload_strategy: if a.firmware.differential {
            UploadStrategy::Differential
        } else {
            UploadStrategy::Monolith
        },
    };
    let opts = UploadOptions {
        metadata: meta,
        after: after_action,
        cold,
    };

    log(&format!("Uploading staged {} to slot {slot}", a.id));
    let rt = crate::io_runtime()?;
    let summary = rt.block_on(ozton_v5::upload_program(
        port,
        &transfer_bin,
        &opts,
        cancel,
        |ev| {
            if let Some(note) = &ev.note {
                log(note);
            }
            on_event(ev);
        },
    ))?;

    log(&format!(
        "Upload complete ({} bytes in {:.1}s on {}{})",
        summary.bytes_uploaded,
        summary.elapsed.as_secs_f64(),
        summary.port,
        if after_action == AfterUpload::Run {
            "; start requested"
        } else {
            ""
        }
    ));
    Ok(a)
}

pub fn run_slot(slot: u8) -> Result<String, crate::AnalysisError> {
    run_slot_on(None, slot)
}

pub fn run_slot_on(port: Option<&str>, slot: u8) -> Result<String, crate::AnalysisError> {
    let rt = crate::io_runtime()?;
    Ok(rt.block_on(ozton_v5::run_slot_over_usb(port, slot))?)
}

pub fn stop_slot(slot: u8) -> Result<String, crate::AnalysisError> {
    stop_slot_on(None, slot)
}

pub fn stop_slot_on(port: Option<&str>, slot: u8) -> Result<String, crate::AnalysisError> {
    let rt = crate::io_runtime()?;
    Ok(rt.block_on(ozton_v5::stop_slot_over_usb(port, slot))?)
}

pub fn erase_slot(slot: u8) -> Result<String, crate::AnalysisError> {
    erase_slot_on(None, slot)
}

pub fn erase_slot_on(port: Option<&str>, slot: u8) -> Result<String, crate::AnalysisError> {
    let _guard = upload_lock()?;
    let rt = crate::io_runtime()?;
    Ok(rt.block_on(ozton_v5::erase_slot_over_usb(port, slot))?)
}
