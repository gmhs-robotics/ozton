//! Host deployment using native `ozton-v5`. Upload always consumes a staged BIN, never invokes a build.
use std::{
    fs,
    io::{BufRead, BufReader, Read},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::{SystemTime, UNIX_EPOCH},
};

use fs2::FileExt;
use ozton_v5::{AfterUpload, ProgramIcon, UploadEvent, UploadOptions, UploadStrategy, V5Metadata};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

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
}

pub fn discover(root: &Path) -> Result<Firmware, String> {
    let raw = fs::read_to_string(root.join("Cargo.toml")).map_err(|e| e.to_string())?;
    let t: toml::Value = toml::from_str(&raw).map_err(|e| e.to_string())?;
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
        logging_available: t.get("features").and_then(|v| v.get("logging")).is_some(),
    })
}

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

fn git(root: &Path, args: &[&str]) -> Option<String> {
    let o = Command::new("git")
        .current_dir(root)
        .args(args)
        .output()
        .ok()?;
    o.status
        .success()
        .then(|| String::from_utf8_lossy(&o.stdout).trim().to_owned())
}

fn revision(root: &Path) -> (Option<String>, Option<bool>) {
    (
        git(root, &["rev-parse", "HEAD"]),
        git(root, &["status", "--porcelain", "--untracked-files=normal"]).map(|v| !v.is_empty()),
    )
}

fn hash(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

fn cache(root: &Path) -> PathBuf {
    root.join(".ozton").join("builds")
}

fn lock(path: &Path) -> Result<fs::File, String> {
    if let Some(p) = path.parent() {
        fs::create_dir_all(p).map_err(|e| e.to_string())?;
    }
    let f = fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(path)
        .map_err(|e| e.to_string())?;
    FileExt::try_lock_exclusive(&f)
        .map_err(|e| format!("Another operation may be running: {e}"))?;
    Ok(f)
}

fn upload_lock() -> Result<fs::File, String> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|p| PathBuf::from(p).join(".config")))
        .or_else(|| std::env::var_os("APPDATA").map(PathBuf::from))
        .ok_or("No user config directory for upload lock")?;
    lock(&base.join("ozton-hub/upload.lock"))
}

// Cargo updates progress with carriage returns, not newlines.
fn read_output(
    reader: &mut impl BufRead,
    mut emit: impl FnMut(String) -> bool,
) -> std::io::Result<()> {
    let mut line = Vec::new();
    loop {
        let buf = reader.fill_buf()?;
        if buf.is_empty() {
            if !line.is_empty() {
                emit(String::from_utf8_lossy(&line).into_owned());
            }
            return Ok(());
        }
        let end = buf.iter().position(|b| matches!(b, b'\r' | b'\n'));
        let n = end.unwrap_or(buf.len());
        line.extend_from_slice(&buf[..n]);
        reader.consume(n + usize::from(end.is_some()));
        if end.is_some() && !line.is_empty() {
            let value = String::from_utf8_lossy(&line).into_owned();
            line.clear();
            if !emit(value) {
                return Ok(());
            }
        }
    }
}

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

fn run(
    mut cmd: Command,
    cancel: Option<&Arc<AtomicBool>>,
    mut on_line: impl FnMut(bool, &str),
) -> Result<bool, String> {
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("Could not launch command: {e}"))?;
    let (tx, rx) = mpsc::channel();
    let stdout = child.stdout.take().ok_or("Missing stdout")?;
    let stderr = child.stderr.take().ok_or("Missing stderr")?;
    let a = tx.clone();
    let b = tx;
    let reader = |stream: Box<dyn Read + Send>, error: bool, tx: mpsc::Sender<(bool, String)>| {
        std::thread::spawn(move || {
            let mut r = BufReader::new(stream);
            let _ = read_output(&mut r, |line| tx.send((error, line)).is_ok());
        })
    };
    let r1 = reader(Box::new(stdout), false, a);
    let r2 = reader(Box::new(stderr), true, b);
    for (e, line) in rx {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            let _ = child.kill();
            let _ = child.wait();
            return Err("Operation cancelled".into());
        }
        on_line(e, &line);
    }
    let _ = r1.join();
    let _ = r2.join();
    Ok(child.wait().map_err(|e| e.to_string())?.success())
}

const TOOLCHAIN_FILE: &str = include_str!("../../../rust-toolchain.toml");

fn channel(source: &str) -> Result<String, String> {
    let t: toml::Value = toml::from_str(source).map_err(|e| e.to_string())?;
    t.get("toolchain")
        .and_then(|v| v.get("channel"))
        .and_then(|v| v.as_str())
        .map(str::to_owned)
        .ok_or("Missing toolchain.channel".into())
}

fn firmware_command(root: &Path, nix: bool) -> Result<(Command, String), String> {
    let pin = channel(TOOLCHAIN_FILE)?;
    for path in [
        root.join("rust-toolchain.toml"),
        root.join("../ozton/rust-toolchain.toml"),
    ] {
        if path.is_file() {
            let actual = channel(&fs::read_to_string(&path).map_err(|e| e.to_string())?)?;
            if actual != pin {
                return Err(format!(
                    "{} pins {actual}; this Hub uses {pin}. Update the project and Hub together.",
                    path.display()
                ));
            }
        }
    }
    let mut cmd = if nix {
        let mut c = Command::new("nix");
        c.args(["develop", ".", "-c", "cargo"]);
        c
    } else if Command::new("rustup")
        .arg("--version")
        .output()
        .is_ok_and(|o| o.status.success())
    {
        let mut c = Command::new("rustup");
        c.args(["run", &pin, "cargo"]);
        c
    } else if std::env::var_os("IN_NIX_SHELL").is_some() {
        Command::new("cargo")
    } else {
        return Err(format!(
            "No rustup or Nix toolchain found; firmware requires {pin}. Launch Hub using its Nix app or install the pinned Rust toolchain."
        ));
    };
    for key in [
        "RUSTUP_TOOLCHAIN",
        "RUSTC",
        "RUSTDOC",
        "CARGO",
        "CARGO_BUILD_TARGET",
        "CARGO_ENCODED_RUSTFLAGS",
        "RUSTFLAGS",
        "RUSTC_WRAPPER",
        "RUSTC_WORKSPACE_WRAPPER",
    ] {
        cmd.env_remove(key);
    }
    cmd.current_dir(root);
    Ok((cmd, pin))
}

pub fn build(
    root: &Path,
    logging: bool,
    nix: bool,
    log: impl FnMut(&str),
) -> Result<Artifact, String> {
    build_cancellable(root, logging, nix, None, log)
}

pub fn build_cancellable(
    root: &Path,
    logging: bool,
    nix: bool,
    cancel: Option<Arc<AtomicBool>>,
    mut log: impl FnMut(&str),
) -> Result<Artifact, String> {
    let root = root.canonicalize().map_err(|e| e.to_string())?;
    let f = discover(&root)?;
    if logging && !f.logging_available {
        return Err("This Cargo package has no logging feature".into());
    }
    fs::create_dir_all(root.join(".ozton")).map_err(|e| e.to_string())?;
    let ignore = root.join(".ozton/.gitignore");
    if !ignore.exists() {
        use std::io::Write;
        match fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&ignore)
        {
            Ok(mut f) => f.write_all(b"*\n").map_err(|e| e.to_string())?,
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e.to_string()),
        }
    }
    let _guard = lock(&root.join(".ozton/build.lock"))?;
    let description = ozton_sim_core::project_description_path(&root);
    if description.is_file() {
        ozton_sim_core::load_project_description(&root).map_err(|e| e.to_string())?;
        log(&format!(
            "Validated configuration: {}",
            description.display()
        ));
    }
    let (source_revision, source_dirty) = revision(&root);
    let (ozton_revision, ozton_dirty) = revision(&root.join("../ozton"));
    let (mut cmd, pin) = firmware_command(&root, nix)?;
    log(&format!("Building with Ozton toolchain {pin}"));
    cmd.current_dir(&root).args([
        "build",
        "--package",
        &f.package,
        "--bin",
        &f.binary,
        "--target",
        "thumbv7a-vex-v5",
        "--release",
        "--locked",
        "--no-default-features",
        "--message-format=json-render-diagnostics",
    ]);
    cmd.env("CARGO_TERM_PROGRESS_WHEN", "always")
        .env("CARGO_TERM_PROGRESS_WIDTH", "100")
        .env("CARGO_TERM_COLOR", "never");
    if logging {
        cmd.args(["--features", "logging"]);
    }
    let mut elf = None;
    let mut ambiguous = false;
    let ok = run(cmd, cancel.as_ref(), |err, line| {
        if !err {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(line) {
                if v["reason"] == "compiler-artifact" {
                    log(&format!(
                        "Cargo artifact: {} ({})",
                        v["package_id"].as_str().unwrap_or("?"),
                        if v["fresh"].as_bool() == Some(true) {
                            "cached"
                        } else {
                            "built"
                        }
                    ));
                }
                if v["reason"] == "compiler-artifact"
                    && v["target"]["name"] == f.binary
                    && v["target"]["kind"]
                        .as_array()
                        .is_some_and(|a| a.iter().any(|v| v == "bin"))
                {
                    if let Some(path) = v["executable"].as_str() {
                        let p = PathBuf::from(path);
                        if elf.as_ref().is_some_and(|old| old != &p) {
                            ambiguous = true;
                        }
                        elf = Some(p);
                    }
                }
                if let Some(rendered) = v["message"]["rendered"].as_str() {
                    log(rendered);
                }
                return;
            }
        }
        log(line);
    })?;
    if !ok {
        return Err("Release build failed. No new upload artifact was staged.".into());
    }
    log("Cargo build finished");
    if ambiguous {
        return Err("Multiple executable paths returned; refusing ambiguous build".into());
    }
    let elf = elf.ok_or("Cargo did not report the requested executable")?;
    let bytes =
        ozton_v5::objcopy(&fs::read(elf).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let sha256 = hash(&bytes);
    let time = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_millis() as u64;
    let id = format!("{time}-{}", &sha256[..16]);
    let artifact = Artifact {
        schema_version: 1,
        id: id.clone(),
        created_unix_ms: time,
        firmware: f,
        logging,
        bytes: bytes.len() as u64,
        sha256,
        source_revision,
        source_dirty,
        ozton_revision,
        ozton_dirty,
    };
    fs::create_dir_all(cache(&root)).map_err(|e| e.to_string())?;
    let tmp = tempfile::tempdir_in(cache(&root)).map_err(|e| e.to_string())?;
    fs::write(tmp.path().join("firmware.bin"), bytes).map_err(|e| e.to_string())?;
    serde_json::to_writer_pretty(
        fs::File::create(tmp.path().join("artifact.json")).map_err(|e| e.to_string())?,
        &artifact,
    )
    .map_err(|e| e.to_string())?;
    let dest = cache(&root).join(&id);
    if dest.exists() {
        return Err("Artifact ID collision".into());
    }
    fs::rename(tmp.path(), &dest).map_err(|e| e.to_string())?;
    log(&format!(
        "Staged {} bytes, SHA-256 {}",
        artifact.bytes, artifact.sha256
    ));
    Ok(artifact)
}

fn directory(root: &Path, id: &str) -> Result<PathBuf, String> {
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

pub fn upload(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    upload_with_after(root, id, slot, cold, "none", log)
}

pub fn upload_with_after(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    upload_with_events(root, id, slot, cold, after, None, |_| {}, log)
}

#[allow(clippy::too_many_arguments)]
pub fn upload_with_events(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    cancel: Option<Arc<AtomicBool>>,
    mut on_event: impl FnMut(UploadEvent) + Send,
    mut log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    if !(1..=8).contains(&slot) {
        return Err("Slot must be 1–8".into());
    }
    let after_action = match after {
        "none" => AfterUpload::None,
        "run" => AfterUpload::Run,
        "screen" => AfterUpload::ShowScreen,
        _ => return Err("Invalid after-upload action".into()),
    };
    let root = root.canonicalize().map_err(|e| e.to_string())?;
    let _guard = upload_lock()?;
    let a = verify(&root, id)?;
    let artifact_dir = directory(&root, id)?;
    let transfer_dir = root.join(".ozton/transfer");
    fs::create_dir_all(&transfer_dir).map_err(|e| e.to_string())?;
    let bytes = fs::read(artifact_dir.join("firmware.bin")).map_err(|e| e.to_string())?;
    if hash(&bytes) != a.sha256 {
        return Err("Firmware changed after verification".into());
    }
    let transfer_bin = transfer_dir.join("firmware.bin");
    fs::write(&transfer_bin, &bytes).map_err(|e| e.to_string())?;

    let meta = V5Metadata {
        slot,
        name: a.firmware.name.clone(),
        description: a.firmware.description.clone(),
        icon: ProgramIcon::from_slug(&a.firmware.icon),
        program_type: "vexide".to_owned(),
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
        retries: 2,
    };

    log(&format!("Uploading staged {} to slot {slot}", a.id));
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    let summary = rt
        .block_on(ozton_v5::upload_program(
            None,
            &transfer_bin,
            &opts,
            cancel,
            |ev| {
                if let Some(note) = &ev.note {
                    log(note);
                }
                on_event(ev);
            },
        ))
        .map_err(|e| e.to_string())?;

    log(&format!(
        "Upload complete ({} bytes in {:.1}s on {}{})",
        summary.bytes_uploaded,
        summary.elapsed.as_secs_f64(),
        summary.port,
        if after_action == AfterUpload::Run {
            "; program started"
        } else {
            ""
        }
    ));
    Ok(a)
}

pub fn run_slot(slot: u8) -> Result<String, String> {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    rt.block_on(ozton_v5::run_slot_over_usb(None, slot))
        .map_err(|e| e.to_string())
}

pub fn stop_slot(slot: u8) -> Result<String, String> {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    rt.block_on(ozton_v5::stop_slot_over_usb(None, slot))
        .map_err(|e| e.to_string())
}

#[cfg(test)]
mod output_tests {
    use super::*;

    #[test]
    fn carriage_return_progress_is_streamed() {
        let mut input = BufReader::with_capacity(3, &b"one\rtwo\r\nthree\nfour"[..]);
        let mut rows = Vec::new();
        read_output(&mut input, |line| {
            rows.push(line);
            true
        })
        .unwrap();
        assert_eq!(rows, ["one", "two", "three", "four"]);
    }

    #[test]
    fn parses_only_valid_cargo_counts() {
        assert_eq!(
            cargo_progress("    Building [====>    ] 17/42: ozton"),
            Some((17, 42))
        );
        assert_eq!(
            cargo_progress("\x1b[K    Building [==] 42/42"),
            Some((42, 42))
        );
        assert_eq!(cargo_progress("Building [=] 7/2"), None);
        assert_eq!(cargo_progress("Building [=] 0/0"), None);
    }
}
