use super::*;

const TOOLCHAIN_FILE: &str = include_str!("../../../../rust-toolchain.toml");

fn channel(source: &str) -> Result<String, String> {
    let t: toml::Value = toml::from_str(source).map_err(|e| e.to_string())?;
    t.get("toolchain")
        .and_then(|v| v.get("channel"))
        .and_then(|v| v.as_str())
        .map(str::to_owned)
        .ok_or("Missing toolchain.channel".into())
}

fn firmware_command(root: &Path) -> Result<(Command, String), String> {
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
    // The rustup proxy reads the project's pin and installs its requested
    // components (including rust-src) on the first build.
    let mut cmd = if root.join("rust-toolchain.toml").is_file() {
        cargo_command()
    } else if tools::rustup()
        .arg("--version")
        .output()
        .is_ok_and(|o| o.status.success())
    {
        let mut c = tools::rustup();
        c.args(["run", &pin, "cargo"]);
        c
    } else if cargo_command()
        .arg("--version")
        .output()
        .is_ok_and(|o| o.status.success())
    {
        cargo_command()
    } else {
        return Err(format!(
            "No Rust toolchain found; firmware requires {pin}. Install rustup and the pinned Rust toolchain."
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

fn ensure_lockfile(
    root: &Path,
    cancel: Option<&Arc<AtomicBool>>,
    log: &mut impl FnMut(&str),
) -> Result<(), String> {
    if root.join("Cargo.lock").is_file() {
        return Ok(());
    }
    let (mut locate, _) = firmware_command(root)?;
    let output = locate
        .args(["locate-project", "--workspace", "--message-format", "plain"])
        .output()
        .map_err(|e| {
            format!("Cannot run Cargo. Install Rust from https://rustup.rs and reopen Hub. {e}")
        })?;
    if !output.status.success() {
        return Err(String::from_utf8_lossy(&output.stderr).trim().to_owned());
    }
    let manifest = std::str::from_utf8(&output.stdout).map_err(|e| e.to_string())?;
    if Path::new(manifest.trim())
        .with_file_name("Cargo.lock")
        .is_file()
    {
        return Ok(());
    }
    let (mut generate, _) = firmware_command(root)?;
    generate.arg("generate-lockfile");
    log("Resolving firmware dependencies and creating Cargo.lock");
    if !run(generate, cancel, |_, line| log(line))? {
        return Err("Could not create the firmware Cargo.lock".into());
    }
    Ok(())
}

pub fn build(root: &Path, logging: bool, log: impl FnMut(&str)) -> Result<Artifact, String> {
    build_cancellable(root, logging, None, log)
}

pub fn build_cancellable(
    root: &Path,
    logging: bool,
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
    let (mut cmd, pin) = firmware_command(&root)?;
    log(&format!("Building with Ozton toolchain {pin}"));
    ensure_lockfile(&root, cancel.as_ref(), &mut log)?;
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
    let base_id = make_build_id(time, logging, source_revision.as_deref(), &sha256);
    fs::create_dir_all(cache(&root)).map_err(|e| e.to_string())?;
    let id = if cache(&root).join(&base_id).exists() {
        format!("{base_id}-{:03}", time % 1000)
    } else {
        base_id
    };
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
