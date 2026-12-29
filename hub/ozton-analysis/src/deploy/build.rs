use cargo_metadata::{Message, TargetKind};

use super::*;

fn ensure_lockfile(
    root: &Path,
    cancel: Option<&CancellationToken>,
    log: &mut impl FnMut(&str),
) -> Result<(), crate::AnalysisError> {
    if root.join("Cargo.lock").is_file() {
        return Ok(());
    }
    let (mut locate, _) = firmware_command(root)?;
    locate.args(["locate-project", "--workspace", "--message-format", "plain"]);
    let manifest = query_cargo(locate, cancel, &mut *log)?;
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

pub fn build(
    root: &Path,
    logging: bool,
    log: impl FnMut(&str),
) -> Result<Artifact, crate::AnalysisError> {
    build_cancellable(root, logging, None, log)
}

pub fn build_cancellable(
    root: &Path,
    logging: bool,
    cancel: Option<CancellationToken>,
    log: impl FnMut(&str),
) -> Result<Artifact, crate::AnalysisError> {
    build_with_features(root, logging, &[], cancel, log)
}

pub fn build_with_features(
    root: &Path,
    logging: bool,
    features: &[String],
    cancel: Option<CancellationToken>,
    mut log: impl FnMut(&str),
) -> Result<Artifact, crate::AnalysisError> {
    let root = root.canonicalize()?;
    let f = discover(&root)?;
    if logging && !f.logging_available {
        return Err("This Cargo package has no logging feature".into());
    }
    for feature in features {
        if feature == "logging" || !f.features.contains(feature) {
            return Err(format!("Invalid additional firmware feature: {feature}").into());
        }
    }
    fs::create_dir_all(root.join(".ozton"))?;
    let ignore = root.join(".ozton/.gitignore");
    if !ignore.exists() {
        use std::io::Write;
        match fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&ignore)
        {
            Ok(mut f) => f.write_all(b"*\n")?,
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e.into()),
        }
    }
    let _guard = build_lock(&root)?;
    let description = ozton_robot_model::project_description_path(&root);
    if description.is_file() {
        ozton_robot_model::load_project_description(&root)?;
        log(&format!(
            "Validated configuration: {}",
            description.display()
        ));
    }
    let (source_revision, source_dirty) = revision(&root);
    let (ozton_revision, ozton_dirty) = if crate::project::sdk::package(&root).is_some() {
        // A bundled SDK is part of the project, not a separate Git checkout.
        (None, None)
    } else {
        revision(&root.join("../ozton"))
    };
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
    for feature in features {
        cmd.args(["--features", feature]);
    }
    let mut elf = None;
    let mut ambiguous = false;
    let mut channels = Vec::new();
    let ok = run(cmd, cancel.as_ref(), |err, line| {
        if err {
            log(line);
            return;
        }
        match serde_json::from_str::<Message>(line) {
            Ok(Message::CompilerArtifact(built)) => {
                log(&format!(
                    "Cargo artifact: {} ({})",
                    built.package_id,
                    if built.fresh { "cached" } else { "built" }
                ));
                // Record the dependency features Cargo actually unified, including
                // channels selected through an application-defined preset.
                if built.target.name == "ozton"
                    && built.target.kind.contains(&TargetKind::Lib)
                    && built
                        .filenames
                        .iter()
                        .any(|path| path.components().any(|c| c.as_str() == "thumbv7a-vex-v5"))
                {
                    channels.extend(
                        built
                            .features
                            .iter()
                            .filter(|name| name.starts_with("log-"))
                            .map(|name| format!("ozton/{name}")),
                    );
                }
                if let Some(path) = built.executable.filter(|_| {
                    built.target.name == f.binary && built.target.kind.contains(&TargetKind::Bin)
                }) {
                    let path = (path.into_std_path_buf(), built.features);
                    if elf.as_ref().is_some_and(|old| old != &path) {
                        ambiguous = true;
                    }
                    elf = Some(path);
                }
            }
            Ok(Message::CompilerMessage(diagnostic)) => {
                if let Some(rendered) = diagnostic.message.rendered {
                    log(&rendered);
                }
            }
            Ok(_) => {}
            Err(_) => log(line),
        }
    })?;
    if !ok {
        return Err("Release build failed. No new upload artifact was staged.".into());
    }
    log("Cargo build finished");
    if ambiguous {
        return Err("Multiple executable paths returned; refusing ambiguous build".into());
    }
    let (elf, mut enabled_features) = elf.ok_or("Cargo did not report the requested executable")?;
    let logging =
        !channels.is_empty() || enabled_features.iter().any(|feature| feature == "logging");
    enabled_features.extend(channels);
    enabled_features.sort_unstable();
    enabled_features.dedup();
    let bytes = ozton_v5::objcopy(&fs::read(elf)?)?;
    let sha256 = hash(&bytes);
    let time = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis() as u64;
    let base_id = make_build_id(time, logging, source_revision.as_deref(), &sha256);
    fs::create_dir_all(cache(&root))?;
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
        enabled_features,
        bytes: bytes.len() as u64,
        sha256,
        source_revision,
        source_dirty,
        ozton_revision,
        ozton_dirty,
    };
    let tmp = tempfile::tempdir_in(cache(&root))?;
    fs::write(tmp.path().join("firmware.bin"), bytes)?;
    serde_json::to_writer_pretty(
        fs::File::create(tmp.path().join("artifact.json"))?,
        &artifact,
    )?;
    let dest = cache(&root).join(&id);
    if dest.exists() {
        return Err("Artifact ID collision".into());
    }
    fs::rename(tmp.path(), &dest)?;
    log(&format!(
        "Staged {} bytes, SHA-256 {}",
        artifact.bytes, artifact.sha256
    ));
    Ok(artifact)
}
