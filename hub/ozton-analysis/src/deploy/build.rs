use ozton_v5::build::{compile, BuildOptions, CargoEvent};

use super::*;

/// Use the same revision snapshot for a staged manifest and the firmware's BUILD row.
pub struct BuildRevisions {
    source_revision: Option<String>,
    source_dirty: Option<bool>,
    ozton_revision: Option<String>,
    ozton_dirty: Option<bool>,
}

impl BuildRevisions {
    pub fn capture(root: &Path) -> Self {
        let (source_revision, source_dirty) = revision(root);
        // Never attribute a bundled SDK or registry dependency to an unrelated checkout.
        let (ozton_revision, ozton_dirty) = fs::read_to_string(root.join("Cargo.toml"))
            .ok()
            .and_then(|text| toml::from_str::<toml::Table>(&text).ok())
            .and_then(|manifest| {
                let (_, path) = discovery::sdk_paths(&manifest).next()?;
                root.join(path).canonicalize().ok()
            })
            .filter(|path| !path.starts_with(root))
            .map(|path| revision(&path))
            .unwrap_or_default();
        Self {
            source_revision,
            source_dirty,
            ozton_revision,
            ozton_dirty,
        }
    }

    pub fn configure_release(&self, command: &mut Command, target: &str) {
        let tree = |dirty| match dirty {
            Some(true) => "dirty",
            Some(false) => "clean",
            None => "unknown",
        };
        command
            .env(
                "OZTON_APP_COMMIT",
                self.source_revision.as_deref().unwrap_or("unknown"),
            )
            .env("OZTON_APP_TREE", tree(self.source_dirty))
            .env(
                "OZTON_COMMIT",
                self.ozton_revision.as_deref().unwrap_or("unknown"),
            )
            .env("OZTON_TREE", tree(self.ozton_dirty))
            .env("OZTON_APP_BUILD_PROFILE", "release")
            .env("OZTON_APP_BUILD_TARGET", target);
    }
}

#[test]
fn release_uses_the_captured_revisions_even_with_inherited_metadata() {
    let mut command = Command::new("cargo");
    command.env("OZTON_COMMIT", "unrelated");
    BuildRevisions {
        source_revision: Some("abc123".into()),
        source_dirty: Some(true),
        ozton_revision: None,
        ozton_dirty: None,
    }
    .configure_release(&mut command, "test-host");
    let value = |key: &str| {
        command
            .get_envs()
            .find(|(name, _)| *name == key)
            .and_then(|(_, value)| value?.to_str())
    };
    assert_eq!(value("OZTON_APP_COMMIT"), Some("abc123"));
    assert_eq!(value("OZTON_APP_TREE"), Some("dirty"));
    assert_eq!(value("OZTON_COMMIT"), Some("unknown"));
    assert_eq!(value("OZTON_TREE"), Some("unknown"));
    assert_eq!(value("OZTON_APP_BUILD_TARGET"), Some("test-host"));
}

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
    let mut f = if features.iter().any(|feature| feature.contains('/')) {
        discover_cancellable(&root, cancel.as_ref())?
    } else {
        read_firmware(&root)?
    };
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
    let (mut cmd, pin) = firmware_command(&root)?;
    log(&format!("Building with Ozton toolchain {pin}"));
    ensure_lockfile(&root, cancel.as_ref(), &mut log)?;
    let revisions = BuildRevisions::capture(&root);
    revisions.configure_release(&mut cmd, ozton_v5::build::V5_TARGET_TRIPLE);
    let (metadata, _) = firmware_command(&root)?;
    cmd.env("CARGO_TERM_PROGRESS_WHEN", "always")
        .env("CARGO_TERM_PROGRESS_WIDTH", "100")
        .env("CARGO_TERM_COLOR", "never");
    let mut opts = BuildOptions::release(&root);
    opts.extra_args = vec!["--locked".into(), "--no-default-features".into()];
    opts.features = features.to_vec();
    if logging {
        opts.features.push("logging".into());
    }
    let elf = crate::io_runtime()?.block_on(compile(
        &opts,
        metadata.into(),
        cmd.into(),
        cancel.as_ref(),
        |event| match event {
            CargoEvent::Line(line) | CargoEvent::Diagnostic { rendered: line, .. } => log(line),
            CargoEvent::Artifact { package_id, fresh } => log(&format!(
                "Cargo artifact: {package_id} ({})",
                if fresh { "cached" } else { "built" }
            )),
        },
    ))?;
    log("Cargo build finished");
    f.binary = elf.binary;
    let enabled_features = elf.features;
    let logging = enabled_features
        .iter()
        .any(|f| f == "logging" || f.starts_with("ozton/log-"));
    let bytes = ozton_v5::objcopy(&fs::read(elf.path)?)?;
    let sha256 = hash(&bytes);
    let time = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis() as u64;
    let BuildRevisions {
        source_revision,
        source_dirty,
        ozton_revision,
        ozton_dirty,
    } = revisions;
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
    if cancel.as_ref().is_some_and(CancellationToken::is_cancelled) {
        return Err("Operation cancelled".into());
    }
    fs::rename(tmp.path(), &dest)?;
    log(&format!(
        "Staged {} bytes, SHA-256 {}",
        artifact.bytes, artifact.sha256
    ));
    Ok(artifact)
}
