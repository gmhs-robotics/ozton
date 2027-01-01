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
            .or_else(|| {
                let lock = fs::read_to_string(root.join("Cargo.lock"))
                    .ok()?
                    .parse::<toml::Table>()
                    .ok()?;
                let package = lock
                    .get("package")?
                    .as_array()?
                    .iter()
                    .find(|p| p.get("name").and_then(|v| v.as_str()) == Some("ozton"))?;
                let (_, commit) = package
                    .get("source")?
                    .as_str()?
                    .strip_prefix("git+")?
                    .rsplit_once('#')?;
                Some((Some(commit.to_owned()), Some(false)))
            })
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
    stage(root, root, logging, features, cancel, &mut log)
}

pub fn history(root: &Path) -> Vec<(String, String)> {
    git(
        root,
        &[
            "log",
            "-50",
            "--no-show-signature",
            "--format=%H%x09%s",
            "HEAD",
            "--",
            ".",
        ],
    )
    .unwrap_or_default()
    .lines()
    .filter_map(|line| line.split_once('\t'))
    .map(|(hash, title)| (hash.to_owned(), title.to_owned()))
    .collect()
}

fn snapshot(
    root: &Path,
    revision: &str,
    destination: &Path,
) -> Result<PathBuf, crate::AnalysisError> {
    if !(7..=64).contains(&revision.len()) || !revision.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err("Select a Git commit by its hexadecimal ID".into());
    }
    let commit = git(
        root,
        &["rev-parse", "--verify", &format!("{revision}^{{commit}}")],
    )
    .ok_or("Unknown or ambiguous local commit")?;
    let repo = git(root, &["rev-parse", "--show-toplevel"]).ok_or("Open a Git project")?;
    let relative = root
        .strip_prefix(Path::new(&repo).canonicalize()?)
        .map_err(std::io::Error::other)?;
    let copy = host_command("git")
        .args(["clone", "--quiet", "--shared", "--no-checkout", "--"])
        .arg(repo)
        .arg(destination)
        .output()?;
    if !copy.status.success() {
        return Err(String::from_utf8_lossy(&copy.stderr).into_owned().into());
    }
    let checkout = host_command("git")
        .current_dir(destination)
        .args(["checkout", "--quiet", "--detach", &commit, "--"])
        .output()?;
    if !checkout.status.success() {
        return Err(String::from_utf8_lossy(&checkout.stderr)
            .into_owned()
            .into());
    }
    let project = destination.join(relative);
    if !project.join("Cargo.lock").is_file() {
        return Err("Historical builds require a committed Cargo.lock".into());
    }
    Ok(project)
}

pub fn build_commit(
    root: &Path,
    revision: &str,
    cancel: Option<CancellationToken>,
    mut log: impl FnMut(&str),
) -> Result<Artifact, crate::AnalysisError> {
    let root = root.canonicalize()?;
    let temp = tempfile::tempdir()?;
    log(&format!("Preparing trusted revision {revision}"));
    let source = snapshot(&root, revision, temp.path())?;
    let settings = crate::project::load(&source)?.firmware;
    stage(
        &source,
        &root,
        settings.logging.unwrap_or(false),
        &settings.features,
        cancel,
        &mut log,
    )
}

fn stage(
    source: &Path,
    project: &Path,
    logging: bool,
    features: &[String],
    cancel: Option<CancellationToken>,
    log: &mut impl FnMut(&str),
) -> Result<Artifact, crate::AnalysisError> {
    let root = source.canonicalize()?;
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
    let _guard = build_lock(project)?;
    let description = ozton_robot_model::project_description_path(&root);
    {
        ozton_robot_model::load_project_description(&root)?;
        log(&format!(
            "Validated configuration: {}",
            description.display()
        ));
    }
    let (mut cmd, pin) = firmware_command(&root)?;
    log(&format!("Building with Ozton toolchain {pin}"));
    ensure_lockfile(&root, cancel.as_ref(), log)?;
    let robot_hash = hash(&fs::read(&description)?);
    let revisions = BuildRevisions::capture(&root);
    revisions.configure_release(&mut cmd, ozton_v5::build::V5_TARGET_TRIPLE);
    let (mut metadata, _) = firmware_command(&root)?;
    for command in [&mut cmd, &mut metadata] {
        if std::env::var_os("CARGO_TARGET_DIR").is_none() {
            command.env("CARGO_TARGET_DIR", project.canonicalize()?.join("target"));
        }
    }
    cmd.env("CARGO_TERM_PROGRESS_WHEN", "always")
        .env("CARGO_TERM_PROGRESS_WIDTH", "100")
        .env("CARGO_TERM_COLOR", "never");
    let mut opts = BuildOptions::release(&root);
    opts.extra_args = vec!["--locked".into(), "--no-default-features".into()];
    opts.extra_args.extend([
        "-Zbuild-std=std,panic_abort".into(),
        "-Zbuild-std-features=compiler-builtins-mem,panic-unwind".into(),
    ]);
    cmd.env(
        "CARGO_TARGET_THUMBV7A_VEX_V5_RUSTFLAGS",
        "-Clink-arg=-Tvexide.ld",
    );
    opts.features = features.to_vec();
    let game = ozton_simulator::games::ProjectGame::read(&root).map_err(|e| e.to_string())?;
    opts.features.push(format!("ozton/{}", game.id()));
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
    // Cargo's package artifact omits features activated on the SDK dependency.
    let mut enabled_features = elf.features;
    enabled_features.extend(
        opts.features
            .iter()
            .filter(|feature| feature.contains('/'))
            .cloned(),
    );
    enabled_features.sort();
    enabled_features.dedup();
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
    if hash(&fs::read(&description)?) != robot_hash
        || revision(&root) != (source_revision.clone(), source_dirty)
    {
        return Err("Robot or project revision changed during the build. Build again.".into());
    }
    let base_id = make_build_id(time, logging, source_revision.as_deref(), &sha256);
    fs::create_dir_all(cache(project))?;
    let id = if cache(project).join(&base_id).exists() {
        format!("{base_id}-{:03}", time % 1000)
    } else {
        base_id
    };
    let artifact = Artifact {
        schema_version: 1,
        robot_sha256: Some(robot_hash),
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
    let tmp = tempfile::tempdir_in(cache(project))?;
    fs::write(tmp.path().join("firmware.bin"), bytes)?;
    serde_json::to_writer_pretty(
        fs::File::create(tmp.path().join("artifact.json"))?,
        &artifact,
    )?;
    let dest = cache(project).join(&id);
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
    let verified = verify(project, &id)?;
    if let Err(error) = trim_rebuildable(project, &verified) {
        log(&format!("Could not prune older staged builds: {error}"));
    }
    Ok(verified)
}

fn trim_rebuildable(project: &Path, newest: &Artifact) -> Result<(), crate::AnalysisError> {
    // A dirty or unversioned binary might be the only surviving copy.
    let mut retained = 0;
    for item in artifacts(project)? {
        if item.robot_sha256.is_none()
            || item.ozton_dirty != Some(false)
            || item.logging != newest.logging
            || item.source_dirty != Some(false)
            || item.ozton_revision.is_none()
        {
            continue;
        }
        let Some(commit) = item
            .source_revision
            .as_deref()
            .filter(|id| id.len() == 40 && id.bytes().all(|b| b.is_ascii_hexdigit()))
        else {
            continue;
        };
        retained += 1;
        if retained <= 5 || item.id == newest.id {
            continue;
        }
        if git(
            project,
            &["cat-file", "-e", &format!("{commit}:./Cargo.lock")],
        )
        .is_none()
        {
            continue;
        }
        let folder = directory(project, &item.id)?;
        if folder.is_symlink()
            || fs::read_dir(&folder)?.any(|entry| {
                entry.is_err()
                    || entry.is_ok_and(|file| {
                        file.file_name() != "firmware.bin" && file.file_name() != "artifact.json"
                    })
            })
        {
            continue;
        }
        verify(project, &item.id)?;
        delete_artifact(project, &item.id)?;
    }
    Ok(())
}

#[test]
fn historical_snapshot_ignores_uncommitted_edits() -> Result<(), crate::AnalysisError> {
    let repo = tempfile::tempdir()?;
    let root = repo.path().canonicalize()?;
    let run = |args: &[&str]| git(&root, args).ok_or("Git fixture command failed");
    run(&["init", "-q"])?;
    fs::write(root.join("Cargo.lock"), "pinned")?;
    fs::write(root.join("robot.ozton"), "original")?;
    run(&["add", "."])?;
    run(&[
        "-c",
        "user.name=Fixture",
        "-c",
        "user.email=fixture@example.invalid",
        "-c",
        "commit.gpgsign=false",
        "commit",
        "-qm",
        "robot one",
    ])?;
    let (commit, _) = history(&root).into_iter().next().ok_or("Missing history")?;
    fs::write(root.join("robot.ozton"), "current")?;
    let temp = tempfile::tempdir()?;
    assert!(snapshot(&root, "--help", temp.path()).is_err());
    let copy = snapshot(&root, &commit, temp.path())?;
    assert_eq!(fs::read(copy.join("robot.ozton"))?, b"original");
    assert_eq!(fs::read(root.join("robot.ozton"))?, b"current");
    assert_eq!(revision(&copy), (Some(commit), Some(false)));
    Ok(())
}
