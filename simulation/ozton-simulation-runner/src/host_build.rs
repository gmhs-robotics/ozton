//! Build the project's V5 application against the host simulation SDK.

use std::{
    collections::VecDeque,
    fs, io,
    path::{Path, PathBuf},
    process::Command,
};

use cargo_metadata::{Message, TargetKind};
use ozton_analysis::deploy::{BuildRevisions, CancellationToken};
use ozton_simulator::launch::Settings;

use crate::RunError;

/// Check the current sources with Cargo every run and reuse cached release artifacts.
pub fn build_host_sim_binary(project_root: &Path) -> Result<PathBuf, RunError> {
    build_host_sim_binary_streaming(project_root, None, |_| {})
}

/// Features Cargo actually resolved for the simulation target.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HostFeatures {
    pub project: Vec<String>,
    pub ozton: Option<Vec<String>>,
}

/// Stream Cargo diagnostics and progress while building the host simulation binary.
pub fn build_host_sim_binary_streaming(
    project_root: &Path,
    cancel: Option<CancellationToken>,
    mut on_line: impl FnMut(&str),
) -> Result<PathBuf, RunError> {
    build_host_with_features(project_root, cancel, &mut on_line).map(|(path, _)| path)
}

pub fn build_host_with_features(
    project_root: &Path,
    cancel: Option<CancellationToken>,
    mut on_line: impl FnMut(&str),
) -> Result<(PathBuf, HostFeatures), RunError> {
    let root = project_root.canonicalize()?;
    let manifest_path = root.join("Cargo.toml").canonicalize()?;
    let manifest: toml::Table = fs::read_to_string(&manifest_path)?
        .parse()
        .map_err(|error| RunError::Sim(format!("{}: {error}", manifest_path.display())))?;
    let target_dir = root.join(".ozton/sim-target");
    let sim_sdk = find_sim_sdk_dir(&root, &manifest)?;
    let target = host_target_triple()?;

    // Cargo must resolve the host SDK patch without modifying the firmware lockfile.
    let lock_dir = tempfile::Builder::new()
        .prefix("ozton-sim-build-")
        .tempdir()?;
    let host_lock = lock_dir.path().join("Cargo.lock");
    match fs::read(root.join("Cargo.lock")) {
        Ok(bytes) => fs::write(&host_lock, bytes)?,
        Err(error) if error.kind() == io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }

    let sim_sdk = sim_sdk
        .to_str()
        .ok_or_else(|| RunError::Sim("Simulation SDK path must be UTF-8".into()))?;
    let patch = format!(
        "patch.crates-io.vex-sdk-mock.path={}",
        toml::Value::String(sim_sdk.to_owned()),
    );
    // Default the SDK to parallel so project-specific RUSTFLAGS overriding
    // build.rustflags cannot accidentally disable the requested worker pool.
    let rustflags = if Settings::from_environment().physics_threads()? > 1
        && crate::batch::jobs::capacity() > 1
    {
        r#"build.rustflags=["-Ctarget-cpu=native"]"#
    } else {
        r#"build.rustflags=["-Ctarget-cpu=native","--cfg=ozton_serial_physics"]"#
    };
    let (mut cmd, version) = cargo_command(&root, cancel.as_ref(), &mut on_line)?;
    on_line(&version);
    BuildRevisions::capture(&root).configure_release(&mut cmd, target);
    cmd.env("CARGO_RESOLVER_LOCKFILE_PATH", host_lock)
        .env("CARGO_TERM_PROGRESS_WHEN", "always")
        .env("CARGO_TERM_PROGRESS_WIDTH", "100")
        .env("CARGO_TERM_COLOR", "never")
        .args(["build", "--release", "--target", target])
        .arg("--target-dir")
        .arg(target_dir)
        .arg("--config")
        .arg(patch)
        // Robot projects have their own workspace and may tune release builds for V5 size.
        .args(["--config", "profile.release.opt-level=3"])
        .args(["--config", r#"profile.release.lto="fat""#])
        .args(["--config", "profile.release.codegen-units=1"])
        // This executable runs locally. Let Rapier use the host's SIMD instructions.
        // Cargo gives explicit RUSTFLAGS and target-specific flags precedence.
        .args(["--config", rustflags])
        .arg("--message-format=json-render-diagnostics");

    if let Some(name) = manifest
        .get("package")
        .and_then(|package| package.get("default-run"))
        .and_then(toml::Value::as_str)
    {
        cmd.args(["--bin", name]);
    }
    let mut uses_ozton = false;
    if let Some(deps) = manifest.get("dependencies").and_then(toml::Value::as_table) {
        for (key, value) in deps {
            let package = value
                .get("package")
                .and_then(toml::Value::as_str)
                .unwrap_or(key);
            if package == "ozton"
                && !value
                    .get("optional")
                    .and_then(toml::Value::as_bool)
                    .unwrap_or(false)
            {
                uses_ozton = true;
                let game = ozton_simulator::games::ProjectGame::read(&root)
                    .map_err(|error| RunError::Sim(error.to_string()))?;
                cmd.args([
                    "--features",
                    &format!("{key}/logging-all,{key}/{}", game.id()),
                ]);
            }
        }
    }
    if uses_ozton
        && manifest
            .get("features")
            .and_then(|f| f.get("logging"))
            .is_some()
    {
        cmd.args(["--features", "logging"]);
    }

    let mut features = HostFeatures {
        project: Vec::new(),
        ozton: None,
    };
    let mut executables = Vec::new();
    let mut stderr_tail = VecDeque::new();
    let ok = ozton_analysis::deploy::run_streaming(cmd, cancel.as_ref(), |is_err, line| {
        if !is_err && let Ok(message) = serde_json::from_str::<Message>(line) {
            match message {
                Message::CompilerArtifact(built) => {
                    on_line(&format!(
                        "Cargo artifact: {} ({})",
                        built.package_id,
                        if built.fresh { "cached" } else { "built" }
                    ));
                    if built.target.name == "ozton" && built.target.kind.contains(&TargetKind::Lib)
                    {
                        features.ozton =
                            Some(built.features.iter().map(ToString::to_string).collect());
                    }
                    if built.target.kind.contains(&TargetKind::Bin)
                        && built
                            .manifest_path
                            .as_std_path()
                            .canonicalize()
                            .ok()
                            .as_ref()
                            == Some(&manifest_path)
                        && let Some(executable) = built.executable
                    {
                        features.project = built.features.iter().map(ToString::to_string).collect();
                        executables.push(executable.into_std_path_buf());
                    }
                }
                Message::CompilerMessage(diagnostic) => {
                    if let Some(rendered) = diagnostic.message.rendered {
                        for part in rendered.lines().filter(|part| !part.is_empty()) {
                            on_line(part);
                        }
                    }
                }
                _ => {}
            }
            return;
        }
        if is_err {
            if stderr_tail.len() == 24 {
                stderr_tail.pop_front();
            }
            stderr_tail.push_back(line.to_owned());
        }
        on_line(line);
    })?;

    if !ok {
        let details = stderr_tail.into_iter().collect::<Vec<_>>().join("\n");
        return Err(RunError::Sim(format!("Sim build failed:\n{details}")));
    }
    on_line("Cargo build finished");

    let mut executables = executables.into_iter();
    let binary = executables.next().ok_or_else(|| {
        RunError::Sim(format!(
            "No robot executable built from {}",
            manifest_path.display()
        ))
    })?;
    if executables.next().is_some() {
        return Err(RunError::Sim(
            "Set package.default-run in Cargo.toml to select the robot binary".into(),
        ));
    }
    on_line(&format!(
        "Host features (Cargo defaults enabled): {}",
        serde_json::to_string(&features)?
    ));
    Ok((binary, features))
}

fn find_sim_sdk_dir(root: &Path, manifest: &toml::Table) -> Result<PathBuf, RunError> {
    let build_source = Path::new(env!("CARGO_MANIFEST_DIR"));
    let configured = std::env::var_os("OZTON_SIM_SDK_PATH").map(|path| root.join(path));
    let project_sdk = manifest
        .get("dependencies")
        .and_then(|dependencies| dependencies.get("ozton"))
        .and_then(|ozton| ozton.get("path"))
        .and_then(toml::Value::as_str)
        .map(|path| root.join(path).join("../.."));
    let project_locations = project_sdk.into_iter().flat_map(|source| {
        [
            source.join("simulation/vex-sdk-mock"),
            source.join("simulation/ozton-sim"),
            source.join("hub/ozton-sim"),
        ]
    });
    let installed =
        ozton_analysis::project::installed_sdk().map(|sdk| sdk.join("simulation/vex-sdk-mock"));
    let candidates = project_locations.chain(configured).chain(installed).chain([
        root.join("simulation/vex-sdk-mock"),
        root.join("ozton/simulation/vex-sdk-mock"),
        root.join("../ozton/simulation/vex-sdk-mock"),
        build_source.join("../vex-sdk-mock"),
    ]);
    // Preserve symlinked checkout paths so Cargo sees the same path dependencies.
    candidates
        .into_iter()
        .find(|path| path.join("Cargo.toml").is_file())
        .ok_or_else(|| RunError::Sim("Cannot find the simulation SDK. Reinstall Hub or set OZTON_SIM_SDK_PATH to simulation/vex-sdk-mock.".into()))
}

fn host_target_triple() -> Result<&'static str, RunError> {
    match (std::env::consts::OS, std::env::consts::ARCH) {
        ("linux", "x86_64") => Ok("x86_64-unknown-linux-gnu"),
        ("linux", "aarch64") => Ok("aarch64-unknown-linux-gnu"),
        ("macos", "x86_64") => Ok("x86_64-apple-darwin"),
        ("macos", "aarch64") => Ok("aarch64-apple-darwin"),
        ("windows", "x86_64") => Ok("x86_64-pc-windows-msvc"),
        ("windows", "aarch64") => Ok("aarch64-pc-windows-msvc"),
        (os, arch) => Err(RunError::Sim(format!(
            "Host simulator is unavailable for {os}/{arch}"
        ))),
    }
}

/// Use the same environment selection and minimum version as a simulation build.
pub fn check_toolchain(root: &Path) -> Result<String, RunError> {
    let (_, report) = cargo_command(root, None, &mut |_| {})?;
    Ok(report)
}

fn cargo_command(
    root: &Path,
    cancel: Option<&CancellationToken>,
    log: &mut impl FnMut(&str),
) -> Result<(Command, String), RunError> {
    let mut version = |mut command: Command| {
        command.arg("--version");
        ozton_analysis::deploy::query_cargo(command, cancel, &mut *log)
    };
    let local_cargo = || {
        let mut command = ozton_analysis::deploy::cargo_command();
        command.current_dir(root);
        command
    };
    let nix_cargo = || {
        let mut command = ozton_analysis::deploy::host_command("nix");
        command.current_dir(root).args([
            "--extra-experimental-features",
            "nix-command flakes",
            "develop",
            "--no-write-lock-file",
            ".",
            "-c",
            "cargo",
        ]);
        command
    };
    let flake = root.join("flake.nix").is_file() && std::env::var_os("IN_NIX_SHELL").is_none();
    let use_nix = flake && version(ozton_analysis::deploy::host_command("nix")).is_ok();
    let selected = || if use_nix { nix_cargo() } else { local_cargo() };
    let command = selected();
    let selected_version = version(selected())?;
    let release = selected_version.split_whitespace().nth(1).and_then(|v| {
        let mut components = v.split('.');
        Some((
            components.next()?.parse().ok()?,
            components.next()?.parse().ok()?,
        ))
    });
    if !release.is_some_and(|release: (u32, u32)| release >= (1, 97)) {
        let detected = selected_version.trim();
        return Err(RunError::Sim(format!(
            "Simulation requires Cargo 1.97+ to isolate the firmware lockfile. Detected {detected}. Install Rust from https://rustup.rs and the project toolchain, then reopen Hub."
        )));
    }
    let provider = if use_nix { "Nix flake" } else { "Local" };
    Ok((command, format!("{provider} · {}", selected_version.trim())))
}
