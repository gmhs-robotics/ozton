//! Build the project's V5 application against the host simulation SDK.

use std::{
    fs, io,
    path::{Path, PathBuf},
    process::Command,
};

use serde_json::Value;

use crate::OptError;

/// Check the current sources with Cargo every run and reuse its incremental artifacts.
pub fn build_host_sim_binary(project_root: &Path) -> Result<PathBuf, OptError> {
    let root = project_root.canonicalize()?;
    let manifest_path = root.join("Cargo.toml").canonicalize()?;
    let manifest: toml::Table = fs::read_to_string(&manifest_path)?
        .parse()
        .map_err(|error| OptError::Sim(format!("{}: {error}", manifest_path.display())))?;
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
        .ok_or_else(|| OptError::Sim("Simulation SDK path must be UTF-8".into()))?;
    let patch = format!(
        "patch.crates-io.vex-sdk-mock.path={}",
        toml::Value::String(sim_sdk.to_owned()),
    );
    let mut cmd = cargo_command(&root)?;
    cmd.env("CARGO_RESOLVER_LOCKFILE_PATH", host_lock)
        .args(["build", "--target", target])
        .arg("--target-dir")
        .arg(target_dir)
        .arg("--config")
        .arg(patch)
        .args(["--config", "profile.dev.opt-level=2"])
        // This executable runs locally. Let Rapier use the host's SIMD instructions.
        // Cargo gives explicit RUSTFLAGS and target-specific flags precedence.
        .args(["--config", r#"build.rustflags=["-Ctarget-cpu=native"]"#])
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
                cmd.args(["--features", &format!("{key}/sim")]);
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

    let output = cmd
        .output()
        .map_err(|error| OptError::Sim(format!("Could not run Cargo: {error}")))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let tail: Vec<_> = stderr.lines().rev().take(24).collect();
        let details = tail.into_iter().rev().collect::<Vec<_>>().join("\n");
        return Err(OptError::Sim(format!("Sim build failed:\n{details}")));
    }

    let stdout = String::from_utf8_lossy(&output.stdout);
    let mut executables = stdout.lines().filter_map(|line| {
        let message: Value = serde_json::from_str(line).ok()?;
        if message.get("reason")?.as_str()? != "compiler-artifact"
            || Path::new(message.get("manifest_path")?.as_str()?)
                .canonicalize()
                .ok()?
                != manifest_path
            || !message
                .pointer("/target/kind")?
                .as_array()?
                .iter()
                .any(|kind| kind == "bin")
        {
            return None;
        }
        message.get("executable")?.as_str().map(PathBuf::from)
    });
    let binary = executables.next().ok_or_else(|| {
        OptError::Sim(format!(
            "No robot executable built from {}",
            manifest_path.display()
        ))
    })?;
    if executables.next().is_some() {
        return Err(OptError::Sim(
            "Set package.default-run in Cargo.toml to select the robot binary".into(),
        ));
    }
    Ok(binary)
}

fn cargo_command(root: &Path) -> Result<Command, OptError> {
    let version = |mut command: Command| {
        command
            .arg("--version")
            .output()
            .ok()
            .filter(|output| output.status.success())
            .and_then(|output| String::from_utf8(output.stdout).ok())
    };
    let local_cargo = || {
        let mut command = Command::new("cargo");
        command.current_dir(root);
        command
    };
    let nix_cargo = || {
        let mut command = Command::new("nix");
        command
            .current_dir(root)
            .args(["develop", "--no-write-lock-file", ".", "-c", "cargo"]);
        command
    };
    let local_version = version(local_cargo());
    let nightly_in_shell = std::env::var_os("IN_NIX_SHELL").is_some()
        && local_version
            .as_ref()
            .is_some_and(|v| v.contains("nightly"));
    let (command, selected_version) = if !nightly_in_shell
        && root.join("flake.nix").is_file()
        && version(Command::new("nix")).is_some()
    {
        (nix_cargo(), version(nix_cargo()))
    } else {
        (local_cargo(), local_version)
    };
    let release = selected_version
        .as_deref()
        .and_then(|v| v.split_whitespace().nth(1))
        .and_then(|v| {
            let mut components = v.split('.');
            Some((
                components.next()?.parse().ok()?,
                components.next()?.parse().ok()?,
            ))
        });
    if !release.is_some_and(|release: (u32, u32)| release >= (1, 97)) {
        let detected = selected_version.as_deref().map_or("unavailable", str::trim);
        return Err(OptError::Sim(format!(
            "Simulation requires Cargo 1.97+ to isolate the firmware lockfile. Detected {detected}"
        )));
    }
    Ok(command)
}

fn find_sim_sdk_dir(root: &Path, manifest: &toml::Table) -> Result<PathBuf, OptError> {
    let build_source = Path::new(env!("CARGO_MANIFEST_DIR"));
    let configured = std::env::var_os("OZTON_SIM_SDK_PATH").map(|path| root.join(path));
    let project_sdk = manifest
        .get("dependencies")
        .and_then(|dependencies| dependencies.get("ozton"))
        .and_then(|ozton| ozton.get("path"))
        .and_then(toml::Value::as_str)
        .map(|path| root.join(path).join("../../hub/ozton-sim"));
    let candidates = project_sdk.into_iter().chain(configured).chain([
        root.join("hub/ozton-sim"),
        root.join("ozton/hub/ozton-sim"),
        root.join("../ozton/hub/ozton-sim"),
        build_source.join("../ozton-sim"),
    ]);
    // Preserve symlinked checkout paths so Cargo sees the same path dependencies.
    candidates
        .into_iter()
        .find(|path| path.join("Cargo.toml").is_file())
        .ok_or_else(|| OptError::Sim("Could not locate hub/ozton-sim crate".into()))
}

fn host_target_triple() -> Result<&'static str, OptError> {
    match (std::env::consts::OS, std::env::consts::ARCH) {
        ("linux", "x86_64") => Ok("x86_64-unknown-linux-gnu"),
        ("linux", "aarch64") => Ok("aarch64-unknown-linux-gnu"),
        ("macos", "x86_64") => Ok("x86_64-apple-darwin"),
        ("macos", "aarch64") => Ok("aarch64-apple-darwin"),
        ("windows", "x86_64") => Ok("x86_64-pc-windows-msvc"),
        ("windows", "aarch64") => Ok("aarch64-pc-windows-msvc"),
        (os, arch) => Err(OptError::Sim(format!(
            "Host simulator is unavailable for {os}/{arch}"
        ))),
    }
}
