use std::{path::Path, process::Command};

use ozton_analysis::deploy::CancellationToken;

use crate::RunError;

/// Use the same environment selection and minimum version as a simulation build.
pub fn check_toolchain(root: &Path) -> Result<String, RunError> {
    let (_, report) = cargo_command(root, None, &mut |_| {})?;
    Ok(report)
}

pub(super) fn cargo_command(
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
