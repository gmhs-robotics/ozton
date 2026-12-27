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
