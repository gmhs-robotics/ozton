//! Desktop launchers may omit rustup's bin directory from PATH.
use std::{env, path::PathBuf, process::Command};

fn rust_tool(name: &str) -> Command {
    let binary = format!("{name}{}", env::consts::EXE_SUFFIX);
    let path = env::var_os("PATH").unwrap_or_default();
    if env::split_paths(&path).any(|dir| dir.is_absolute() && dir.join(&binary).is_file()) {
        return Command::new(name);
    }
    let home = env::var_os("CARGO_HOME")
        .map(PathBuf::from)
        .or_else(|| env::home_dir().map(|dir| dir.join(".cargo")));
    if let Some(bin) = home.map(|dir| dir.join("bin")) {
        if bin.is_absolute() && bin.join(&binary).is_file() {
            let mut command = Command::new(bin.join(binary));
            if let Ok(search) = env::join_paths(std::iter::once(bin).chain(env::split_paths(&path)))
            {
                command.env("PATH", search);
            }
            return command;
        }
    }
    Command::new(name)
}

pub fn cargo_command() -> Command {
    rust_tool("cargo")
}

pub(super) fn rustup() -> Command {
    rust_tool("rustup")
}
