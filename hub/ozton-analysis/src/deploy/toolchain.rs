//! Choose the compiler paired with the project SDK.
use super::*;

const TOOLCHAIN_FILE: &str = include_str!("../../../../rust-toolchain.toml");

fn channel(source: &str) -> Result<String, crate::AnalysisError> {
    let t: toml::Value = toml::from_str(source)?;
    t.get("toolchain")
        .and_then(|v| v.get("channel"))
        .and_then(|v| v.as_str())
        .map(str::to_owned)
        .ok_or("Missing toolchain.channel".into())
}

pub(crate) fn firmware_command(root: &Path) -> Result<(Command, String), crate::AnalysisError> {
    let pin = channel(TOOLCHAIN_FILE)?;
    let mut cmd = if tools::rustup()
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
        ).into());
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
