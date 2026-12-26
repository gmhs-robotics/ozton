//! Choose the compiler paired with the project SDK.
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

pub(crate) fn firmware_command(root: &Path) -> Result<(Command, String), String> {
    let managed = crate::project::sdk::package(root);
    // A project SDK keeps its own compiler pin across Hub upgrades. A sibling
    // checkout only belongs to the legacy development layout.
    let pin = match &managed {
        Some(package) => {
            let path = package.directory(root).join("rust-toolchain.toml");
            channel(&fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?)?
        }
        None => channel(TOOLCHAIN_FILE)?,
    };
    let checkout = managed
        .is_none()
        .then(|| root.join("../ozton/rust-toolchain.toml"));
    for path in std::iter::once(root.join("rust-toolchain.toml")).chain(checkout) {
        if path.is_file() {
            let actual = channel(&fs::read_to_string(&path).map_err(|e| e.to_string())?)?;
            if actual != pin {
                return Err(format!(
                    "{} pins {actual}; the robot SDK uses {pin}. Match the project toolchain to the SDK.",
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
