use std::{env, fs, path::Path, process::Command};

use toml_edit::DocumentMut;

use crate::error::{Error, Result};

pub fn generate(check: bool) -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let log = root.join("common/ozton-log");
    let manifest = fs::read_to_string(log.join("Cargo.toml"))?.parse::<DocumentMut>()?;
    let version = manifest["dependencies"]["flatbuffers"]
        .as_str()
        .and_then(|v| v.strip_prefix('='))
        .ok_or(Error::Missing("pin the exact FlatBuffers runtime version"))?;
    let flatc = env::var_os("FLATC").unwrap_or_else(|| "flatc".into());
    let actual = Command::new(&flatc)
        .arg("--version")
        .output()
        .map_err(|source| Error::Operation {
            action: "run flatc in the Nix development shell or set FLATC".into(),
            source,
        })?;
    if !(actual.status.success()
        && String::from_utf8_lossy(&actual.stdout).trim() == format!("flatc version {version}"))
    {
        return Err(Error::Check(format!(
            "OZLOG bindings require flatc {version}"
        )));
    }

    let generated = tempfile::tempdir()?;
    let status = Command::new(flatc)
        .args(["--rust", "--swift", "-o"])
        .arg(generated.path())
        .arg(log.join("schema/ozlog.fbs"))
        .status()?;
    if !(status.success()) {
        return Err(Error::Check(format!("flatc failed with {status}")));
    }
    for target in [
        log.join("src/ozlog_generated.rs"),
        root.join("ios/OztonHub/Protocol/ozlog_generated.swift"),
    ] {
        let name = target
            .file_name()
            .ok_or(Error::Missing("missing binding filename"))?;
        let source = fs::read_to_string(generated.path().join(name))?;
        let normalized = normalize(&source);
        if check {
            let existing = fs::read_to_string(&target)?.replace("\r\n", "\n");
            if !(existing == normalized) {
                return Err(Error::Check(format!(
                    "{} is stale. Run cargo xtask bindings",
                    target.display()
                )));
            }
        } else {
            fs::write(target, normalized)?;
        }
    }
    Ok(())
}

fn normalize(source: &str) -> String {
    let mut result = String::with_capacity(source.len());
    for line in source.trim_end().lines() {
        result.push_str(line.trim_end());
        result.push('\n');
    }
    result
}

#[test]
fn normalization_preserves_indentation_and_interior_blank_lines() {
    assert_eq!(normalize("  one \t\r\n  \r\ntwo\n\n"), "  one\n\ntwo\n");
}
