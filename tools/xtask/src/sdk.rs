use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
};

use toml_edit::DocumentMut;
use walkdir::WalkDir;

use crate::error::{Error, Result};

const PLAN: &str = include_str!("../sdk.toml");

fn manifest(root: &Path) -> Result<(DocumentMut, Vec<PathBuf>)> {
    let mut source = fs::read_to_string(root.join("Cargo.toml"))?.parse::<DocumentMut>()?;
    let mut plan = PLAN.parse::<DocumentMut>()?;
    let mut inputs = Vec::new();
    for field in ["members", "exclude", "include"] {
        let paths = plan[field]
            .as_array()
            .ok_or(Error::Missing("expected SDK paths"))?;
        for path in paths {
            let path = Path::new(
                path.as_str()
                    .ok_or(Error::Missing("expected an SDK path"))?,
            );
            if !(path
                .components()
                .all(|c| matches!(c, std::path::Component::Normal(_))))
            {
                return Err(Error::Check(format!("invalid SDK path {path:?}")));
            }
            if field == "members"
                && !(source["workspace"]["members"]
                    .as_array()
                    .is_some_and(|list| list.iter().any(|item| item.as_str() == path.to_str())))
            {
                return Err(Error::Check(format!("{path:?} is not a workspace member")));
            }
            inputs.push(path.to_owned());
        }
    }
    let mut sdk = DocumentMut::new();
    sdk["workspace"] = source
        .remove("workspace")
        .ok_or(Error::Missing("missing workspace"))?;
    for field in ["members", "exclude"] {
        sdk["workspace"][field] = plan
            .remove(field)
            .ok_or(Error::Missing("missing SDK workspace configuration"))?;
    }
    Ok((sdk, inputs))
}

fn sources(root: &Path, inputs: &[PathBuf], filtered: bool) -> Result<Vec<PathBuf>> {
    if !filtered {
        let output = Command::new("git")
            .current_dir(root)
            .args(["ls-files", "--error-unmatch", "-z", "--"])
            .args(inputs)
            .output()?;
        if !(output.status.success()) {
            return Err(Error::Check(format!(
                "git ls-files: {}",
                String::from_utf8_lossy(&output.stderr)
            )));
        }
        return Ok(std::str::from_utf8(&output.stdout)?
            .split_terminator('\0')
            .map(PathBuf::from)
            .collect());
    }
    let mut files = Vec::new();
    for input in inputs {
        for entry in WalkDir::new(root.join(input))
            .into_iter()
            .filter_entry(|e| e.file_name() != "target")
        {
            let entry = entry?;
            if !entry.file_type().is_dir() {
                files.push(entry.path().strip_prefix(root)?.to_owned());
            }
        }
    }
    Ok(files)
}

pub fn stage(destination: &Path, filtered: Option<&Path>) -> Result<()> {
    let checkout = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let root = filtered.unwrap_or(&checkout);
    let (sdk, inputs) = manifest(root)?;
    let files = sources(root, &inputs, filtered.is_some())?;
    fs::create_dir(destination).map_err(|source| Error::Operation {
        action: format!("creating {}", destination.display()),
        source,
    })?;
    fs::write(destination.join("Cargo.toml"), sdk.to_string())?;
    for path in files {
        let source = root.join(&path);
        if !(source
            .symlink_metadata()
            .map_err(|source| Error::Operation {
                action: format!("reading tracked SDK entry {path:?}"),
                source,
            })?
            .is_file())
        {
            return Err(Error::Check(format!("unexpected SDK entry {path:?}")));
        }
        let target = destination.join(&path);
        fs::create_dir_all(
            target
                .parent()
                .ok_or(Error::Missing("missing SDK directory"))?,
        )?;
        fs::copy(&source, &target).map_err(|source| Error::Operation {
            action: format!("copying {path:?}"),
            source,
        })?;
    }
    Ok(())
}
