//! Import a GitHub checkout without executing the project's build or replacing local files.
use std::{
    fs,
    path::{Path, PathBuf},
};

use crate::{
    deploy::{self, CancellationToken},
    AnalysisError,
};

struct Repository<'a> {
    owner: &'a str,
    name: &'a str,
}

fn parse(input: &str) -> Result<Repository<'_>, AnalysisError> {
    let input = input.trim().trim_end_matches('/');
    let slug = input.strip_prefix("https://github.com/").unwrap_or(input);
    let slug = slug.strip_suffix(".git").unwrap_or(slug);
    let invalid = "Enter owner/repository or an HTTPS GitHub repository URL.";
    let (owner, name) = slug.split_once('/').ok_or(invalid)?;
    if !owner.starts_with(|c: char| c.is_ascii_alphanumeric())
        || !owner
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || c == b'-')
        || name.is_empty()
        || name.ends_with('.')
        || !name
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || b"._-".contains(&c))
    {
        return Err(invalid.into());
    }
    Ok(Repository { owner, name })
}

pub struct Import {
    pub root: PathBuf,
    pub notes: Vec<String>,
}

pub fn clone_repository(input: &str, cancel: &CancellationToken) -> Result<Import, AnalysisError> {
    let repo = parse(input)?;
    let parent = std::env::home_dir()
        .ok_or("Cannot locate your home directory")?
        .join("Ozton")
        .join(repo.owner);
    clone_into(repo, &parent, deploy::host_command("git"), cancel)
}

fn clone_into(
    repo: Repository<'_>,
    parent: &Path,
    mut cmd: std::process::Command,
    cancel: &CancellationToken,
) -> Result<Import, AnalysisError> {
    fs::create_dir_all(parent)?;
    let folder = parent.join(repo.name);
    if folder.try_exists()? {
        return Err(format!(
            "{} already exists. Open the existing project or move the folder before cloning again.",
            folder.display()
        )
        .into());
    }
    let temp = tempfile::tempdir_in(parent)?;
    let checkout = temp.path().join(repo.name);
    cmd.current_dir(temp.path())
        .env("GIT_TERMINAL_PROMPT", "0")
        .args([
            "clone",
            "--quiet",
            "--",
            &format!("https://github.com/{}/{}.git", repo.owner, repo.name),
        ])
        .arg(&checkout);
    // Credential-helper diagnostics can contain private URLs. Never journal them.
    if !deploy::run_streaming(cmd, Some(cancel), |_, _| {})? {
        return Err("Clone failed. Check the repository name and network. Private repositories require GitHub access through your Git credential helper.".into());
    }
    let mut notes = prepare(&checkout)?;
    let sibling = prepare_sibling(&checkout, &mut notes)?;
    if cancel.is_cancelled() {
        return Err("Clone cancelled".into());
    }
    // Reserve the project directory with create_dir, which never reuses an existing checkout.
    fs::create_dir(&folder)?;
    let root = folder.join(repo.name);
    let result = (|| {
        if let Some(sdk) = sibling {
            fs::rename(sdk, folder.join("ozton"))?;
        }
        fs::rename(&checkout, &root)
    })();
    if result.is_err() {
        let _ = fs::remove_dir(&folder);
    }
    result?;
    Ok(Import { root, notes })
}

fn prepare(root: &Path) -> Result<Vec<String>, AnalysisError> {
    // Never follow a repository link to write the scaffold outside the checkout.
    for name in [
        "Cargo.toml",
        "cad",
        "ozton.json",
        "robot.yaml",
        "vendor",
        "runs",
    ] {
        if root.join(name).is_symlink() {
            return Err(format!("Expected a regular project entry at {name}").into());
        }
    }
    if !root.join("Cargo.toml").is_file() {
        return Err("Choose a robot repository with Cargo.toml at its root.".into());
    }
    deploy::discover(root)?;
    let mut notes = Vec::new();
    if !root.join(ozton_sim_core::BUNDLE_DIR).exists() {
        fs::create_dir_all(root.join("cad"))?;
        super::starter::add_empty_cad_if_missing(root)?;
        notes.push("No robot model. Import the robot CAD bundle before driving.".into());
    }
    if let Some(package) = super::sdk::package(root) {
        let dest = package.directory(root);
        if !dest.exists() && package.version.to_string() == super::sdk::VERSION {
            if let Some(source) = super::installed_sdk() {
                fs::create_dir_all(root.join("vendor"))?;
                super::sdk::copy_bundle(&source, &dest)?;
            }
        }
        if !dest.join("robot/ozton/Cargo.toml").is_file() {
            notes.push(format!(
                "This project needs the Ozton {} SDK.",
                package.version
            ));
        }
    }
    Ok(notes)
}

// Keep sibling SDK dependencies isolated per project. Never rewrite the robot manifest.
fn prepare_sibling(root: &Path, notes: &mut Vec<String>) -> Result<Option<PathBuf>, AnalysisError> {
    let manifest: toml::Value = toml::from_str(&fs::read_to_string(root.join("Cargo.toml"))?)?;
    let paths: Vec<_> = ["dependencies", "build-dependencies", "dev-dependencies"]
        .into_iter()
        .filter_map(|section| manifest.get(section)?.as_table())
        .flat_map(|table| table.values())
        .filter_map(|dep| dep.get("path")?.as_str()?.strip_prefix("../ozton/"))
        .collect();
    if paths.is_empty() {
        return Ok(None);
    }
    let sdk = super::installed_sdk();
    let missing: Vec<_> = paths
        .into_iter()
        .filter(|path| {
            let relative = Path::new(path);
            !relative
                .components()
                .all(|c| matches!(c, std::path::Component::Normal(_)))
                || !sdk
                    .as_ref()
                    .is_some_and(|sdk| sdk.join(relative).join("Cargo.toml").is_file())
        })
        .collect();
    let sibling = root.with_file_name("ozton");
    if !missing.is_empty() || sibling.exists() {
        notes.push(format!(
            "Supply a compatible SDK at ../ozton for {}.",
            if missing.is_empty() {
                "this project".into()
            } else {
                missing.join(", ")
            }
        ));
        return Ok(None);
    }
    if let Some(sdk) = sdk {
        super::sdk::copy_bundle(&sdk, &sibling)?;
        return Ok(Some(sibling));
    }
    Ok(None)
}

#[cfg(test)]
mod tests;
