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
    for name in ["Cargo.toml", "robot.ozton", ".ozton"] {
        if checkout.join(name).is_symlink() {
            return Err(format!("Expected a regular project entry at {name}").into());
        }
    }
    super::load(&checkout)?;
    if cancel.is_cancelled() {
        return Err("Clone cancelled".into());
    }
    fs::rename(checkout, &folder)?;
    Ok(Import {
        root: folder,
        notes: Vec::new(),
    })
}
