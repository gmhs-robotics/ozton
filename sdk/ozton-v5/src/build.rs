use std::{
    path::{Path, PathBuf},
    process::Stdio,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
};

use object::{Object, ObjectSection, ObjectSegment};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use tokio::{
    io::{AsyncBufReadExt, BufReader},
    process::Command,
};

use crate::error::{V5Error, V5Result};

/// Default embedded target triple used by VEX V5 binaries.
pub const V5_TARGET_TRIPLE: &str = "thumbv7a-vex-v5";

/// Configuration for building a VEX V5 project via `cargo build`.
#[derive(Debug, Clone)]
pub struct BuildOptions {
    pub project_dir: PathBuf,
    pub release: bool,
    pub features: Vec<String>,
    pub extra_args: Vec<String>,
}

impl BuildOptions {
    pub fn release(project_dir: impl Into<PathBuf>) -> Self {
        Self {
            project_dir: project_dir.into(),
            release: true,
            features: Vec::new(),
            extra_args: Vec::new(),
        }
    }
}

/// Output produced by [`build_project`].
#[derive(Debug, Clone)]
pub struct BuildOutput {
    pub elf_path: PathBuf,
    pub bin_path: PathBuf,
    pub package_id: String,
    pub bin_sha256: [u8; 32],
    pub bin_size: usize,
    pub warnings: Vec<String>,
}

/// Incremental events emitted while Cargo builds and converts the ELF binary.
#[derive(Debug, Clone)]
pub enum BuildEvent {
    Started { command: String },
    CompilerArtifact { package_id: String },
    Diagnostic { rendered: String, is_error: bool },
    ObjcopyFinished { bin_path: PathBuf, size: usize },
}

#[derive(Deserialize)]
struct CargoMessage {
    reason: String,
    package_id: Option<String>,
    executable: Option<PathBuf>,
    message: Option<CompilerDiagnostic>,
}

#[derive(Deserialize)]
struct CompilerDiagnostic {
    level: String,
    rendered: Option<String>,
}

/// Runs `cargo build --target thumbv7a-vex-v5 --message-format=json-render-diagnostics`
/// and converts the resulting ELF executable into a flat `.bin` image in pure Rust.
pub async fn build_project(
    opts: &BuildOptions,
    cancel: Option<Arc<AtomicBool>>,
    mut on_event: impl FnMut(BuildEvent) + Send,
) -> V5Result<BuildOutput> {
    let cargo = std::env::var_os("CARGO").unwrap_or_else(|| "cargo".to_owned().into());
    let mut cmd = Command::new(cargo);
    cmd.current_dir(&opts.project_dir)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .arg("build")
        .arg("--target")
        .arg(V5_TARGET_TRIPLE)
        .arg("--message-format")
        .arg("json-render-diagnostics");

    if opts.release {
        cmd.arg("--release");
    }
    if !opts.features.is_empty() {
        cmd.arg("--features").arg(opts.features.join(","));
    }
    cmd.args(&opts.extra_args);

    on_event(BuildEvent::Started {
        command: format!(
            "cargo build --target {V5_TARGET_TRIPLE}{}{}",
            if opts.release { " --release" } else { "" },
            if opts.features.is_empty() {
                String::new()
            } else {
                format!(" --features {}", opts.features.join(","))
            }
        ),
    });

    let mut child = cmd.spawn()?;
    let stdout = child.stdout.take().ok_or_else(|| V5Error::BuildFailed {
        code: None,
        diagnostics: "failed to capture cargo stdout".to_owned(),
    })?;
    let stderr = child.stderr.take();

    let stderr_handle = tokio::spawn(async move {
        let mut collected = String::new();
        if let Some(err) = stderr {
            let mut lines = BufReader::new(err).lines();
            while let Ok(Some(line)) = lines.next_line().await {
                if !collected.is_empty() {
                    collected.push('\n');
                }
                collected.push_str(&line);
            }
        }
        collected
    });

    let mut lines = BufReader::new(stdout).lines();
    let mut warnings = Vec::new();
    let mut errors = String::new();
    let mut artifact: Option<(String, PathBuf)> = None;

    while let Some(line) = lines.next_line().await? {
        if cancel
            .as_ref()
            .is_some_and(|flag| flag.load(Ordering::Relaxed))
        {
            let _ = child.kill().await;
            return Err(V5Error::Cancelled);
        }

        let Ok(msg) = serde_json::from_str::<CargoMessage>(&line) else {
            continue;
        };

        match msg.reason.as_str() {
            "compiler-artifact" => {
                if let Some(pkg) = &msg.package_id {
                    on_event(BuildEvent::CompilerArtifact {
                        package_id: pkg.clone(),
                    });
                }
                if let (Some(pkg), Some(exe)) = (msg.package_id, msg.executable) {
                    artifact = Some((pkg, exe));
                }
            }
            "compiler-message" => {
                if let Some(diag) = msg.message
                    && let Some(rendered) = diag.rendered
                {
                    let is_error = diag.level == "error";
                    if is_error {
                        errors.push_str(&rendered);
                    } else if diag.level == "warning" {
                        warnings.push(rendered.clone());
                    }
                    on_event(BuildEvent::Diagnostic { rendered, is_error });
                }
            }
            _ => {}
        }
    }

    let status = child.wait().await?;
    let stderr_text = stderr_handle.await.unwrap_or_default();
    if !status.success() {
        let diagnostics = if errors.trim().is_empty() {
            stderr_text
        } else {
            errors
        };
        return Err(V5Error::BuildFailed {
            code: status.code(),
            diagnostics,
        });
    }

    let Some((package_id, elf_path)) = artifact else {
        return Err(V5Error::NoElfArtifact);
    };

    write_bin_from_elf(&elf_path, &mut on_event, package_id, warnings).await
}

async fn write_bin_from_elf(
    elf_path: &Path,
    on_event: &mut impl FnMut(BuildEvent),
    package_id: String,
    warnings: Vec<String>,
) -> V5Result<BuildOutput> {
    let elf_bytes = tokio::fs::read(elf_path).await?;
    let bin = objcopy(&elf_bytes)?;
    let bin_path = elf_path.with_extension("bin");
    tokio::fs::write(&bin_path, &bin).await?;

    let bin_sha256: [u8; 32] = Sha256::digest(&bin).into();
    let bin_size = bin.len();
    on_event(BuildEvent::ObjcopyFinished {
        bin_path: bin_path.clone(),
        size: bin_size,
    });

    Ok(BuildOutput {
        elf_path: elf_path.to_path_buf(),
        bin_path,
        package_id,
        bin_sha256,
        bin_size,
        warnings,
    })
}

/// Pure-Rust `objcopy -O binary` extracting all sections inside `PT_LOAD` segments.
pub fn objcopy(elf_bytes: &[u8]) -> V5Result<Vec<u8>> {
    let elf = object::File::parse(elf_bytes)?;

    let mut loadable: Vec<_> = elf
        .sections()
        .filter(|section| {
            let Some((sec_off, sec_len)) = section.file_range() else {
                return false;
            };
            elf.segments().any(|segment| {
                let (seg_off, seg_len) = segment.file_range();
                seg_off <= sec_off
                    && seg_off.saturating_add(seg_len) >= sec_off.saturating_add(sec_len)
            })
        })
        .collect();

    if loadable.is_empty() {
        return Ok(Vec::new());
    }
    loadable.sort_by_key(|section| section.address());

    let start_addr = loadable.first().map_or(0, |s| s.address());
    let end_addr = loadable
        .last()
        .map_or(start_addr, |s| s.address().saturating_add(s.size()));

    let total_len = usize::try_from(end_addr.saturating_sub(start_addr))
        .map_err(|_| V5Error::ProgramTooLarge(usize::MAX))?;
    let mut binary = vec![0u8; total_len];

    for section in loadable {
        let start = usize::try_from(section.address().saturating_sub(start_addr))
            .map_err(|_| V5Error::ProgramTooLarge(usize::MAX))?;
        let data = section.data()?;
        let end = start.saturating_add(data.len());
        if let Some(slice) = binary.get_mut(start..end) {
            slice.copy_from_slice(data);
        }
    }

    Ok(binary)
}

#[cfg(test)]
mod tests {
    use super::objcopy;

    #[test]
    fn objcopy_rejects_invalid_elf() {
        assert!(objcopy(b"not an elf binary").is_err());
    }
}
