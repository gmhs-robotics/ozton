use std::path::{Path, PathBuf};

use cargo_metadata::{Message, diagnostic::DiagnosticLevel};
use object::{Object, ObjectSection, ObjectSegment};
use sha2::{Digest, Sha256};
use tokio::process::Command;

use crate::{
    CancellationToken,
    error::{V5Error, V5Result},
};

mod compiler;
mod selection;
pub use compiler::{CargoEvent, FirmwareElf, compile};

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

/// Runs `cargo build --target thumbv7a-vex-v5 --message-format=json-render-diagnostics`
/// and converts the resulting ELF executable into a flat `.bin` image in pure Rust.
pub async fn build_project(
    opts: &BuildOptions,
    cancel: Option<CancellationToken>,
    mut on_event: impl FnMut(BuildEvent) + Send,
) -> V5Result<BuildOutput> {
    let cargo = std::env::var_os("CARGO").unwrap_or_else(|| "cargo".to_owned().into());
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

    let mut warnings = Vec::new();
    let elf = compile(
        opts,
        Command::new(&cargo),
        Command::new(&cargo),
        cancel.as_ref(),
        |event| match event {
            CargoEvent::Artifact { package_id, .. } => on_event(BuildEvent::CompilerArtifact {
                package_id: package_id.into(),
            }),
            CargoEvent::Diagnostic { rendered, level } => {
                if level == DiagnosticLevel::Warning {
                    warnings.push(rendered.into());
                }
                on_event(BuildEvent::Diagnostic {
                    rendered: rendered.into(),
                    is_error: level == DiagnosticLevel::Error,
                });
            }
            CargoEvent::Line(_) => {}
        },
    )
    .await?;
    write_bin_from_elf(&elf.path, &mut on_event, elf.package_id, warnings).await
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
        return Err(V5Error::NoElfArtifact);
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
