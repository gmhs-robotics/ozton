use super::{selection::Selection, *};

/// Only paths reported by a successful invocation can reach conversion.
pub struct FirmwareElf {
    pub path: PathBuf,
    pub package_id: String,
    pub binary: String,
    pub features: Vec<String>,
}

pub enum CargoEvent<'a> {
    Line(&'a str),
    Artifact {
        package_id: &'a str,
        fresh: bool,
    },
    Diagnostic {
        rendered: &'a str,
        level: DiagnosticLevel,
    },
}

/// Both commands must use the project's toolchain. The caller chooses Cargo's
/// lockfile and feature policy. Target resolution always uses that same package.
pub async fn compile(
    opts: &BuildOptions,
    mut metadata: Command,
    mut cmd: Command,
    cancel: Option<&CancellationToken>,
    mut event: impl FnMut(CargoEvent<'_>),
) -> V5Result<FirmwareElf> {
    metadata
        .current_dir(&opts.project_dir)
        .args(["metadata", "--format-version=1", "--no-deps"]);
    let mut json = String::new();
    let mut diagnostics = String::new();
    let status = crate::process::run(metadata, cancel, |stderr, line| {
        if stderr {
            event(CargoEvent::Line(line));
            diagnostics.push_str(line);
            diagnostics.push('\n');
        } else {
            json.push_str(line);
        }
    })
    .await?;
    if !status.success() {
        return Err(V5Error::BuildFailed {
            code: status.code(),
            diagnostics,
        });
    }
    let mut selection = Selection::resolve(opts, &json)?;
    cmd.current_dir(&opts.project_dir).args([
        "build",
        "--package",
        &selection.package,
        "--target",
        V5_TARGET_TRIPLE,
        "--message-format=json-render-diagnostics",
    ]);
    if !opts
        .extra_args
        .iter()
        .any(|s| s == "--bin" || s.starts_with("--bin="))
    {
        cmd.args(["--bin", &selection.binary]);
    }
    if opts.release {
        cmd.arg("--release");
    }
    if !opts.features.is_empty() {
        cmd.arg("--features").arg(opts.features.join(","));
    }
    cmd.args(&opts.extra_args);

    let mut errors = String::new();
    let status = crate::process::run(cmd, cancel, |stderr, line| {
        if stderr {
            diagnostics.push_str(line);
            diagnostics.push('\n');
            event(CargoEvent::Line(line));
            return;
        }
        match serde_json::from_str::<Message>(line) {
            Ok(Message::CompilerArtifact(built)) => {
                event(CargoEvent::Artifact {
                    package_id: &built.package_id.repr,
                    fresh: built.fresh,
                });
                selection.record(built);
            }
            Ok(Message::CompilerMessage(msg)) => {
                if let Some(rendered) = msg.message.rendered {
                    if msg.message.level == DiagnosticLevel::Error {
                        errors.push_str(&rendered);
                    }
                    event(CargoEvent::Diagnostic {
                        rendered: &rendered,
                        level: msg.message.level,
                    });
                }
            }
            Err(_) => event(CargoEvent::Line(line)),
            _ => {}
        }
    })
    .await?;
    if cancel.is_some_and(CancellationToken::is_cancelled) {
        return Err(V5Error::Cancelled);
    }
    if !status.success() {
        return Err(V5Error::BuildFailed {
            code: status.code(),
            diagnostics: if errors.is_empty() {
                diagnostics
            } else {
                errors
            },
        });
    }
    selection.finish()
}

#[cfg(all(test, unix))]
#[tokio::test]
async fn cancellation_and_nonzero_exit_never_return_an_elf() {
    let opts = BuildOptions::release(Path::new(env!("CARGO_MANIFEST_DIR")).join("../ozton-hub"));
    let cancel = CancellationToken::new();
    cancel.cancel();
    for token in [Some(&cancel), None] {
        let metadata = Command::new(env!("CARGO"));
        let mut failed = Command::new("sh");
        failed.args(["-c", "echo failed >&2; exit 17"]);
        let result = compile(&opts, metadata, failed, token, |_| {}).await;
        if token.is_some() {
            assert!(matches!(result, Err(V5Error::Cancelled)));
        } else {
            assert!(
                matches!(result, Err(V5Error::BuildFailed { code: Some(17), diagnostics }) if diagnostics.contains("failed"))
            );
        }
    }
}
