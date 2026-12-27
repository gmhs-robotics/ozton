use super::*;

/// Actual counts printed by Cargo's progress renderer.
pub fn cargo_progress(line: &str) -> Option<(u32, u32)> {
    let (_, tail) = line.split_once("Building [")?;
    let (_, tail) = tail.split_once(']')?;
    let counts = tail.split_whitespace().next()?.trim_end_matches(':');
    let (done, total) = counts.split_once('/')?;
    let done = done.parse().ok()?;
    let total = total.parse().ok()?;
    (total > 0 && done <= total).then_some((done, total))
}

pub const CARGO_MISSING: &str =
    "Cannot find Cargo. Install Rust from https://rustup.rs and reopen Hub.";

pub fn run(
    cmd: Command,
    cancel: Option<&CancellationToken>,
    on_line: impl FnMut(bool, &str),
) -> Result<bool, crate::AnalysisError> {
    let tool = PathBuf::from(cmd.get_program());
    Ok(crate::io_runtime()?
        .block_on(ozton_v5::process::run(cmd.into(), cancel, on_line))
        .map(|status| status.success())
        .map_err(|error| match error {
            ozton_v5::V5Error::Cancelled => "Operation cancelled".into(),
            ozton_v5::V5Error::Io(e)
                if e.kind() == std::io::ErrorKind::NotFound
                    && tool.file_stem().is_some_and(|stem| stem == "cargo") =>
            {
                CARGO_MISSING.into()
            }
            e => format!("Could not run {}: {e}", tool.display()),
        })?)
}

/// Even "cargo --version" may start a toolchain download on a fresh machine.
/// Stream rustup diagnostics and keep cancellation active while reading the result.
pub fn query_cargo(
    command: Command,
    cancel: Option<&CancellationToken>,
    mut log: impl FnMut(&str),
) -> Result<String, crate::AnalysisError> {
    let mut result = String::new();
    let mut diagnostic = String::new();
    let success = run(command, cancel, |err, line| {
        if err {
            log(line);
            diagnostic.clear();
            diagnostic.push_str(line);
        } else {
            result.push_str(line);
        }
    })?;
    if success && !result.is_empty() {
        Ok(result)
    } else if !diagnostic.is_empty() {
        Err(diagnostic.into())
    } else {
        Err("Cargo did not return a result".into())
    }
}

#[cfg(test)]
mod output_tests {
    use super::*;

    #[test]
    fn parses_only_valid_cargo_counts() {
        assert_eq!(
            cargo_progress("    Building [====>    ] 17/42: ozton"),
            Some((17, 42))
        );
        assert_eq!(
            cargo_progress("\x1b[K    Building [==] 42/42"),
            Some((42, 42))
        );
        assert_eq!(cargo_progress("Building [=] 7/2"), None);
        assert_eq!(cargo_progress("Building [=] 0/0"), None);
    }
}
