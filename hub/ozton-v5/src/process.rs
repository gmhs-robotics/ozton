//! Cargo subprocess management shared by firmware and simulator builds.
use std::{
    io,
    process::{ExitStatus, Stdio},
};

use process_wrap::tokio::{CommandWrap, KillOnDrop};
use tokio::{
    io::{AsyncBufReadExt, AsyncRead, BufReader},
    process::Command,
};

use crate::{CancellationToken, V5Error, V5Result};

/// Stream both pipes on the caller's task. Cancellation covers silent builds and
/// descendants holding a pipe open after Cargo exits.
pub async fn run(
    mut command: Command,
    cancel: Option<&CancellationToken>,
    mut on_line: impl FnMut(bool, &str),
) -> V5Result<ExitStatus> {
    let never = CancellationToken::new();
    let cancel = cancel.unwrap_or(&never);
    if cancel.is_cancelled() {
        return Err(V5Error::Cancelled);
    }
    command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut command = CommandWrap::from(command);
    command.wrap(KillOnDrop);
    #[cfg(unix)]
    command.wrap(process_wrap::tokio::ProcessGroup::leader());
    #[cfg(windows)]
    command.wrap(process_wrap::tokio::JobObject);
    let mut child = command.spawn()?;

    let result = tokio::select! {
        biased;
        () = cancel.cancelled() => Err(V5Error::Cancelled),
        result = async {
            let stdout = child.stdout().take().ok_or_else(|| io::Error::other("Missing stdout"))?;
            let stderr = child.stderr().take().ok_or_else(|| io::Error::other("Missing stderr"))?;
            drain(stdout, stderr, &mut on_line).await?;
            child.wait().await
        } => result.map_err(V5Error::Io),
    };
    if result.is_err() {
        // A child can exit between the last read and the cancellation signal.
        if let Err(error) = child.start_kill()
            && child.try_wait()?.is_none()
        {
            return Err(error.into());
        }
        child.wait().await?;
    }
    result
}

async fn drain(
    stdout: impl AsyncRead + Unpin,
    stderr: impl AsyncRead + Unpin,
    mut emit: impl FnMut(bool, &str),
) -> io::Result<()> {
    let mut out = BufReader::new(stdout);
    let mut err = BufReader::new(stderr);
    let mut out_line = Vec::new();
    let mut err_line = Vec::new();
    let (mut read_out, mut read_err) = (true, true);
    while read_out || read_err {
        tokio::select! {
            line = next_line(&mut out, &mut out_line), if read_out => match line? {
                Some(line) => emit(false, &line),
                None => read_out = false,
            },
            line = next_line(&mut err, &mut err_line), if read_err => match line? {
                Some(line) => emit(true, &line),
                None => read_err = false,
            }
        }
    }
    Ok(())
}

// Cargo uses CR for progress. Keep partially read bytes outside the future
// because select! drops the pending read whenever the other pipe wins.
async fn next_line(
    reader: &mut (impl tokio::io::AsyncBufRead + Unpin),
    pending: &mut Vec<u8>,
) -> io::Result<Option<String>> {
    loop {
        let buf = reader.fill_buf().await?;
        if buf.is_empty() {
            if pending.is_empty() {
                return Ok(None);
            }
            break;
        }
        let end = buf.iter().position(|b| matches!(b, b'\r' | b'\n'));
        let n = end.unwrap_or(buf.len());
        pending.extend_from_slice(&buf[..n]);
        reader.consume(n + usize::from(end.is_some()));
        if end.is_some() && !pending.is_empty() {
            break;
        }
    }
    let line = String::from_utf8_lossy(pending).into_owned();
    pending.clear();
    Ok(Some(line))
}

#[cfg(test)]
mod tests;
