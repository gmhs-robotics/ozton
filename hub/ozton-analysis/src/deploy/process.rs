use super::*;

// Cargo updates progress with carriage returns, not newlines.
fn read_output(
    reader: &mut impl BufRead,
    mut emit: impl FnMut(String) -> bool,
) -> std::io::Result<()> {
    let mut line = Vec::new();
    loop {
        let buf = reader.fill_buf()?;
        if buf.is_empty() {
            if !line.is_empty() {
                emit(String::from_utf8_lossy(&line).into_owned());
            }
            return Ok(());
        }
        let end = buf.iter().position(|b| matches!(b, b'\r' | b'\n'));
        let n = end.unwrap_or(buf.len());
        line.extend_from_slice(&buf[..n]);
        reader.consume(n + usize::from(end.is_some()));
        if end.is_some() && !line.is_empty() {
            let value = String::from_utf8_lossy(&line).into_owned();
            line.clear();
            if !emit(value) {
                return Ok(());
            }
        }
    }
}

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
    mut cmd: Command,
    cancel: Option<&Arc<AtomicBool>>,
    mut on_line: impl FnMut(bool, &str),
) -> Result<bool, String> {
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("Operation cancelled".into());
    }
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = cmd.spawn().map_err(|e| {
        let tool = Path::new(cmd.get_program());
        if e.kind() == std::io::ErrorKind::NotFound
            && tool.file_stem().is_some_and(|stem| stem == "cargo")
        {
            return CARGO_MISSING.to_owned();
        }
        format!("Could not launch {}: {e}", tool.display())
    })?;
    let (tx, rx) = mpsc::channel();
    let stdout = child.stdout.take().ok_or("Missing stdout")?;
    let stderr = child.stderr.take().ok_or("Missing stderr")?;
    let a = tx.clone();
    let b = tx;
    let reader = |stream: Box<dyn Read + Send>, error: bool, tx: mpsc::Sender<(bool, String)>| {
        std::thread::spawn(move || {
            let mut r = BufReader::new(stream);
            let _ = read_output(&mut r, |line| tx.send((error, line)).is_ok());
        })
    };
    let r1 = reader(Box::new(stdout), false, a);
    let r2 = reader(Box::new(stderr), true, b);
    loop {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            let _ = child.kill();
            let _ = child.wait();
            drop(rx);
            let _ = r1.join();
            let _ = r2.join();
            return Err("Operation cancelled".into());
        }
        match rx.recv_timeout(std::time::Duration::from_millis(100)) {
            Ok((e, line)) => on_line(e, &line),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    let _ = r1.join();
    let _ = r2.join();
    Ok(child.wait().map_err(|e| e.to_string())?.success())
}

/// Even "cargo --version" may start a toolchain download on a fresh machine.
/// Stream rustup diagnostics and keep cancellation active while reading the result.
pub fn query_cargo(
    command: Command,
    cancel: Option<&Arc<AtomicBool>>,
    mut log: impl FnMut(&str),
) -> Result<String, String> {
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
        Err(diagnostic)
    } else {
        Err("Cargo did not return a result".into())
    }
}

#[cfg(test)]
mod output_tests {
    use super::*;

    #[test]
    fn carriage_return_progress_is_streamed() {
        let mut input = BufReader::with_capacity(3, &b"one\rtwo\r\nthree\nfour"[..]);
        let mut rows = Vec::new();
        read_output(&mut input, |line| {
            rows.push(line);
            true
        })
        .unwrap();
        assert_eq!(rows, ["one", "two", "three", "four"]);
    }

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
