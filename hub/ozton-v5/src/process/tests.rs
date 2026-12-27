use std::{
    io::Read,
    net::{TcpListener, TcpStream},
    time::Duration,
};

use super::*;

#[tokio::test]
async fn handles_progress_partial_utf8_and_eof() -> io::Result<()> {
    let mut input = BufReader::with_capacity(2, &b"one\rtwo\r\nthree\nfour\xff"[..]);
    let mut rows = Vec::new();
    let mut bytes = Vec::new();
    while let Some(line) = next_line(&mut input, &mut bytes).await? {
        rows.push(line);
    }
    assert_eq!(rows, ["one", "two", "three", "four�"]);
    Ok(())
}

#[tokio::test]
async fn pre_cancelled_command_never_launches() {
    let token = CancellationToken::new();
    token.cancel();
    let result = run(Command::new("nonexistent-tool"), Some(&token), |_, _| {}).await;
    assert!(matches!(result, Err(V5Error::Cancelled)));
}

fn helper(mode: &str) -> io::Result<std::process::Command> {
    let mut cmd = std::process::Command::new(std::env::current_exe()?);
    cmd.args(["--exact", "process::tests::subprocess", "--nocapture"])
        .env("OZTON_TEST_PROCESS", mode);
    Ok(cmd)
}

#[test]
fn subprocess() -> io::Result<()> {
    match std::env::var("OZTON_TEST_PROCESS").as_deref() {
        Ok("parent") => {
            helper("child")?.status()?;
        }
        Ok("child") => {
            // The parent test observes EOF only when this descendant exits.
            let _connection =
                TcpStream::connect(std::env::var("OZTON_TEST_ADDR").map_err(io::Error::other)?)?;
            eprintln!("child ready");
            std::thread::sleep(Duration::from_secs(15));
        }
        _ => {}
    }
    Ok(())
}

#[tokio::test]
async fn cancellation_closes_descendant_pipes() -> Result<(), Box<dyn std::error::Error>> {
    let token = CancellationToken::new();
    let mut cmd = Command::from(helper("parent")?);
    let listener = TcpListener::bind(("127.0.0.1", 0))?;
    cmd.env("OZTON_TEST_ADDR", listener.local_addr()?.to_string());
    let result = tokio::time::timeout(
        Duration::from_secs(5),
        run(cmd, Some(&token), |err, line| {
            if err && line.contains("child ready") {
                token.cancel();
            }
        }),
    )
    .await?;
    assert!(matches!(result, Err(V5Error::Cancelled)));
    listener.set_nonblocking(true)?;
    let (mut stream, _) = listener.accept()?;
    stream.set_read_timeout(Some(Duration::from_secs(5)))?;
    match stream.read(&mut [0]) {
        Ok(0) => Ok(()),
        Err(e) if e.kind() == io::ErrorKind::ConnectionReset => Ok(()),
        other => Err(format!("Descendant still has the socket open: {other:?}").into()),
    }
}
