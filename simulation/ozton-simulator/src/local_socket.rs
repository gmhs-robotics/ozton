//! Filesystem-backed sockets for local desktop IPC.

#[cfg(unix)]
pub use std::os::unix::net::{UnixListener, UnixStream};

#[cfg(windows)]
pub use uds_windows::{UnixListener, UnixStream};

/// The Hub gives a robot this long to stop before terminating a wedged program.
pub const STOP_GRACE: std::time::Duration = std::time::Duration::from_secs(2);

/// Signal the end of telemetry and let the host close its command channel.
/// Closing with unread commands can reset the socket and lose the final frames.
pub fn finish_telemetry(mut stream: UnixStream) -> std::io::Result<()> {
    stream.shutdown(std::net::Shutdown::Write)?;
    stream.set_nonblocking(false)?;
    stream.set_read_timeout(Some(STOP_GRACE))?;
    std::io::copy(&mut stream, &mut std::io::sink())?;
    Ok(())
}

/// Use a short socket path when Unix has a long customized temp directory.
pub fn temp_root() -> std::path::PathBuf {
    let path = std::env::temp_dir();
    #[cfg(unix)]
    if path.as_os_str().len() > 60 {
        return "/tmp".into();
    }
    path
}
