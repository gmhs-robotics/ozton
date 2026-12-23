//! Filesystem-backed sockets for local desktop IPC.

#[cfg(unix)]
pub use std::os::unix::net::{UnixListener, UnixStream};

#[cfg(windows)]
pub use uds_windows::{UnixListener, UnixStream};

/// Use a short socket path when Unix has a long customized temp directory.
pub fn temp_root() -> std::path::PathBuf {
    let path = std::env::temp_dir();
    #[cfg(unix)]
    if path.as_os_str().len() > 60 {
        return "/tmp".into();
    }
    path
}
