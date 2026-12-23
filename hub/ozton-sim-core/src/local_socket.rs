//! Filesystem-backed sockets for local desktop IPC.

/// Child startup can fail before a socket connection exists. Both launchers
/// own a fresh private directory per child and remove it after exit.
pub const FAILURE_FILE: &str = "simulation-error";

pub fn child_failure(dir: &std::path::Path) -> Option<String> {
    std::fs::read_to_string(dir.join(FAILURE_FILE)).ok()
}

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
