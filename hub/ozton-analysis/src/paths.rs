//! Shared locations for host settings, locks and local IPC.
use std::path::PathBuf;

pub fn settings_dir() -> PathBuf {
    user_settings_dir().unwrap_or_else(|| PathBuf::from("./ozton-hub"))
}

/// Keep existing Hub installations and the interprocess upload lock together.
pub(crate) fn user_settings_dir() -> Option<PathBuf> {
    std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|path| PathBuf::from(path).join(".config")))
        .or_else(|| std::env::var_os("APPDATA").map(PathBuf::from))
        .or_else(dirs::config_dir)
        .map(|path| path.join("ozton-hub"))
}

pub fn runtime_dir() -> PathBuf {
    if let Some(path) = std::env::var_os("OZTON_RUNTIME_DIR").filter(|path| !path.is_empty()) {
        return path.into();
    }
    #[cfg(windows)]
    let runtime = std::env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .or_else(dirs::data_local_dir)
        .map(|dir| dir.join("ozton-hub"));
    #[cfg(unix)]
    let runtime = std::env::var_os("XDG_RUNTIME_DIR")
        .map(|path| PathBuf::from(path).join("ozton-hub"))
        .or_else(user_settings_dir);
    runtime.unwrap_or_else(|| std::env::temp_dir().join("ozton-hub"))
}
