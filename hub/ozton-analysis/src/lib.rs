//! Host-only robot telemetry, log analysis, project, and deployment core.
mod error {
    #[derive(Debug, thiserror::Error)]
    pub enum AnalysisError {
        #[error(transparent)]
        Clock(#[from] std::time::SystemTimeError),
        #[error(transparent)]
        Io(#[from] std::io::Error),
        #[error(transparent)]
        Json(#[from] serde_json::Error),
        #[error(transparent)]
        Simulation(#[from] ozton_simulator::SimulationError),
        #[error(transparent)]
        Spec(#[from] ozton_robot_model::SpecError),
        #[error(transparent)]
        Description(#[from] ozton_robot::DescriptionError),
        #[error(transparent)]
        V5(#[from] ozton_v5::V5Error),
        #[error(transparent)]
        TomlDecode(#[from] toml::de::Error),
        #[error("{0}")]
        Invalid(String),
    }

    impl From<String> for AnalysisError {
        fn from(message: String) -> Self {
            Self::Invalid(message)
        }
    }

    impl From<&str> for AnalysisError {
        fn from(message: &str) -> Self {
            Self::Invalid(message.into())
        }
    }
}
pub use error::AnalysisError;

pub mod analysis;
pub mod calibration;
pub mod deploy;
pub mod journal;
pub mod log;
pub mod mechanism_playback {
    //! Decode a single recorded mechanism observation.
    use ozton_log::{JointPosition, JointSource, JointUnit};

    use crate::log::Row;

    pub const MAX_GAP_S: f64 = 0.25;

    pub fn read_joint(row: &Row) -> Option<JointPosition<'_>> {
        let source = match row.text("source") {
            "robot" => JointSource::Robot,
            "truth" | "simulation" => JointSource::Reference,
            _ => return None,
        };
        let unit = match row.text("unit") {
            "m" => JointUnit::Metres,
            "rad" => JointUnit::Radians,
            _ => return None,
        };
        let name = row.text("name");
        if name.is_empty() {
            return None;
        }
        Some(JointPosition {
            source,
            name,
            unit,
            position: row
                .num("position")
                .filter(|value| (*value as f32).is_finite())?,
            velocity: row
                .num("velocity")
                .filter(|value| (*value as f32).is_finite()),
        })
    }
}
pub mod paths {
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
}
pub mod pose_comparison;
pub mod project;
pub mod recording;
pub mod recording_timing;
pub mod route;
pub mod synchronized;
pub mod tuning;

pub use ozton_robot as description;

/// Shared I/O driver for synchronous host workers. Keep GPUI and CPU work
/// on their own executors and call block_on only from blocking threads.
pub fn io_runtime() -> Result<&'static tokio::runtime::Runtime, crate::AnalysisError> {
    use std::sync::LazyLock;
    static RUNTIME: LazyLock<std::io::Result<tokio::runtime::Runtime>> = LazyLock::new(|| {
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .thread_name("ozton-io")
            .enable_all()
            .build()
    });
    Ok(RUNTIME.as_ref().map_err(ToString::to_string)?)
}
