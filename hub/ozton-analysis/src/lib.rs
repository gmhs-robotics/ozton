//! Host-only robot telemetry, log analysis, project, and deployment core.
mod error;
pub use error::AnalysisError;

pub mod analysis;
pub mod calibration;
pub mod deploy;
pub mod journal;
pub mod log;
pub mod mechanism_playback;
pub mod paths;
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
