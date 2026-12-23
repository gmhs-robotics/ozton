//! Host-only robot telemetry, log analysis, fitting, project, and deployment core.
pub mod analysis;
pub mod calibration;
pub mod coast_fit;
pub mod csv;
pub mod deploy;
pub mod drivetrain_fit;
pub mod journal;
pub mod log;
pub mod mechanism_playback;
pub mod pose_comparison;
pub mod project;
pub mod recording_timing;
pub mod synchronized;
pub mod tuning;

pub use ozton_robot as description;
