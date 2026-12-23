//! Headless CLI, JSON-line agent server, live IPC, and stdio MCP adapter.
pub mod agent;
pub mod diagnostics;
pub mod instance;
pub mod mcp;
mod pose_comparison;
pub mod sim;
mod synchronized;

pub use ozton_analysis::{
    analysis, calibration, coast_fit, csv, deploy, drivetrain_fit, log, project, tuning,
};
pub use ozton_robot as description;
