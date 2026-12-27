//! Headless CLI, JSON-line agent server, live IPC, and stdio MCP adapter.
mod error;
pub use error::CommandError;

pub mod agent;
pub mod cli;
pub mod diagnostics;
pub use ozton_workspace::instance;
mod commands;
pub mod mcp;
mod pose_comparison;
pub mod sim;
mod synchronized;

pub use ozton_analysis::{analysis, deploy, log, project, tuning};
pub use ozton_robot as description;
