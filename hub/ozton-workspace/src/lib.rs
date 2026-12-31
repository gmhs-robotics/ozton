//! Project, simulation and recording operations shared by Hub and MCP.
mod error;
pub use error::WorkspaceError;

pub mod capture;
pub mod field;
pub mod instance;
pub mod onshape;
mod session;

pub mod commands;
mod execute;
mod operations;
pub use execute::{execute, Request};
mod pose_comparison;
pub mod sim;
mod synchronized;
pub use ozton_analysis::{analysis, deploy, journal, log, project};
pub use ozton_robot as description;

/// Allocate names from one sequence across live and simulated recordings.
pub fn capture_name(kind: &str) -> String {
    use std::{
        sync::atomic::{AtomicU64, Ordering},
        time::{SystemTime, UNIX_EPOCH},
    };
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    format!(
        "{kind}-{stamp}-{}-{}.log",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    )
}

pub fn create_project(
    root: &std::path::Path,
    name: String,
    drivetrain: bool,
) -> Result<serde_json::Value, WorkspaceError> {
    let create = if drivetrain {
        project::init_drivetrain
    } else {
        project::init
    };
    Ok(create(root, name)?)
}
