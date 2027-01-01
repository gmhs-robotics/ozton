//! Project, simulation and recording operations shared by Hub and MCP.
mod error {
    #[derive(Debug, thiserror::Error)]
    pub enum WorkspaceError {
        #[error(transparent)]
        Game(#[from] ozton_simulator::GameError),
        #[error(transparent)]
        SimulationRun(#[from] ozton_simulation_runner::RunError),
        #[error(transparent)]
        Spec(#[from] ozton_robot_model::SpecError),
        #[error(transparent)]
        Description(#[from] ozton_robot::DescriptionError),
        #[error(transparent)]
        Import(#[from] ozton_onshape_import::ImportError),

        #[error(transparent)]
        Io(#[from] std::io::Error),
        #[error(transparent)]
        Json(#[from] serde_json::Error),
        #[error(transparent)]
        Analysis(#[from] ozton_analysis::AnalysisError),
        #[error(transparent)]
        Simulation(#[from] ozton_simulator::SimulationError),
        #[error("{0}")]
        InvalidRequest(String),
    }

    impl From<String> for WorkspaceError {
        fn from(message: String) -> Self {
            Self::InvalidRequest(message)
        }
    }

    impl From<&str> for WorkspaceError {
        fn from(message: &str) -> Self {
            Self::InvalidRequest(message.into())
        }
    }
}
pub use error::WorkspaceError;

pub mod calibration;
pub mod capture;
pub mod field;
pub mod instance;
pub mod onshape;
mod session;

pub mod commands;
mod execute;
mod operations;
pub(crate) use execute::execute;
pub use execute::Request;
mod pose_comparison;
pub mod sim;
mod synchronized {
    use std::path::Path;

    use ozton_analysis::{
        analysis,
        pose_comparison::{self, Alignment, FusionOptions},
        synchronized::SynchronizedSession,
    };
    use serde_json::{json, Value};

    use crate::execute::Arguments;

    pub(crate) fn dispatch(command: &str, input: &Value) -> Result<Value, crate::WorkspaceError> {
        let combined = SynchronizedSession::open(Path::new(input.arg::<&str>("log")?))?;
        match command {
            "session" => {
                let start: i64 = input.arg("start_us")?;
                let end: i64 = input.arg("end_us")?;
                if start > end {
                    return Err("Start must precede end".into());
                }
                Ok(json!({
                    "inputs": combined.inputs().map(|(info, source)| json!({
                        "input": info.id, "entity": info.entity, "epoch": info.epoch,
                        "clock": info.clock, "segments": info.segments, "streams": info.streams,
                        "references": info.references, "source_integrity": info.source_integrity,
                        "skipped": source.skipped, "integrity": source.recording_integrity,
                        "provenance": source.rows.iter().filter(|row| row.timestamp_us.is_none())
                            .map(analysis::row).collect::<Vec<_>>()
                    })).collect::<Vec<_>>(),
                    "rows": combined.rows(start, end).into_iter().map(|entry| json!({
                        "input": entry.input, "entity": entry.entity, "epoch": entry.epoch,
                        "session_us": entry.session_us, "uncertainty_us": entry.uncertainty_us,
                        "record": analysis::row(entry.row)
                    })).collect::<Vec<_>>()
                }))
            }
            "session-compare" | "session-fuse" => {
                let (left, left_clock) = combined.pose_epoch(
                    input.arg("left_input")?,
                    input.arg("left_epoch")?,
                    input.arg("left_source")?,
                )?;
                let (right, right_clock) = combined.pose_epoch(
                    input.arg("right_input")?,
                    input.arg("right_epoch")?,
                    input.arg("right_source")?,
                )?;
                let alignment = Alignment::Synchronized {
                    left: left_clock,
                    right: right_clock,
                };
                let gap = input.arg("max_gap_s")?;
                if command == "session-compare" {
                    Ok(pose_comparison::compare(left, right, alignment, gap)?)
                } else {
                    let options: FusionOptions = input.arg("options")?;
                    let output = Path::new(input.arg::<&str>("output_log")?);
                    Ok(pose_comparison::fuse_to_recording(
                        left, right, alignment, gap, options, output,
                    )?)
                }
            }
            _ => Err("Unknown synchronized session operation".into()),
        }
    }
}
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
) -> Result<serde_json::Value, WorkspaceError> {
    Ok(project::init(root, name)?)
}
