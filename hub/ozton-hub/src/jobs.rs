//! Small JSON client for scripts. Async jobs need a persistent owner.
use ozton_workspace::{instance::Connection, Request, WorkspaceError};
use serde_json::Value;

#[derive(clap::Subcommand)]
pub enum Command {
    /// Submit a simulation using sim_job_submit JSON.
    #[command(name = "sim-job-submit")]
    JobSubmit { json: String },
    /// Inspect a simulation or list active and recent jobs.
    #[command(name = "sim-job-status")]
    JobStatus { job_id: Option<String> },
    /// Cancel a simulation job.
    #[command(name = "sim-job-cancel")]
    JobCancel { job_id: String },
    /// Discover the project's registered routes.
    #[command(name = "sim-routes")]
    Routes { directory: Option<String> },
    /// Run a simulation synchronously using sim_run JSON.
    #[command(name = "sim-run")]
    Run { json: String },
    /// Run a seed batch synchronously using sim_batch JSON.
    #[command(name = "sim-batch")]
    Batch { json: String },
}

pub fn execute(command: Command) -> Result<(), WorkspaceError> {
    use Command::*;
    let (name, mut input) = match command {
        JobSubmit { json } => ("sim_job_submit", serde_json::from_str(&json)?),
        Run { json } => ("sim_run", serde_json::from_str(&json)?),
        Batch { json } => ("sim_batch", serde_json::from_str(&json)?),
        Routes { directory } => ("sim_routes", serde_json::json!({"directory":directory})),
        JobStatus { job_id } => ("sim_job_status", serde_json::json!({"job_id":job_id})),
        JobCancel { job_id } => ("sim_job_cancel", serde_json::json!({"job_id":job_id})),
    };
    if let Some(Value::String(dir)) = input.get_mut("directory") {
        *dir = std::path::absolute(&*dir)?.to_string_lossy().into_owned();
    }
    let req = Request {
        name: name.into(),
        arguments: serde_json::from_value(input)?,
    };
    let response = match Connection::connect("Ozton CLI", name == "sim_job_status", false)? {
        Some(mut hub) => hub.execute(req)?,
        None if name.starts_with("sim_job_") => {
            return Err(
                "Start Hub for asynchronous CLI jobs, or use a persistent MCP session".into(),
            )
        }
        None => ozton_workspace::execute(req, None, false)?,
    };
    println!("{response}");
    Ok(())
}
