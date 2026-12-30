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
}

fn build_request(command: Command) -> Result<Request, WorkspaceError> {
    use Command::*;
    let (name, mut input) = match command {
        JobSubmit { json } => ("sim_job_submit", serde_json::from_str(&json)?),
        Routes { directory } => ("sim_routes", serde_json::json!({"directory":directory})),
        JobStatus { job_id } => ("sim_job_status", serde_json::json!({"job_id":job_id})),
        JobCancel { job_id } => ("sim_job_cancel", serde_json::json!({"job_id":job_id})),
    };
    if let Some(Value::String(dir)) = input.get_mut("directory") {
        *dir = std::path::absolute(&*dir)?.to_string_lossy().into_owned();
    }
    Ok(Request {
        name: name.into(),
        arguments: serde_json::from_value(input)?,
    })
}

pub fn execute(command: Command) -> Result<(), WorkspaceError> {
    let req = build_request(command)?;
    let response = match Connection::connect("Ozton CLI", req.name == "sim_job_status", false)? {
        Some(mut hub) => hub.execute(req)?,
        None if req.name.starts_with("sim_job_") => {
            return Err(
                "Start Hub for asynchronous CLI jobs, or use a persistent MCP session".into(),
            )
        }
        None => ozton_workspace::execute(req, None, false)?,
    };
    println!("{response}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use clap::Parser;

    use super::*;

    #[derive(Parser)]
    struct Cli {
        #[command(subcommand)]
        command: Command,
    }

    #[test]
    fn cli_routes_only_shared_sim_job_subcommands() {
        let submit = Cli::try_parse_from([
            "ozton",
            "sim-job-submit",
            r#"{"directory":".","kind":"single","seed":7}"#,
        ])
        .unwrap();
        let req = build_request(submit.command).unwrap();
        assert_eq!(req.name, "sim_job_submit");
        assert_eq!(req.arguments["kind"], "single");
        assert_eq!(req.arguments["seed"], 7);
        assert!(std::path::Path::new(req.arguments["directory"].as_str().unwrap()).is_absolute());

        let status = Cli::try_parse_from(["ozton", "sim-job-status", "job-1"]).unwrap();
        let req = build_request(status.command).unwrap();
        assert_eq!(req.name, "sim_job_status");
        assert_eq!(req.arguments["job_id"], "job-1");

        let cancel = Cli::try_parse_from(["ozton", "sim-job-cancel", "job-1"]).unwrap();
        let req = build_request(cancel.command).unwrap();
        assert_eq!(req.name, "sim_job_cancel");
        assert_eq!(req.arguments["job_id"], "job-1");

        let routes = Cli::try_parse_from(["ozton", "sim-routes", "."]).unwrap();
        let req = build_request(routes.command).unwrap();
        assert_eq!(req.name, "sim_routes");
        assert!(std::path::Path::new(req.arguments["directory"].as_str().unwrap()).is_absolute());

        for removed in ["sim-run", "sim-batch"] {
            assert!(Cli::try_parse_from(["ozton", removed, "{}"]).is_err());
        }
    }
}
