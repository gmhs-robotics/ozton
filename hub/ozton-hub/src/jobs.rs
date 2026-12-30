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

fn build_request(command: Command) -> Result<Request, WorkspaceError> {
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
    Ok(Request {
        name: name.into(),
        arguments: serde_json::from_value(input)?,
    })
}

fn dispatch_without_hub(req: Request) -> Result<Value, WorkspaceError> {
    if req.name.starts_with("sim_job_") {
        return Err("Start Hub for asynchronous CLI jobs, or use a persistent MCP session".into());
    }
    ozton_workspace::execute(req, None, false)
}

pub fn execute(command: Command) -> Result<(), WorkspaceError> {
    let req = build_request(command)?;
    let response = match Connection::connect("Ozton CLI", req.name == "sim_job_status", false)? {
        Some(mut hub) => hub.execute(req)?,
        None => dispatch_without_hub(req)?,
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
    fn cli_builds_requests_for_async_and_synchronous_sim_subcommands() {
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

        let run = Cli::try_parse_from([
            "ozton",
            "sim-run",
            r#"{"directory":".","seed":42,"duration_s":10}"#,
        ])
        .unwrap();
        let req = build_request(run.command).unwrap();
        assert_eq!(req.name, "sim_run");
        assert_eq!(req.arguments["seed"], 42);
        assert_eq!(req.arguments["duration_s"], 10);
        assert!(std::path::Path::new(req.arguments["directory"].as_str().unwrap()).is_absolute());

        let batch = Cli::try_parse_from([
            "ozton",
            "sim-batch",
            r#"{"directory":".","count":4,"jitter_mm":10}"#,
        ])
        .unwrap();
        let req = build_request(batch.command).unwrap();
        assert_eq!(req.name, "sim_batch");
        assert_eq!(req.arguments["count"], 4);
        assert_eq!(req.arguments["jitter_mm"], 10);
        assert!(std::path::Path::new(req.arguments["directory"].as_str().unwrap()).is_absolute());
    }

    #[test]
    fn no_hub_dispatch_requires_hub_only_for_async_jobs() {
        for args in [
            vec!["ozton", "sim-job-submit", r#"{"directory":"."}"#],
            vec!["ozton", "sim-job-status"],
            vec!["ozton", "sim-job-cancel", "job-1"],
        ] {
            let cli = Cli::try_parse_from(args).unwrap();
            let err = dispatch_without_hub(build_request(cli.command).unwrap())
                .unwrap_err()
                .to_string();
            assert!(err.contains("Start Hub for asynchronous CLI jobs"), "{err}");
        }

        let example = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a");
        let run_json = serde_json::json!({
            "directory": example,
            "duration_s": 0.0,
        })
        .to_string();
        let run = Cli::try_parse_from(["ozton", "sim-run", &run_json]).unwrap();
        let run_err = dispatch_without_hub(build_request(run.command).unwrap())
            .unwrap_err()
            .to_string();
        assert!(!run_err.contains("Start Hub"), "{run_err}");
        assert_ne!(run_err, "Unknown operation");

        let batch_json = serde_json::json!({
            "directory": example,
            "jitter_mm": -1.0,
        })
        .to_string();
        let batch = Cli::try_parse_from(["ozton", "sim-batch", &batch_json]).unwrap();
        let batch_err = dispatch_without_hub(build_request(batch.command).unwrap())
            .unwrap_err()
            .to_string();
        assert!(batch_err.contains("jitter"), "{batch_err}");

        let missing = tempfile::tempdir().unwrap();
        let missing_dir = missing.path().join("absent").display().to_string();
        let routes = Cli::try_parse_from(["ozton", "sim-routes", &missing_dir]).unwrap();
        let routes_err = dispatch_without_hub(build_request(routes.command).unwrap())
            .unwrap_err()
            .to_string();
        assert!(!routes_err.contains("Start Hub"), "{routes_err}");
        assert_ne!(routes_err, "Unknown operation");
    }
}
