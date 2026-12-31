//! Shared workspace operations.
use std::path::Path;

use serde_json::{json, Value};

use crate::{analysis, execute::Arguments, log, project};

fn sessions(path: &str) -> Result<Vec<log::Session>, crate::WorkspaceError> {
    let s = log::read(Path::new(path))?;
    if s.is_empty() {
        return Err("No decoded sessions".into());
    }
    Ok(s)
}
pub(crate) fn inspect(path: &str) -> Result<Value, crate::WorkspaceError> {
    let summaries = sessions(path)?
        .iter()
        .map(|session| {
            let mut summary = analysis::summary(session);
            if let Some(info) = &session.input {
                summary["input"] = json!(info);
                summary["input"]["streams"] = json!(info.streams);
            }
            summary
        })
        .collect::<Vec<_>>();
    Ok(json!({"schema_version":1,"command":"inspect","result":{"path":path,"sessions":summaries}}))
}

pub(crate) fn session(path: &str, index: usize) -> Result<log::Session, crate::WorkspaceError> {
    let mut s = sessions(path)?;
    if index >= s.len() {
        return Err(format!("Session {index} does not exist; {} available", s.len()).into());
    }
    Ok(s.swap_remove(index))
}
pub(crate) fn dispatch(cmd: &str, input: &Value) -> Result<Value, crate::WorkspaceError> {
    let directory = || input.arg::<&str>("directory").map(Path::new);
    let result = match cmd {
        "calibrate-sessions" => crate::session::calibrate(directory()?, input)?,
        "compare-poses" | "fuse-poses" => {
            crate::pose_comparison::dispatch(input, cmd == "fuse-poses")?
        }
        "session" | "session-compare" | "session-fuse" => {
            crate::synchronized::dispatch(cmd, input)?
        }
        "description-read" => {
            let root = directory()?;
            json!(ozton_simulator::load_project_description(root)?)
        }
        "project-info" => {
            let root = directory()?;
            json!({"firmware":crate::deploy::discover(root)?,"project":project::load(root)?,"metadata":project::manifest_for(root)})
        }
        "builds" => json!(crate::deploy::artifacts(directory()?)?),
        "verify-build" => json!(crate::deploy::verify(directory()?, input.arg("id")?)?),
        "behaviors-read" | "behaviors-save" | "behaviors-assign" => {
            use ozton_simulator::behavior::Library;
            let root = directory()?;
            let before = Library::load(root)?;
            let mut doc = before.clone();
            match cmd {
                "behaviors-save" => doc = serde_json::from_str(input.arg("document_json")?)?,
                "behaviors-assign" => {
                    let names = serde_json::from_str(input.arg("names_json")?)?;
                    doc.routes.insert(input.arg("route")?, names);
                }
                _ => {}
            }
            if doc != before {
                doc.save(root, &before)?;
            }
            json!(doc)
        }
        "sim-job-status" | "sim-job-cancel" => {
            crate::sim::jobs::query(cmd, input["job_id"].as_str())?
        }
        "sim-job-submit" => crate::sim::jobs::submit(directory()?, input)?,
        "sim-routes" => json!(ozton_simulation_runner::batch::jobs::routes(directory()?)?),
        "sim-run" => crate::sim::jobs::run_sync(directory()?, input)?,
        "sim-batch" => crate::sim::jobs::batch_sync(directory()?, input)?,
        "robot-import-onshape" => crate::onshape::import_onshape(input.arg("url")?, directory()?)?,
        "sim-fields" => crate::sim::fields(),
        "init" => {
            let root = directory()?;
            let name = input.arg("name")?;
            let drivetrain = match input["template"].as_str() {
                None => false,
                Some("drivetrain") => true,
                Some(_) => {
                    return Err("Use template drivetrain or omit it for a blank project".into())
                }
            };
            crate::create_project(root, name, drivetrain)?
        }
        "validate" => {
            let p = project::load(Path::new(input.arg::<&str>("robot_json")?))?;
            json!({"valid":true,"warnings":p.validate()?,"project":p})
        }
        "import" => project::import(directory()?, Path::new(input.arg::<&str>("log")?))?,
        "output-history" => {
            json!(serde_json::from_value::<crate::journal::history::Query>(input.clone())?.read()?)
        }
        "runs" => project::list_runs(
            directory()?,
            input
                .arg::<Option<bool>>("include_batches")?
                .unwrap_or(false),
            input.arg::<Option<usize>>("offset")?.unwrap_or(0),
            input.arg("limit")?,
        )?,
        _ => return Err(format!("Unknown command {cmd}").into()),
    };
    Ok(json!({"schema_version":1,"command":cmd,"result":result}))
}
