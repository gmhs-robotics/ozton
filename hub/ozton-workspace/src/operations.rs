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
        "sim-run" | "sim-batch" => {
            let root = directory()?;
            let route = input
                .arg::<Option<String>>("route")?
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| crate::sim::default_route_for_project(root));
            let field = input["field"].as_str().or(Some("auto"));
            let duration = input.arg::<Option<f64>>("duration_s")?.unwrap_or(25.0);
            let options = crate::sim::Options::parse(input["mode"].as_str())?;
            if cmd == "sim-run" {
                crate::sim::run_with_options(
                    root,
                    &route,
                    field,
                    duration,
                    input.arg::<Option<u64>>("seed")?.unwrap_or_default(),
                    options,
                )?
            } else {
                crate::sim::batch(
                    root,
                    &route,
                    field,
                    input.arg::<Option<usize>>("count")?.unwrap_or(8),
                    duration,
                    [
                        input.arg::<Option<f64>>("jitter_mm")?.unwrap_or_default(),
                        input
                            .arg::<Option<f64>>("heading_jitter_deg")?
                            .unwrap_or_default(),
                    ],
                    input.arg::<Option<usize>>("workers")?.unwrap_or_default(),
                    options,
                )?
            }
        }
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
        "runs" => project::runs(directory()?)?,
        _ => return Err(format!("Unknown command {cmd}").into()),
    };
    Ok(json!({"schema_version":1,"command":cmd,"result":result}))
}
