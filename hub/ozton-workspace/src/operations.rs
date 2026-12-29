//! Shared workspace operations.
use std::path::Path;

use serde_json::{json, Value};

pub use crate::session::dispatch_on_session;
use crate::{
    analysis, log, project,
    session::{arg, num},
};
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
        .map(analysis::summary)
        .collect::<Vec<_>>();
    Ok(json!({"schema_version":1,"command":"inspect","result":{"path":path,"sessions":summaries}}))
}

fn session(a: &[String]) -> Result<log::Session, crate::WorkspaceError> {
    let mut s = sessions(arg(a, 1)?)?;
    let index: usize = num(a, 2)?;
    if index >= s.len() {
        return Err(format!("Session {index} does not exist; {} available", s.len()).into());
    }
    Ok(s.swap_remove(index))
}
pub fn dispatch(a: &[String]) -> Result<Value, crate::WorkspaceError> {
    let cmd = a.first().map(String::as_str).ok_or("Missing tool")?;
    let result = match cmd {
        "compare-poses" => crate::pose_comparison::dispatch(&a[1..], false)?,
        "session" | "session-compare" | "session-fuse" => {
            crate::synchronized::dispatch(cmd, &a[1..])?
        }
        "fuse-poses" => crate::pose_comparison::dispatch(&a[1..], true)?,
        "channels" | "events" | "decode" | "query" | "series" | "tracking-error" | "step" => {
            return dispatch_on_session(a, &session(a)?, arg(a, 1)?, num(a, 2)?);
        }
        "description-read" => {
            let root = Path::new(arg(a, 1)?);
            json!(ozton_simulator::load_project_description(root)?)
        }
        "project-info" => {
            let root = Path::new(arg(a, 1)?);
            json!({"firmware":crate::deploy::discover(root)?,"project":project::load(root)?,"metadata":project::manifest_for(root)})
        }
        "builds" => json!(crate::deploy::artifacts(Path::new(arg(a, 1)?))?),
        "verify-build" => json!(crate::deploy::verify(Path::new(arg(a, 1)?), arg(a, 2)?)?),
        "behaviors-read" | "behaviors-save" | "behaviors-assign" => {
            use ozton_simulator::behavior::Library;
            let root = Path::new(arg(a, 1)?);
            let before = Library::load(root)?;
            let mut doc = before.clone();
            match cmd {
                "behaviors-save" => doc = serde_json::from_str(arg(a, 2)?)?,
                "behaviors-assign" => {
                    let names = serde_json::from_str(arg(a, 3)?)?;
                    doc.routes.insert(arg(a, 2)?.to_owned(), names);
                }
                _ => {}
            }
            if doc != before {
                doc.save(root, &before)?;
            }
            json!(doc)
        }
        "sim-run" => {
            let root = Path::new(arg(a, 1)?);
            let route = a
                .get(2)
                .map(String::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .unwrap_or_else(|| crate::sim::default_route_for_project(root));
            let field = a.get(3).map(String::as_str);
            let duration_s: f64 = if a.len() > 4 { num(a, 4)? } else { 25.0 };
            let seed: u64 = if a.len() > 5 { num(a, 5)? } else { 0 };
            crate::sim::run_with_options(
                root,
                &route,
                field,
                duration_s,
                seed,
                crate::sim::Options::parse(a, 6)?,
            )?
        }
        "sim-batch" => {
            let root = Path::new(arg(a, 1)?);
            let route = a
                .get(2)
                .map(String::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .unwrap_or_else(|| crate::sim::default_route_for_project(root));
            let field = a.get(3).map(String::as_str);
            let count: usize = if a.len() > 4 { num(a, 4)? } else { 8 };
            let duration_s: f64 = if a.len() > 5 { num(a, 5)? } else { 25.0 };
            let jitter_mm: f64 = if a.len() > 6 { num(a, 6)? } else { 0.0 };
            let workers: usize = if a.len() > 7 { num(a, 7)? } else { 0 };
            let heading_deg: f64 = if a.len() > 8 { num(a, 8)? } else { 0. };
            crate::sim::batch(
                root,
                &route,
                field,
                count,
                duration_s,
                [jitter_mm, heading_deg],
                workers,
                crate::sim::Options::parse(a, 9)?,
            )?
        }
        "robot-import-onshape" | "sim-import-onshape" => {
            if a.len() != 3 {
                return Err("Usage: robot-import-onshape ONSHAPE_URL PROJECT_DIR".into());
            }
            crate::onshape::import_onshape(arg(a, 1)?, Path::new(arg(a, 2)?))?
        }
        "sim-fields" => crate::sim::fields(),
        "init" => {
            let root = Path::new(arg(a, 1)?);
            let name = arg(a, 2)?.to_owned();
            let drivetrain = match a.get(3).map(String::as_str) {
                None => false,
                Some("drivetrain") => true,
                Some(_) => {
                    return Err("Use template drivetrain or omit it for a blank project".into())
                }
            };
            crate::create_project(root, name, drivetrain)?
        }
        "validate" => {
            let p = project::load(Path::new(arg(a, 1)?))?;
            json!({"valid":true,"warnings":p.validate()?,"project":p})
        }
        "import" => project::import(Path::new(arg(a, 1)?), Path::new(arg(a, 2)?))?,
        "runs" => project::runs(Path::new(arg(a, 1)?))?,
        _ => return Err(format!("Unknown command {cmd}").into()),
    };
    Ok(json!({"schema_version":1,"command":cmd,"result":result}))
}
