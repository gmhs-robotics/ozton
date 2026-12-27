//! Agent-facing interface. One request and one JSON result; never starts a GUI.
use std::path::Path;

use serde_json::{json, Value};

use crate::{analysis, commands::commands, log, project};
pub fn capabilities() -> Value {
    json!({"name":"ozton-hub","schema_version":1,"protocol":"CLI JSON or newline-delimited JSON over stdio (serve) or local MCP (mcp)",
        "commands":crate::cli::usage(),
        "session_index":"zero-based","time":"session-relative seconds, original values retained in fields","pagination":"offset, limit <= 10000",
        "pose_comparison":crate::pose_comparison::help(),
        "effects":"init/import/build/compact/unpack write local files. Build executes trusted project scripts. Upload requires explicit confirmation and is CLI-only; it does not start the program.",
        "cad":"Robot configuration defines CAD units and alignment, device mounts, and joint bindings for articulated replay."})
}

pub fn command_name(args: &[String]) -> &str {
    match args.first().map(String::as_str) {
        None | Some("--help" | "-h") => "capabilities",
        Some(command) if commands().any(|entry| entry.name == command) => command,
        _ => "unknown-command",
    }
}
pub use ozton_workspace::session::dispatch_on_session;
use ozton_workspace::session::{arg, num};
fn sessions(path: &str) -> Result<Vec<log::Session>, String> {
    let s = log::read(Path::new(path)).map_err(|e| e.to_string())?;
    if s.is_empty() {
        return Err("No decoded sessions".into());
    }
    Ok(s)
}
pub(crate) fn inspect(path: &str) -> Result<Value, String> {
    let summaries = sessions(path)?
        .iter()
        .map(analysis::summary)
        .collect::<Vec<_>>();
    Ok(json!({"schema_version":1,"command":"inspect","result":{"path":path,"sessions":summaries}}))
}

fn session(a: &[String]) -> Result<log::Session, String> {
    let mut s = sessions(arg(a, 1)?)?;
    let index: usize = num(a, 2)?;
    if index >= s.len() {
        return Err(format!(
            "Session {index} does not exist; {} available",
            s.len()
        ));
    }
    Ok(s.swap_remove(index))
}
pub fn dispatch(a: &[String]) -> Result<Value, String> {
    let cmd = a.first().map(String::as_str).unwrap_or("capabilities");
    let result = match cmd {
        "capabilities" | "--help" | "-h" => return Ok(capabilities()),
        "workspace-state" => {
            crate::instance::query_state().unwrap_or_else(|| json!({"running":false}))
        }
        "diagnostics-path" => json!({
            "directory": ozton_analysis::journal::directory(),
            "journal": crate::diagnostics::path(),
        }),
        "compact" | "unpack" => {
            if a.len() != 3 {
                return Err(format!("Usage: ozton-cli {cmd} INPUT OUTPUT"));
            }
            let bytes = log::convert(Path::new(&a[1]), Path::new(&a[2]), cmd == "compact")
                .map_err(|e| e.to_string())?;
            json!({"path":a[2], "bytes":bytes})
        }
        "inspect" => return inspect(arg(a, 1)?),
        "compare" => {
            if a.len() < 3 {
                return Err("compare needs at least two logs".into());
            }
            let mut runs = Vec::new();
            for path in &a[1..] {
                runs.push(json!({"path":path,"sessions":sessions(path)?.iter().map(analysis::summary).collect::<Vec<_>>()}));
            }
            json!({"runs":runs,"warning":"Compare matched experiments/builds and measured ground truth; durations alone do not establish accuracy."})
        }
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
            json!(ozton_sim_core::load_project_description(root).map_err(|e| e.to_string())?)
        }
        "project-info" => {
            let root = Path::new(arg(a, 1)?);
            json!({"firmware":crate::deploy::discover(root)?,"project":project::load(root)?,"metadata":project::manifest_for(root)})
        }
        "build" => {
            let root = Path::new(arg(a, 1)?);
            let logging = match arg(a, 2)? {
                "logging" => true,
                "competition" => false,
                _ => return Err("Expected competition or logging".into()),
            };
            json!(crate::deploy::build(root, logging, |s| eprintln!("{s}"))?)
        }
        "builds" => json!(crate::deploy::artifacts(Path::new(arg(a, 1)?))?),
        "verify-build" => json!(crate::deploy::verify(Path::new(arg(a, 1)?), arg(a, 2)?)?),
        "behaviors-read" | "behaviors-save" | "behaviors-assign" => {
            use ozton_sim_core::behavior::Library;
            let root = Path::new(arg(a, 1)?);
            let before = Library::load(root)?;
            let mut doc = before.clone();
            match cmd {
                "behaviors-save" => {
                    doc = serde_json::from_str(arg(a, 2)?).map_err(|e| e.to_string())?
                }
                "behaviors-assign" => {
                    let names = serde_json::from_str(arg(a, 3)?).map_err(|e| e.to_string())?;
                    doc.routes.insert(arg(a, 2)?.to_owned(), names);
                }
                _ => {}
            }
            if doc != before {
                doc.save(root, &before)?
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
        "sim-import-onshape" => {
            if a.len() != 3 {
                return Err("Usage: sim-import-onshape ONSHAPE_URL PROJECT_DIR".into());
            }
            crate::sim::import_onshape(arg(a, 1)?, Path::new(arg(a, 2)?))?
        }
        "sim-fields" => crate::sim::fields(),
        "init" => {
            let root = Path::new(arg(a, 1)?);
            let name = arg(a, 2)?.to_owned();
            match a.get(3).map(String::as_str) {
                None => project::init(root, name)?,
                Some("drivetrain") => project::init_drivetrain(root, name)?,
                Some(_) => return Err("Expected init DIRECTORY NAME [drivetrain]".into()),
            }
        }
        "validate" => {
            let p = project::load(Path::new(arg(a, 1)?))?;
            json!({"valid":true,"warnings":p.validate()?,"project":p})
        }
        "import" => project::import(Path::new(arg(a, 1)?), Path::new(arg(a, 2)?))?,
        "runs" => project::runs(Path::new(arg(a, 1)?))?,
        _ => return Err(format!("Unknown command {cmd}; run capabilities")),
    };
    Ok(json!({"schema_version":1,"command":cmd,"result":result}))
}
pub fn request(line: &str) -> Value {
    let v: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(e) => {
            crate::diagnostics::event("WARN", "invalid JSON request");
            return json!({"schema_version":1,"id":null,"error":e.to_string()});
        }
    };
    let id = v.get("id").cloned().unwrap_or(Value::Null);
    let args: Vec<String> =
        match serde_json::from_value(v.get("args").cloned().unwrap_or(Value::Null)) {
            Ok(a) => a,
            Err(e) => {
                crate::diagnostics::event("WARN", "invalid request arguments");
                return json!({"schema_version":1,"id":id,"error":e.to_string()});
            }
        };
    match crate::diagnostics::operation(command_name(&args), || dispatch(&args)) {
        Ok(v) => json!({"schema_version":1,"id":id,"result":v}),
        Err(e) => json!({"schema_version":1,"id":id,"error":e}),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn create_move_and_reopen_a_robot_without_overwriting_student_code() {
        let home = tempfile::tempdir().unwrap();
        let project = home.path().join("My Robot");
        let initialize = |dir: &Path| {
            dispatch(&[
                "init".into(),
                dir.to_str().unwrap().into(),
                "Robot".into(),
                "drivetrain".into(),
            ])
        };
        let created = initialize(&project).unwrap();
        let new_home = home.path().join("Moved Robot");
        std::fs::rename(project, &new_home).unwrap();
        let source = new_home.join("src/main.rs");
        let mut program = std::fs::read_to_string(&source).unwrap();
        assert!(program.contains("Drivetrain Test"));
        program.push_str("\n// my changes\n");
        std::fs::write(&source, &program).unwrap();
        assert!(initialize(&new_home).is_err());
        assert_eq!(std::fs::read_to_string(&source).unwrap(), program);
        let path = new_home.join("ozton.json");
        let check = dispatch(&["validate".into(), path.to_str().unwrap().into()]).unwrap();
        assert_eq!(check["result"]["project"]["name"], "Robot");
        assert_eq!(check["result"]["valid"], true);
        assert_eq!(created["result"]["warnings"], check["result"]["warnings"]);
        assert_eq!(check["result"]["project"]["geometry_measured"], true);
        let metadata: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
        assert!(metadata.get("drive").is_none());
    }
}
