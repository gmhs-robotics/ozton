//! Agent-facing interface. One request and one JSON result; never starts a GUI.
mod channels;

use std::{collections::HashSet, fs::File, io::BufReader, path::Path, sync::OnceLock};

use serde_json::{Value, json};

use crate::{analysis, calibration, coast_fit, csv, log, project, tuning};
pub fn capabilities() -> Value {
    json!({"name":"ozton-hub","schema_version":1,"protocol":"CLI JSON or newline-delimited JSON over stdio (serve) or local MCP (mcp)",
        "commands":[
        "capabilities","workspace-state","diagnostics-path","inspect LOG","compare LOG LOG ...",crate::pose_comparison::USAGE,crate::pose_comparison::FUSION_USAGE,"channels LOG SESSION","events LOG SESSION [OFFSET LIMIT]",
        "query LOG SESSION KIND START_S END_S OFFSET LIMIT","series LOG SESSION CHANNEL START_S END_S OFFSET LIMIT",
        "session MANIFEST START_US END_US","session-compare MANIFEST INPUT SOURCE INPUT SOURCE GAP_S","session-fuse MANIFEST INPUT SOURCE INPUT SOURCE GAP_S OPTIONS_JSON NEW_LOG",
        "decode LOG SESSION OFFSET LIMIT","export LOG jsonl|text (CLI only; streaming output)","calibrate CSV [EXPERIMENT]",
        "tracking-error LOG SESSION TARGET MEASURED START_S END_S MAX_AGE_S",
        "fit-response LOG SESSION INPUT OUTPUT START_S END_S DT_S MAX_DELAY_S LAMBDA_S",
        "fit-feedforward LOG SESSION SPEED ACCEL VOLTS START_S END_S MAX_AGE_S",
        "step LOG SESSION OUTPUT START_S END_S INITIAL TARGET BAND_FRACTION","fit-drive-load LOG SESSION PROJECT START_S END_S","fit-pulses LOG SESSION","fit-coast LOG SESSION",
        "description-read DIRECTORY","project-info DIRECTORY","build DIRECTORY competition|logging [nix]","builds DIRECTORY","verify-build DIRECTORY ID","upload DIRECTORY ID SLOT --confirm [cold] (CLI only)","sim-run DIRECTORY [ROUTE] [FIELD] [DURATION_S] [SEED]","sim-batch DIRECTORY [ROUTE] [FIELD] [COUNT] [DURATION_S] [JITTER_MM] [WORKERS] [HEADING_JITTER_DEG]","sim-calibrate DIRECTORY LOG [MAX_ITERS] [OUT_PARAMS_JSON] [CAMERA_JSON]","sim-import-onshape ONSHAPE_URL PROJECT_DIR","sim-fields","init DIRECTORY NAME","validate DIRECTORY","import DIRECTORY LOG","runs DIRECTORY","serve","mcp"],
        "session_index":"zero-based","time":"session-relative seconds, original values retained in fields","pagination":"offset, limit <= 10000",
        "pose_comparison":crate::pose_comparison::help(),
        "effects":"init/import/build write local files. Build executes trusted project scripts. Upload requires explicit confirmation and is CLI-only; it does not start the program.",
        "cad":"Robot configuration defines CAD units and alignment, device mounts, and joint bindings for articulated replay."})
}

pub fn command_name(args: &[String]) -> &str {
    static COMMANDS: OnceLock<HashSet<String>> = OnceLock::new();
    let names = COMMANDS.get_or_init(|| {
        capabilities()["commands"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|value| {
                value
                    .as_str()?
                    .split_ascii_whitespace()
                    .next()
                    .map(str::to_owned)
            })
            .collect()
    });
    match args.first().map(String::as_str) {
        None | Some("--help" | "-h") => "capabilities",
        Some(command) if names.contains(command) => command,
        _ => "unknown-command",
    }
}
fn arg(a: &[String], i: usize) -> Result<&str, String> {
    a.get(i)
        .map(String::as_str)
        .ok_or_else(|| format!("Missing argument {i}; run capabilities"))
}
fn num<T: std::str::FromStr>(a: &[String], i: usize) -> Result<T, String> {
    arg(a, i)?
        .parse()
        .map_err(|_| format!("Invalid numeric argument {i}"))
}
fn sessions(path: &str) -> Result<Vec<log::Session>, String> {
    let s = log::read(Path::new(path)).map_err(|e| e.to_string())?;
    if s.is_empty() {
        return Err("No decoded sessions".into());
    }
    Ok(s)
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
fn page<'a, T>(items: impl Iterator<Item = T>, offset: usize, limit: usize) -> Result<Value, String>
where
    T: serde::Serialize + 'a,
{
    if limit == 0 || limit > 10000 {
        return Err("limit must be 1..10000".into());
    }
    let mut iter = items.skip(offset);
    let data: Vec<_> = iter.by_ref().take(limit).collect();
    let next = iter.next().map(|_| offset + data.len());
    Ok(json!({"offset":offset,"count":data.len(),"next_offset":next,"items":data}))
}
fn window(a: &[String], start: usize) -> Result<(f64, f64), String> {
    let lo: f64 = num(a, start)?;
    let hi: f64 = num(a, start + 1)?;
    if !lo.is_finite() || !hi.is_finite() || lo < 0.0 || hi < lo {
        return Err("Invalid interval".into());
    }
    Ok((lo, hi))
}
/// Execute a session-scoped analysis command directly on an already-decoded session.
/// Used by both the standalone CLI/MCP and the running Hub's local IPC server.
pub fn dispatch_on_session(
    a: &[String],
    s: &log::Session,
    path: &str,
    session_index: usize,
) -> Result<Value, String> {
    let cmd = a.first().map(String::as_str).unwrap_or("");
    let result = match cmd {
        "inspect" => json!({
            "path": path,
            "session_index": session_index,
            "source": "hub_live_memory",
            "sessions": [analysis::summary(s)]
        }),
        "channels" => channels::describe(s),
        "events" => {
            let offset = if a.len() > 3 { num(a, 3)? } else { 0 };
            let limit = if a.len() > 4 { num(a, 4)? } else { 200 };
            page(
                s.event_indices.iter().map(|&i| analysis::row(&s.rows[i])),
                offset,
                limit,
            )?
        }
        "decode" => page(s.rows.iter().map(analysis::row), num(a, 3)?, num(a, 4)?)?,
        "query" => {
            let kind = arg(a, 3)?;
            let (lo, hi) = window(a, 4)?;
            page(
                s.rows
                    .iter()
                    .filter(|r| {
                        (r.kind == kind || r.identity() == kind)
                            && r.time.is_some_and(|t| t >= lo && t <= hi)
                    })
                    .map(analysis::row),
                num(a, 6)?,
                num(a, 7)?,
            )?
        }
        "series" => {
            let data = s.series.get(arg(a, 3)?).ok_or("Unknown channel")?;
            let (lo, hi) = window(a, 4)?;
            page(
                data.iter().filter(|p| p[0] >= lo && p[0] <= hi),
                num(a, 6)?,
                num(a, 7)?,
            )?
        }
        "tracking-error" => tuning::error(
            s,
            arg(a, 3)?,
            arg(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
        )?,
        "fit-response" => tuning::response(
            s,
            arg(a, 3)?,
            arg(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
            num(a, 9)?,
        )?,
        "fit-feedforward" => tuning::feedforward(
            s,
            arg(a, 3)?,
            arg(a, 4)?,
            arg(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
        )?,
        "fit-drive-load" => {
            let robot = ozton_robot::Robot::read(&ozton_robot::source_path(Path::new(arg(a, 3)?)))
                .map_err(|e| e.to_string())?;
            crate::drivetrain_fit::load(s, &robot, num(a, 4)?, num(a, 5)?)?
        }
        "fit-pulses" => crate::drivetrain_fit::pulses(s)?,
        "fit-coast" => coast_fit::fit_coast(s)?,
        "step" => tuning::step(
            s,
            arg(a, 3)?,
            num(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
        )?,
        _ => return Err(format!("Command {cmd} is not session-scoped")),
    };
    Ok(json!({"schema_version": 1, "command": cmd, "result": result}))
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
        "inspect" => {
            json!({"path":arg(a,1)?,"sessions":sessions(arg(a,1)?)?.iter().map(analysis::summary).collect::<Vec<_>>()})
        }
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
        "channels" => channels::describe(&session(a)?),
        "events" => {
            let s = session(a)?;
            let offset = if a.len() > 3 { num(a, 3)? } else { 0 };
            let limit = if a.len() > 4 { num(a, 4)? } else { 200 };
            page(
                s.rows
                    .iter()
                    .filter(|r| analysis::event(r))
                    .map(analysis::row),
                offset,
                limit,
            )?
        }
        "decode" => {
            let s = session(a)?;
            page(s.rows.iter().map(analysis::row), num(a, 3)?, num(a, 4)?)?
        }
        "query" => {
            let s = session(a)?;
            let kind = arg(a, 3)?;
            let (lo, hi) = window(a, 4)?;
            page(
                s.rows
                    .iter()
                    .filter(|r| {
                        (r.kind == kind || r.identity() == kind)
                            && r.time.is_some_and(|t| t >= lo && t <= hi)
                    })
                    .map(analysis::row),
                num(a, 6)?,
                num(a, 7)?,
            )?
        }
        "series" => {
            let s = session(a)?;
            let data = s.series.get(arg(a, 3)?).ok_or("Unknown channel")?;
            let (lo, hi) = window(a, 4)?;
            page(
                data.iter().filter(|p| p[0] >= lo && p[0] <= hi),
                num(a, 6)?,
                num(a, 7)?,
            )?
        }
        "calibrate" => {
            let reader = BufReader::new(File::open(arg(a, 1)?).map_err(|e| e.to_string())?);
            let data =
                csv::read(reader, a.get(2).map(String::as_str)).map_err(|e| e.to_string())?;
            json!({"estimates":calibration::fit(&data).map_err(|e|e.to_string())?,"source":arg(a,1)?,"experiment":a.get(2),"warning":"Reference measurement quality determines accuracy; validate independently."})
        }
        "tracking-error" => tuning::error(
            &session(a)?,
            arg(a, 3)?,
            arg(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
        )?,
        "fit-response" => tuning::response(
            &session(a)?,
            arg(a, 3)?,
            arg(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
            num(a, 9)?,
        )?,
        "fit-feedforward" => tuning::feedforward(
            &session(a)?,
            arg(a, 3)?,
            arg(a, 4)?,
            arg(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
        )?,
        "fit-drive-load" => {
            let robot = ozton_robot::Robot::read(&ozton_robot::source_path(Path::new(arg(a, 3)?)))
                .map_err(|e| e.to_string())?;
            crate::drivetrain_fit::load(&session(a)?, &robot, num(a, 4)?, num(a, 5)?)?
        }
        "fit-pulses" => crate::drivetrain_fit::pulses(&session(a)?)?,
        "fit-coast" => coast_fit::fit_coast(&session(a)?)?,
        "step" => tuning::step(
            &session(a)?,
            arg(a, 3)?,
            num(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
        )?,
        "description-read" => {
            let root = Path::new(arg(a, 1)?);
            json!(
                ozton_robot::Robot::read(&ozton_robot::source_path(root))
                    .map_err(|e| e.to_string())?
            )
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
            json!(crate::deploy::build(
                root,
                logging,
                a.get(3).is_some_and(|v| v == "nix"),
                |s| eprintln!("{s}")
            )?)
        }
        "builds" => json!(crate::deploy::artifacts(Path::new(arg(a, 1)?))?),
        "verify-build" => json!(crate::deploy::verify(Path::new(arg(a, 1)?), arg(a, 2)?)?),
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
            crate::sim::run_with_options(root, &route, field, duration_s, seed)?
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
            )?
        }
        "sim-calibrate" => {
            let root = Path::new(arg(a, 1)?);
            let log_path = Path::new(arg(a, 2)?);
            let max_iters: usize = if a.len() > 3 { num(a, 3)? } else { 120 };
            let out_params = a.get(4).filter(|s| !s.is_empty()).map(Path::new);
            crate::sim::calibrate(
                root,
                log_path,
                max_iters,
                out_params,
                a.get(5).map(Path::new),
            )?
        }
        "sim-import-onshape" => {
            if a.len() != 3 {
                return Err("Usage: sim-import-onshape ONSHAPE_URL PROJECT_DIR".into());
            }
            crate::sim::import_onshape(arg(a, 1)?, Path::new(arg(a, 2)?))?
        }
        "sim-fields" => crate::sim::fields(),
        "init" => project::init(Path::new(arg(a, 1)?), arg(a, 2)?.to_owned())?,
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
    fn dispatch_capabilities_lists_sim_commands() {
        let caps = dispatch(&["capabilities".into()]).expect("capabilities dispatch");
        let cmds = caps["commands"].as_array().expect("commands array");
        for expected in [
            "sim-run",
            "sim-batch",
            "sim-calibrate",
            "sim-import-onshape",
            "sim-fields",
        ] {
            assert!(
                cmds.iter()
                    .filter_map(Value::as_str)
                    .any(|c| c == expected || c.starts_with(&format!("{expected} "))),
                "missing command {expected} in capabilities"
            );
        }
    }

    #[test]
    fn dispatch_sim_fields_lists_registry_entries() {
        let res = dispatch(&["sim-fields".into()]).expect("sim-fields dispatch");
        assert_eq!(res["command"], "sim-fields");
        let fields = res["result"]["fields"].as_array().expect("fields array");
        assert!(fields.iter().any(|f| f["id"] == "override_match"));
        assert!(fields.iter().any(|f| f["id"] == "override_skills"));
        assert!(fields.iter().any(|f| f["id"] == "empty"));
    }

    #[test]
    fn dispatch_sim_import_onshape_rejects_local_files() {
        let err = dispatch(&[
            "sim-import-onshape".into(),
            "/tmp/not_an_onshape_url.json".into(),
            "/tmp/project".into(),
        ])
        .unwrap_err();
        assert!(
            err.contains("Onshape document element URL"),
            "unexpected error: {err}"
        );
    }
}
