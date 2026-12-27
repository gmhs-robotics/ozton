use serde_json::Value;

use crate::{commands::tools, instance::HubSnapshot, operations, WorkspaceError};

#[derive(serde::Serialize, serde::Deserialize)]
pub struct Request {
    pub name: String,
    pub arguments: serde_json::Map<String, Value>,
}

pub fn execute(
    request: Request,
    snapshot: Option<&HubSnapshot>,
    read_only: bool,
) -> Result<Value, WorkspaceError> {
    let name = request.name.as_str();
    if name.starts_with("hub_") {
        return Err("This action requires an approved writable Hub session".into());
    }
    let tool = tools()
        .find_map(|(candidate, tool)| (candidate == name).then_some(tool))
        .ok_or("Unknown operation")?;
    if read_only && !tool.read_only {
        return Err("This session is read-only".into());
    }
    let input = &(tool.decode)(request.arguments)?;
    // Serialize project mutations across concurrent HTTP sessions, including
    // read-modify-write operations.
    let _writer = if tool.read_only {
        None
    } else {
        let dir = crate::instance::runtime_dir();
        std::fs::create_dir_all(&dir)?;
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(dir.join("workspace-writer.lock"))?;
        file.lock()?;
        Some(file)
    };
    let mut summary = serde_json::json!({"running":false});
    if let Some(snapshot) = snapshot {
        summary = serde_json::to_value(&snapshot.summary)?;
        summary["running"] = true.into();
        summary["in_memory_session"] = snapshot.active_session.is_some().into();
    }
    let state = &summary;
    if matches!(name, "compare_poses" | "fuse_poses") {
        let left = !input["left_origin_s"].is_null();
        let right = !input["right_origin_s"].is_null();
        if left != right {
            return Err("Provide both elapsed origins or omit both".into());
        }
        let second_left = !input["left_second_s"].is_null();
        let second_right = !input["right_second_s"].is_null();
        if second_left != second_right || (second_left && !left) {
            return Err("Provide both second event times with both elapsed origins".into());
        }
    }

    if name == "workspace_state" {
        return Ok(
            serde_json::json!({"schema_version":1,"command":"workspace-state","result":state}),
        );
    }
    let mut args = vec![name.replace('_', "-")];
    if tool.session {
        let source = SessionSource::resolve(input, state)?;
        args.push(source.log.clone());
        if name != "inspect" {
            args.push(source.index.to_string());
        }
        args.extend(
            tool.keys
                .iter()
                .copied()
                .filter(|key| !matches!(*key, "log" | "session"))
                .filter_map(|key| argument(&input[key])),
        );
        if source.use_live_hub {
            let session = snapshot
                .and_then(|s| s.active_session.as_deref())
                .ok_or("No active recording")?;
            return crate::session::dispatch_on_session(
                &args,
                session,
                &source.log,
                source.index as usize,
            );
        }
        if name == "inspect" {
            return operations::inspect(&source.log);
        }
    } else {
        for &key in tool.keys {
            if matches!(key, "directory" | "robot_json") && input[key].is_null() {
                args.push(
                    state["project_dir"]
                        .as_str()
                        .ok_or("Open a project in Hub or supply an explicit project path")?
                        .to_owned(),
                );
                continue;
            }
            let value = argument(&input[key]).or_else(|| sim_default(name, key).map(str::to_owned));
            if let Some(value) = value {
                if name == "fuse_poses" && key == "out_log" {
                    args.push("--out-log".into());
                }
                args.push(value);
            }
        }
    }
    operations::dispatch(&args)
}

fn argument(value: &Value) -> Option<String> {
    match value {
        Value::Null => None,
        Value::String(text) => Some(text.clone()),
        _ => Some(value.to_string()),
    }
}

fn sim_default(name: &str, key: &str) -> Option<&'static str> {
    if !matches!(name, "sim_run" | "sim_batch") {
        return None;
    }
    Some(match key {
        "route" => "",
        "field" | "mode" => "auto",
        "duration_s" => "25",
        "count" => "8",
        "inventory" => "regulation",
        "seed" | "jitter_mm" | "workers" | "heading_jitter_deg" => "0",
        _ => return None,
    })
}

struct SessionSource {
    log: String,
    index: u64,
    use_live_hub: bool,
}

impl SessionSource {
    fn resolve(input: &Value, state: &Value) -> Result<Self, crate::WorkspaceError> {
        let explicit_log = input["log"].as_str();
        let explicit_session = input["session"].as_u64();
        let hub_log = state["open_log"]
            .as_str()
            .or_else(|| state["live_capture"].as_str());
        let hub_session = state["session_index"].as_u64().unwrap_or(0);
        let use_live_hub = state["in_memory_session"].as_bool().unwrap_or(false)
            && explicit_log.is_none_or(|path| Some(path) == hub_log)
            && explicit_session.is_none_or(|index| index == hub_session);
        let log = explicit_log
            .or(hub_log)
            .or_else(|| use_live_hub.then_some("<live>"));
        let log = log.ok_or("No running Ozton Hub instance with an open log; open a recording in Ozton Hub or pass an explicit 'log' path.")?;

        Ok(Self {
            log: log.to_owned(),
            index: explicit_session.unwrap_or(
                if explicit_log.is_some() && explicit_log != hub_log {
                    0
                } else {
                    hub_session
                },
            ),
            use_live_hub,
        })
    }
}
