use serde_json::Value;

use crate::{agent, commands::Tool, instance};

pub(super) fn call(name: &str, tool: &Tool, input: &Value) -> Result<Value, crate::CommandError> {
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

    let mut args = vec![name.replace('_', "-")];
    if tool.session {
        let source = SessionSource::resolve(input)?;
        if name == "inspect" {
            if source.use_live_hub {
                args.push(source.log.clone());
                if let Some(result) = instance::query_session_command(&args) {
                    return Ok(result?);
                }
            }
            return agent::inspect(&source.log);
        }

        args.extend([source.log, source.index.to_string()]);
        args.extend(
            tool.keys
                .iter()
                .copied()
                .filter(|key| !matches!(*key, "log" | "session"))
                .filter_map(|key| argument(&input[key])),
        );
        if source.use_live_hub {
            if let Some(result) = instance::query_session_command(&args) {
                return Ok(result?);
            }
        }
    } else {
        for &key in tool.keys {
            let value = argument(&input[key]).or_else(|| sim_default(name, key).map(str::to_owned));
            if let Some(value) = value {
                if name == "fuse_poses" && key == "out_log" {
                    args.push("--out-log".into());
                }
                args.push(value);
            }
        }
    }
    agent::dispatch(&args)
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
    fn resolve(input: &Value) -> Result<Self, crate::CommandError> {
        let explicit_log = input["log"].as_str();
        let explicit_session = input["session"].as_u64();
        let state = instance::query_state().unwrap_or(Value::Null);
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
            index: explicit_session.unwrap_or(hub_session),
            use_live_hub,
        })
    }
}
