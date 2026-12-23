//! Local stdio MCP adapter. Connects to the single running Ozton Hub instance
//! when available (zero re-parse, works on open logs and live USB captures) and
//! falls back cleanly to standalone CLI dispatch.
use serde_json::{Value, json};

const SESSION_TOOLS: &[&str] = &[
    "inspect",
    "channels",
    "events",
    "query",
    "series",
    "tracking_error",
    "fit_response",
    "fit_feedforward",
    "fit_drive_load",
    "fit_pulses",
    "fit_coast",
    "step",
];

type ToolDef = (
    &'static str,
    &'static str,
    &'static [(&'static str, &'static str)],
);

const TOOLS: &[ToolDef] = &[
    (
        "workspace_state",
        "Inspect the currently running Ozton Hub instance: open project, active recording or live USB capture, session index, and playback cursor.",
        &[],
    ),
    (
        "diagnostics_path",
        "Locate the shared Ozton diagnostics directory and this MCP process's journal.",
        &[],
    ),
    (
        "inspect",
        "Inspect a recorded run (defaults to the log open in Ozton Hub) for recording integrity, competition modes, route outcomes, faults, registration, profiling and metrics.",
        &[("log", "optional_string")],
    ),
    (
        "compare_poses",
        crate::pose_comparison::DESCRIPTION,
        &[
            ("left_log", "string"),
            ("left_session", "integer"),
            ("left_source", "string"),
            ("right_log", "string"),
            ("right_session", "integer"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
            ("left_origin_s", "optional_number"),
            ("right_origin_s", "optional_number"),
            ("left_second_s", "optional_number"),
            ("right_second_s", "optional_number"),
        ],
    ),
    (
        "fuse_poses",
        crate::pose_comparison::FUSION_DESCRIPTION,
        &[
            ("left_log", "string"),
            ("left_session", "integer"),
            ("left_source", "string"),
            ("right_log", "string"),
            ("right_session", "integer"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
            ("options", "object"),
            ("left_origin_s", "optional_number"),
            ("right_origin_s", "optional_number"),
            ("left_second_s", "optional_number"),
            ("right_second_s", "optional_number"),
            ("out_log", "optional_string"),
        ],
    ),
    (
        "session",
        "Query telemetry and provenance on the shared timeline of an OZLOG session manifest.",
        &[
            ("manifest", "string"),
            ("start_us", "signed_integer"),
            ("end_us", "signed_integer"),
        ],
    ),
    (
        "session_compare",
        "Compare two pose streams using the clock mappings in a session manifest.",
        &[
            ("manifest", "string"),
            ("left_input", "string"),
            ("left_source", "string"),
            ("right_input", "string"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
        ],
    ),
    (
        "session_fuse",
        "Fuse two aligned pose streams into a new derived OZLOG recording.",
        &[
            ("manifest", "string"),
            ("left_input", "string"),
            ("left_source", "string"),
            ("right_input", "string"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
            ("options", "object"),
            ("output_log", "string"),
        ],
    ),
    (
        "channels",
        "Discover telemetry channels with observed rates, largest gaps and missing camera pose sequences (defaults to the open Hub log/session).",
        &[("log", "optional_string"), ("session", "optional_integer")],
    ),
    (
        "events",
        "Page chronological recorded events with source line numbers (defaults to the open Hub log/session).",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("offset", "integer"),
            ("limit", "integer"),
        ],
    ),
    (
        "query",
        "Page decoded records matching a kind or stream and time interval (defaults to the open Hub log/session).",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("kind", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("offset", "integer"),
            ("limit", "integer"),
        ],
    ),
    (
        "series",
        "Read an exact numeric telemetry series within an interval (defaults to the open Hub log/session).",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("channel", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("offset", "integer"),
            ("limit", "integer"),
        ],
    ),
    (
        "calibrate",
        "Fit reference calibration CSV; optionally select one experiment.",
        &[("csv", "string"), ("experiment", "optional_string")],
    ),
    (
        "tracking_error",
        "Compare same-unit target and measured channels; previous-sample alignment (defaults to the open Hub log/session).",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("target", "string"),
            ("measured", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("max_age_s", "number"),
        ],
    ),
    (
        "fit_response",
        "Fit first-order delayed physical response with chronological holdout; optional PI candidate.",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("input", "string"),
            ("output", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("dt_s", "number"),
            ("max_delay_s", "number"),
            ("lambda_s", "number"),
        ],
    ),
    (
        "fit_feedforward",
        "Fit Ks, Kv, Ka from measured SI speed, acceleration and applied volts.",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("speed", "string"),
            ("accel", "string"),
            ("volts", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("max_age_s", "number"),
        ],
    ),
    (
        "fit_drive_load",
        "Estimate differential drive load from clean straight motor telemetry and measured RON gearing.",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("project", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
        ],
    ),
    (
        "fit_pulses",
        "Fit integrated voltage response and separate coast/brake stopping distances from calibration pulses.",
        &[("log", "optional_string"), ("session", "optional_integer")],
    ),
    (
        "fit_coast",
        "Fit coast deceleration, glide distances, stopping reversals, and recommended StoppingConfig from recorded DRIVE logs.",
        &[("log", "optional_string"), ("session", "optional_integer")],
    ),
    (
        "step",
        "Compute observed rise time, overshoot and settling over a declared step.",
        &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("output", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("initial", "number"),
            ("target", "number"),
            ("band_fraction", "number"),
        ],
    ),
    (
        "description_read",
        "Read validated YAML robot description, dimensions, devices, and sensor mounts.",
        &[("directory", "string")],
    ),
    (
        "project_info",
        "Inspect a Rust application and optional Ozton project metadata.",
        &[("directory", "string")],
    ),
    (
        "builds",
        "List locally staged immutable firmware builds.",
        &[("directory", "string")],
    ),
    (
        "verify_build",
        "Verify the checksum of a staged firmware build.",
        &[("directory", "string"), ("id", "string")],
    ),
    (
        "validate",
        "Validate a robot project manifest.",
        &[("robot_json", "string")],
    ),
    (
        "runs",
        "List imported robot run logs.",
        &[("directory", "string")],
    ),
    (
        "init",
        "Create a new robot project; never overwrite a manifest.",
        &[("directory", "string"), ("name", "string")],
    ),
    (
        "import",
        "Import a log into a robot project; never overwrite a log.",
        &[("directory", "string"), ("log", "string")],
    ),
    (
        "sim_run",
        "Run a single headless 3D physics simulation for any robot project, route, competition field, and deterministic RNG seed.",
        &[
            ("directory", "string"),
            ("route", "optional_string"),
            ("field", "optional_string"),
            ("duration_s", "optional_number"),
            ("seed", "optional_integer"),
        ],
    ),
    (
        "sim_batch",
        "Run a parallel Rayon batch of headless 3D simulations across multiple seeds with optional deterministic pose jitter.",
        &[
            ("directory", "string"),
            ("route", "optional_string"),
            ("field", "optional_string"),
            ("count", "optional_integer"),
            ("duration_s", "optional_number"),
            ("jitter_mm", "optional_number"),
            ("heading_jitter_deg", "optional_number"),
            ("workers", "optional_integer"),
        ],
    ),
    (
        "sim_calibrate",
        "Calibrate physical robot parameters (mass, inertia, drag, friction, efficiency) against a real binary .log recording.",
        &[
            ("directory", "string"),
            ("log", "string"),
            ("max_iters", "optional_integer"),
            ("out_params_json", "optional_string"),
            ("camera_json", "optional_string"),
        ],
    ),
    (
        "sim_import_onshape",
        "Import an Onshape assembly URL into a project's canonical cad/robot.ozcad/ bundle (meshes + explicit mates & gear relations).",
        &[("url", "string"), ("directory", "string")],
    ),
    (
        "sim_fields",
        "List available competition fields from FieldRegistry::list_ids() with dimensions, goals, toggles, and pieces.",
        &[],
    ),
];

fn schema_type(kind: &str) -> &'static str {
    match kind {
        "string" | "optional_string" => "string",
        "integer" | "optional_integer" | "signed_integer" => "integer",
        "boolean" | "optional_boolean" => "boolean",
        "object" => "object",
        _ => "number",
    }
}

fn is_optional(kind: &str) -> bool {
    kind.starts_with("optional_")
}

fn definitions() -> Vec<Value> {
    TOOLS
        .iter()
        .map(|(name, description, args)| {
            let properties: serde_json::Map<String, Value> = args
                .iter()
                .map(|(key, kind)| ((*key).into(), json!({"type": schema_type(kind)})))
                .collect();
            let required: Vec<_> = args
                .iter()
                .filter(|(_, kind)| !is_optional(kind))
                .map(|(k, _)| *k)
                .collect();
            json!({
                "name": name,
                "description": description,
                "inputSchema": {
                    "type": "object",
                    "properties": properties,
                    "required": required,
                    "additionalProperties": false
                },
                "annotations": {
                    "readOnlyHint": !matches!(
                        *name,
                        "init"
                            | "import"
                            | "sim_run"
                            | "sim_batch"
                            | "sim_calibrate"
                            | "sim_import_onshape"
                            | "fuse_poses"
                            | "session_fuse"
                    ),
                    "destructiveHint": false
                }
            })
        })
        .collect()
}

fn call(params: &Value) -> Result<Value, String> {
    let name = params["name"].as_str().ok_or("Missing tool name")?;
    let (_, _, spec) = TOOLS
        .iter()
        .find(|(n, _, _)| *n == name)
        .ok_or("Unknown tool")?;
    let empty = serde_json::Map::new();
    let input = match params.get("arguments") {
        None | Some(Value::Null) => &empty,
        Some(Value::Object(map)) => map,
        Some(_) => return Err("Expected arguments object".into()),
    };
    if input
        .keys()
        .any(|k| !spec.iter().any(|(key, _)| k.as_str() == *key))
    {
        return Err("Unknown argument".into());
    }

    if matches!(name, "compare_poses" | "fuse_poses") {
        let left = input.contains_key("left_origin_s");
        let right = input.contains_key("right_origin_s");
        if left != right {
            return Err("Provide both elapsed origins or omit both".into());
        }
        let second_left = input.contains_key("left_second_s");
        let second_right = input.contains_key("right_second_s");
        if second_left != second_right || (second_left && !left) {
            return Err("Provide both second event times with both elapsed origins".into());
        }
    }

    if name == "sim_run" {
        let dir = input
            .get("directory")
            .and_then(Value::as_str)
            .ok_or("Missing directory")?;
        let route = match input.get("route") {
            None => String::new(),
            Some(v) => format_arg("route", "optional_string", v)?,
        };
        let field = match input.get("field") {
            None => "auto".to_owned(),
            Some(v) => format_arg("field", "optional_string", v)?,
        };
        let duration_s = match input.get("duration_s") {
            None => "25".to_owned(),
            Some(v) => format_arg("duration_s", "optional_number", v)?,
        };
        let seed = match input.get("seed") {
            None => "0".to_owned(),
            Some(v) => format_arg("seed", "optional_integer", v)?,
        };
        return crate::agent::dispatch(&[
            "sim-run".into(),
            dir.to_owned(),
            route,
            field,
            duration_s,
            seed,
        ]);
    }
    if name == "sim_batch" {
        let dir = input
            .get("directory")
            .and_then(Value::as_str)
            .ok_or("Missing directory")?;
        let route = match input.get("route") {
            None => String::new(),
            Some(v) => format_arg("route", "optional_string", v)?,
        };
        let field = match input.get("field") {
            None => "auto".to_owned(),
            Some(v) => format_arg("field", "optional_string", v)?,
        };
        let count = match input.get("count") {
            None => "8".to_owned(),
            Some(v) => format_arg("count", "optional_integer", v)?,
        };
        let duration_s = match input.get("duration_s") {
            None => "25".to_owned(),
            Some(v) => format_arg("duration_s", "optional_number", v)?,
        };
        let jitter_mm = match input.get("jitter_mm") {
            None => "0".to_owned(),
            Some(v) => format_arg("jitter_mm", "optional_number", v)?,
        };
        let workers = match input.get("workers") {
            None => "0".to_owned(),
            Some(v) => format_arg("workers", "optional_integer", v)?,
        };
        return crate::agent::dispatch(&[
            "sim-batch".into(),
            dir.to_owned(),
            route,
            field,
            count,
            duration_s,
            jitter_mm,
            workers,
            match input.get("heading_jitter_deg") {
                None => "0".into(),
                Some(v) => format_arg("heading_jitter_deg", "optional_number", v)?,
            },
        ]);
    }
    if name == "sim_calibrate" {
        let dir = input
            .get("directory")
            .and_then(Value::as_str)
            .ok_or("Missing directory")?;
        let log_path = input
            .get("log")
            .and_then(Value::as_str)
            .ok_or("Missing log")?;
        let max_iters = match input.get("max_iters") {
            None => "120".to_owned(),
            Some(v) => format_arg("max_iters", "optional_integer", v)?,
        };
        let mut args = vec![
            "sim-calibrate".into(),
            dir.to_owned(),
            log_path.to_owned(),
            max_iters,
        ];
        if let Some(v) = input.get("out_params_json") {
            args.push(format_arg("out_params_json", "optional_string", v)?);
        }
        if let Some(v) = input.get("camera_json") {
            if args.len() == 4 {
                args.push(String::new());
            }
            args.push(format_arg("camera_json", "optional_string", v)?);
        }
        return crate::agent::dispatch(&args);
    }

    let is_session_tool = SESSION_TOOLS.contains(&name);
    let explicit_log = input.get("log").and_then(Value::as_str);
    let explicit_session = input.get("session").and_then(Value::as_u64);
    let mut use_live_hub = false;

    let mut args = vec![name.replace('_', "-")];
    if is_session_tool {
        let hub_state = crate::instance::query_state();
        let hub_log = hub_state.as_ref().and_then(|state| {
            state["open_log"]
                .as_str()
                .or_else(|| state["live_capture"].as_str())
        });
        let hub_session = hub_state
            .as_ref()
            .and_then(|state| state["session_index"].as_u64())
            .unwrap_or(0);
        let hub_has_memory = hub_state
            .as_ref()
            .and_then(|state| state["in_memory_session"].as_bool())
            .unwrap_or(false);

        if explicit_log.is_none() {
            if hub_has_memory
                && (explicit_session.is_none() || explicit_session == Some(hub_session))
            {
                use_live_hub = true;
            } else if hub_log.is_none() {
                return Err(
                    "No running Ozton Hub instance with an open log; open a recording in Ozton Hub or pass an explicit 'log' path."
                        .into(),
                );
            }
        } else if hub_has_memory
            && explicit_log == hub_log
            && (explicit_session.is_none() || explicit_session == Some(hub_session))
        {
            use_live_hub = true;
        }

        for &(key, kind) in *spec {
            if key == "log" {
                let value = explicit_log.or(hub_log).unwrap_or("<live>").to_owned();
                args.push(value);
                continue;
            }
            if key == "session" {
                let value = explicit_session.unwrap_or(hub_session).to_string();
                args.push(value);
                continue;
            }
            let Some(v) = input.get(key) else {
                if is_optional(kind) {
                    continue;
                }
                return Err(format!("Missing {key}"));
            };
            args.push(format_arg(key, kind, v)?);
        }
    } else {
        for &(key, kind) in *spec {
            let Some(v) = input.get(key) else {
                if is_optional(kind) {
                    continue;
                }
                return Err(format!("Missing {key}"));
            };
            if name == "fuse_poses" && key == "out_log" {
                args.push("--out-log".into());
            }
            args.push(format_arg(key, kind, v)?);
        }
    }

    if use_live_hub {
        if let Some(result) = crate::instance::query_session_command(&args) {
            return result;
        }
    }
    crate::agent::dispatch(&args)
}

fn format_arg(key: &str, kind: &str, v: &Value) -> Result<String, String> {
    match kind {
        "string" | "optional_string" => Ok(v
            .as_str()
            .ok_or_else(|| format!("{key} must be a string"))?
            .to_owned()),
        "integer" | "optional_integer" => Ok(v
            .as_u64()
            .ok_or_else(|| format!("{key} must be a nonnegative integer"))?
            .to_string()),
        "signed_integer" => Ok(v
            .as_i64()
            .ok_or_else(|| format!("{key} must be a signed integer"))?
            .to_string()),
        "boolean" | "optional_boolean" => Ok(v
            .as_bool()
            .ok_or_else(|| format!("{key} must be a boolean"))?
            .to_string()),
        "object" if v.is_object() => Ok(v.to_string()),
        "object" => Err(format!("{key} must be an object")),
        _ => Ok(v
            .as_f64()
            .filter(|v| v.is_finite())
            .ok_or_else(|| format!("{key} must be a finite number"))?
            .to_string()),
    }
}

pub fn message(line: &str) -> Option<Value> {
    let v: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(_) => {
            crate::diagnostics::event("WARN", "invalid JSON-RPC request");
            return Some(json!({
                "jsonrpc": "2.0",
                "id": null,
                "error": {"code": -32700, "message": "Parse error"}
            }));
        }
    };
    let id = v.get("id")?.clone(); // Notifications have no response.
    let result = match v["method"].as_str() {
        Some("initialize") => {
            let requested = v["params"]["protocolVersion"]
                .as_str()
                .unwrap_or("2025-03-26");
            let version = if matches!(requested, "2024-11-05" | "2025-03-26" | "2025-06-18") {
                requested
            } else {
                "2025-06-18"
            };
            json!({
                "protocolVersion": version,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "ozton-hub", "version": env!("CARGO_PKG_VERSION")},
                "instructions": "Call workspace_state first to see the open project, recording, or live USB capture in the running Ozton Hub. Log analysis tools default to the currently open Hub log/session when 'log' is omitted."
            })
        }
        Some("ping") => json!({}),
        Some("tools/list") => json!({"tools": definitions()}),
        Some("tools/call") => {
            let params = &v["params"];
            let name = params["name"]
                .as_str()
                .filter(|name| TOOLS.iter().any(|(tool, _, _)| tool == name))
                .unwrap_or("unknown-tool");
            match crate::diagnostics::operation(name, || call(params)) {
                Ok(r) => {
                    json!({"content": [{"type": "text", "text": r.to_string()}], "isError": false})
                }
                Err(e) => json!({"content": [{"type": "text", "text": e}], "isError": true}),
            }
        }
        _ => {
            crate::diagnostics::event("WARN", "unknown JSON-RPC method");
            return Some(json!({
                "jsonrpc": "2.0",
                "id": id,
                "error": {"code": -32601, "message": "Method not found"}
            }));
        }
    };
    Some(json!({"jsonrpc": "2.0", "id": id, "result": result}))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workspace_state_accepts_omitted_arguments() {
        let response = message(
            r#"{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"workspace_state"}}"#,
        )
        .expect("expected json-rpc response");
        assert_eq!(response["id"], 1);
        assert_eq!(response["result"]["isError"], false);
    }

    #[test]
    fn tools_list_exposes_workspace_state_and_optional_log() {
        let response = message(r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#)
            .expect("expected tools/list response");
        let tools = response["result"]["tools"].as_array().expect("tools array");
        assert!(tools.iter().any(|t| t["name"] == "workspace_state"));
        assert!(tools.iter().any(|t| t["name"] == "sim_run"));
        assert!(tools.iter().any(|t| t["name"] == "sim_batch"));
        assert!(tools.iter().any(|t| t["name"] == "sim_calibrate"));
        assert!(tools.iter().any(|t| t["name"] == "sim_import_onshape"));
        assert!(tools.iter().any(|t| t["name"] == "sim_fields"));
        let comparison = tools.iter().find(|t| t["name"] == "compare_poses").unwrap();
        assert_eq!(comparison["annotations"]["readOnlyHint"], true);
        assert_eq!(
            comparison["inputSchema"]["properties"]["max_gap_s"]["type"],
            "number"
        );
        let inspect = tools
            .iter()
            .find(|t| t["name"] == "inspect")
            .expect("inspect tool");
        assert!(
            inspect["inputSchema"]["required"]
                .as_array()
                .expect("required array")
                .is_empty()
        );
    }

    #[test]
    fn pose_comparison_requires_both_elapsed_origins() {
        let request = json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "compare_poses",
                "arguments": {
                    "left_log": "robot.log", "left_session": 0, "left_source": "robot",
                    "right_log": "camera.log", "right_session": 0, "right_source": "camera",
                    "max_gap_s": 0.2, "right_origin_s": 1.25
                }
            }
        });
        let response = message(&request.to_string()).unwrap();
        assert_eq!(response["result"]["isError"], true);
        assert!(
            response["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("both elapsed origins")
        );
    }

    #[test]
    fn mcp_sim_fields_and_import_onshape_rejects_local_files() {
        let fields_resp = message(
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"sim_fields"}}"#,
        )
        .expect("sim_fields response");
        assert_eq!(fields_resp["result"]["isError"], false);

        let req = json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "sim_import_onshape",
                "arguments": { "url": "/tmp/local.json", "directory": "/tmp/project" }
            }
        });
        let import_resp = message(&req.to_string()).expect("sim_import_onshape response");
        assert_eq!(import_resp["result"]["isError"], true);
    }
}
