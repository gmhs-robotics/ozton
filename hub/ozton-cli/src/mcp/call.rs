use super::{schema::is_optional, *};
pub(super) fn call(params: &Value) -> Result<Value, String> {
    let name = params["name"].as_str().ok_or("Missing tool name")?;
    let (_, tool) = tools().find(|(n, _)| n == name).ok_or("Unknown tool")?;
    let spec = tool.args;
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

    let option = |name: &str, default: &str| match input.get(name) {
        None => Ok(default.to_owned()),
        Some(value) => format_arg(name, "optional_string", value),
    };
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
            option("mode", "auto")?,
            option("inventory", "regulation")?,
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
            option("mode", "auto")?,
            option("inventory", "regulation")?,
        ]);
    }

    let is_session_tool = tool.session;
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

        for &(key, kind) in spec {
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
        for &(key, kind) in spec {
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
