mod activity;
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
    let name = crate::commands::canonical_name(&request.name);
    if name.starts_with("hub_") {
        return Err("This action requires an approved writable Hub session".into());
    }
    let tool = tools()
        .find_map(|(candidate, tool)| (candidate == name).then_some(tool))
        .ok_or("Unknown operation")?;
    if read_only && !tool.read_only {
        return Err("This session is read-only".into());
    }
    let mut input = (tool.decode)(request.arguments)?;
    // Serialize project mutations across concurrent HTTP sessions, including
    // read-modify-write operations and single-run project SD card mounts.
    // Isolated simulation workers own their leases and outputs, so a synchronous
    // batch wait must never hold the writer lock needed to submit or cancel another job.
    let _writer = if !acquires_writer_lock(name, tool.read_only) {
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
    let command = name.replace('_', "-");
    if name == "workspace_state" {
        return Ok(serde_json::json!({"schema_version":1,"command":command,"result":summary}));
    }
    if name == "recent_activity" {
        let result = activity::recent(snapshot, &input)?;
        return Ok(serde_json::json!({"schema_version":1,"command":command,"result":result}));
    }
    if name == "sim_job_results" {
        let result = activity::trials(&input)?;
        return Ok(serde_json::json!({"schema_version":1,"command":command,"result":result}));
    }
    if tool.session {
        if !input["job_id"].is_null() || !input["run_id"].is_null() {
            if input["log"].is_string() {
                return Err("Supply either log or job_id plus run_id".into());
            }
            input["log"] = activity::trial_log(&input)?;
        }
        let source = SessionSource::resolve(&input, &summary)?;
        let index = usize::try_from(source.index).map_err(|_| "Invalid session index")?;
        let recorded;
        let session = if source.use_live_hub {
            snapshot
                .and_then(|s| s.active_session.as_deref())
                .ok_or("No active recording")?
        } else if name == "inspect" {
            return operations::inspect(&source.log);
        } else {
            recorded = operations::session(&source.log, index)?;
            &recorded
        };
        return crate::session::dispatch(&command, &input, session, &source.log, index);
    }
    for key in ["directory", "manifest"] {
        if input.get(key).is_some_and(Value::is_null) {
            input[key] = summary["project_dir"]
                .as_str()
                .ok_or("Open a project in Hub or supply an explicit project path")?
                .into();
        }
    }
    operations::dispatch(&command, &input)
}

fn acquires_writer_lock(name: &str, read_only: bool) -> bool {
    !read_only
        && !matches!(
            name,
            "sim_job_submit" | "sim_job_cancel" | "sim_batch" | "sim_routes"
        )
}

/// Borrow named values from the validated request, including nested JSON.
pub(crate) trait Arguments {
    fn arg<'a, T: serde::Deserialize<'a>>(&'a self, key: &str) -> Result<T, WorkspaceError>;
}

impl Arguments for Value {
    fn arg<'a, T: serde::Deserialize<'a>>(&'a self, key: &str) -> Result<T, WorkspaceError> {
        T::deserialize(&self[key]).map_err(|error| format!("Invalid {key}: {error}").into())
    }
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

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn request(name: &str, arguments: Value) -> Request {
        Request {
            name: name.to_owned(),
            arguments: arguments.as_object().unwrap().clone(),
        }
    }

    #[test]
    fn live_queries_keep_named_windows_and_pagination() {
        let mut session = crate::log::Session::default();
        session.series.insert(
            "Left motor".into(),
            vec![[0., 10.], [1., 11.], [2., 12.], [3., 13.]],
        );
        let snapshot = HubSnapshot {
            active_session: Some(session.into()),
            ..Default::default()
        };
        let query = request(
            "series",
            json!({"limit":1,"start_s":1,"offset":1,"channel":"Left motor","end_s":3}),
        );
        let response = execute(query, Some(&snapshot), true).unwrap();
        assert_eq!(
            response["result"],
            json!({"offset":1,"count":1,"next_offset":2,"items":[[2.0,12.0]]})
        );
    }

    #[test]
    fn recent_activity_only_reads_the_existing_snapshot() {
        let mut snapshot = HubSnapshot::default();
        snapshot.summary.project_name = Some("Practice".into());
        snapshot.summary.field = json!({"active_session":2,"sessions":[{"id":2,"recording":true,"physics_status":"stopped"}]});
        snapshot.active_session = Some(crate::log::Session::default().into());
        let value = execute(
            request("recent_activity", json!({"lookback_s":1,"limit":1})),
            Some(&snapshot),
            true,
        )
        .unwrap();
        let recent = &value["result"];
        assert_eq!(recent["hub"]["project"], "Practice");
        assert_eq!(recent["hub"]["field_session"]["physics_status"], "stopped");
        assert_eq!(recent["session_events_newest_first"], json!([]));
        assert!(recent["output"]["hub"].is_object());
        assert!(execute(
            request("recent_activity", json!({"limit":31})),
            Some(&snapshot),
            true
        )
        .is_err());
    }

    #[test]
    fn trace_pages_preserve_gaps_timestamps_and_exact_extrema() {
        let mut session = crate::log::Session::default();
        for port in 1..=17 {
            session.series.insert(
                format!("motor_{port:02}"),
                vec![[0., 9.], [6., 1.], [7., 4.], [10., 2.]],
            );
        }
        let snapshot = HubSnapshot {
            active_session: Some(session.into()),
            ..Default::default()
        };
        let call = |arguments| {
            execute(
                request("telemetry_window", arguments),
                Some(&snapshot),
                true,
            )
        };
        let result = call(json!({"contains":"MOTOR","samples":2})).unwrap();
        let page = &result["result"];
        assert_eq!(page["start_s"], 5.);
        assert_eq!(page["next_offset"], 16);
        assert_eq!(page["items"][0]["max_sample"], json!([7., 4.]));
        assert_eq!(page["items"][0]["samples"], json!([[6., 1.], [10., 2.]]));
        assert_eq!(page["items"][0]["largest_gap_s"], 3.);
        assert_eq!(call(json!({"offset":16})).unwrap()["result"]["count"], 1);
        assert!(call(json!({"samples":33})).is_err());
        assert!(call(json!({"log":"bad","job_id":"a","run_id":1})).is_err());
        assert!(call(json!({"channels":["wrong"]})).is_err());
    }

    #[test]
    fn field_controls_require_desktop_access_and_reject_physical_actuation() {
        let field = tools().find(|(name, _)| name == "hub_field").unwrap().1;
        assert!(!field.read_only);
        let args = json!({"action":{"operation":"field","session":1,"layout":"override_skills","estimate_physics":true}});
        assert!((field.decode)(request("hub_field", args.clone()).arguments).is_ok());
        assert!(execute(request("hub_field", args), None, true).is_err());
        for operation in ["usb_control", "start_robot", "upload"] {
            let args = request(
                "hub_field",
                json!({"action":{"operation":operation,"source":1}}),
            );
            assert!((field.decode)(args.arguments).is_err());
        }
        let fit = tools()
            .find(|(name, _)| name == "calibrate_sessions")
            .unwrap()
            .1;
        assert!(fit.read_only);
        assert!((fit.decode)(
            request("calibrate_sessions", json!({"sessions":["a.log","b.log"]})).arguments
        )
        .is_ok());
    }
    #[test]
    fn only_registered_operations_can_run_and_aliases_keep_permissions() {
        let rejected = |name| {
            execute(request(name, json!({})), None, true)
                .unwrap_err()
                .to_string()
        };
        for name in [
            "sim_job_submit",
            "sim_routes",
            "sim_job_cancel",
            "sim_run",
            "sim_batch",
        ] {
            assert_eq!(rejected(name), "This session is read-only");
        }
        assert!(execute(request("sim_job_status", json!({})), None, true).is_ok());
        assert_eq!(rejected("decode"), "Unknown operation");
        assert_eq!(rejected("sim_import_onshape"), "This session is read-only");
        assert_eq!(
            rejected("robot_import_onshape"),
            rejected("sim_import_onshape")
        );
    }

    #[test]
    fn writer_lock_serializes_project_sd_runs_but_not_isolated_jobs() {
        assert!(acquires_writer_lock("sim_run", false));
        assert!(acquires_writer_lock("behaviors_save", false));
        for name in [
            "sim_job_submit",
            "sim_job_cancel",
            "sim_batch",
            "sim_routes",
        ] {
            assert!(!acquires_writer_lock(name, false), "{name} should not lock");
        }
        assert!(!acquires_writer_lock("sim_job_status", true));
    }

    #[test]
    fn second_events_cannot_fill_omitted_origin_fields() {
        let query = request(
            "compare_poses",
            json!({
                "left_log":"a", "right_log":"b", "left_source":"robot", "right_source":"robot",
                "left_session":0, "right_session":0, "max_gap_s":0.1, "left_second_s":1, "right_second_s":2
            }),
        );
        assert!(execute(query, None, true)
            .unwrap_err()
            .to_string()
            .contains("both elapsed origins"));
    }
}
