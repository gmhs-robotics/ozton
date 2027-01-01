use std::time::{SystemTime, UNIX_EPOCH};

use ozton_simulation_runner::batch::jobs;
use serde_json::{json, Value};

use super::{Arguments, HubSnapshot, WorkspaceError};
use crate::{analysis, journal};

fn output(source: Option<&str>, level: Option<&str>, since_ms: u64, limit: usize) -> Value {
    let query =
        json!({"process":"hub","source":source,"level":level,"since_ms":since_ms,"limit":limit});
    let page = serde_json::from_value::<journal::history::Query>(query)
        .map_err(WorkspaceError::from)
        .and_then(|q| Ok(q.read()?));
    match page {
        Ok(page) => json!(page),
        Err(error) => json!({"error":error.to_string()}),
    }
}

pub(super) fn recent(snapshot: &HubSnapshot, input: &Value) -> Result<Value, WorkspaceError> {
    let lookback = input.arg::<Option<u64>>("lookback_s")?.unwrap_or(300);
    let limit = input.arg::<Option<usize>>("limit")?.unwrap_or(10);
    if !(1..=86400).contains(&lookback) || !(1..=30).contains(&limit) {
        return Err("Use lookback_s from 1 to 86400 and limit from 1 to 30".into());
    }
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_millis() as u64;
    let since = now.saturating_sub(lookback * 1000);
    let summary = &snapshot.summary;
    let root = summary.project_dir.as_deref();
    let jobs = jobs::list(root, false)
        .into_iter()
        .take(limit)
        .collect::<Vec<_>>();
    let context = json!({
        "project":summary.project_name,"directory":summary.project_dir,"page":summary.active_page,
        "active_session":summary.field["active_session"],"active_source":summary.field["active_source"],
        "log":summary.open_log,"capture":summary.live_capture,"live_connected":summary.live_connected,
        "session":summary.session_index,"cursor_s":summary.cursor_s,"duration_s":summary.duration_s,
        "field_session":summary.field["sessions"].as_array().and_then(|sessions|sessions.iter().find(|session|session["id"]==summary.field["active_session"])),
        "calibration_issues":summary.field["calibration"]["issues"]
    });
    let events=snapshot.active_session.as_deref().map(|session|{
        session.event_indices.iter().rev().filter_map(|&index|session.rows.get(index))
            .take(limit).map(|row|json!({"time_s":row.time,"line":row.line,"kind":row.kind,
                "level":row.text("level"),"title":analysis::event_title(row).chars().take(500).collect::<String>()}))
            .collect::<Vec<_>>()
    });
    // Keep the two clocks separate. A replay's last event may be hours older than Hub Output.
    Ok(json!({
        "now_unix_ms":now,"output_since_ms":since,"hub_connected":true,
        "hub":context,"session_events_newest_first":events,
        "jobs":jobs,"jobs_scope":if root.is_some(){"open_project"}else{"scheduler"},
        "output":{
            "hub":output(None,None,since,limit),
            "hub_errors":output(None,Some("ERROR"),since,limit),
            "hub_warnings":output(None,Some("WARN"),since,limit),
            "mcp":output(Some("mcp"),None,since,limit)
        },
        "follow_up":"Output is process-wide. For older entries call output_history with the section's source, level, since_ms and next_cursor. For a job use sim_job_results with job_id and optional verdict=failed. For an active session use events or telemetry_window. For saved recordings filter runs by source, commit, route, job or seed."
    }))
}

fn job(input: &Value) -> Result<Value, WorkspaceError> {
    let id = input["job_id"]
        .as_str()
        .ok_or("Supply job_id with run_id")?;
    jobs::status(id,None).ok_or_else(||"Job no longer available. Use runs with job and include_batches=true for saved recordings.".into())
}

pub(super) fn trial_log(input: &Value) -> Result<Value, WorkspaceError> {
    let id = input["run_id"]
        .as_u64()
        .ok_or("Supply run_id from sim_job_results with job_id")?;
    let job = job(input)?;
    let run = job["runs"]
        .as_array()
        .and_then(|runs| runs.iter().find(|run| run["id"] == id))
        .ok_or("No completed trial with this run_id. Check sim_job_results.")?;
    if !run["log_path"].is_string() {
        return Err("No recording was saved for this trial. Outcomes and issues are available in sim_job_results.".into());
    }
    Ok(run["log_path"].clone())
}

pub(super) fn trials(input: &Value) -> Result<Value, WorkspaceError> {
    trial_page(&job(input)?, input)
}

fn trial_page(job: &Value, input: &Value) -> Result<Value, WorkspaceError> {
    let offset = input.arg::<Option<usize>>("offset")?.unwrap_or_default();
    let limit = input.arg::<Option<usize>>("limit")?.unwrap_or(10);
    let verdict = input["verdict"].as_str();
    if !(1..=100).contains(&limit)
        || !matches!(verdict, None | Some("failed" | "passed" | "ungraded"))
    {
        return Err("Use limit 1..100 and verdict failed, passed or ungraded".into());
    }
    let mut runs = job["runs"]
        .as_array()
        .ok_or("No job results")?
        .iter()
        .filter(|run| {
            ["route", "seed", "candidate"]
                .iter()
                .all(|key| input[key].is_null() || input[key] == run[key])
        })
        .filter_map(|run| {
            let outcome = match (run["completed"].as_bool(), run["success"].as_bool()) {
                (Some(true), Some(true)) => "passed",
                (Some(true), None) => "ungraded",
                _ => "failed",
            };
            verdict
                .is_none_or(|v| v == outcome)
                .then_some((run, outcome))
        });
    let total = runs.clone().count();
    let items = runs
        .by_ref()
        .skip(offset)
        .take(limit)
        .map(|(run, outcome)| {
            let mut row = run.clone();
            if let Some(object) = row.as_object_mut() {
                if let Some(id) = object.remove("id") {
                    object.insert("run_id".into(), id);
                }
            }
            row["verdict"] = json!(outcome);
            row
        })
        .collect::<Vec<_>>();
    let next = offset.saturating_add(items.len());
    Ok(
        json!({"job_id":job["id"],"state":job["state"],"last_error":job["last_error"],
        "completed":job["completed"],"planned":job["total"],"matching":total,
        "items":items,"next_offset":(next<total).then_some(next)}),
    )
}

#[test]
fn verdicts_use_actual_run_ids_and_never_count_ungraded_as_passed() {
    let job = json!({"id":"a","runs":[
        {"id":6,"completed":true,"success":null,"seed":12},
        {"id":1,"completed":false,"success":null,"seed":14},
        {"id":4,"completed":true,"success":true,"seed":12},
        {"id":3,"completed":true,"success":false,"seed":16}
    ]});
    let failures = trial_page(&job, &json!({"verdict":"failed","limit":1})).unwrap();
    assert_eq!(failures["matching"], 2);
    assert_eq!(failures["next_offset"], 1);
    assert_eq!(failures["items"][0]["run_id"], 1);
    let passed = trial_page(&job, &json!({"verdict":"passed","seed":12})).unwrap();
    assert_eq!(passed["matching"], 1);
    assert_eq!(passed["items"][0]["run_id"], 4);
    assert!(trial_page(&job, &json!({"verdict":"maybe"})).is_err());
}
