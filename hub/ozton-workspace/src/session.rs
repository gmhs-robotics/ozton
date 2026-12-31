//! Execute identical queries against a recorded session or a live snapshot.
mod channels;
use ozton_analysis::{analysis, log, tuning};
use serde_json::{json, Value};

use crate::execute::Arguments;

fn page<T>(
    items: impl Iterator<Item = T>,
    offset: usize,
    limit: usize,
) -> Result<Value, crate::WorkspaceError>
where
    T: serde::Serialize,
{
    if limit == 0 || limit > 10000 {
        return Err("limit must be 1..10000".into());
    }
    let mut iter = items.skip(offset);
    let data: Vec<_> = iter.by_ref().take(limit).collect();
    let next = iter.next().map(|_| offset + data.len());
    Ok(json!({"offset":offset,"count":data.len(),"next_offset":next,"items":data}))
}
fn window(input: &Value) -> Result<(f64, f64), crate::WorkspaceError> {
    let lo: f64 = input.arg("start_s")?;
    let hi: f64 = input.arg("end_s")?;
    if !lo.is_finite() || !hi.is_finite() || lo < 0.0 || hi < lo {
        return Err("Invalid interval".into());
    }
    Ok((lo, hi))
}
/// Execute a session-scoped analysis command directly on an already-decoded session.
/// Used by both the standalone MCP and the running Hub's local IPC server.
pub(crate) fn dispatch(
    cmd: &str,
    input: &Value,
    s: &log::Session,
    path: &str,
    session_index: usize,
) -> Result<Value, crate::WorkspaceError> {
    let result = match cmd {
        "inspect" => json!({
            "path": path,
            "session_index": session_index,
            "source": "hub_live_memory",
            "sessions": [analysis::summary(s)]
        }),
        "channels" => channels::describe(s),
        "events" => page(
            s.event_indices.iter().map(|&i| analysis::row(&s.rows[i])),
            input.arg("offset")?,
            input.arg("limit")?,
        )?,
        "query" => {
            let kind: &str = input.arg("kind")?;
            let (lo, hi) = window(input)?;
            page(
                s.rows
                    .iter()
                    .filter(|r| {
                        (r.kind == kind || r.identity() == kind)
                            && r.time.is_some_and(|t| t >= lo && t <= hi)
                    })
                    .map(analysis::row),
                input.arg("offset")?,
                input.arg("limit")?,
            )?
        }
        "series" => {
            let data = s
                .series
                .get(input.arg::<&str>("channel")?)
                .ok_or("Unknown channel")?;
            let (lo, hi) = window(input)?;
            page(
                data.iter().filter(|p| p[0] >= lo && p[0] <= hi),
                input.arg("offset")?,
                input.arg("limit")?,
            )?
        }
        "tracking-error" => tuning::error(
            s,
            input.arg("target")?,
            input.arg("measured")?,
            input.arg("start_s")?,
            input.arg("end_s")?,
            input.arg("max_age_s")?,
        )?,
        "step" => tuning::step(
            s,
            input.arg("output")?,
            input.arg("start_s")?,
            input.arg("end_s")?,
            input.arg("initial")?,
            input.arg("target")?,
            input.arg("band_fraction")?,
        )?,
        _ => return Err(format!("Command {cmd} is not session-scoped").into()),
    };
    Ok(json!({"schema_version": 1, "command": cmd, "result": result}))
}

pub(crate) fn calibrate(
    root: &std::path::Path,
    input: &Value,
) -> Result<Value, crate::WorkspaceError> {
    let paths: Vec<std::path::PathBuf> = input.arg("sessions")?;
    if paths.is_empty() {
        return Err("Select at least one recorded session".into());
    }
    let current = crate::project::load(root)?.calibration.unwrap_or_default();
    let fit = ozton_analysis::calibration::fit_sessions(&paths, root, &current);
    Ok(
        json!({"sessions":fit.sessions,"issues":fit.issues,"report":fit.report.map(|report|json!({"profile":report.profile,"sections":report.sections}))}),
    )
}
