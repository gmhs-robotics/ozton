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
    let lo = input.arg::<Option<f64>>("start_s")?.unwrap_or(0.);
    let hi = input.arg::<Option<f64>>("end_s")?.unwrap_or(f64::MAX);
    if !lo.is_finite() || !hi.is_finite() || lo < 0.0 || hi < lo {
        return Err("Invalid interval".into());
    }
    Ok((lo, hi))
}
/// Execute a session-scoped analysis command directly on an already-decoded session.
/// Used by the desktop, its HTTP MCP listener and local IPC.
pub(crate) fn dispatch(
    cmd: &str,
    input: &Value,
    s: &log::Session,
    path: &str,
    session_index: usize,
) -> Result<Value, crate::WorkspaceError> {
    let offset = input.arg::<Option<usize>>("offset")?.unwrap_or_default();
    let limit = input.arg::<Option<usize>>("limit")?.unwrap_or(50);
    let result = match cmd {
        "inspect" => json!({
            "path": path,
            "session_index": session_index,
            "source": "hub_live_memory",
            "sessions": [analysis::summary(s)]
        }),
        "channels" => channels::describe(s),
        "telemetry-window" => {
            let mut data = channels::window(s, input, offset)?;
            data["path"] = json!(path);
            data["session_index"] = json!(session_index);
            data
        }
        "events" => {
            let (start, end) = window(input)?;
            let bounded = input["start_s"].is_number() || input["end_s"].is_number();
            let contains = input["contains"].as_str().map(str::to_lowercase);
            let level = input["level"].as_str();
            let events = s
                .event_indices
                .iter()
                .filter_map(|&index| s.rows.get(index))
                .filter(|row| {
                    (!bounded || row.time.is_some_and(|time| (start..=end).contains(&time)))
                        && level.is_none_or(|level| row.text("level").eq_ignore_ascii_case(level))
                        && contains.as_ref().is_none_or(|needle| {
                            row.kind.to_lowercase().contains(needle)
                                || analysis::event_title(row).to_lowercase().contains(needle)
                        })
                })
                .map(analysis::row);
            if input["newest_first"] == true {
                page(events.rev(), offset, limit)?
            } else {
                page(events, offset, limit)?
            }
        }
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
                offset,
                limit,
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
                offset,
                limit,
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
    let fit = crate::calibration::fit_sessions(&paths, root, &current);
    Ok(
        json!({"sessions":fit.sessions,"baseline":fit.baseline,"issues":fit.issues,"report":fit.report.map(|report|json!({"profile":report.profile,"sections":report.sections}))}),
    )
}
