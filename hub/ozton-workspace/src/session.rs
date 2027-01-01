//! Execute identical queries against a recorded session or a live snapshot.
mod channels {
    use ozton_analysis::{analysis, log::Session, recording_timing};
    use serde::Serialize;
    use serde_json::{json, Value};

    #[derive(Serialize)]
    struct NamedTiming<'a> {
        stream: &'a str,
        #[serde(flatten)]
        timing: recording_timing::StreamTiming,
    }

    pub(super) fn describe(session: &Session) -> Value {
        let channels: Vec<_> = session
            .series
            .iter()
            .map(|(name, values)| json!({"channel": name, "stats": analysis::stats(values)}))
            .collect();
        let timing: Vec<_> = recording_timing::streams(session)
            .map(|(stream, timing)| NamedTiming { stream, timing })
            .collect();
        json!({
            "channels": channels,
            "streams": session.streams.keys().collect::<Vec<_>>(),
            "stream_timing": timing
        })
    }

    pub(super) fn window(
        session: &Session,
        input: &Value,
        offset: usize,
    ) -> Result<Value, crate::WorkspaceError> {
        use crate::execute::Arguments;
        let samples = input.arg::<Option<usize>>("samples")?.unwrap_or(8);
        let requested = input.arg::<Option<Vec<&str>>>("channels")?;
        let contains = input["contains"].as_str().map(str::to_lowercase);
        if samples > 32 {
            return Err("samples must be 0..32 per channel".into());
        }
        if let Some(channels) = &requested {
            if contains.is_some() || channels.is_empty() || channels.len() > 16 {
                return Err("Select 1..16 exact channels or a contains filter".into());
            }
            for channel in channels {
                if !session.series.contains_key(*channel) {
                    return Err(format!("Unknown channel {channel:?}. Use telemetry_window with contains to find channel names.").into());
                }
            }
        }
        let (start, _) = super::window(input)?;
        let end = input["end_s"].as_f64().unwrap_or_else(|| {
            session
                .series
                .values()
                .filter_map(|points| points.last().map(|point| point[0]))
                .fold(session.duration, f64::max)
        });
        let start = if input["start_s"].is_null() {
            (end - 5.).max(0.)
        } else {
            start
        };
        if end < start {
            return Err("start_s is after the last recorded sample".into());
        }
        let mut matches = session
            .series
            .iter()
            .filter(|(name, _)| {
                requested
                    .as_ref()
                    .is_none_or(|channels| channels.contains(&name.as_str()))
                    && contains
                        .as_ref()
                        .is_none_or(|needle| name.to_lowercase().contains(needle))
            })
            .skip(offset);
        let items = matches
            .by_ref()
            .take(16)
            .map(|(name, data)| summarize(name, data, start, end, samples))
            .collect::<Vec<_>>();
        let next = matches.next().map(|_| offset + items.len());
        let page = json!({"start_s":start,"end_s":end,"offset":offset,"next_offset":next,"items":items,"count":items.len()});
        Ok(page)
    }

    fn summarize(name: &str, data: &[[f64; 2]], start: f64, end: f64, samples: usize) -> Value {
        let points = data
            .iter()
            .copied()
            .filter(|p| (start..=end).contains(&p[0]))
            .collect::<Vec<_>>();
        let count = samples.min(points.len());
        let values = (0..count)
            .filter_map(|i| {
                let index = if count == 1 {
                    points.len() - 1
                } else {
                    i * (points.len() - 1) / (count - 1)
                };
                points.get(index)
            })
            .collect::<Vec<_>>();
        let minimum = points.iter().min_by(|a, b| a[1].total_cmp(&b[1]));
        let maximum = points.iter().max_by(|a, b| a[1].total_cmp(&b[1]));
        let largest_gap = points
            .windows(2)
            .map(|pair| pair[1][0] - pair[0][0])
            .max_by(f64::total_cmp);
        json!({"channel":name,"stats":analysis::stats(&points),"min_sample":minimum,
            "max_sample":maximum,"first":points.first(),"last":points.last(),
            "largest_gap_s":largest_gap,"samples":values})
    }
}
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
