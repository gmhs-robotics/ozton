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
