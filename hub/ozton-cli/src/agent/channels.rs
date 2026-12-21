use ozton_analysis::recording_timing;
use serde::Serialize;
use serde_json::{Value, json};

use crate::{analysis, log::Session};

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
