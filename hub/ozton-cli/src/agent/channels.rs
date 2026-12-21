use serde_json::{Value, json};

use crate::{analysis, log::Session};

pub(super) fn describe(session: &Session) -> Value {
    let channels: Vec<_> = session
        .series
        .iter()
        .map(|(name, values)| json!({"channel": name, "stats": analysis::stats(values)}))
        .collect();
    let timing: Vec<_> = session
        .streams
        .iter()
        .map(|(name, indices)| {
            let mut first = None;
            let mut last = None;
            let mut distinct = 0;
            let mut largest_gap_s: f64 = 0.0;
            for &index in indices {
                let Some(time) = session.rows[index].time else {
                    continue;
                };
                if let Some(previous) = last {
                    if previous == time {
                        continue;
                    }
                    largest_gap_s = largest_gap_s.max(time - previous);
                }
                first.get_or_insert(time);
                last = Some(time);
                distinct += 1;
            }
            let duration = first.zip(last).map_or(0.0, |(start, end)| end - start);
            json!({
                "stream": name,
                "records": indices.len(),
                "distinct_sample_times": distinct,
                "first_s": first,
                "last_s": last,
                "observed_hz": (distinct > 1).then(|| (distinct - 1) as f64 / duration),
                "largest_gap_s": (distinct > 1).then_some(largest_gap_s)
            })
        })
        .collect();
    json!({
        "channels": channels,
        "streams": session.streams.keys().collect::<Vec<_>>(),
        "stream_timing": timing
    })
}
