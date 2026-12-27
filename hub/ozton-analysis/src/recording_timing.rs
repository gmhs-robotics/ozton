use serde::Serialize;

use crate::log::Session;

/// Timing of the observations present in one recorded stream.
#[derive(Debug, Serialize)]
pub struct StreamTiming {
    pub records: usize,
    pub distinct_sample_times: usize,
    pub first_s: Option<f64>,
    pub last_s: Option<f64>,
    pub observed_hz: Option<f64>,
    pub largest_gap_s: Option<f64>,
    /// Missing sequence values between accepted camera observations, when measurable.
    pub missing_sequences: Option<u64>,
}

pub fn streams(session: &Session) -> impl Iterator<Item = (&str, StreamTiming)> {
    session.streams.iter().map(|(name, indices)| {
        let mut first = None;
        let mut last = None;
        let mut distinct = 0;
        let mut largest_gap_s: f64 = 0.0;
        for time in indices.iter().filter_map(|&i| session.rows[i].time) {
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
        let observed_hz = first
            .zip(last)
            .and_then(|(start, end)| (end > start).then(|| (distinct - 1) as f64 / (end - start)));
        (
            name.as_str(),
            StreamTiming {
                records: indices.len(),
                distinct_sample_times: distinct,
                first_s: first,
                last_s: last,
                observed_hz,
                largest_gap_s: (distinct > 1).then_some(largest_gap_s),
                missing_sequences: missing_camera_pose_sequences(session, indices),
            },
        )
    })
}

fn missing_camera_pose_sequences(session: &Session, indices: &[usize]) -> Option<u64> {
    let [first, rest @ ..] = indices else {
        return None;
    };
    if rest.is_empty() || session.rows[*first].kind != "CAMERA_POSE" {
        return None;
    }
    let sequence = |row: usize| session.rows[row].unsigned("sequence");
    let mut previous = sequence(*first).filter(|&value| value > 0)?;
    let mut missing = 0;
    for &row in rest {
        let current = sequence(row)?;
        missing += current.checked_sub(previous)?.checked_sub(1)?;
        previous = current;
    }
    Some(missing)
}
