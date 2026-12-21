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
            },
        )
    })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_diagnostics::wire;

    use super::*;
    use crate::log;

    #[test]
    fn rate_uses_distinct_timestamps_in_each_stream() {
        let mut recording = wire::FILE_HEADER.to_vec();
        for (kind, time_ms) in [
            ("JOINT_POSITION", 700),
            ("ROBOT_POSE", 200),
            ("JOINT_POSITION", 200),
            ("JOINT_POSITION", 200),
            ("JOINT_POSITION", 325),
        ] {
            let mut frame = Vec::new();
            wire::encode(
                &mut frame,
                kind,
                Some(Duration::from_millis(time_ms)),
                [("source", wire::Value::Text("robot"))],
            )
            .unwrap();
            recording.extend(frame);
        }
        let sessions = log::parse(recording.as_slice()).unwrap();
        let timing: std::collections::BTreeMap<_, _> = streams(&sessions[0]).collect();

        let joint = &timing["JOINT_POSITION [source=robot]"];
        assert_eq!(joint.records, 4);
        assert_eq!(joint.distinct_sample_times, 3);
        assert_eq!(joint.first_s, Some(0.0));
        assert_eq!(joint.last_s, Some(0.5));
        assert_eq!(joint.observed_hz, Some(4.0));
        assert_eq!(joint.largest_gap_s, Some(0.375));

        let pose = &timing["ROBOT_POSE [source=robot]"];
        assert_eq!(pose.distinct_sample_times, 1);
        assert_eq!(pose.observed_hz, None);
        assert_eq!(pose.largest_gap_s, None);
    }
}
