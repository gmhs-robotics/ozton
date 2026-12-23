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

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_log as wire;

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
            let time = Duration::from_millis(time_ms);
            if kind == "ROBOT_POSE" {
                wire::RobotPose::new(wire::PoseMethod::Estimated, [0.0; 3])
                    .encode(&mut frame, time, [])
                    .unwrap();
            } else {
                wire::encode(
                    &mut frame,
                    kind,
                    Some(time),
                    [("source", wire::Value::Text("robot"))],
                )
                .unwrap();
            }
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

    #[test]
    fn counts_only_numbered_camera_observations_between_recorded_samples() {
        let base = u64::MAX - 8;
        assert_eq!(
            camera_missing(&[Some(base), Some(base + 1), Some(base + 5)]),
            Some(3)
        );
        assert_eq!(camera_missing(&[Some(base), Some(base + 1)]), Some(0));
        for sequences in [
            &[Some(1)][..],
            &[Some(1), None, Some(3)],
            &[Some(0), Some(2)],
            &[Some(1), Some(1)],
            &[Some(2), Some(1)],
        ] {
            assert_eq!(camera_missing(sequences), None);
        }
    }

    fn camera_missing(sequences: &[Option<u64>]) -> Option<u64> {
        let mut recording = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for (index, &sequence) in sequences.iter().enumerate() {
            use wire::flat;
            let time = Duration::from_millis(10 * index as u64);
            wire::encode_record(&mut frame, 0, Some(time), |builder| {
                let id = builder.create_string("field");
                let field_map = flat::FieldMap::create(
                    builder,
                    &flat::FieldMapArgs {
                        id: Some(id),
                        revision: 1,
                    },
                );
                let camera = flat::CameraPose::create(
                    builder,
                    &flat::CameraPoseArgs {
                        sequence: sequence.unwrap_or_default(),
                        position: Some(&flat::PlanarPose::new(0.0, 0.0, 0.0)),
                        field_map: Some(field_map),
                        ..Default::default()
                    },
                );
                Ok((flat::Payload::CameraPose, camera.as_union_value()))
            })
            .unwrap();
            recording.extend_from_slice(&frame);
            if index == 0 || index == sequences.len() - 1 {
                wire::RobotPose::new(wire::PoseMethod::Estimated, [0.0; 3])
                    .encode(&mut frame, time, [])
                    .unwrap();
                recording.extend_from_slice(&frame);
            }
        }
        let sessions = log::parse(recording.as_slice()).unwrap();
        let timing: std::collections::BTreeMap<_, _> = streams(&sessions[0]).collect();
        assert_eq!(timing["ROBOT_POSE [source=robot]"].missing_sequences, None);
        timing["CAMERA_POSE"].missing_sequences
    }
}
