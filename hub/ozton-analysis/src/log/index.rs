use std::{cmp::Ordering, collections::BTreeMap};

use ozton_log as wire;

use super::{PoseSample, Row};

pub(super) const SKIPPED_SERIES_FIELDS: [&str; 9] = [
    "t_ms",
    "sample_ms",
    "sample_us",
    "seq",
    "sequence",
    "port",
    "index",
    "path_id",
    "sample_index",
];

pub(super) fn record_stream_source(
    stream_sources: &mut BTreeMap<wire::StreamId, Option<wire::Source>>,
    row: &Row,
) {
    if row.kind != wire::Source::KIND {
        return;
    }
    let source = (row.timestamp_us.is_none())
        .then(|| wire::Source::from_fields(row.fields()))
        .flatten();
    stream_sources
        .entry(row.stream_id)
        .and_modify(|previous| {
            if *previous != source {
                *previous = None;
            }
        })
        .or_insert(source);
}

pub(super) fn is_tracking_row(row: &Row) -> bool {
    matches!(
        row.kind.as_str(),
        "LOCALIZATION"
            | "LOCALIZATION_POSE"
            | "LOCALIZATION_RANGE"
            | "VELOCITY_UNCERTAINTY"
            | "TRACKING_INPUT"
            | "TRACKING_WHEEL"
            | wire::mcl::KIND
    ) || row.pose_role() == Some("robot")
}

pub(super) fn cmp_opt_time(a: Option<f64>, b: Option<f64>) -> Ordering {
    match (a, b) {
        (Some(a), Some(b)) => a.total_cmp(&b),
        (None, None) => Ordering::Equal,
        (None, _) => Ordering::Less,
        (_, None) => Ordering::Greater,
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn index_row(
    rows: &[Row],
    event_indices: &mut Vec<usize>,
    pose_tracks: &mut BTreeMap<String, Vec<PoseSample>>,
    port_streams: &mut BTreeMap<u8, Vec<String>>,
    streams: &mut BTreeMap<String, Vec<usize>>,
    series: &mut BTreeMap<String, Vec<[f64; 2]>>,
    i: usize,
    id: &mut String,
    mut on_path_sample: impl FnMut(u64, usize),
) {
    let row = &rows[i];
    if crate::analysis::event(row) {
        event_indices.push(i);
    }
    if let Some(time) = row.time {
        if row.kind == "PATH_SAMPLE" {
            if let Some(path_id) = row.unsigned("path_id") {
                on_path_sample(path_id, i);
            }
        }
        row.write_identity(id);
        if row.kind == "ROBOT_POSE" {
            append(
                pose_tracks,
                id,
                PoseSample {
                    time,
                    line: row.line,
                    position: row
                        .robot_pose()
                        .map(|pose| [pose.x_m as f32, pose.y_m as f32]),
                },
            );
        }
        if let Some(port) = row.num("port").filter(|&p| (1.0..=21.0).contains(&p)) {
            let port = port as u8;
            if !streams.contains_key(id.as_str()) {
                port_streams.entry(port).or_default().push(id.clone());
            }
        }
        append(streams, id, i);
        id.push('.');
        let prefix = id.len();
        for (key, value) in row.fields() {
            if SKIPPED_SERIES_FIELDS.contains(&key) {
                continue;
            }
            if let Some(v) = value.as_number() {
                id.truncate(prefix);
                id.push_str(key);
                append(series, id, [time, v]);
            }
        }
    }
}

pub(super) fn sort_dedup_path(rows: &[Row], indices: &mut Vec<usize>) {
    indices.sort_by_key(|&i| rows[i].unsigned("sample_index").unwrap_or(u64::MAX));
    indices.dedup_by_key(|i| rows[*i].unsigned("sample_index"));
}

// The entry API would allocate a String for every sample on the hot path.
fn append<T>(map: &mut BTreeMap<String, Vec<T>>, key: &str, value: T) {
    match map.get_mut(key) {
        Some(samples) => samples.push(value),
        None => {
            map.insert(key.to_owned(), vec![value]);
        }
    }
}
