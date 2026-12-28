use std::{cmp::Ordering, collections::BTreeMap};

use ozton_log as wire;

use super::{clock, PoseSample, Row, Session};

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

impl Session {
    /// Build the same indexed view used for recordings from a bounded live window.
    pub fn from_rows(rows: Vec<Row>, skipped: usize) -> Self {
        let mut session = Self {
            rows,
            skipped,
            ..Self::default()
        };
        session.finish();
        session
    }

    pub(super) fn finish(&mut self) {
        for row in &self.rows {
            record_stream_source(&mut self.stream_sources, row);
        }
        self.tracking_offset_ms = if self.shared_tracking_clock().is_some() {
            Some(0.0)
        } else {
            clock::infer_tracking_offset(&self.rows)
        };
        if let Some(offset) = self.tracking_offset_ms.filter(|offset| *offset != 0.0) {
            for row in &mut self.rows {
                if is_tracking_row(row) {
                    row.time = row.time.map(|v| v + offset);
                }
            }
        }
        self.origin = self
            .rows
            .iter()
            .filter_map(|r| r.time)
            .min_by(f64::total_cmp)
            .unwrap_or(0.0);
        // Keep untimed metadata accessible without assigning it a fabricated clock.
        self.rows.sort_by(|a, b| cmp_opt_time(a.time, b.time));
        self.event_indices.clear();
        self.port_streams.clear();
        // Reuse the scratch key across every row. Only distinct channels own
        // a key in the index, even for long high-frequency simulations.
        let mut id = String::new();
        for i in 0..self.rows.len() {
            if let Some(raw_time) = self.rows[i].time {
                let time = (raw_time - self.origin) / 1000.0;
                self.rows[i].time = Some(time);
                self.duration = self.duration.max(time);
            }
            let planned = &mut self.planned_paths;
            index_row(
                &self.rows,
                &mut self.event_indices,
                &mut self.pose_tracks,
                &mut self.port_streams,
                &mut self.streams,
                &mut self.series,
                i,
                &mut id,
                |path_id, row_index| {
                    planned.entry(path_id).or_default().push(row_index);
                },
            );
        }
        // Pre-sort and deduplicate planned path samples once so per-frame reads are O(k).
        for indices in self.planned_paths.values_mut() {
            sort_dedup_path(&self.rows, indices);
        }
    }
}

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
