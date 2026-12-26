use ozton_log as wire;

use super::{clock, PoseSample, Row, Session};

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
        for row in self
            .rows
            .iter()
            .filter(|row| row.kind == wire::Source::KIND)
        {
            let source = (row.timestamp_us.is_none())
                .then(|| wire::Source::from_fields(row.fields()))
                .flatten();
            self.stream_sources
                .entry(row.stream_id)
                .and_modify(|previous| {
                    if *previous != source {
                        *previous = None;
                    }
                })
                .or_insert(source);
        }
        self.tracking_offset_ms = if self.simulated_tracking_clock().is_some() {
            Some(0.0)
        } else {
            clock::infer_tracking_offset(&self.rows)
        };
        if let Some(offset) = self.tracking_offset_ms.filter(|offset| *offset != 0.0) {
            for row in &mut self.rows {
                if matches!(
                    row.kind.as_str(),
                    "LOCALIZATION"
                        | "LOCALIZATION_POSE"
                        | "LOCALIZATION_RANGE"
                        | "VELOCITY_UNCERTAINTY"
                        | "TRACKING_INPUT"
                        | "TRACKING_WHEEL"
                ) || row.pose_role() == Some("robot")
                {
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
        self.rows.sort_by(|a, b| match (a.time, b.time) {
            (Some(a), Some(b)) => a.total_cmp(&b),
            (None, None) => std::cmp::Ordering::Equal,
            (None, _) => std::cmp::Ordering::Less,
            (_, None) => std::cmp::Ordering::Greater,
        });
        self.event_indices.clear();
        self.port_streams.clear();
        // Reuse the scratch key across every row. Only distinct channels own
        // a key in the index, even for long high-frequency simulations.
        let mut id = String::new();
        for (i, row) in self.rows.iter_mut().enumerate() {
            if crate::analysis::event(row) {
                self.event_indices.push(i);
            }
            if let Some(raw_time) = row.time {
                let time = (raw_time - self.origin) / 1000.0;
                row.time = Some(time);
                self.duration = self.duration.max(time);
                if row.kind == "PATH_SAMPLE" {
                    if let Some(id) = row.unsigned("path_id") {
                        self.planned_paths.entry(id).or_default().push(i);
                    }
                }
                row.write_identity(&mut id);
                if row.kind == "ROBOT_POSE" {
                    append(
                        &mut self.pose_tracks,
                        &id,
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
                    if !self.streams.contains_key(&id) {
                        self.port_streams.entry(port).or_default().push(id.clone());
                    }
                }
                append(&mut self.streams, &id, i);
                id.push('.');
                let prefix = id.len();
                for (key, value) in row.fields() {
                    if [
                        "t_ms",
                        "sample_ms",
                        "sample_us",
                        "seq",
                        "sequence",
                        "port",
                        "index",
                        "path_id",
                        "sample_index",
                    ]
                    .contains(&key)
                    {
                        continue;
                    }
                    if let Some(v) = value.as_number() {
                        id.truncate(prefix);
                        id.push_str(key);
                        append(&mut self.series, &id, [time, v]);
                    }
                }
            }
        }
        // Pre-sort and deduplicate planned path samples once so per-frame reads are O(k).
        for indices in self.planned_paths.values_mut() {
            indices.sort_by_key(|&i| self.rows[i].unsigned("sample_index").unwrap_or(u64::MAX));
            indices.dedup_by_key(|i| self.rows[*i].unsigned("sample_index"));
        }
    }
}

// The entry API would allocate a String for every sample on the hot path.
fn append<T>(map: &mut std::collections::BTreeMap<String, Vec<T>>, key: &str, value: T) {
    match map.get_mut(key) {
        Some(samples) => samples.push(value),
        None => {
            map.insert(key.to_owned(), vec![value]);
        }
    }
}
