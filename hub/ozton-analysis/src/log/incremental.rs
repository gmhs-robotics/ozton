use std::{
    cmp::Ordering,
    collections::{BTreeMap, BTreeSet},
};

use ozton_log::{Packet, ELAPSED_CLOCK, TRACKING_CLOCK};

use super::{
    index::{
        cmp_opt_time, index_row, is_tracking_row, record_stream_source, sort_dedup_path,
        SKIPPED_SERIES_FIELDS,
    },
    RecordingIntegrity, Row, Session,
};

/// Maintains an indexed [`Session`] incrementally as packets stream from disk,
/// avoiding O(N^2) re-indexing while guaranteeing exact parity with `Session::finish()`.
#[derive(Default)]
pub(super) struct IncrementalSession {
    session: Session,
    next_ordinal: usize,
    pending: Vec<Row>,
    tracking_declared: bool,
    shared_clock_id: Option<String>,
    shared_clock_invalid: bool,
    tracking_update_offsets: Vec<f64>,
    applied_offset: Option<f64>,
    min_raw_ms: Option<f64>,
    raw_planned_paths: BTreeMap<u64, Vec<usize>>,
    id_buf: String,
}

impl IncrementalSession {
    pub(super) fn row_count(&self) -> usize {
        self.session.rows.len() + self.pending.len()
    }

    pub(super) fn push_packet(&mut self, packet: &Packet) {
        self.next_ordinal += 1;
        let row = Row::from_packet(packet, self.next_ordinal);
        record_stream_source(&mut self.session.stream_sources, &row);
        self.observe_clock(&row);
        self.pending.push(row);
    }

    pub(super) fn snapshot(&mut self) -> Session {
        self.flush(false);
        self.session.clone()
    }

    pub(super) fn finish(mut self, integrity: RecordingIntegrity) -> Session {
        self.flush(true);
        self.session.skipped = integrity
            .rejected_frame_candidates
            .saturating_add(usize::from(integrity.trailing_bytes != 0));
        self.session.recording_integrity = Some(integrity);
        self.session
    }

    fn observe_clock(&mut self, row: &Row) {
        if row.kind == "STREAM_CONTEXT" && !self.shared_clock_invalid {
            match row.text("clock") {
                TRACKING_CLOCK if row.stream_id == 0 => {
                    self.tracking_declared = row.value("clock_id").is_none();
                }
                ELAPSED_CLOCK => {
                    let id = row.text("clock_id");
                    if row.text("firmware_clock") != TRACKING_CLOCK
                        || id.is_empty()
                        || self
                            .shared_clock_id
                            .as_deref()
                            .is_some_and(|first| first != id)
                    {
                        self.shared_clock_invalid = true;
                    } else {
                        self.shared_clock_id = Some(id.to_owned());
                    }
                }
                _ => {}
            }
        } else if row.kind == "TRACKING_UPDATE" {
            if let (Some(t), Some(snap)) = (row.time, row.num("snapshot_ms")) {
                let offset = t - snap;
                if offset.is_finite() {
                    self.tracking_update_offsets.push(offset);
                }
            }
        }
    }

    fn compute_tracking_offset(&self) -> Option<f64> {
        if !self.shared_clock_invalid && self.tracking_declared && self.shared_clock_id.is_some() {
            return Some(0.0);
        }
        if self.tracking_update_offsets.len() < 2 {
            return None;
        }
        let mut offsets = self.tracking_update_offsets.clone();
        let middle = offsets.len() / 2;
        let (_, median, _) = offsets.select_nth_unstable_by(middle, f64::total_cmp);
        let median = *median;
        (offsets
            .iter()
            .filter(|&&v| (v - median).abs() <= 5.0)
            .count()
            * 4
            >= offsets.len() * 3)
            .then_some(median)
    }

    fn flush(&mut self, exact_offset: bool) {
        let target_offset = self.compute_tracking_offset();
        let offset_changed = if exact_offset {
            opt_bits(target_offset) != opt_bits(self.applied_offset)
        } else {
            match (self.applied_offset, target_offset) {
                (None, None) => false,
                (Some(a), Some(b)) => (a - b).abs() > 0.5,
                _ => true,
            }
        };
        if offset_changed {
            self.applied_offset = target_offset;
            self.rebuild_all();
            return;
        }
        if self.pending.is_empty() {
            return;
        }

        let offset = self.applied_offset;
        let mut has_untimed = false;
        let mut batch_min_raw_ms: Option<f64> = None;
        for row in &self.pending {
            if let Some(raw) = raw_adjusted_ms(row, offset) {
                batch_min_raw_ms = Some(match batch_min_raw_ms {
                    Some(prev) if prev.total_cmp(&raw) != Ordering::Greater => prev,
                    _ => raw,
                });
            } else {
                has_untimed = true;
            }
        }

        if let Some(batch_min) = batch_min_raw_ms {
            match self.min_raw_ms {
                None => {
                    self.min_raw_ms = Some(batch_min);
                    self.session.origin = batch_min;
                }
                Some(cur_min) if batch_min.total_cmp(&cur_min) == Ordering::Less => {
                    self.rebuild_all();
                    return;
                }
                Some(_) => {}
            }
        }
        self.session.tracking_offset_ms = offset;

        let min_key = if has_untimed { None } else { batch_min_raw_ms };
        let split = if self.session.rows.is_empty() {
            0
        } else {
            let last_key = raw_adjusted_ms(self.session.rows.last().unwrap(), offset);
            if cmp_opt_time(last_key, min_key) != Ordering::Greater {
                self.session.rows.len()
            } else {
                self.session.rows.partition_point(|r| {
                    cmp_opt_time(raw_adjusted_ms(r, offset), min_key) != Ordering::Greater
                })
            }
        };

        let mut touched_paths = BTreeSet::new();
        let mut merge = if split < self.session.rows.len() {
            let tail = self.session.rows.split_off(split);
            for row in tail.iter().rev() {
                unindex_row(
                    &mut self.session,
                    &mut self.raw_planned_paths,
                    row,
                    &mut self.id_buf,
                    &mut touched_paths,
                );
            }
            tail
        } else {
            Vec::new()
        };

        merge.append(&mut self.pending);
        merge.sort_by(|a, b| {
            cmp_opt_time(raw_adjusted_ms(a, offset), raw_adjusted_ms(b, offset))
                .then_with(|| a.line.cmp(&b.line))
        });

        let origin = self.session.origin;
        for row in &mut merge {
            row.time = raw_adjusted_ms(row, offset).map(|raw| (raw - origin) / 1000.0);
        }

        let start = self.session.rows.len();
        self.session.rows.extend(merge);
        for i in start..self.session.rows.len() {
            let raw_paths = &mut self.raw_planned_paths;
            index_row(
                &self.session.rows,
                &mut self.session.event_indices,
                &mut self.session.pose_tracks,
                &mut self.session.port_streams,
                &mut self.session.streams,
                &mut self.session.series,
                i,
                &mut self.id_buf,
                |path_id, idx| {
                    raw_paths.entry(path_id).or_default().push(idx);
                    touched_paths.insert(path_id);
                },
            );
        }

        for path_id in touched_paths {
            if let Some(raw) = self.raw_planned_paths.get(&path_id) {
                let mut sorted = raw.clone();
                sort_dedup_path(&self.session.rows, &mut sorted);
                self.session.planned_paths.insert(path_id, sorted);
            }
        }
        self.session.duration = self
            .session
            .rows
            .last()
            .and_then(|r| r.time)
            .unwrap_or(0.0)
            .max(0.0);
    }

    fn rebuild_all(&mut self) {
        self.session.rows.append(&mut self.pending);
        let offset = self.applied_offset;
        self.session.tracking_offset_ms = offset;
        self.min_raw_ms = self
            .session
            .rows
            .iter()
            .filter_map(|r| raw_adjusted_ms(r, offset))
            .min_by(f64::total_cmp);
        self.session.origin = self.min_raw_ms.unwrap_or(0.0);
        self.session.rows.sort_by(|a, b| {
            cmp_opt_time(raw_adjusted_ms(a, offset), raw_adjusted_ms(b, offset))
                .then_with(|| a.line.cmp(&b.line))
        });

        self.session.duration = 0.0;
        self.session.event_indices.clear();
        self.session.port_streams.clear();
        self.session.streams.clear();
        self.session.pose_tracks.clear();
        self.session.series.clear();
        self.session.planned_paths.clear();
        self.raw_planned_paths.clear();

        let origin = self.session.origin;
        for i in 0..self.session.rows.len() {
            let time =
                raw_adjusted_ms(&self.session.rows[i], offset).map(|raw| (raw - origin) / 1000.0);
            self.session.rows[i].time = time;
            if let Some(t) = time {
                self.session.duration = self.session.duration.max(t);
            }
            let raw_paths = &mut self.raw_planned_paths;
            index_row(
                &self.session.rows,
                &mut self.session.event_indices,
                &mut self.session.pose_tracks,
                &mut self.session.port_streams,
                &mut self.session.streams,
                &mut self.session.series,
                i,
                &mut self.id_buf,
                |path_id, idx| {
                    raw_paths.entry(path_id).or_default().push(idx);
                },
            );
        }
        for (&path_id, raw) in &self.raw_planned_paths {
            let mut sorted = raw.clone();
            sort_dedup_path(&self.session.rows, &mut sorted);
            self.session.planned_paths.insert(path_id, sorted);
        }
    }
}

fn unindex_row(
    session: &mut Session,
    raw_planned_paths: &mut BTreeMap<u64, Vec<usize>>,
    row: &Row,
    id: &mut String,
    touched_paths: &mut BTreeSet<u64>,
) {
    if crate::analysis::event(row) {
        session.event_indices.pop();
    }
    if row.time.is_some() {
        if row.kind == "PATH_SAMPLE" {
            if let Some(path_id) = row.unsigned("path_id") {
                if let Some(indices) = raw_planned_paths.get_mut(&path_id) {
                    indices.pop();
                    if indices.is_empty() {
                        raw_planned_paths.remove(&path_id);
                        session.planned_paths.remove(&path_id);
                    } else {
                        touched_paths.insert(path_id);
                    }
                }
            }
        }
        row.write_identity(id);
        if row.kind == "ROBOT_POSE" {
            if let Some(samples) = session.pose_tracks.get_mut(id.as_str()) {
                samples.pop();
                if samples.is_empty() {
                    session.pose_tracks.remove(id.as_str());
                }
            }
        }
        let port = row
            .num("port")
            .filter(|&p| (1.0..=21.0).contains(&p))
            .map(|p| p as u8);
        if let Some(indices) = session.streams.get_mut(id.as_str()) {
            indices.pop();
            if indices.is_empty() {
                session.streams.remove(id.as_str());
                if let Some(port) = port {
                    if let Some(names) = session.port_streams.get_mut(&port) {
                        if let Some(pos) = names.iter().rposition(|name| name == id) {
                            names.remove(pos);
                        }
                        if names.is_empty() {
                            session.port_streams.remove(&port);
                        }
                    }
                }
            }
        }
        id.push('.');
        let prefix = id.len();
        for (key, value) in row.fields() {
            if SKIPPED_SERIES_FIELDS.contains(&key) {
                continue;
            }
            if value.as_number().is_some() {
                id.truncate(prefix);
                id.push_str(key);
                if let Some(points) = session.series.get_mut(id.as_str()) {
                    points.pop();
                    if points.is_empty() {
                        session.series.remove(id.as_str());
                    }
                }
            }
        }
    }
}

fn raw_adjusted_ms(row: &Row, offset: Option<f64>) -> Option<f64> {
    let mut ms = row.timestamp_us.map(|t| t as f64 / 1000.0)?;
    if let Some(offset) = offset.filter(|&o| o != 0.0) {
        if is_tracking_row(row) {
            ms += offset;
        }
    }
    Some(ms)
}

fn opt_bits(value: Option<f64>) -> Option<u64> {
    value.map(f64::to_bits)
}
