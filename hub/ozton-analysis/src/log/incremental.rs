use std::{
    cmp::Ordering,
    collections::{BTreeMap, BTreeSet},
};

use ozton_log::Packet;

use super::{
    index::{cmp_opt_time, index_row, is_tracking_row, record_stream_source, sort_dedup_path},
    unindex::unindex_row,
    RecordingIntegrity, Row, Session,
};

/// Maintains a single input in producer-local time and stream IDs.
#[derive(Default)]
pub(super) struct IncrementalSession {
    session: Session,
    next_ordinal: usize,
    pending: Vec<Row>,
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
        self.push_row(row);
    }

    pub(super) fn push_row(&mut self, row: Row) {
        record_stream_source(&mut self.session.stream_sources, &row);
        self.pending.push(row);
    }

    pub(super) fn snapshot(&mut self, integrity: RecordingIntegrity) -> Session {
        self.flush();
        self.set_integrity(integrity);
        self.session.clone()
    }

    pub(super) fn finish(mut self, integrity: RecordingIntegrity) -> Session {
        self.flush();
        self.set_integrity(integrity);
        self.session
    }

    fn set_integrity(&mut self, integrity: RecordingIntegrity) {
        self.session.skipped = integrity
            .rejected_frame_candidates
            .saturating_add(usize::from(integrity.trailing_bytes != 0));
        self.session.recording_integrity = Some(integrity);
    }

    fn flush(&mut self) {
        if self.pending.is_empty() {
            return;
        }
        let target_offset = if self
            .pending
            .iter()
            .any(|row| matches!(row.kind.as_str(), "STREAM_CONTEXT" | "TRACKING_UPDATE"))
        {
            super::clock::infer_tracking_offset(self.session.rows.iter().chain(&self.pending))
        } else {
            self.applied_offset
        };
        if opt_bits(target_offset) != opt_bits(self.applied_offset) {
            self.applied_offset = target_offset;
            if !self.session.rows.is_empty() {
                self.reset_index();
            }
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
                    self.reset_index();
                    self.min_raw_ms = Some(batch_min);
                    self.session.origin = batch_min;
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

        if merge.is_empty() {
            merge = std::mem::take(&mut self.pending);
        } else {
            merge.append(&mut self.pending);
        }
        merge.sort_by(|a, b| {
            cmp_opt_time(raw_adjusted_ms(a, offset), raw_adjusted_ms(b, offset))
                .then_with(|| a.line.cmp(&b.line))
        });

        let origin = self.session.origin;
        for row in &mut merge {
            row.time = raw_adjusted_ms(row, offset).map(|raw| (raw - origin) / 1000.0);
        }

        self.append_indexed(merge, touched_paths);
    }

    fn append_indexed(&mut self, merge: Vec<Row>, mut touched_paths: BTreeSet<u64>) {
        let start = self.session.rows.len();
        if start == 0 {
            self.session.rows = merge;
        } else {
            self.session.rows.extend(merge);
        }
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

    fn reset_index(&mut self) {
        self.session.rows.append(&mut self.pending);
        self.pending = std::mem::take(&mut self.session.rows);
        self.min_raw_ms = None;
        self.session = Session {
            stream_sources: std::mem::take(&mut self.session.stream_sources),
            ..Session::default()
        };
        self.raw_planned_paths.clear();
    }
}

impl Session {
    /// Project producer epochs onto their declared session clock. Keep native timestamps
    /// intact for inspection. Never align an input by guessing its wall clock.
    pub fn timeline(inputs: &[Session]) -> Option<Self> {
        let first = inputs.first()?;
        let entity = &first.input.as_ref()?.entity;
        let mut builder = IncrementalSession::default();
        let mut rows = Vec::new();
        for source in inputs {
            let info = source.input.as_ref()?;
            if &info.entity != entity || info.clock.is_none() {
                return None;
            }
            for original in &source.rows {
                let mut row = original.clone();
                row.stream_id = *info.streams.get(&row.stream_id)?;
                if let Some(t) = row.time {
                    let elapsed = (t * 1e6).round() as i64;
                    row.time = Some(info.clock_at(elapsed)?.session_us(elapsed)? as f64 / 1e6);
                }
                record_stream_source(&mut builder.session.stream_sources, &row);
                rows.push(row);
            }
            builder.session.skipped = builder.session.skipped.saturating_add(source.skipped);
        }
        rows.sort_by(|a, b| cmp_opt_time(a.time, b.time));
        for (index, row) in rows.iter_mut().enumerate() {
            row.line = index + 1;
        }
        builder.session.recording_integrity = first.recording_integrity;
        builder.append_indexed(rows, BTreeSet::new());
        Some(builder.session)
    }

    /// Build the same indexed view from a live window, even for previously indexed rows.
    pub fn from_rows(rows: Vec<Row>, skipped: usize) -> Self {
        let mut builder = IncrementalSession {
            pending: rows,
            ..Default::default()
        };
        for row in &builder.pending {
            record_stream_source(&mut builder.session.stream_sources, row);
        }
        builder.flush();
        builder.session.skipped = skipped;
        builder.session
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
